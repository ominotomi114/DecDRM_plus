//! The DRM30 receiver chain.
//!
//! [`Receiver`] is push-driven: feed it interleaved sound-card / file samples at
//! 48 kHz with [`Receiver::push`] and collect [`ReceiverEvent`]s. Internally the
//! stages are:
//!
//! ```text
//! input ─▶ SRO resampler ─▶ frequency acquisition / mixer ─▶ time sync (mode,
//! symbol timing) ─▶ OFDM ─▶ frame sync + frequency tracking ─▶ channel estimation
//! ─▶ cell demapping ─▶ FAC / SDC / MSC decoding
//! ```
//!
//! with feedback of the frequency offset (pilots → mixer), timing (impulse
//! response → time sync) and sample-rate offset (impulse-response drift →
//! resampler), mirroring Dream's `CDRMReceiver`.

pub mod chanest;
pub mod diversity;
pub mod framesync;
pub mod freqacq;
pub mod input;
pub mod ofdm;
pub mod scatter;
pub mod timesync;
mod chain;
mod mscdec;

pub use chain::{CHAN_ROWS, ChainVisuals, MscConfig, MscFrame, SdcBlock};
pub use chanest::{ChanEstTuning, PdsAxis};
pub use diversity::{CarrierMix, DiversityReceiver, DiversityStats, MixRecord, MscCells, RECENT_MIX};
pub use scatter::DelayDoppler;
pub use input::{InputFormat, RealChannel};

use crate::dsp::resampler::FracResampler;
use crate::fac::{ChannelParams, Fac};
use crate::fec::qam::MetricKind;
use crate::params::{RobustnessMode, SpectrumOccupancy, WorkingRate};
use crate::{Cplx, Real};
use chain::SymbolChain;
use freqacq::FreqAcquisition;
use input::InputConverter;
use std::collections::VecDeque;
use std::f64::consts::PI;
use timesync::{TimeSync, TimeSyncEvent};

/// Symbols of time sync without a valid FAC before restarting acquisition. Sized for modes
/// A-D, whose symbols are 20-26.7 ms: 150 of them is 3-4 s.
const MAX_SYMBOLS_WITHOUT_FAC: usize = 150;
/// [`MAX_SYMBOLS_WITHOUT_FAC`] in seconds, which is what mode E needs instead of a count:
/// its symbols are 2.5 ms, so 150 of them is only 0.375 s — far too little for a mode E
/// signal whose carrier the mixer has only roughly on frequency (§8.4.2 gives the mode no
/// frequency reference cells, so the guard-interval tracker has to pull the carrier in and
/// the frame alignment has to be found, which takes a second or so). Modes A-D keep the
/// symbol count, which is what their tests were tuned against.
const FAC_WAIT_S: Real = 4.0;
/// A frequency acquisition that no FAC has confirmed yet is dropped at once when the
/// input power rises this many times (10 dB) above its level during the search: the
/// detection predates the signal. A virtual audio cable, for instance, carries the
/// ±1 LSB dither of an idle player before the SDR audio starts, and that dither's
/// spectral lines can pass the pilot test; without this the receiver would wait
/// `MAX_SYMBOLS_WITHOUT_FAC` symbols (4 s in mode B) on the wrong frequency.
const ACQ_POWER_JUMP: Real = 10.0;
/// The rise must last this long, s (a click is not a signal).
const ACQ_POWER_JUMP_S: Real = 0.05;
/// Consecutive bad FACs (while locked) before restarting acquisition.
const MAX_BAD_FACS_LOCKED: usize = 10;
/// Timing-loss detection from the cyclic-prefix correlation (a timing jump, e.g.
/// samples lost or inserted by a network stream, makes it collapse while the input
/// power stays; a fade lowers both). Averaging lengths in symbols:
const CP_FAST_SYMBOLS: Real = 4.0;
const CP_SLOW_SYMBOLS: Real = 60.0;
/// The correlation counts as collapsed below this fraction of its reference ...
const CP_LOSS_RATIO: Real = 0.35;
/// ... while the power stays above this fraction of its reference ...
const CP_POWER_RATIO: Real = 0.5;
/// ... for this many symbols; with 2 bad FACs in a row the receiver then restarts at
/// once instead of after `MAX_BAD_FACS_LOCKED`.
const CP_LOSS_SYMBOLS: usize = 8;
const CP_LOSS_BAD_FACS: usize = 2;
/// Symbols per fine carrier estimate for mode E (see [`Receiver::track_cp_frequency`]): 16
/// symbols are 40 ms there, and the block averages the guard correlation's phase noise
/// (a few Hz per symbol) down to about a hertz.
const CP_TRACK_SYMBOLS: usize = 16;
/// Guard correlations weaker than this are not used for the carrier estimate: below it the
/// phase is noise (a collapse at a timing jump, or a deep fade).
const CP_TRACK_MIN_RHO: Real = 0.35;
/// Good FACs before switching timing to impulse-response tracking.
const DELAYED_TRACKING_FACS: usize = 2;
/// Limit of the sample-rate offset correction, Hz.
const MAX_SRO_HZ: Real = 200.0;
/// Pilot-slope SRO estimates above this fraction are applied during acquisition.
/// Only offsets the receiver cannot lock on by itself need it (it locks up to
/// ~1000 ppm and then measures the offset from the impulse-response drift); on
/// fading channels the pilot-slope estimate is noisy (hundreds of ppm on DRM
/// channel 3), so it must also be confirmed.
const SRO_ACQ_THRESHOLD: Real = 600e-6;
/// Pilot-slope estimates are compared every this many symbols; two successive ones
/// (nearly independent: the estimate averages over 0.5 s) must agree.
const SRO_ACQ_BLOCK: usize = 40;

/// Receiver configuration.
#[derive(Debug, Clone)]
pub struct ReceiverConfig {
    pub input: InputFormat,
    /// Channels in the interleaved input.
    pub channels: usize,
    /// Channel-estimator overrides (normally the per-mode Wiener defaults; a sweep sets them
    /// here — see [`ChanEstTuning`]).
    pub chanest: ChanEstTuning,
    /// Mirror the spectrum (manual).
    pub flip: bool,
    /// Also accept spectrally inverted signals during acquisition.
    pub auto_flip: bool,
    /// Additional MLC decoding passes for the MSC. Dream uses 1; 2 (the default, and
    /// what ES 201 980 annex A assumes) gains ~0.3–0.5 dB with 64-QAM for ~15 % more
    /// CPU time; more passes gain nothing measurable.
    pub msc_iterations: usize,
    /// Soft metric of the MSC decoder (FAC and SDC keep `MetricKind::default()`,
    /// Dream's). Default: [`MSC_METRIC`].
    pub metric: MetricKind,
    /// A branch of diversity reception: hand the equalised MSC cells out per multiplex
    /// frame ([`ReceiverEvent::MscCells`]) for the combiner instead of decoding them.
    pub diversity_branch: bool,
    /// Working sample rate of the input: the rate the OFDM baseband is demodulated at, in Hz.
    /// Modes A–D are received at 48 kHz (the default); robustness mode E (DRM+) needs
    /// [`WorkingRate::R120`] or more, because its 213 carriers reach ±47.11 kHz.
    pub working_rate: WorkingRate,
    /// Decode this robustness mode instead of searching for one, at this spectrum
    /// occupancy (see [`Receiver::set_mode`]). Pinning is no longer needed for mode E
    /// (DRM+): the frequency scan finds its spectrum plateau, the time sync identifies the
    /// mode, and the guard interval refines the carrier (see [`Receiver::track_cp_frequency`]),
    /// at 120/192 kHz. It remains a shortcut when both the mode and the centre frequency are
    /// known, and skips the second or so the search takes. A pinned receiver runs at DC with
    /// no frequency search, so a signal pinned while off centre by more than the guard
    /// interval's ±222 Hz decodes nothing.
    pub pinned: Option<(RobustnessMode, SpectrumOccupancy)>,
    /// DC carrier frequency of the input, Hz, for a **pinned** receiver: the mixer runs at
    /// this offset instead of at 0. A pinned receiver does not search for the signal, and a
    /// DRM+ recording whose carrier is off centre (the reference recordings carry +20 kHz)
    /// would otherwise decode nothing. Ignored while searching — the scan finds the carrier
    /// itself — and refined from there by the tracking loop once the FAC arrives.
    pub dc_hz: Real,
}

/// The default MSC soft metric: the Huber shape with Dream's amplitude weighting and a
/// threshold of a quarter of each level's subset half-distance. Measured with
/// `examples/bercurve` on DRM channels 1–5 (64-QAM R = 0.6, 3–4 seeds × 300–600 s per
/// point) against Dream's linear metric: never worse at BER 1e-4 (−0.01 to −0.07 dB),
/// and 0.17 / 0.11 dB better at an MSC frame error rate of 1 % on channels 1 / 2
/// (neutral within ±0.05 dB on 3–5). Weighting by |h|² instead (the Euclidean metric,
/// or the Huber shape with |h|²) costs 0.2–0.4 dB on the fading channels; larger
/// thresholds trade BER 1e-4 on channel 3 for frame errors on channel 1.
pub const MSC_METRIC: MetricKind = MetricKind::HuberAmplitude(0.25);

impl Default for ReceiverConfig {
    fn default() -> Self {
        Self {
            input: InputFormat::default(),
            channels: 1,
            chanest: ChanEstTuning::default(),
            flip: false,
            auto_flip: true,
            msc_iterations: 2,
            metric: MSC_METRIC,
            diversity_branch: false,
            working_rate: WorkingRate::R48,
            pinned: None,
            dc_hz: 0.0,
        }
    }
}

/// High-level receiver state for status displays.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxState {
    /// Looking for a DRM signal.
    #[default]
    Acquisition,
    /// First FAC decoded, synchronisation loops tightening.
    Tracking,
    /// Stable reception.
    Locked,
}

/// Snapshot of synchronisation and quality parameters.
#[derive(Debug, Clone, Default)]
pub struct RxStatus {
    pub state: RxState,
    pub mode: Option<RobustnessMode>,
    pub occupancy: Option<SpectrumOccupancy>,
    /// Frequency of the DRM DC carrier in the input spectrum (Hz), incl. tracking.
    /// With an inverted spectrum the carriers above it are the lower ones.
    pub dc_frequency_hz: Option<Real>,
    pub inverted: bool,
    /// Sample-rate offset being corrected (Hz at 48 kHz).
    pub sro_hz: Real,
    pub snr_db: Option<Real>,
    pub mer_db: Option<Real>,
    pub wmer_db: Option<Real>,
    pub fac_mer_db: Option<Real>,
    pub doppler_hz: Real,
    pub delay_ms: Real,
    pub fac_ok: u64,
    pub fac_bad: u64,
    pub sdc_ok: u64,
    pub sdc_bad: u64,
    pub frame_sync: framesync::FrameSyncState,
}

/// Something the receiver produced.
#[derive(Debug, Clone)]
pub enum ReceiverEvent {
    /// A DRM signal was found in the spectrum.
    SignalFound { dc_hz: Real, inverted: bool },
    ModeDetected(RobustnessMode),
    /// A FAC block decoded with a valid CRC.
    Fac(Fac),
    FacError,
    /// A complete SDC block (CRC checked by the SDC layer).
    Sdc(SdcBlock),
    /// One decoded MSC multiplex frame (400 ms).
    Msc(MscFrame),
    /// A diversity branch's multiplex frame of equalised cells, instead of `Msc`
    /// (see [`ReceiverConfig::diversity_branch`]).
    MscCells(MscCells),
    /// Synchronisation was lost; acquisition restarted.
    Restarted,
    /// The symbol timing jumped (e.g. samples lost or inserted by a network stream);
    /// timing and frame sync are re-acquired, keeping the frequency, robustness mode,
    /// sample-rate correction and MSC configuration.
    Resynchronising,
    /// The FAC identities stopped (`trusted: false`) or started again (`true`) to count
    /// through the super frame. Meanwhile the frames are counted and an SDC block's CRC
    /// shows which one starts the super frame (a non-standard transmitter).
    FrameIdentity { trusted: bool },
}

/// Snapshot of the receiver's plot data (see [`Receiver::visuals`]).
#[derive(Debug, Clone, Default)]
pub struct Visuals {
    pub chain: ChainVisuals,
    /// Averaged input power spectrum in dB, bins from −fs/2 to +fs/2 (for real input
    /// only the upper half carries information).
    pub spectrum_db: Vec<Real>,
    /// Waterfall rows: the same bins averaged over a few FFTs only (~0.1 s), so fades and
    /// bursts show that the smoother `spectrum_db` evens out; a row per FFT, the latest
    /// few (oldest first, at most [`WATERFALL_ROWS_KEPT`]).
    pub waterfall_rows: Vec<Vec<f32>>,
    /// FFTs taken so far: the last of `waterfall_rows` is FFT `spectrum_seq − 1`, so a
    /// display appends the rows it has not seen yet.
    pub spectrum_seq: u64,
    /// The time an FFT (a waterfall row) covers, seconds.
    pub spectrum_row_s: Real,
    pub spectrum_centre_hz: Real,
    pub spectrum_span_hz: Real,
    pub real_input: bool,
    /// DRM DC carrier in the displayed input spectrum, Hz.
    pub dc_hz: Option<Real>,
    /// Occupied band (lowest carrier − ½ spacing … highest carrier + ½ spacing) in the
    /// displayed input spectrum, Hz, once mode and occupancy are known.
    pub signal_band_hz: Option<(Real, Real)>,
}

/// Waterfall rows kept for the displays ([`Visuals::waterfall_rows`]): more than the FFTs
/// between two snapshots (they come in bursts).
pub const WATERFALL_ROWS_KEPT: usize = 8;

/// Averaged power spectrum of the (analytic / I/Q) input for display.
#[derive(Debug)]
struct InputSpectrum {
    fft: crate::dsp::fft::Fft,
    window: Vec<Real>,
    buf: Vec<Cplx>,
    avg: Vec<Real>,
    /// The lightly averaged spectrum for the waterfall, and its latest rows in dB.
    fast: Vec<Real>,
    rows: VecDeque<Vec<f32>>,
    count: u64,
}

impl InputSpectrum {
    const LEN: usize = 2048;
    /// IIR weight of the waterfall's average: about three FFTs (0.1 s).
    const FAST_LAMBDA: Real = 0.5;

    fn new() -> Self {
        Self {
            fft: crate::dsp::fft::Fft::new(Self::LEN),
            window: crate::dsp::hamming(Self::LEN),
            buf: Vec::with_capacity(Self::LEN),
            avg: vec![0.0; Self::LEN],
            fast: vec![0.0; Self::LEN],
            rows: VecDeque::new(),
            count: 0,
        }
    }

    fn push(&mut self, samples: &[Cplx]) {
        for &s in samples {
            self.buf.push(s);
            if self.buf.len() == Self::LEN {
                let mut work: Vec<Cplx> = self.buf.iter().zip(&self.window).map(|(s, w)| s * *w).collect();
                self.fft.forward(&mut work);
                let lambda = if self.count < 8 { 0.5 } else { 0.9 };
                let half = Self::LEN / 2;
                let fast = if self.count == 0 { 0.0 } else { Self::FAST_LAMBDA };
                for (j, (a, f)) in self.avg.iter_mut().zip(&mut self.fast).enumerate() {
                    let p = work[(j + half) % Self::LEN].norm_sqr() / (Self::LEN * Self::LEN) as Real;
                    *a = lambda * *a + (1.0 - lambda) * p;
                    *f = fast * *f + (1.0 - fast) * p;
                }
                let mut row = if self.rows.len() >= WATERFALL_ROWS_KEPT {
                    self.rows.pop_front().unwrap_or_default()
                } else {
                    Vec::new()
                };
                row.clear();
                row.extend(self.fast.iter().map(|p| (10.0 * p.max(1e-20).log10()) as f32));
                self.rows.push_back(row);
                self.count += 1;
                self.buf.clear();
            }
        }
    }

    fn db(&self) -> Vec<Real> {
        self.avg.iter().map(|p| 10.0 * p.max(1e-20).log10()).collect()
    }
}

/// Wall-clock breakdown of [`Receiver::push`], in seconds, for diagnostics. Empty unless
/// the environment variable `DECDRM_RX_PROFILE` is set before the receiver is created
/// (one `Instant::now` per stage and chunk is cheap, but not free).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct RxProfile {
    /// Whole `push` calls, including event collection.
    pub push_s: f64,
    /// Interleaved f32 input → complex working-rate samples.
    pub input_s: f64,
    /// Level spectrum for the visual displays.
    pub spectrum_s: f64,
    /// SRO-correcting fractional resampler.
    pub resampler_s: f64,
    /// Frequency acquisition (spectrum scan) while searching for a signal.
    pub acq_s: f64,
    /// Automatic gain / power bookkeeping.
    pub power_s: f64,
    /// Mixing to baseband (NCO).
    pub mix_s: f64,
    /// Time sync: decimation, timing and mode detection.
    pub timesync_s: f64,
    /// Windows handed to the symbol chain: OFDM demodulation, channel estimation,
    /// frame sync, FAC/SDC/MSC decoding.
    pub window_s: f64,
    /// Part of `window_s`: OFDM demodulation.
    pub ofdm_s: f64,
    /// Part of `window_s`: frame sync and frequency/SRO tracking.
    pub framesync_s: f64,
    /// Part of `window_s`: channel estimation and equalisation.
    pub chanest_s: f64,
    /// Part of `window_s`: keeping the window for a possible replay.
    pub remember_s: f64,
    /// Part of `window_s`: constellation plots and channel history (display data).
    pub capture_s: f64,
    /// Part of `window_s`: FAC/SDC/MSC extraction and decoding.
    pub demap_s: f64,
    /// Part of `chanest_s`: time-Wiener interpolation at the scattered pilots.
    pub tw_s: f64,
    /// Part of `chanest_s`: impulse-response tracking.
    pub track_s: f64,
    /// Part of `chanest_s`: rebuilding the frequency-Wiener filter.
    pub freqwiener_s: f64,
    /// Part of `chanest_s`: frequency interpolation to every carrier.
    pub interp_s: f64,
    /// Part of `chanest_s`: equalising the symbol.
    pub equalise_s: f64,
    /// Part of `chanest_s`: SNR/MER statistics.
    pub quality_s: f64,
    /// How many times the channel estimator rebuilt its frequency-Wiener filter so far
    /// (diagnostic; reset when the estimator is rebuilt on a frame-alignment change).
    pub fw_updates: u64,
}

fn since(t: Option<std::time::Instant>) -> f64 {
    t.map_or(0.0, |t| t.elapsed().as_secs_f64())
}

pub struct Receiver {
    cfg: ReceiverConfig,
    input: InputConverter,
    conv: Vec<Cplx>,
    resampler: FracResampler,
    sro_hz: Real,
    res: Vec<Cplx>,
    acq: Option<FreqAcquisition>,
    /// Input power during the frequency search, while no FAC has confirmed it.
    acq_power: Option<Real>,
    /// Input samples in a row (whole chunks) above `ACQ_POWER_JUMP` × `acq_power`.
    loud_samples: usize,
    pending: Vec<Cplx>,
    conj: bool,
    dc_hz: Real,
    track_hz: Real,
    /// Mixer phasor e^{-j·phase} at the next input sample. It is rotated by a constant
    /// step per sample (one complex multiply instead of a sin/cos pair) and put back on
    /// the unit circle once per piece, see [`Self::feed_baseband`].
    nco: Cplx,
    mixed: Vec<Cplx>,
    timesync: TimeSync,
    chain: Option<SymbolChain>,
    mode: RobustnessMode,
    /// A mode/occupancy the caller pinned with [`Receiver::set_mode`], instead of searching.
    pinned: Option<(RobustnessMode, SpectrumOccupancy)>,
    state: RxState,
    symbols_without_fac: usize,
    bad_facs: usize,
    good_facs: usize,
    delayed_cnt: usize,
    delayed_done: bool,
    /// Timing health: fast/slow averages of the cyclic-prefix correlation and of the
    /// window power, reference samples, symbols with a collapsed correlation.
    cp: TimingHealth,
    /// Mode E's fine carrier estimate: the cyclic-prefix correlations of the symbols since
    /// the last correction, summed (their common phase is the frequency error), and how many
    /// there are. See [`Self::track_cp_frequency`].
    cp_sum: Cplx,
    cp_symbols: usize,
    /// Pilot-slope SRO acquisition: estimates seen, and the previous block's.
    sro_reports: usize,
    sro_prev: Option<Real>,
    msc_config: Option<chain::MscConfig>,
    /// Channel configuration of the FACs passed on, and another one that a FAC brought
    /// and a second FAC has to confirm (see `fac_confirmed`).
    fac_config: Option<ChannelParams>,
    fac_pending: Option<ChannelParams>,
    spectrum: InputSpectrum,
    status: RxStatus,
    events: Vec<ReceiverEvent>,
    /// Input frames pushed so far (the time of `MscCells`).
    samples_in: u64,
    /// Whether to time the stages into `prof` (`DECDRM_RX_PROFILE`).
    profile: bool,
    prof: RxProfile,
}

impl Receiver {
    pub fn new(cfg: ReceiverConfig) -> Self {
        let mut rx = Self::searching(cfg.clone());
        // A configured pinned mode needs no frequency search and no mode detection.
        if let Some((mode, occupancy)) = cfg.pinned {
            rx.set_mode(mode, occupancy);
        }
        rx
    }

    /// A receiver that searches for a signal: frequency scan and mode detection armed.
    fn searching(cfg: ReceiverConfig) -> Self {
        let input = InputConverter::new(cfg.input, cfg.channels, cfg.flip);
        let real = input.is_real();
        let mode = RobustnessMode::B;
        Self {
            pinned: None,
            acq: Some(FreqAcquisition::new_at(real, cfg.auto_flip, cfg.working_rate)),
            acq_power: None,
            loud_samples: 0,
            input,
            conv: Vec::new(),
            resampler: FracResampler::new(),
            sro_hz: 0.0,
            res: Vec::new(),
            pending: Vec::new(),
            conj: false,
            dc_hz: 0.0,
            track_hz: 0.0,
            nco: Cplx::new(1.0, 0.0),
            mixed: Vec::new(),
            timesync: TimeSync::new_at(mode, cfg.working_rate),
            chain: None,
            mode,
            state: RxState::Acquisition,
            symbols_without_fac: 0,
            bad_facs: 0,
            good_facs: 0,
            delayed_cnt: DELAYED_TRACKING_FACS,
            delayed_done: false,
            cp: TimingHealth::default(),
            cp_sum: Cplx::new(0.0, 0.0),
            cp_symbols: 0,
            sro_reports: 0,
            sro_prev: None,
            msc_config: None,
            fac_config: None,
            fac_pending: None,
            spectrum: InputSpectrum::new(),
            status: RxStatus::default(),
            events: Vec::new(),
            samples_in: 0,
            profile: std::env::var_os("DECDRM_RX_PROFILE").is_some(),
            prof: RxProfile::default(),
            cfg,
        }
    }

    pub fn config(&self) -> &ReceiverConfig {
        &self.cfg
    }

    pub fn status(&self) -> &RxStatus {
        &self.status
    }

    /// Stage timings accumulated since the last [`Receiver::reset_profile`]; all zeros
    /// unless `DECDRM_RX_PROFILE` was set in the environment before the receiver was made.
    pub fn profile(&self) -> RxProfile {
        self.prof
    }

    /// Zero the [`RxProfile`] accumulators (call before the measurement you care about).
    pub fn reset_profile(&mut self) {
        self.prof = RxProfile::default();
    }

    /// Set the MSC decoding parameters (from FAC + SDC multiplex description). MSC
    /// frames are only decoded once this is known. `None` stops MSC decoding.
    pub fn set_msc_config(&mut self, cfg: Option<MscConfig>) {
        self.msc_config = cfg;
        if let Some(chain) = self.chain.as_mut() {
            chain.set_msc_config(cfg, self.cfg.metric);
        }
    }

    /// Plot data: constellations, channel, impulse response, per-carrier SNR,
    /// delay–Doppler map and the input spectrum, for each snapshot (the GUI takes up to
    /// 60 a second). `&mut`: the delay–Doppler map is made here when new symbols came.
    pub fn visuals(&mut self) -> Visuals {
        let dc_hz = self.status.dc_frequency_hz;
        let signal_band_hz = match (dc_hz, self.status.mode, self.status.occupancy) {
            (Some(dc), Some(mode), Some(so)) => crate::params::carrier_range(mode, so).map(|(kmin, kmax)| {
                let df = mode.carrier_spacing();
                let (lo, hi) = (Real::from(kmin) * df - df / 2.0, Real::from(kmax) * df + df / 2.0);
                if self.conj { (dc - hi, dc - lo) } else { (dc + lo, dc + hi) }
            }),
            _ => None,
        };
        Visuals {
            chain: self.chain.as_mut().map(|c| c.visuals()).unwrap_or_default(),
            spectrum_db: self.spectrum.db(),
            waterfall_rows: self.spectrum.rows.iter().cloned().collect(),
            spectrum_seq: self.spectrum.count,
            spectrum_row_s: InputSpectrum::LEN as Real / Real::from(self.fs()),
            spectrum_centre_hz: 0.0,
            spectrum_span_hz: Real::from(self.fs()),
            real_input: self.input.is_real(),
            dc_hz,
            signal_band_hz,
        }
    }

    /// The latest multiplex frame's worth of equalised MSC cells (the MSC constellation
    /// of [`Self::visuals`], without making the other plot data).
    pub fn msc_cells(&self) -> Vec<Cplx> {
        self.chain.as_ref().map(|c| c.msc_cells()).unwrap_or_default()
    }

    /// Latest robustness-mode detection scores, one per mode (A, B, C, D, E), for
    /// diagnostics.
    pub fn mode_scores(&self) -> [Real; crate::params::RobustnessMode::ALL.len()] {
        self.timesync.last_mode_scores
    }

    /// Restart acquisition from scratch (e.g. after retuning).
    /// Pin the robustness mode and spectrum occupancy instead of searching for them.
    ///
    /// Pinning is not needed for mode E (DRM+) any more — the search finds it and the guard
    /// interval tracks its carrier — but it saves the second or so acquisition takes, and it
    /// is what a caller who already knows the mode (a recording decoded at a known carrier)
    /// wants. The receiver then does not try to detect the mode and does not re-derive the
    /// occupancy from the FAC.
    pub fn set_mode(&mut self, mode: RobustnessMode, occupancy: SpectrumOccupancy) {
        self.pinned = Some((mode, occupancy));
        self.mode = mode;
        self.timesync.stop_mode_detection();
        self.timesync.restart(mode);
        self.chain = None;
        // The caller has already told us what and where the signal is, so there is nothing
        // to search for: drop the frequency acquisition and run at DC. (Its scan is built
        // for 48 kHz geometry — a fixed 6144-point FFT over fixed pilot bins — and would
        // not find a mode E signal at 120/192 kHz anyway.)
        self.acq = None;
        self.acq_power = None;
        self.conj = false;
        // A pinned receiver was told where the signal is, which includes how far its carrier
        // is from DC (`ReceiverConfig::dc_hz`). The tracking loop refines it once the FAC
        // arrives; this is what gets the first FAC.
        self.dc_hz = self.cfg.dc_hz;
        self.track_hz = 0.0;
        // Stay in `Acquisition`, NOT `Tracking`: pinning says where the signal is, not where
        // the frame boundary is. The receiver still has to find symbol 0 of the frame (FrameSync
        // and the time-reference pilots do that), and `Acquisition` is the state that keeps
        // trying and, after `MAX_SYMBOLS_WITHOUT_FAC`, resynchronises if it cannot. Forcing
        // `Tracking` skipped both, so a pinned mode E file never aligned and never recovered -
        // which is why the same signal decoded in memory and not through a file (measured: the
        // file is the same signal, shifted by the transmit filter's group delay).
        self.state = RxState::Acquisition;
        self.symbols_without_fac = 0;
    }

    /// The pinned mode and occupancy, if any (see [`Self::set_mode`]).
    pub fn pinned_mode(&self) -> Option<(RobustnessMode, SpectrumOccupancy)> {
        self.pinned
    }

    pub fn restart(&mut self) {
        // A pinned receiver was told where the signal is, and the frequency scan is built
        // for 48 kHz geometry: re-arming it would lose a mode E signal at 120/192 kHz for
        // good. Pinned, run at DC as `set_mode` left it. Unpinned, scan afresh.
        if self.pinned.is_none() {
            let real = self.input.is_real();
            self.acq = Some(FreqAcquisition::new_at(real, self.cfg.auto_flip, self.cfg.working_rate));
            self.conj = false;
            self.dc_hz = 0.0;
        }
        self.acq_power = None;
        self.loud_samples = 0;
        self.pending.clear();
        self.track_hz = 0.0;
        self.mode = self.pinned.map_or(RobustnessMode::B, |(m, _)| m);
        self.timesync.restart(self.mode);
        // The FAC's 2-bit mode field cannot express mode E, so a pinned receiver keeps
        // believing what it was told instead of re-deriving the mode from the FAC.
        if self.pinned.is_some() {
            self.timesync.stop_mode_detection();
        }
        self.chain = None;
        self.state = RxState::Acquisition;
        self.symbols_without_fac = 0;
        self.bad_facs = 0;
        self.good_facs = 0;
        self.delayed_cnt = DELAYED_TRACKING_FACS;
        self.delayed_done = false;
        self.cp = TimingHealth::default();
        self.cp_sum = Cplx::new(0.0, 0.0);
        self.cp_symbols = 0;
        self.fac_config = None;
        self.fac_pending = None;
        let (ok, bad, sok, sbad) = (self.status.fac_ok, self.status.fac_bad, self.status.sdc_ok, self.status.sdc_bad);
        self.status = RxStatus { fac_ok: ok, fac_bad: bad, sdc_ok: sok, sdc_bad: sbad, sro_hz: self.sro_hz, ..Default::default() };
    }

    /// Change the sample-rate correction. Frequencies at the resampler output scale
    /// with (fs - sro), so the mixer frequency is rescaled to stay on the signal.
    fn set_sro(&mut self, new_sro: Real) {
        let fs = Real::from(self.fs());
        let new_sro = new_sro.clamp(-MAX_SRO_HZ, MAX_SRO_HZ);
        let scale = (fs - new_sro) / (fs - self.sro_hz);
        self.dc_hz *= scale;
        self.track_hz *= scale;
        self.sro_hz = new_sro;
    }

    /// The working sample rate of the input, Hz: everything that converts between samples
    /// and seconds (frequencies, the SRO, the spectrum axis) uses this. 48 kHz for modes
    /// A–D; mode E (DRM+) is received at 120 or 192 kHz.
    fn fs(&self) -> u32 {
        self.cfg.working_rate.hz()
    }

    /// Time-sync symbols without a valid FAC that acquisition tolerates (see
    /// [`MAX_SYMBOLS_WITHOUT_FAC`] and [`FAC_WAIT_S`]).
    fn max_symbols_without_fac(&self) -> usize {
        if self.mode != RobustnessMode::E {
            return MAX_SYMBOLS_WITHOUT_FAC;
        }
        let symbol_s = self.mode.symbol_len_at(self.cfg.working_rate) as Real / Real::from(self.fs());
        (FAC_WAIT_S / symbol_s.max(1e-9)).ceil() as usize
    }

    /// Feed interleaved samples (any number of frames) at the working rate and return the
    /// events produced.
    pub fn push(&mut self, interleaved: &[f32]) -> Vec<ReceiverEvent> {
        let t_push = self.profile.then(std::time::Instant::now);
        let ch = self.cfg.channels.max(1);
        // Small chunks keep the feedback loops responsive.
        for chunk in interleaved.chunks(512 * ch) {
            self.push_chunk(chunk);
        }
        self.prof.push_s += since(t_push);
        std::mem::take(&mut self.events)
    }

    fn push_chunk(&mut self, chunk: &[f32]) {
        self.samples_in += (chunk.len() / self.cfg.channels.max(1)) as u64;
        let t = self.profile.then(std::time::Instant::now);
        self.conv.clear();
        self.input.process(chunk, &mut self.conv);
        self.prof.input_s += since(t);
        let t = self.profile.then(std::time::Instant::now);
        self.spectrum.push(&self.conv);
        self.prof.spectrum_s += since(t);
        self.res.clear();
        let fs = Real::from(self.fs());
        let sro = self.sro_hz.clamp(-MAX_SRO_HZ, MAX_SRO_HZ);
        let ratio = fs / (fs - sro);
        let t = self.profile.then(std::time::Instant::now);
        self.resampler.process(&self.conv, ratio, &mut self.res);
        self.prof.resampler_s += since(t);
        let samples = std::mem::take(&mut self.res);
        if let Some(p0) = self.acq_power
            && !samples.is_empty()
        {
            let t = self.profile.then(std::time::Instant::now);
            let p = samples.iter().map(|s| s.norm_sqr()).sum::<Real>() / samples.len() as Real;
            self.loud_samples = if p > ACQ_POWER_JUMP * p0 { self.loud_samples + samples.len() } else { 0 };
            self.prof.power_s += since(t);
        }

        if let Some(acq) = self.acq.as_mut() {
            self.pending.extend_from_slice(&samples);
            // Keep only what the frequency search looked at (≈0.45 s), so no
            // pre-signal data reaches time sync.
            let max_pending = freqacq::analysis_span_at(self.cfg.working_rate);
            if self.pending.len() > max_pending {
                let d = self.pending.len() - max_pending;
                self.pending.drain(..d);
            }
            let t = self.profile.then(std::time::Instant::now);
            let found = acq.push(&samples);
            self.prof.acq_s += since(t);
            if let Some(a) = found {
                self.acq = None;
                self.conj = a.inverted;
                self.dc_hz = if a.inverted { -a.dc_hz } else { a.dc_hz };
                self.track_hz = 0.0;
                self.events.push(ReceiverEvent::SignalFound { dc_hz: a.dc_hz, inverted: a.inverted });
                self.acq_power = Some(a.power);
                self.loud_samples = 0;
                self.status.inverted = a.inverted;
                let pending = std::mem::take(&mut self.pending);
                self.feed_baseband(&pending);
            }
        } else {
            self.feed_baseband(&samples);
        }
        if self.acq_power.is_some() && self.loud_samples as Real >= ACQ_POWER_JUMP_S * fs {
            self.restart();
            self.events.push(ReceiverEvent::Restarted);
        }
        self.res = samples;
        self.status.sro_hz = self.sro_hz;
        // The mixer works on the conjugated input when the spectrum is inverted.
        let dc = self.dc_hz + self.track_hz;
        self.status.dc_frequency_hz = self.acq.is_none().then_some(if self.conj { -dc } else { dc });
    }

    /// Mix to baseband and run time sync and the symbol chain.
    fn feed_baseband(&mut self, samples: &[Cplx]) {
        // Process in pieces so frequency corrections take effect quickly.
        for piece in samples.chunks(256) {
            let t_mix = self.profile.then(std::time::Instant::now);
            self.mixed.clear();
            let fs = Real::from(self.fs());
            let w = 2.0 * PI * (self.dc_hz + self.track_hz) / fs;
            // Rotate a unit phasor by a constant step instead of calling sin and cos
            // for every sample: the mixed baseband is the same, sample for sample
            // (the phasor is renormalised below so rounding cannot make it spiral).
            let rot = Cplx::from_polar(1.0, -w);
            for &s in piece {
                let s = if self.conj { s.conj() } else { s };
                self.mixed.push(s * self.nco);
                self.nco *= rot;
            }
            let norm = self.nco.norm();
            if norm > 0.0 {
                self.nco /= norm;
            }
            self.prof.mix_s += since(t_mix);
            let mixed = std::mem::take(&mut self.mixed);
            let t_sync = self.profile.then(std::time::Instant::now);
            let sync_events = self.timesync.push(&mixed);
            self.prof.timesync_s += since(t_sync);
            for ev in sync_events {
                let TimeSyncEvent::ModeDetected { mode, .. } = ev;
                self.events.push(ReceiverEvent::ModeDetected(mode));
                let fresh = mode != self.mode || self.chain.is_none();
                // Before this event the samples the chain demodulated can be pre-signal
                // noise (the frequency search hands over its analysis window, which starts
                // in the lead-in), and the mode is still the provisional one: the default
                // mode B, or the mode of a wrong guess. The pilot-based frequency tracking
                // runs on that anyway — its "continuous pilots" are data cells or noise —
                // and the corrections it makes are random. Measured at 96 kHz: noise
                // symbols drove the mixer +65 Hz off; at 192 kHz a provisional mode B
                // pulled mode A 40 Hz off (3-17 Hz per symbol, in random directions). Once
                // the real symbols arrived the pilots no longer correlated and no FAC
                // ever decoded. ModeDetected is the first moment the receiver knows the
                // signal is there, so restart the tracking from the frequency
                // acquisition's estimate, whether the mode differs or not.
                self.track_hz = 0.0;
                self.chain = None;
                self.symbols_without_fac = 0;
                if fresh {
                    self.mode = mode;
                    self.timesync.configure(mode);
                }
            }
            self.mixed = mixed;
            loop {
                let t = self.profile.then(std::time::Instant::now);
                let win = self.timesync.next_window();
                self.prof.timesync_s += since(t);
                let Some(win) = win else { break };
                let t = self.profile.then(std::time::Instant::now);
                self.process_window(win);
                self.prof.window_s += since(t);
                if self.acq.is_some() {
                    // A restart happened inside; drop the rest of this block.
                    return;
                }
            }
            let t = self.profile.then(std::time::Instant::now);
            self.timesync.trim_unsynchronised();
            self.prof.timesync_s += since(t);
        }
    }

    /// Fine carrier correction for mode E from the phase of the guard-interval correlation.
    ///
    /// A residual offset `df` rotates every sample by `2π·df·t`, so the correlation between
    /// the cyclic prefix and the copy of it at the end of the symbol has the phase
    /// `−2π·df·Tu`. Tu is the useful symbol length, 27T = 2.25 ms in mode E, so the estimate
    /// is unambiguous within ±1/(2Tu) = ±222 Hz — wider than the spectrum search's error —
    /// and it is independent of the channel (both samples pass through the same taps) and of
    /// where in the guard the window sits. Averaging [`CP_TRACK_SYMBOLS`] symbols takes the
    /// per-symbol phase noise down to about a hertz.
    ///
    /// This is what makes unpinned mode E decode. Nothing else refines the spectrum
    /// search's estimate (measured: 14–62 Hz of scatter per window, and up to 220 Hz from
    /// the receiver's own restarts), and mode E loses most of its multiplex frames beyond
    /// about ±50 Hz while ±20 Hz decodes cleanly — measured by shifting a pinned receiver's
    /// mixer over the reference recording.
    fn track_cp_frequency(&mut self, win: &timesync::SymbolWindow) {
        let (Some(rho), Some(phase)) = (win.guard_corr, win.guard_phase) else {
            return;
        };
        if rho < CP_TRACK_MIN_RHO {
            return;
        }
        self.cp_sum += Cplx::from_polar(rho, phase);
        self.cp_symbols += 1;
        if self.cp_symbols < CP_TRACK_SYMBOLS {
            return;
        }
        let tu_s = self.mode.fft_size_at(self.cfg.working_rate) as Real / Real::from(self.fs());
        let residual = -self.cp_sum.arg() / (2.0 * PI * tu_s);
        self.cp_sum = Cplx::new(0.0, 0.0);
        self.cp_symbols = 0;
        // The estimate is the mixer's *current* residual, which is why it is added rather
        // than integrated: the block after this one measures what is left.
        self.track_hz += residual;
    }

    fn process_window(&mut self, win: timesync::SymbolWindow) {
        // Mode E cannot track its carrier from pilots — §8.4.2 gives it no frequency
        // reference cells and it has no continuous pilots either, so `framesync` disables
        // its frequency tracking outright. The guard interval does it instead.
        if self.mode == RobustnessMode::E {
            self.track_cp_frequency(&win);
        }
        if self.chain.is_none() {
            // Mode E exists at occupancy 0 only (§8.1), so an unpinned receiver that mode
            // detection has just switched to E must not be given the DRM30 default: the
            // cell map refuses that pair, `SymbolChain::new` returns None, and the receiver
            // stays in acquisition with no chain at all.
            let default_so = if self.mode == RobustnessMode::E {
                SpectrumOccupancy::SO_0
            } else {
                SpectrumOccupancy::SO_3
            };
            let so = self.pinned.map_or(default_so, |(_, so)| so);
            self.chain = SymbolChain::new(self.mode, so, &self.cfg);
            self.sro_reports = 0;
            self.sro_prev = None;
            if let Some(c) = self.chain.as_mut() {
                c.set_msc_config(self.msc_config, self.cfg.metric);
            }
        }
        if let Some(rho) = win.guard_corr {
            self.cp.update(rho, win.power, self.state == RxState::Locked && self.bad_facs == 0);
        }
        // Read the rate before `chain` takes its mutable borrow of `self`.
        let fs = self.fs();
        let Some(chain) = self.chain.as_mut() else { return };
        let out = chain.process(&win);
        if self.profile {
            let cp = chain.chain_profile();
            self.prof.ofdm_s += cp.ofdm_s;
            self.prof.framesync_s += cp.framesync_s;
            self.prof.chanest_s += cp.chanest_s;
            self.prof.remember_s += cp.remember_s;
            self.prof.capture_s += cp.capture_s;
            self.prof.demap_s += cp.demap_s;
            self.prof.tw_s += cp.tw_s;
            self.prof.track_s += cp.track_s;
            self.prof.freqwiener_s += cp.freqwiener_s;
            self.prof.interp_s += cp.interp_s;
            self.prof.equalise_s += cp.equalise_s;
            self.prof.quality_s += cp.quality_s;
            self.prof.fw_updates = cp.fw_updates;
        }
        // The time-pilot monitor alone misfires on harsh channels (mode D on channels
        // 5/6); a good FAC CRC proves the alignment, so a failed one must confirm it.
        if out.alignment_lost && self.state == RxState::Locked && self.bad_facs >= 1 {
            self.resync();
            self.events.push(ReceiverEvent::Resynchronising);
            return;
        }
        self.track_hz += out.freq_delta_hz;
        if self.delayed_done && out.timing_adjust != 0 {
            self.timesync.adjust(out.timing_adjust);
        }
        // Coarse SRO acquisition from the pilot slope, only while searching: clock
        // offsets beyond ~1000 ppm otherwise prevent the first FAC.
        let mut sro_delta = out.sro_delta_hz;
        if self.state == RxState::Acquisition
            && let Some(eps) = out.sro_estimate
        {
            self.sro_reports += 1;
            if self.sro_reports.is_multiple_of(SRO_ACQ_BLOCK) {
                let prev = self.sro_prev.replace(eps);
                if let Some(prev) = prev
                    && prev.abs() > SRO_ACQ_THRESHOLD
                    && eps.abs() > SRO_ACQ_THRESHOLD
                    && (prev - eps).abs() < 0.25 * prev.abs().max(eps.abs())
                {
                    sro_delta += 0.5 * (prev + eps) * Real::from(fs);
                    chain.reset_sro_estimate();
                    self.sro_reports = 0;
                    self.sro_prev = None;
                }
            }
        }
        let chain_stats = chain.stats();
        self.status.snr_db = chain_stats.snr_db;
        self.status.mer_db = chain_stats.mer_db;
        self.status.wmer_db = chain_stats.wmer_db;
        self.status.fac_mer_db = chain_stats.fac_mer_db;
        self.status.doppler_hz = chain_stats.doppler_hz;
        self.status.delay_ms = chain_stats.delay_ms;
        self.status.frame_sync = chain.frame_sync_state();
        self.status.mode = Some(self.mode);
        self.status.occupancy = Some(chain.occupancy());
        self.status.state = self.state;
        if sro_delta != 0.0 {
            self.set_sro(self.sro_hz + sro_delta);
        }

        let mut need_rebuild = None;
        for ev in out.events {
            match ev {
                chain::ChainEvent::Fac(fac) => {
                    self.status.fac_ok += 1;
                    self.on_good_fac();
                    if !self.fac_confirmed(&fac) {
                        continue;
                    }
                    if let Some(chain) = self.chain.as_ref()
                        && chain.needs_reconfigure(&fac)
                    {
                        need_rebuild = Some(fac);
                    }
                    self.events.push(ReceiverEvent::Fac(fac));
                }
                chain::ChainEvent::FacError => {
                    self.status.fac_bad += 1;
                    self.events.push(ReceiverEvent::FacError);
                    self.on_bad_fac();
                }
                chain::ChainEvent::Sdc(b) => {
                    if b.crc_ok {
                        self.status.sdc_ok += 1;
                    } else {
                        self.status.sdc_bad += 1;
                    }
                    self.events.push(ReceiverEvent::Sdc(b));
                }
                chain::ChainEvent::FrameIdentity(trusted) => self.events.push(ReceiverEvent::FrameIdentity { trusted }),
                chain::ChainEvent::Msc(m) => self.events.push(ReceiverEvent::Msc(m)),
                chain::ChainEvent::MscCells { cells, index, gap, carriers, kmin } => {
                    let time_s = self.samples_in as Real / Real::from(self.fs());
                    self.events.push(ReceiverEvent::MscCells(MscCells { cells, index, gap, time_s, carriers, kmin }));
                }
            }
        }
        if let Some(fac) = need_rebuild
            && let Some(chain) = self.chain.as_mut()
        {
            chain.reconfigure(&fac, &self.cfg);
            chain.set_msc_config(self.msc_config, self.cfg.metric);
        }

        if self.state == RxState::Acquisition {
            self.symbols_without_fac += 1;
            if self.symbols_without_fac > self.max_symbols_without_fac() {
                self.restart();
                self.events.push(ReceiverEvent::Restarted);
            }
        }
    }

    /// Whether to pass on a FAC with a good CRC: its channel configuration (layout,
    /// modes, interleaving, number of services) is the current one, or a new one that
    /// the good FAC before it brought as well. An 8-bit CRC lets about one corrupted FAC
    /// block in 256 through, and acting on one would rebuild the receiver's decoders and
    /// the services for a frame (one on 1557 kHz, 2026-10, said 16-QAM SDC and three
    /// services instead of 4-QAM and one). A real reconfiguration takes effect a frame
    /// later. The first FAC after acquisition passes at once.
    fn fac_confirmed(&mut self, fac: &Fac) -> bool {
        let c = fac.channel;
        // The fields that change from frame to frame or count down do not count.
        let cfg = ChannelParams { frame_index: 0, afs_valid: false, reconfiguration_index: 0, toggle: false, ..c };
        if self.fac_config.is_some_and(|cur| cur != cfg) && self.fac_pending != Some(cfg) {
            self.fac_pending = Some(cfg);
            return false;
        }
        self.fac_config = Some(cfg);
        self.fac_pending = None;
        true
    }

    fn on_good_fac(&mut self) {
        self.bad_facs = 0;
        self.acq_power = None;
        if self.state == RxState::Acquisition {
            self.state = RxState::Tracking;
            self.symbols_without_fac = 0;
            self.timesync.stop_mode_detection();
            if let Some(c) = self.chain.as_mut() {
                c.enter_tracking();
            }
            self.good_facs = 1;
            return;
        }
        self.good_facs += 1;
        if self.good_facs >= 2 {
            self.state = RxState::Locked;
            if !self.delayed_done {
                if self.delayed_cnt > 0 {
                    self.delayed_cnt -= 1;
                } else {
                    self.delayed_done = true;
                    self.timesync.stop_timing_acquisition();
                    if let Some(c) = self.chain.as_mut() {
                        c.enter_timing_tracking();
                    }
                }
            }
        }
    }

    fn on_bad_fac(&mut self) {
        self.good_facs = 0;
        self.bad_facs += 1;
        if self.state != RxState::Locked {
            return;
        }
        if self.bad_facs >= CP_LOSS_BAD_FACS && self.cp.lost_symbols >= CP_LOSS_SYMBOLS {
            self.resync();
            self.events.push(ReceiverEvent::Resynchronising);
        } else if self.bad_facs > MAX_BAD_FACS_LOCKED {
            self.restart();
            self.events.push(ReceiverEvent::Restarted);
        }
    }

    /// Re-acquire symbol timing and frame sync after a timing jump, keeping the
    /// frequency, robustness mode, sample-rate correction and MSC configuration (a full
    /// restart would also repeat the frequency search and mode detection, and the
    /// session would wait for the next SDC). Without a FAC within
    /// `MAX_SYMBOLS_WITHOUT_FAC` symbols the receiver still restarts fully.
    fn resync(&mut self) {
        self.timesync.configure(self.mode);
        self.chain = None;
        self.state = RxState::Acquisition;
        self.symbols_without_fac = 0;
        self.bad_facs = 0;
        self.good_facs = 0;
        self.delayed_cnt = DELAYED_TRACKING_FACS;
        self.delayed_done = false;
        self.cp = TimingHealth::default();
        self.cp_sum = Cplx::new(0.0, 0.0);
        self.cp_symbols = 0;
        self.status.state = RxState::Acquisition;
    }
}

/// Cyclic-prefix correlation and window power, averaged fast and slow (the slow
/// reference only while reception is good), for detecting timing jumps.
#[derive(Debug, Clone, Default)]
struct TimingHealth {
    fast: Real,
    slow: Real,
    power_fast: Real,
    power_slow: Real,
    ref_symbols: usize,
    /// Consecutive symbols with a collapsed correlation at normal power.
    lost_symbols: usize,
}

impl TimingHealth {
    fn update(&mut self, rho: Real, power: Real, good: bool) {
        let (af, as_) = (1.0 / CP_FAST_SYMBOLS, 1.0 / CP_SLOW_SYMBOLS);
        if self.ref_symbols == 0 && self.fast == 0.0 {
            self.fast = rho;
            self.power_fast = power;
        }
        self.fast += af * (rho - self.fast);
        self.power_fast += af * (power - self.power_fast);
        // The reference only learns while the correlation is healthy (a collapse must
        // not drag it down).
        if good && (self.ref_symbols == 0 || self.fast > 0.7 * self.slow) {
            if self.ref_symbols == 0 {
                self.slow = rho;
                self.power_slow = power;
            }
            self.slow += as_ * (rho - self.slow);
            self.power_slow += as_ * (power - self.power_slow);
            self.ref_symbols += 1;
        }
        let lost = self.ref_symbols >= CP_SLOW_SYMBOLS as usize
            && self.fast < CP_LOSS_RATIO * self.slow
            && self.power_fast > CP_POWER_RATIO * self.power_slow;
        self.lost_symbols = if lost { self.lost_symbols + 1 } else { 0 };
    }
}
