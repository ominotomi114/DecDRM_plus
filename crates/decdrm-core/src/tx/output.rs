//! Output stage: turns the transmitter's complex baseband (DC carrier at 0 Hz) into
//! interleaved `f32` samples for a sound card or file, either as a real IF signal
//! or as I/Q (the role of Dream's `CTransmitData` in `ctransmitdata.cpp`).
//!
//! Steps:
//!
//! 1. Optional PAPR reduction ([`PeakLimit`]): a memoryless limiter that
//!    compresses the baseband peaks before the filter, so the out-of-band part of the
//!    distortion it creates is removed along with the OFDM side lobes (clipping after
//!    the filter, as the final ±1 clip does, would spray it straight into the output).
//! 2. Optional transmit channel filter (Dream's `CDRMBandpassFilt`,
//!    `FT_TRANSMITTER`): a linear-phase FIR band-pass that passes the carriers
//!    Kmin..Kmax plus [`BAND_MARGIN_HZ`] on each side and suppresses the slowly
//!    decaying OFDM side lobes. It also removes out-of-band noise added by the
//!    [`crate::channel`] simulator, which would otherwise fold into the band when
//!    the real part is taken (costing 3 dB of SNR on real output).
//! 3. Frequency shift to the IF (real output) or to the I/Q offset.
//! 4. Scaling to the requested RMS level, real part (real output) or I/Q split,
//!    clipping to ±1.
//!
//! Level: Dream scales to a fixed 3000/32768 RMS (≈ −21 dBFS for the complex
//! signal). Here the level is given explicitly as the RMS of each output channel
//! in dBFS for the undistorted transmitter signal; the default of −15 dBFS leaves
//! 15 dB of headroom, enough for the OFDM peak-to-average ratio (a Gaussian-like
//! signal exceeds 5.6σ in only ~10⁻⁸ of the samples).
//!
//! With a limiter the same level refers to the limited signal: the limiter restores the
//! power it removes (see [`PeakLimit`]), so its peaks are bounded by the knee's asymptote
//! — 6.0 dB above the RMS for a 6 dB knee with [`PeakLaw::Clip`], 7.2 dB with
//! [`PeakLaw::Tanh`], where the raw signal reaches 10.7 dB — so the level can be raised by
//! 4.6 or 3.5 dB before the final ±1 clip is reached. That is the point of it: not
//! quantisation noise (at 16 bits it is far below any DRM channel), but keeping the peaks
//! inside full scale at a higher RMS. It is not free: see the MER figures in [`PeakLimit`]
//! and `examples/papr`.

use super::TxError;
use crate::cellmap::CellMap;
use crate::dsp::fir::lowpass;
use crate::params::{ChannelLayout, WorkingRate};
use crate::{Cplx, Real};
use std::f64::consts::PI;

/// Default RMS level of each output channel, dBFS.
pub const DEFAULT_LEVEL_DBFS: Real = -15.0;

/// Accepted range of [`PeakLimit::threshold_db`]: below 2 dB the limiter costs ~17 dB of
/// MER or more, above 20 dB it does nothing measurable.
pub const MIN_PEAK_LIMIT_DB: Real = 2.0;
pub const MAX_PEAK_LIMIT_DB: Real = 20.0;

/// Pass band of the channel filter beyond the outermost carriers' main lobes, Hz
/// (Dream's transmitter filter adds 300 Hz to the nominal bandwidth).
pub const BAND_MARGIN_HZ: Real = 150.0;

/// Transition band of the channel filter, Hz.
const TRANSITION_HZ: Real = 1000.0;
/// Stop-band attenuation of the channel filter, dB.
const FILTER_ATTEN_DB: Real = 70.0;
/// Keep the real-IF signal at least this far from 0 Hz and fs/2 (the receiver's
/// Hilbert transformer needs some room at both ends).
const REAL_EDGE_GUARD_HZ: Real = 1500.0;

/// How the output samples represent the signal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OutputFormat {
    /// Real-valued IF signal with the DRM DC carrier at `if_hz`; one channel.
    Real { if_hz: Real },
    /// Complex I/Q with the DRM DC carrier at `offset_hz` (0 = zero IF); two
    /// channels, I left and Q right (`swap` exchanges them, which mirrors the
    /// spectrum as seen by a receiver expecting I left).
    Iq { offset_hz: Real, swap: bool },
}

/// Peak-to-average power ratio (PAPR) reduction: a memoryless limiter applied to the
/// baseband signal before the channel filter (see the module docs).
///
/// Two laws are available (see [`PeakLaw`]): a radial `tanh`, and a hard clip at the knee.
/// Both work on the amplitude and leave the phase alone, and both use the same knee: `A`
/// is `threshold_db` above the RMS amplitude of the baseband (`√mean_power`), so
/// `threshold_db = 6` says "compress everything above 2σ".
///
/// Two consequences worth knowing:
///
/// * `tanh` compresses *before* the knee as well (at `r = A/2` the gain is already
///   −0.7 dB); a clip leaves everything below the knee exactly alone. Measured on a real
///   mode B frame, a 6 dB knee takes ~4 dB off the crest and costs 23.6 dB MER with
///   `tanh`; a clip at the same knee costs 31.6 dB (35 dB when it is set to tanh's slightly
///   higher peak). The smooth law wins on the *spectrum* of the distortion (its products
///   decay much faster), which the transmit filter after it already handles — so `Clip` is
///   the better default when the limiter is on.
/// * The limiter removes mean power. It restores it with the gain predicted for a
///   circularly symmetric Gaussian signal (which an OFDM symbol with hundreds of carriers
///   is to a good approximation), so the configured level still means what it says. The
///   residual error of that model is a few hundredths of a dB.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeakLimit {
    /// Knee of the limiter, dB above the RMS of the baseband signal.
    pub threshold_db: Real,
    /// Which nonlinearity to use.
    pub law: PeakLaw,
}

/// The shape of a [`PeakLimit`]'s nonlinearity, both radial: `A·tanh(r/A)` or `min(r, A)`
/// for a sample of amplitude `r`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeakLaw {
    /// `A·tanh(r/A)`: smooth (C^∞) everywhere, so its distortion products decay fast, but
    /// it compresses samples well below the knee too.
    Tanh,
    /// `min(r, A)`: exactly transparent below the knee, with a corner at it. Same peak for
    /// the same knee as `Tanh`, ~8 dB better MER at a 6 dB knee (11 dB when compared at
    /// the same peak, since the tanh's peak is a little higher); its distortion has a wider
    /// spectrum, which the channel filter after it removes.
    Clip,
}

impl PeakLimit {
    /// A `tanh` limiter with its knee `threshold_db` above the RMS (6 dB ≈ 2σ).
    pub fn tanh(threshold_db: Real) -> Self {
        Self { threshold_db, law: PeakLaw::Tanh }
    }

    /// A hard clip at the knee (the default recommendation when a limiter is used).
    pub fn clip(threshold_db: Real) -> Self {
        Self { threshold_db, law: PeakLaw::Clip }
    }

    /// The lowest asymptote, relative to the RMS, that this limiter allows, dB: the hard
    /// clip's is the knee itself, the `tanh`'s slightly above it (its asymptote is scaled
    /// up by the power normalisation).
    pub fn ceiling_db(&self) -> Real {
        let gamma = 10f64.powf(self.threshold_db / 20.0);
        let loss = match self.law {
            PeakLaw::Tanh => gaussian_tanh_loss(gamma),
            PeakLaw::Clip => clip_loss(gamma),
        };
        20.0 * (gamma / loss.sqrt()).log10()
    }
}

/// Output stage settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutputConfig {
    pub format: OutputFormat,
    /// RMS level of each output channel for the undistorted transmitter signal
    /// (mean power [`CellMap::avg_power_per_symbol`]), dBFS where full scale is ±1.
    pub level_dbfs: Real,
    /// Apply the transmit channel filter (see the module docs).
    pub band_limit: bool,
    /// Working sample rate of the chain: the rate the samples are produced at, and the one
    /// whose Nyquist limits the output band. Modes A–D use [`WorkingRate::R48`]; robustness
    /// mode E needs [`WorkingRate::R120`] or more.
    pub working_rate: WorkingRate,
    /// PAPR reduction before the channel filter (`None`: none, the output is the raw OFDM
    /// signal, whose peaks reach ~10 dB above the RMS).
    pub peak_limit: Option<PeakLimit>,
}

impl OutputConfig {
    /// Real IF output at `if_hz`, default level, band-limited.
    pub fn real(if_hz: Real) -> Self {
        Self {
            format: OutputFormat::Real { if_hz },
            level_dbfs: DEFAULT_LEVEL_DBFS,
            band_limit: true,
            working_rate: WorkingRate::R48,
            peak_limit: None,
        }
    }

    /// The same, at an explicit working sample rate.
    pub fn real_at(if_hz: Real, rate: WorkingRate) -> Self {
        Self { working_rate: rate, ..Self::real(if_hz) }
    }

    /// I/Q output with the DC carrier at `offset_hz`, default level, band-limited.
    pub fn iq(offset_hz: Real) -> Self {
        Self {
            format: OutputFormat::Iq { offset_hz, swap: false },
            level_dbfs: DEFAULT_LEVEL_DBFS,
            band_limit: true,
            working_rate: WorkingRate::R48,
            peak_limit: None,
        }
    }

    /// The same, at an explicit working sample rate.
    pub fn iq_at(offset_hz: Real, rate: WorkingRate) -> Self {
        Self { working_rate: rate, ..Self::iq(offset_hz) }
    }

    /// Number of interleaved output channels (1 real, 2 I/Q).
    pub fn channels(&self) -> usize {
        match self.format {
            OutputFormat::Real { .. } => 1,
            OutputFormat::Iq { .. } => 2,
        }
    }
}

/// Frequency range (Hz, relative to the DC carrier) from the lowest to the highest
/// carrier of `layout`.
pub fn carrier_span_hz(layout: ChannelLayout) -> (Real, Real) {
    layout.span_hz()
}

/// A sensible real IF for `layout`: the one that centres the signal in the 0..24 kHz
/// band, at 12 kHz, rounded to 100 Hz. That is 12 kHz itself for the 9 and 10 kHz
/// layouts (symmetric about the DC carrier, Dream's `VIRTUAL_INTERMED_FREQ`), ≈ 9.6–9.8
/// kHz for 4.5 and 5 kHz (all carriers lie above the DC carrier), and ≈ 7–7.3 kHz for
/// 18 and 20 kHz (most carriers lie above it).
pub fn suggested_if_hz(layout: ChannelLayout) -> Real {
    suggested_if_hz_at(layout, WorkingRate::R48)
}

/// [`suggested_if_hz`] at an explicit working sample rate (mode E needs a higher one).
pub fn suggested_if_hz_at(layout: ChannelLayout, rate: WorkingRate) -> Real {
    let (lo, hi) = carrier_span_hz(layout);
    let centre = Real::from(rate) / 4.0;
    ((centre - (lo + hi) / 2.0) / 100.0).round() * 100.0
}

/// Real IFs (Hz) that keep the whole signal of `layout` inside the band with the
/// guard a receiver taking the audio directly needs at 0 Hz and fs/2 (its Hilbert
/// transformer), rounded inwards to 100 Hz. [`OutputStage::new`] accepts more: any
/// IF that keeps the carriers strictly inside 0..fs/2.
pub fn recommended_if_range_hz(layout: ChannelLayout) -> (Real, Real) {
    recommended_if_range_hz_at(layout, WorkingRate::R48)
}

/// [`recommended_if_range_hz`] at an explicit working sample rate.
pub fn recommended_if_range_hz_at(layout: ChannelLayout, rate: WorkingRate) -> (Real, Real) {
    let (lo, hi) = carrier_span_hz(layout);
    let nyq = Real::from(rate) / 2.0;
    let min = ((REAL_EDGE_GUARD_HZ - lo) / 100.0).ceil() * 100.0;
    let max = ((nyq - REAL_EDGE_GUARD_HZ - hi) / 100.0).floor() * 100.0;
    if min <= max {
        return (min, max);
    }
    // The guard itself does not fit: mode E at 192 kHz leaves 0.89 kHz per side, and at
    // 120 kHz a real output cannot hold its 94 kHz width at all. Fall back to the IFs
    // the output stage accepts, rounded inwards — possibly an empty range.
    accepted_if_range_hz_at(layout, rate)
}

/// Real IFs (Hz) that keep the whole signal inside what [`OutputStage::new`] accepts at
/// `rate` — carriers strictly inside `0 … fs/2` — rounded to 100 Hz inwards. `min > max`
/// when the layout is wider than the band the rate gives a real output.
pub fn accepted_if_range_hz_at(layout: ChannelLayout, rate: WorkingRate) -> (Real, Real) {
    let (lo, hi) = carrier_span_hz(layout);
    let nyq = Real::from(rate) / 2.0;
    (((-lo) / 100.0).ceil() * 100.0, ((nyq - hi) / 100.0).floor() * 100.0)
}

/// I/Q DC-carrier offsets (Hz) that keep the whole signal inside what
/// [`OutputStage::new`] accepts at `rate` — strictly inside `−fs/2 … fs/2` — rounded
/// to 100 Hz inwards. `min > max` when the layout is wider than the rate's band.
pub fn accepted_iq_offset_range_hz_at(layout: ChannelLayout, rate: WorkingRate) -> (Real, Real) {
    let (lo, hi) = carrier_span_hz(layout);
    let nyq = Real::from(rate) / 2.0;
    (((-nyq - lo) / 100.0).ceil() * 100.0, ((nyq - hi) / 100.0).floor() * 100.0)
}

/// Streaming FIR with real taps over complex samples.
#[derive(Debug, Clone)]
struct Fir {
    taps: Vec<Real>,
    history: Vec<Cplx>,
}

impl Fir {
    fn new(taps: Vec<Real>) -> Self {
        let n = taps.len();
        Self { taps, history: vec![Cplx::new(0.0, 0.0); n - 1] }
    }

    fn delay(&self) -> usize {
        (self.taps.len() - 1) / 2
    }

    /// Filter `data` in place.
    fn process(&mut self, data: &mut [Cplx]) {
        let n = self.taps.len();
        let hist = n - 1;
        let mut buf = std::mem::take(&mut self.history);
        buf.extend_from_slice(data);
        for (i, y) in data.iter_mut().enumerate() {
            // Linear-phase (symmetric) taps, so no reversal is needed for convolution.
            *y = buf[i..i + n].iter().zip(&self.taps).map(|(x, &h)| x * h).sum();
        }
        let keep = buf.len() - hist;
        buf.drain(..keep);
        self.history = buf;
    }
}

/// Channel filter: shift the band centre to 0 Hz, low-pass, shift back.
#[derive(Debug, Clone)]
struct BandFilter {
    fir: Fir,
    /// Band centre in radians per sample, and the down-shift phase.
    center_step: Real,
    phase: Real,
}

impl BandFilter {
    fn new(layout: ChannelLayout, rate: WorkingRate) -> Self {
        let fs = Real::from(rate);
        let (kmin, kmax) = layout.carrier_range();
        let df = layout.mode.carrier_spacing_at(rate);
        let center = Real::from(kmin + kmax) / 2.0 * df;
        // Half-width including the outer carriers' main lobes (±Δf/2).
        let half = Real::from(kmax - kmin + 1) / 2.0 * df;
        let cutoff = half + BAND_MARGIN_HZ + TRANSITION_HZ / 2.0;
        // Kaiser length estimate: N ≈ (A − 7.95) / (14.36·Δf/fs) + 1, made odd.
        let len = ((FILTER_ATTEN_DB - 7.95) / (14.36 * TRANSITION_HZ / fs)).ceil() as usize + 1;
        let len = len | 1;
        let taps = lowpass(len, cutoff / fs, FILTER_ATTEN_DB);
        Self { fir: Fir::new(taps), center_step: 2.0 * PI * center / fs, phase: 0.0 }
    }

    /// Filter in place; the result keeps the band centre at 0 Hz (the caller's mixer
    /// adds `center_step` back), delayed by `fir.delay()` samples.
    fn process(&mut self, data: &mut [Cplx]) {
        if self.center_step != 0.0 {
            for v in data.iter_mut() {
                *v *= Cplx::from_polar(1.0, -self.phase);
                self.phase = wrap(self.phase + self.center_step);
            }
        }
        self.fir.process(data);
    }
}

fn wrap(p: Real) -> Real {
    (p + PI).rem_euclid(2.0 * PI) - PI
}

/// Mean power left by the `tanh` limiter, relative to the input power, for a circularly
/// symmetric complex Gaussian input with `E|z|² = 1`.
///
/// With Rayleigh amplitude `r` (density `2r·e^{−r²}`) and knee `γ` (in units of the RMS),
/// the output amplitude is `γ·tanh(r/γ)`, so after `t = r²`
/// `loss = ∫₀^∞ γ²·tanh²(√t/γ)·e^{−t} dt` — the `γ²` is the amplitude's scale: a sample at
/// `r = γ/2` comes out at 0.46γ (gain 0.92, power ratio 0.85). For a large knee the loss
/// tends to 1 (no limiting); for a knee at the RMS it is several dB. Simpson's rule over
/// the region that carries the mass (`e^{−30}` is 10⁻¹³) is far more accurate than the
/// model itself.
fn gaussian_tanh_loss(gamma: Real) -> Real {
    let f = |t: Real| {
        let y = gamma * (t.sqrt() / gamma).tanh();
        y * y * (-t).exp()
    };
    const STEPS: usize = 2000;
    const TMAX: Real = 30.0;
    let h = TMAX / STEPS as Real;
    let mut s = f(0.0) + f(TMAX);
    for i in 1..STEPS {
        s += if i % 2 == 1 { 4.0 } else { 2.0 } * f(i as Real * h);
    }
    (s * h / 3.0).clamp(1e-9, 1.0)
}

/// Mean power left by a hard clip at `γσ`, relative to the input power: `1 − e^{−γ²}`.
///
/// With the same Rayleigh amplitude model as [`gaussian_tanh_loss`], the samples below the
/// knee give `∫₀^{γ²} t·e^{−t} dt = 1 − e^{−γ²}(1 + γ²)` and the tail contributes
/// `γ²·e^{−γ²}`, so the sum is `1 − e^{−γ²}`. At 6 dB (γ = 2) that is 0.98, i.e. −0.08 dB —
/// a clip barely removes power.
fn clip_loss(gamma: Real) -> Real {
    (1.0 - (-gamma * gamma).exp()).clamp(1e-9, 1.0)
}

/// The [`PeakLimit`] limiter, with its state (see [`PeakLimit`]).
#[derive(Debug, Clone)]
struct Limiter {
    /// Knee amplitude in baseband units: `γ·√mean_power`.
    knee: Real,
    /// Gain restoring the mean power the limiting removes (Gaussian model).
    norm: Real,
    /// Which nonlinearity to apply.
    law: PeakLaw,
    /// Samples whose amplitude exceeded the knee so far.
    limited: u64,
}

impl Limiter {
    fn new(limit: PeakLimit, rms: Real) -> Self {
        let gamma = 10f64.powf(limit.threshold_db / 20.0);
        let loss = match limit.law {
            PeakLaw::Tanh => gaussian_tanh_loss(gamma),
            PeakLaw::Clip => clip_loss(gamma),
        };
        Self { knee: gamma * rms, norm: 1.0 / loss.sqrt(), law: limit.law, limited: 0 }
    }

    /// Limit in place: amplitude `r ↦ A·tanh(r/A)` or `r ↦ min(r, A)`, phase unchanged,
    /// then the power normalisation. The `tanh`'s `r → 0` limit is `x·(1 − r²/(3A²))`,
    /// which the expression `A/r·tanh(r/A)` gives without a special case (both factors are
    /// `O(r)`).
    fn apply(&mut self, data: &mut [Cplx]) {
        let (knee, norm) = (self.knee, self.norm);
        for v in data.iter_mut() {
            let r = v.norm();
            if r > knee {
                self.limited += 1;
            }
            let g = match self.law {
                PeakLaw::Tanh if r > 0.0 => norm * knee / r * (r / knee).tanh(),
                PeakLaw::Tanh => norm,
                PeakLaw::Clip if r > knee => norm * knee / r,
                PeakLaw::Clip => norm,
            };
            v.re *= g;
            v.im *= g;
        }
    }
}

/// Apply the [`PeakLimit`] law to baseband samples whose mean power is `mean_power` (the
/// [`CellMap::avg_power_per_symbol`] of the signal), in place; returns the number of
/// samples above the knee.
///
/// This is what [`OutputStage`] does before the channel filter, exposed for measurements
/// and tests (and for anything that produces baseband of its own). The mean power is
/// restored, so the caller's level convention is unchanged.
pub fn apply_peak_limit(data: &mut [Cplx], mean_power: Real, limit: PeakLimit) -> u64 {
    assert!(mean_power > 0.0, "a signal with no power has no peaks to limit");
    let mut limiter = Limiter::new(limit, mean_power.sqrt());
    limiter.apply(data);
    limiter.limited
}

/// Streaming output stage (see the module docs).
#[derive(Debug, Clone)]
pub struct OutputStage {
    cfg: OutputConfig,
    gain: Real,
    filter: Option<BandFilter>,
    limiter: Option<Limiter>,
    /// Final mixer: from the (filtered) signal's frequency reference to the output
    /// frequency, radians per sample, and its phase.
    mix_step: Real,
    mix_phase: Real,
    clipped: u64,
    work: Vec<Cplx>,
}

impl OutputStage {
    /// Output stage for the signal of a transmitter configured with `layout`. Fails
    /// if the signal would not fit into the output band (0..fs/2 for real output
    /// with a margin for the receiver's Hilbert filter, ±fs/2 for I/Q).
    pub fn new(layout: ChannelLayout, cfg: OutputConfig) -> Result<Self, TxError> {
        let fs = Real::from(cfg.working_rate);
        let (lo, hi) = carrier_span_hz(layout);
        let (shift, lo_limit, hi_limit) = match cfg.format {
            OutputFormat::Real { if_hz } => (if_hz, 0.0, fs / 2.0),
            OutputFormat::Iq { offset_hz, .. } => (offset_hz, -fs / 2.0, fs / 2.0),
        };
        let (lo_hz, hi_hz) = (shift + lo, shift + hi);
        if lo_hz <= lo_limit || hi_hz >= hi_limit {
            return Err(TxError::OutsideOutputBand { lo_hz, hi_hz });
        }
        let map = CellMap::new(layout.mode, layout.occupancy).expect("a ChannelLayout is always valid");
        // Per-channel power of Re{z} (or Im{z}) is P/2 for mean power P.
        let gain = 10f64.powf(cfg.level_dbfs / 20.0) * (2.0 / map.avg_power_per_symbol).sqrt();
        let limiter = match cfg.peak_limit {
            Some(limit) => {
                if !(MIN_PEAK_LIMIT_DB..=MAX_PEAK_LIMIT_DB).contains(&limit.threshold_db) {
                    return Err(TxError::InvalidPeakLimit { db: limit.threshold_db });
                }
                Some(Limiter::new(limit, map.avg_power_per_symbol.sqrt()))
            }
            None => None,
        };
        let filter = cfg.band_limit.then(|| BandFilter::new(layout, cfg.working_rate));
        let center_step = filter.as_ref().map_or(0.0, |f| f.center_step);
        Ok(Self {
            cfg,
            gain,
            filter,
            limiter,
            mix_step: center_step + 2.0 * PI * shift / fs,
            mix_phase: 0.0,
            clipped: 0,
            work: Vec::new(),
        })
    }

    pub fn config(&self) -> &OutputConfig {
        &self.cfg
    }

    /// Number of interleaved output channels.
    pub fn channels(&self) -> usize {
        self.cfg.channels()
    }

    /// Linear gain from baseband to output full scale.
    pub fn gain(&self) -> Real {
        self.gain
    }

    /// Delay of the channel filter in samples (0 without it).
    pub fn latency(&self) -> usize {
        self.filter.as_ref().map_or(0, |f| f.fir.delay())
    }

    /// Output samples clipped to ±1 so far (counting each channel).
    pub fn clipped_samples(&self) -> u64 {
        self.clipped
    }

    /// Baseband samples whose amplitude exceeded the limiter's knee so far (0 without a
    /// limiter). This counts the peaks the limiter is really *for*; it compresses samples
    /// below the knee as well (see [`PeakLimit`]).
    pub fn limited_samples(&self) -> u64 {
        self.limiter.as_ref().map_or(0, |l| l.limited)
    }

    /// Convert baseband samples, appending interleaved `f32` samples to `out`.
    pub fn process(&mut self, baseband: &[Cplx], out: &mut Vec<f32>) {
        let mut w = std::mem::take(&mut self.work);
        w.clear();
        w.extend_from_slice(baseband);
        if let Some(l) = self.limiter.as_mut() {
            l.apply(&mut w);
        }
        if let Some(f) = self.filter.as_mut() {
            f.process(&mut w);
        }
        out.reserve(w.len() * self.channels());
        for &v in &w {
            let y = v * Cplx::from_polar(self.gain, self.mix_phase);
            self.mix_phase = wrap(self.mix_phase + self.mix_step);
            match self.cfg.format {
                OutputFormat::Real { .. } => out.push(self.clip(y.re)),
                OutputFormat::Iq { swap: false, .. } => {
                    out.push(self.clip(y.re));
                    out.push(self.clip(y.im));
                }
                OutputFormat::Iq { swap: true, .. } => {
                    out.push(self.clip(y.im));
                    out.push(self.clip(y.re));
                }
            }
        }
        self.work = w;
    }

    /// Drain the channel filter at the end of a transmission: appends the filter's
    /// tail (2·[`Self::latency`] samples per channel; nothing without the filter).
    pub fn flush(&mut self, out: &mut Vec<f32>) {
        let tail = 2 * self.latency();
        if tail > 0 {
            self.process(&vec![Cplx::new(0.0, 0.0); tail], out);
        }
    }

    fn clip(&mut self, v: Real) -> f32 {
        if v.abs() > 1.0 {
            self.clipped += 1;
            v.clamp(-1.0, 1.0) as f32
        } else {
            v as f32
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fft::Fft;
    use crate::params::{check_mode_rate, RobustnessMode, SpectrumOccupancy, WorkingRate};

    fn layout(m: RobustnessMode, so: SpectrumOccupancy) -> ChannelLayout {
        ChannelLayout::new(m, so).unwrap()
    }

    /// Power spectrum (bin = 1 Hz at 48 kHz) of a real or complex f32 stream.
    fn spectrum(x: &[Cplx]) -> Vec<Real> {
        let n = x.len();
        let mut fft = Fft::new(n);
        let mut s = x.to_vec();
        fft.forward(&mut s);
        s.iter().map(|v| v.norm_sqr()).collect()
    }

    #[test]
    fn suggested_if_fits_every_layout() {
        let nyq = 24_000.0;
        for m in RobustnessMode::ALL {
            // This test asserts 48 kHz geometry (12 kHz IF, a 24 kHz Nyquist), where only
            // modes A-D are defined; mode E needs a higher working rate.
            if check_mode_rate(m, WorkingRate::R48).is_err() {
                continue;
            }
            for so in SpectrumOccupancy::ALL {
                let Some(l) = ChannelLayout::new(m, so) else { continue };
                let f = suggested_if_hz(l);
                let (lo, hi) = carrier_span_hz(l);
                assert!(f + lo > 1000.0 && f + hi < nyq - 1000.0, "{l}: IF {f}");
                // Centred at 12 kHz; the symmetric 9/10 kHz layouts at exactly 12 kHz.
                assert!((f + (lo + hi) / 2.0 - 12_000.0).abs() <= 50.0, "{l}: IF {f}");
                if matches!(so.value(), 2 | 3) {
                    assert_eq!(f, 12_000.0, "{l}");
                }
                let (min, max) = recommended_if_range_hz(l);
                assert!(min <= f && f <= max, "{l}: IF {f} outside {min}..{max}");
                assert!(min + lo >= 1500.0 && max + hi <= nyq - 1500.0, "{l}");
                assert!(OutputStage::new(l, OutputConfig::real(f)).is_ok());
            }
        }
        // 4.5 and 5 kHz have all carriers above the DC carrier: it moves down.
        assert_eq!(suggested_if_hz(layout(RobustnessMode::B, SpectrumOccupancy::SO_0)), 9_800.0);
        assert_eq!(suggested_if_hz(layout(RobustnessMode::B, SpectrumOccupancy::SO_1)), 9_600.0);
        let so5 = layout(RobustnessMode::A, SpectrumOccupancy::SO_5);
        assert!(OutputStage::new(so5, OutputConfig::real(12_000.0)).is_err());
        assert!(OutputStage::new(so5, OutputConfig::iq(12_000.0)).is_err());
        assert!(OutputStage::new(so5, OutputConfig::iq(0.0)).is_ok());
    }

    /// The IF helpers account for the working rate and the signal's width: the 48 kHz
    /// suggestion cannot be carried over to mode E, and a real output at 120 kHz cannot
    /// hold it at all.
    #[test]
    fn the_if_range_follows_the_working_rate_and_bandwidth() {
        let e = layout(RobustnessMode::E, SpectrumOccupancy::SO_0);
        let (lo, hi) = carrier_span_hz(e);
        assert!(lo < -47_000.0 && hi > 47_000.0, "{lo} {hi}");
        assert_eq!(suggested_if_hz_at(e, WorkingRate::R192), 48_000.0);
        let (min, max) = accepted_if_range_hz_at(e, WorkingRate::R192);
        assert_eq!((min, max), (47_200.0, 48_800.0));
        assert!(OutputStage::new(e, OutputConfig::real_at(48_000.0, WorkingRate::R192)).is_ok());
        // The 1.5 kHz edge guard does not fit at 192 kHz; the recommendation falls back to
        // the accepted range rather than turning into an empty (min > max) one.
        assert_eq!(recommended_if_range_hz_at(e, WorkingRate::R192), (min, max));
        // A real output at 120 kHz cannot hold mode E at all.
        let (min, max) = accepted_if_range_hz_at(e, WorkingRate::R120);
        assert!(min > max, "{min}..{max}");
        assert!(OutputStage::new(e, OutputConfig::real_at(48_000.0, WorkingRate::R120)).is_err());
        // I/Q at 120 kHz: ±12.8 kHz of offset (rounded inwards from ±12.89 kHz).
        assert_eq!(accepted_iq_offset_range_hz_at(e, WorkingRate::R120), (-12_800.0, 12_800.0));
        assert!(OutputStage::new(e, OutputConfig::iq_at(12_000.0, WorkingRate::R120)).is_ok());
        assert!(OutputStage::new(e, OutputConfig::iq_at(13_000.0, WorkingRate::R120)).is_err());
    }

    /// Tones at a few carriers: a real output puts them at IF + k·Δf, I/Q output at
    /// offset + k·Δf, with the requested RMS level for a signal of the nominal power.
    #[test]
    fn frequency_placement_and_level() {
        let l = layout(RobustnessMode::B, SpectrumOccupancy::SO_3);
        let map = CellMap::new(l.mode, l.occupancy).unwrap();
        let n = 48_000;
        let df = l.mode.carrier_spacing();
        // A single carrier k = 64 (3000 Hz) at the nominal total power.
        let amp = map.avg_power_per_symbol.sqrt();
        let x: Vec<Cplx> =
            (0..n).map(|i| Cplx::from_polar(amp, 2.0 * PI * 64.0 * df * i as Real / 48_000.0)).collect();
        for (cfg, expect_hz) in [
            (OutputConfig::real(12_000.0), 15_000.0),
            (OutputConfig::iq(0.0), 3_000.0),
            (OutputConfig::iq(-5_000.0), -2_000.0),
        ] {
            let mut st = OutputStage::new(l, cfg).unwrap();
            let mut out = Vec::new();
            st.process(&x, &mut out);
            let ch = st.channels();
            assert_eq!(out.len(), n * ch);
            let skip = 2 * st.latency();
            let z: Vec<Cplx> = out
                .chunks(ch)
                .skip(skip)
                .take(24_000)
                .map(|c| if ch == 1 { Cplx::new(Real::from(c[0]), 0.0) } else { Cplx::new(Real::from(c[0]), Real::from(c[1])) })
                .collect();
            let rms = (z.iter().map(|v| v.re * v.re).sum::<Real>() / z.len() as Real).sqrt();
            let want = 10f64.powf(DEFAULT_LEVEL_DBFS / 20.0);
            assert!((rms / want - 1.0).abs() < 0.01, "{cfg:?}: rms {rms} vs {want}");
            let s = spectrum(&z);
            let bin_hz = 48_000.0 / z.len() as Real;
            let peak = (0..s.len()).max_by(|&a, &b| s[a].total_cmp(&s[b])).unwrap();
            let peak_hz = if peak < s.len() / 2 { peak as Real } else { peak as Real - s.len() as Real } * bin_hz;
            if ch == 1 {
                assert!((peak_hz.abs() - expect_hz).abs() < 1.0, "{cfg:?}: peak at {peak_hz}");
            } else {
                assert!((peak_hz - expect_hz).abs() < 1.0, "{cfg:?}: peak at {peak_hz}");
            }
        }
    }

    /// Both laws: real gain (phase preserved), power restored by the Gaussian model, the
    /// predicted fraction of samples above the knee, and a bounded peak.
    #[test]
    fn the_limiter_is_phase_preserving_and_power_neutral() {
        use crate::channel::Rng;
        let mut rng = Rng::new(3);
        let x: Vec<Cplx> = (0..200_000).map(|_| rng.complex_gaussian()).collect();
        let power = |v: &[Cplx]| v.iter().map(|c| c.norm_sqr()).sum::<Real>() / v.len() as Real;
        let gamma = 10f64.powf(6.0 / 20.0);
        for limit in [PeakLimit::tanh(6.0), PeakLimit::clip(6.0)] {
            let mut y = x.clone();
            let peaks = apply_peak_limit(&mut y, 1.0, limit);
            // E|z|² = 1 for `complex_gaussian`, so the knee is γ and the tail e^{−γ²}.
            let got = peaks as Real / x.len() as Real;
            let want = (-gamma * gamma).exp();
            assert!((got - want).abs() < 0.2 * want, "{limit:?}: {got:.4} above the knee, want ~{want:.4}");
            // Power conserved to the model's accuracy (0.1 dB), peak bounded near the knee.
            let ratio_db = 10.0 * (power(&y) / power(&x)).log10();
            assert!(ratio_db.abs() < 0.1, "{limit:?}: power changed by {ratio_db:.2} dB");
            let peak = y.iter().map(|c| c.norm()).fold(0.0, Real::max);
            // The tanh asymptote is γ/√loss ≈ 1.14·γ at this knee; the clip's is γ itself
            // scaled by its normalisation (≈ 1.009·γ).
            let factor = if limit.law == PeakLaw::Tanh { 1.2 } else { 1.05 };
            assert!(peak <= gamma * factor && peak > gamma * 0.95, "{limit:?}: peak {peak:.3} with a knee of {gamma:.3}");
            // Phase unchanged: y/x is real for every sample (both laws are radial).
            for (a, b) in x.iter().zip(&y) {
                let cross = (b * a.conj()).im.abs();
                assert!(cross <= 1e-12 * a.norm() * b.norm() + 1e-15, "{limit:?}: phase changed at {a:?} -> {b:?}");
            }
        }
        // The clip only scales samples below the knee (by the one power-normalisation
        // gain); the tanh compresses them by varying amounts.
        let mut clipped = x.clone();
        apply_peak_limit(&mut clipped, 1.0, PeakLimit::clip(6.0));
        let g0 = (clipped[0] / x[0]).re;
        for (a, b) in x.iter().zip(&clipped) {
            if a.norm() < gamma * 0.95 {
                assert!((b - a * g0).norm() < 1e-12 * a.norm(), "a clip must not touch samples below the knee");
            }
        }
    }

    /// Chunked processing equals one-shot processing, and `flush` drains the filter.
    #[test]
    fn streaming_and_flush() {
        let l = layout(RobustnessMode::C, SpectrumOccupancy::SO_5);
        let x: Vec<Cplx> = (0..5000).map(|i| Cplx::from_polar(20.0, 0.37 * i as Real)).collect();
        let cfg = OutputConfig::real(suggested_if_hz(l));
        let mut one = OutputStage::new(l, cfg).unwrap();
        let mut a = Vec::new();
        one.process(&x, &mut a);
        one.flush(&mut a);
        let mut chunked = OutputStage::new(l, cfg).unwrap();
        let mut b = Vec::new();
        for c in x.chunks(333) {
            chunked.process(c, &mut b);
        }
        chunked.flush(&mut b);
        assert_eq!(a, b);
        assert_eq!(a.len(), x.len() + 2 * one.latency());
        // The flushed tail carries the last input samples (delayed by the latency).
        let tail_energy: Real = a[x.len()..x.len() + one.latency()].iter().map(|&v| Real::from(v).powi(2)).sum();
        assert!(tail_energy > 0.0);
    }

    /// Taking the real part folds the complex spectrum's negative-frequency half onto
    /// the positive one. Without the channel filter, white noise from the image band
    /// doubles the in-band noise of a real output (−3 dB SNR); with the filter the
    /// in-band noise density is that of the complex input.
    #[test]
    fn channel_filter_prevents_image_noise_folding() {
        use crate::channel::Rng;
        let l = layout(RobustnessMode::B, SpectrumOccupancy::SO_3);
        let mut rng = Rng::new(8);
        let x: Vec<Cplx> = (0..48_000).map(|_| rng.complex_gaussian()).collect();
        let in_band_density = |band_limit: bool| -> Real {
            let cfg = OutputConfig { band_limit, level_dbfs: -40.0, ..OutputConfig::real(12_000.0) };
            let mut st = OutputStage::new(l, cfg).unwrap();
            let mut out = Vec::new();
            st.process(&x, &mut out);
            let z: Vec<Cplx> = out.iter().map(|&v| Cplx::new(Real::from(v), 0.0)).collect();
            let s = spectrum(&z);
            // 1 Hz bins; the DRM band is 12 kHz ± 4.85 kHz.
            (8_000..16_000).map(|f| s[f]).sum::<Real>() / 8_000.0 / (st.gain() * st.gain())
        };
        let ratio = in_band_density(false) / in_band_density(true);
        assert!((ratio - 2.0).abs() < 0.15, "unfiltered/filtered in-band noise {ratio}");
    }

    /// The channel filter passes the DRM band and removes noise far outside it.
    #[test]
    fn channel_filter_band_shape() {
        use crate::channel::Rng;
        let l = layout(RobustnessMode::A, SpectrumOccupancy::SO_5);
        let mut st = OutputStage::new(l, OutputConfig { level_dbfs: -40.0, ..OutputConfig::iq(0.0) }).unwrap();
        let mut rng = Rng::new(4);
        let n = 48_000;
        let x: Vec<Cplx> = (0..n).map(|_| rng.complex_gaussian()).collect();
        let mut out = Vec::new();
        st.process(&x, &mut out);
        let z: Vec<Cplx> = out.chunks(2).map(|c| Cplx::new(Real::from(c[0]), Real::from(c[1]))).collect();
        let s = spectrum(&z);
        let band = |f0: Real, f1: Real| -> Real {
            let (a, b) = (f0.round() as i64, f1.round() as i64);
            (a..b).map(|f| s[f.rem_euclid(n as i64) as usize]).sum::<Real>() / (b - a) as Real
        };
        let (lo, hi) = carrier_span_hz(l);
        let inband = band(lo, hi);
        let edge = band(hi - 200.0, hi);
        let stop_hi = band(hi + 1500.0, hi + 4000.0);
        let stop_lo = band(lo - 4000.0, lo - 1500.0);
        assert!((edge / inband - 1.0).abs() < 0.2, "band edge droops: {}", edge / inband);
        assert!(stop_hi / inband < 1e-5 && stop_lo / inband < 1e-5, "stop band {stop_lo} {stop_hi} vs {inband}");
    }
}
