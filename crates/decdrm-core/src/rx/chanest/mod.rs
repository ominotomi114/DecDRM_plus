//! Channel estimation and equalisation (port of Dream's `CChannelEstimation`):
//! Wiener interpolation in time ([`time_wiener`]) at the gain-reference grid, then
//! Wiener interpolation in frequency to every carrier, adapted to the SNR and to the
//! delay spread measured by the impulse-response tracker ([`track`]). Also produces
//! the SNR (from FAC decisions, like Dream), MER/WMER and per-carrier SNR.

pub mod time_wiener;
pub mod track;

use crate::cellmap::CellMap;
use crate::dsp::{iir1, iir1_lambda, levinson, sinc};
use crate::fec::qam::{EqCell, Mapping};
use crate::params::{RobustnessMode, SAMPLE_RATE};
use crate::tables::{DATA_CELL_POWER, QAM4, QAM16, QAM64_SM};
use crate::{Cplx, Real};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;
use time_wiener::TimeWiener;
pub use track::PdsAxis;
use track::{PdsTracker, TrackOutput};

const INIT_SNR_WIEN_FREQ_DB: Real = 30.0;
const INIT_SNR_ESTIM_DB: Real = 20.0;
const TICONST_SNREST_FAST: Real = 30.0;
const TICONST_SNREST_MSC: Real = 1.0;

/// Overrides for the channel estimator's Wiener parameters.
///
/// The defaults come from the per-mode tables (annex B for modes A–D; mode E's are tuned
/// against synthesised VHF channels — see DESIGN). A sweep (or a diagnostic build) can set
/// them here instead of recompiling; `examples/modee_sweep.rs` is one.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ChanEstTuning {
    /// Time-Wiener filter length, pilots (per-mode default when `None`).
    pub time_len: Option<usize>,
    /// Maximum Doppler σ of the time Wiener, Hz (per-mode default when `None`).
    pub time_sigma_hz: Option<Real>,
    /// Frequency-Wiener filter length, carriers (per-mode default when `None`).
    pub freq_len: Option<usize>,
}

fn freq_wiener_len(mode: RobustnessMode, tuning: ChanEstTuning) -> usize {
    if let Some(len) = tuning.freq_len {
        return len;
    }
    match mode {
        RobustnessMode::A => 6,
        RobustnessMode::B | RobustnessMode::C => 11,
        RobustnessMode::D => 13,
        // Mode E (DRM+): the widest DRM30 value (mode D's), tuned against the VHF sweeps in
        // DESIGN; see `examples/modee_sweep.rs`.
        RobustnessMode::E => 13,
    }
}

/// One equalised OFDM symbol leaving the channel estimator.
#[derive(Debug, Clone)]
pub struct EqSymbol {
    /// Symbol index within the frame.
    pub symbol: usize,
    /// Symbol index within the **super frame**: the row of the cell map this symbol was
    /// actually modulated on. The estimator's output is delayed by `delay` symbols, so
    /// this is not `frame_id * symbols_per_frame + symbol` at the time it is returned.
    pub sf_sym: usize,
    /// Equalised cells with channel power as reliability.
    pub cells: Vec<EqCell>,
    /// Channel estimate per carrier.
    pub chan: Vec<Cplx>,
    /// Cumulative timing shift of this symbol's window (samples at 48 kHz), the timing
    /// `chan` refers to.
    pub cum_shift: i64,
}

/// Measurements published by the estimator.
#[derive(Debug, Clone, Copy, Default)]
pub struct ChanStats {
    /// SNR in the nominal bandwidth, dB (None during initialisation).
    pub snr_db: Option<Real>,
    /// MER and weighted MER of the MSC over the last frame, dB.
    pub mer_db: Option<Real>,
    pub wmer_db: Option<Real>,
    /// MER of the FAC cells over the last frame, dB (diagnostic).
    pub fac_mer_db: Option<Real>,
    /// Mean |H|^2 over the FAC cells of the last frame (diagnostic).
    pub fac_chan_pow: Real,
    /// Doppler spread estimate (2σ), Hz.
    pub doppler_hz: Real,
    /// Delay spread estimate, ms: the smallest of the per-symbol estimates (the span
    /// of the impulse response holding its energy above the noise) over the last
    /// second, as Dream displays it — a single estimate is inflated by the noise in the
    /// impulse response. The frequency Wiener filter uses the current estimate.
    pub delay_ms: Real,
}

/// Stage timings of the last [`ChannelEstimator::process`] call, in seconds (see
/// [`RxProfile`](super::RxProfile)). All zeros unless the receiver was created with
/// `DECDRM_RX_PROFILE` set.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ChanProfile {
    /// Time-Wiener interpolation at the scattered-pilot grid.
    pub time_wiener_s: f64,
    /// Impulse-response tracker (delay spread, timing, SRO).
    pub track_s: f64,
    /// Rebuilding the frequency-Wiener filter for the current SNR and delay spread.
    pub freq_wiener_s: f64,
    /// Frequency interpolation to every carrier.
    pub interp_s: f64,
    /// Equalising the delayed symbol.
    pub equalise_s: f64,
    /// SNR/MER/WMER and per-carrier quality statistics.
    pub quality_s: f64,
    /// How many times the frequency-Wiener filter was rebuilt so far (diagnostic).
    pub fw_updates: u64,
}

fn chan_since(t: Option<std::time::Instant>) -> f64 {
    t.map_or(0.0, |t| t.elapsed().as_secs_f64())
}

#[derive(Debug)]
pub struct ChannelEstimator {
    map: Arc<CellMap>,
    n_car: usize,
    x: usize,
    num_pil: usize,
    dc_grid: Option<usize>,
    tw: TimeWiener,
    track: PdsTracker,
    hist: VecDeque<(Vec<Cplx>, usize, usize, i64)>,
    cum_shift: i64,
    init_cnt: usize,
    grid: Vec<Cplx>,
    // Frequency Wiener.
    fw_len: usize,
    fw_offset: Vec<usize>,
    fw_taps: Vec<Vec<Cplx>>,
    // SNR estimation.
    snr_estimate: Real,
    snr_init_cnt: usize,
    snr_init_phase: bool,
    sig_est: Real,
    noise_est: Real,
    init_sig_cnt: usize,
    init_noise_cnt: usize,
    fac_noise_sym: Vec<Real>,
    fac_sig_sym: Vec<Real>,
    fac_noise_sum: Real,
    fac_sig_sum: Real,
    lam_fast: Real,
    lam_msc: Real,
    snr_fac_corr: Real,
    snr_pil_corr: Real,
    sys_to_nom_bw: Real,
    // MSC quality.
    pub msc_mapping: Option<Mapping>,
    noise_msc: Vec<Real>,
    sig_msc: Vec<Real>,
    mer_acc: Real,
    mer_cnt: usize,
    wmm_noise: Real,
    wmm_sig: Real,
    fac_err_acc: Real,
    fac_pow_acc: Real,
    fac_cnt: usize,
    pub stats: ChanStats,
    /// Per-symbol delay spread estimates of the last second, ms (for `stats.delay_ms`).
    delay_hist: VecDeque<Real>,
    /// Latest outputs of the impulse-response tracker.
    pub last_track: TrackOutput,
    /// Arguments of the frequency-Wiener filter currently held in `fw_taps`: quantised SNR,
    /// delay-spread length ratio and offset ratio. The filters are rebuilt only when this
    /// key changes (the delay spread is an integer number of impulse-response samples in
    /// Real form, the SNR is quantised — see [`quantize_snr`]).
    fw_valid: bool,
    fw_snr_q: Real,
    fw_len_ratio: Real,
    fw_offs_ratio: Real,
    /// Number of frequency-Wiener filter rebuilds (diagnostic).
    fw_updates: u64,
    profile: bool,
    prof: ChanProfile,
}

/// Quantise a linear SNR to a quarter of a decibel (the filter is a smooth function of
/// the SNR; re-tapping at 0.25 dB steps is indistinguishable from rebuilding every
/// symbol, at a fraction of the cost when the estimate sits in one step).
fn quantize_snr(snr: Real) -> Real {
    let db = 10.0 * snr.max(1.0).log10();
    let q = (db * 4.0).round() / 4.0;
    10f64.powf(q / 10.0)
}

impl ChannelEstimator {
    pub fn new(map: Arc<CellMap>) -> Self {
        Self::new_at(map, crate::params::WorkingRate::R48)
    }

    /// [`Self::new`] at an explicit working sample rate (mode E needs 120 or 192 kHz).
    pub fn new_at(map: Arc<CellMap>, rate: crate::params::WorkingRate) -> Self {
        Self::new_with(map, rate, ChanEstTuning::default())
    }

    /// [`Self::new_at`] with the Wiener parameters overridden (see [`ChanEstTuning`]).
    pub fn new_with(map: Arc<CellMap>, rate: crate::params::WorkingRate, tuning: ChanEstTuning) -> Self {
        let n_car = map.num_carriers;
        let x = map.scattered.freq_int;
        let num_pil = (n_car - 1) / x + 1;
        let dc_grid = if map.mode() == RobustnessMode::D {
            (0..n_car).find(|&c| map.cell(0, c).is_dc())
        } else {
            None
        };
        let tw = TimeWiener::new_with(&map, rate, tuning);
        let delay = tw.delay;
        let track = PdsTracker::new_at(&map, num_pil, delay + 1, rate);
        let fw_len = freq_wiener_len(map.mode(), tuning);
        let ns = map.symbols_per_frame;
        let sym_rate = Real::from(rate.hz()) / map.mode().symbol_len_at(rate) as Real;
        let sys_bw = n_car as Real / map.mode().fft_size_at(rate) as Real * Real::from(rate.hz());
        // The nominal bandwidth is the mode's, not the occupancy's alone: §6.3.3 gives
        // occupancy 0 a second meaning for mode E (100 kHz, not 4.5), and this ratio is
        // how the SNR is referred from the system bandwidth to the nominal one. Using the
        // DRM30 reading here would scale a DRM+ SNR by ~21x (+13.5 dB).
        let nom_bw = map.layout.bandwidth_khz() * 1000.0;
        let mut est = Self {
            n_car,
            x,
            num_pil,
            dc_grid,
            tw,
            track,
            hist: VecDeque::with_capacity(delay + 1),
            cum_shift: 0,
            init_cnt: delay,
            grid: vec![Cplx::new(0.0, 0.0); num_pil],
            fw_len,
            fw_offset: vec![0; n_car],
            fw_taps: vec![vec![Cplx::new(0.0, 0.0); fw_len]; n_car],
            snr_estimate: 10f64.powf(INIT_SNR_ESTIM_DB / 10.0),
            snr_init_cnt: 5 * ns,
            snr_init_phase: true,
            sig_est: 0.0,
            noise_est: 0.0,
            init_sig_cnt: 0,
            init_noise_cnt: 0,
            fac_noise_sym: vec![0.0; ns],
            fac_sig_sym: vec![0.0; ns],
            fac_noise_sum: 0.0,
            fac_sig_sum: 0.0,
            lam_fast: iir1_lambda(TICONST_SNREST_FAST, sym_rate),
            lam_msc: iir1_lambda(TICONST_SNREST_MSC, sym_rate),
            snr_fac_corr: map.avg_power_per_symbol / n_car as Real,
            snr_pil_corr: map.avg_scattered_pilot_power * n_car as Real / map.avg_power_per_symbol,
            sys_to_nom_bw: sys_bw / nom_bw,
            msc_mapping: None,
            noise_msc: vec![0.0; n_car],
            sig_msc: vec![0.0; n_car],
            mer_acc: 0.0,
            mer_cnt: 0,
            wmm_noise: 0.0,
            wmm_sig: 0.0,
            fac_err_acc: 0.0,
            fac_pow_acc: 0.0,
            fac_cnt: 0,
            stats: ChanStats::default(),
            delay_hist: VecDeque::new(),
            last_track: TrackOutput::default(),
            fw_valid: false,
            fw_snr_q: 0.0,
            fw_len_ratio: 0.0,
            fw_offs_ratio: 0.0,
            fw_updates: 0,
            profile: std::env::var_os("DECDRM_RX_PROFILE").is_some(),
            prof: ChanProfile::default(),
            map,
        };
        let (gn, gd) = est.map.mode().guard_ratio();
        let snr_q = quantize_snr(10f64.powf(INIT_SNR_WIEN_FREQ_DB / 10.0));
        let len_ratio = gn as Real / gd as Real;
        est.update_freq_wiener(snr_q, len_ratio, 0.0);
        est.fw_valid = true;
        est.fw_snr_q = snr_q;
        est.fw_len_ratio = len_ratio;
        est.fw_offs_ratio = 0.0;
        est
    }

    /// Channel-estimation delay in symbols.
    pub fn delay(&self) -> usize {
        self.tw.delay
    }

    /// Timings of the last [`ChannelEstimator::process`] call (zeros unless profiling is on).
    pub fn chan_profile(&self) -> ChanProfile {
        ChanProfile { fw_updates: self.fw_updates, ..self.prof }
    }

    /// Enable Wiener-filter adaptation in time (Dream enables it on entering tracking).
    pub fn start_time_wiener_tracking(&mut self) {
        self.tw.tracking = true;
    }

    /// Enable impulse-response based timing tracking.
    pub fn start_timing_tracking(&mut self) {
        self.track.tracking = true;
    }

    pub fn timing_tracking(&self) -> bool {
        self.track.tracking
    }

    /// Restart the impulse-response based SRO measurement.
    pub fn reset_sro_tracking(&mut self) {
        self.track.reset_sro();
    }

    /// Averaged power delay profile ordered by delay, and its delay axis (plotting).
    pub fn power_delay_profile(&self) -> (Vec<Real>, PdsAxis) {
        self.track.pds_view()
    }

    fn update_freq_wiener(&mut self, snr: Real, len_ratio: Real, offs_ratio: Real) {
        let l = self.fw_len;
        let x = self.x;
        let n_filters = (l - 1) * x + 1;
        let snr = snr.max(1.0);
        let filters: Vec<Vec<Cplx>> = (0..n_filters)
            .map(|diff| {
                let rhp: Vec<Real> = (0..l).map(|i| sinc(((i * x) as Real - diff as Real) * len_ratio)).collect();
                let mut rpp: Vec<Real> = (0..l).map(|i| sinc((i * x) as Real * len_ratio)).collect();
                rpp[0] += 1.0 / snr;
                let h = levinson(&rpp, &rhp);
                (0..l)
                    .map(|i| {
                        let pos = (i * x) as Real - diff as Real;
                        let arg = PI * pos * (len_ratio + 2.0 * offs_ratio);
                        Cplx::from_polar(h[i], arg)
                    })
                    .collect()
            })
            .collect();
        let offset = l / 2;
        for j in 0..self.n_car {
            let cur = j / x;
            let mut off = if cur < offset {
                0
            } else if cur - offset > self.num_pil - l {
                self.num_pil - l
            } else {
                cur - offset
            };
            // Mode D: the DC carrier carries no pilot; treat it like a spectrum edge.
            if let Some(dc) = self.dc_grid {
                if dc > cur && dc - cur < l {
                    off = dc - l;
                }
                if cur > dc && cur - dc < l {
                    off = dc + 1;
                }
            }
            self.fw_offset[j] = off;
            let diff = j - off * x;
            self.fw_taps[j].clone_from(&filters[diff.min(n_filters - 1)]);
        }
    }

    /// Process one demodulated symbol. `sf_sym` is its **super-frame** symbol index and
    /// `shift` the timing shift of this window. Returns the equalised symbol `delay`
    /// symbols later.
    ///
    /// The map must be indexed by `sf_sym`, not by the frame-relative symbol: for modes
    /// A–D every frame's rows are identical so the two agree, but mode E's AFS
    /// references sit at super-frame symbols 4 and 159 only (§8.4.5).
    pub fn process(&mut self, sym: &[Cplx], sf_sym: usize, shift: i64) -> Option<EqSymbol> {
        let map = Arc::clone(&self.map);
        let sf = sf_sym % map.symbols_per_superframe;
        // Per-frame indices (`fac_noise_sym`, the scattered filter phase, the caller's
        // demapper) count within the frame; only the map rows span the super frame.
        let s_frame = sf % map.symbols_per_frame;
        self.cum_shift += shift;
        self.hist.push_back((sym.to_vec(), sf, s_frame, self.cum_shift));
        if self.hist.len() > self.tw.delay + 1 {
            self.hist.pop_front();
        }
        let out_cum = self.hist.front().map(|h| h.3).unwrap_or(self.cum_shift);

        let snr_pil = self.snr_estimate * self.snr_pil_corr;
        let mut grid = std::mem::take(&mut self.grid);
        self.prof = ChanProfile::default();
        let t = self.profile.then(std::time::Instant::now);
        let snr_after_ti = self.tw.estimate(&map, sym, sf, self.cum_shift, out_cum, snr_pil, &mut grid);
        self.prof.time_wiener_s = chan_since(t);
        if let Some(dc) = self.dc_grid {
            grid[dc] = Cplx::new(0.0, 0.0);
        }

        if self.init_cnt > 0 {
            self.init_cnt -= 1;
            self.grid = grid;
            return None;
        }

        // Impulse-response tracking and delay spread.
        let t = self.profile.then(std::time::Instant::now);
        self.last_track = self.track.process(&grid, shift);
        self.prof.track_s = chan_since(t);
        let track_out = self.last_track;
        let len_ratio = track_out.pds_len / self.n_car as Real;
        let offs_ratio = track_out.pds_offset / self.n_car as Real;
        let snr_q = quantize_snr(snr_after_ti);
        if !self.fw_valid || snr_q != self.fw_snr_q || len_ratio != self.fw_len_ratio || offs_ratio != self.fw_offs_ratio {
            let t_fw = self.profile.then(std::time::Instant::now);
            self.update_freq_wiener(snr_q, len_ratio, offs_ratio);
            self.prof.freq_wiener_s = chan_since(t_fw);
            self.fw_valid = true;
            self.fw_snr_q = snr_q;
            self.fw_len_ratio = len_ratio;
            self.fw_offs_ratio = offs_ratio;
            self.fw_updates += 1;
        }

        // Frequency interpolation.
        let t = self.profile.then(std::time::Instant::now);
        let mut chan = vec![Cplx::new(0.0, 0.0); self.n_car];
        for (j, h) in chan.iter_mut().enumerate() {
            let off = self.fw_offset[j];
            let mut acc = Cplx::new(0.0, 0.0);
            for (i, tap) in self.fw_taps[j].iter().enumerate() {
                acc += grid[off + i] * tap;
            }
            *h = acc;
        }
        self.prof.interp_s = chan_since(t);
        self.grid = grid;

        // Equalise the delayed symbol.
        let t = self.profile.then(std::time::Instant::now);
        let (data, out_s, out_s_frame, cum_shift) = self.hist.front().expect("history filled");
        let (out_s, out_s_frame, cum_shift) = (*out_s, *out_s_frame, *cum_shift);
        let cells: Vec<EqCell> = data
            .iter()
            .zip(&chan)
            .map(|(r, h)| {
                let p = h.norm_sqr();
                if p > 0.0 { EqCell { sig: r / h, chan: p } } else { EqCell { sig: Cplx::new(0.0, 0.0), chan: 0.0 } }
            })
            .collect();
        self.prof.equalise_s = chan_since(t);

        // The map row is per super frame; the caller demaps and captures by the
        // frame-relative symbol, which is what `EqSymbol::symbol` has always meant.
        let t = self.profile.then(std::time::Instant::now);
        self.update_quality(&map, &cells, out_s);
        self.prof.quality_s = chan_since(t);
        Some(EqSymbol { symbol: out_s_frame, sf_sym: out_s, cells, chan, cum_shift })
    }

    fn update_quality(&mut self, map: &CellMap, cells: &[EqCell], sf_sym: usize) {
        // The map row is per super frame; the running per-symbol sums are per frame.
        let row = map.symbol_cells(sf_sym);
        let s = sf_sym % map.symbols_per_frame;
        let min_dist4 = |c: Cplx| -> Real { nearest_err(c.re, &QAM4).powi(2) + nearest_err(c.im, &QAM4).powi(2) };

        // SNR from FAC decisions.
        if self.snr_init_cnt > 0 {
            for (c, ty) in row.iter().enumerate() {
                if ty.is_data() || ty.is_pilot() {
                    self.sig_est += cells[c].chan;
                    self.init_sig_cnt += 1;
                }
                if ty.is_fac() {
                    self.noise_est += cells[c].chan * min_dist4(cells[c].sig);
                    self.init_noise_cnt += 1;
                }
            }
            self.snr_init_cnt -= 1;
        } else {
            if self.snr_init_phase {
                self.sig_est /= self.init_sig_cnt.max(1) as Real;
                self.noise_est /= self.init_noise_cnt.max(1) as Real;
                self.snr_init_phase = false;
            }
            self.fac_noise_sum -= self.fac_noise_sym[s];
            self.fac_sig_sum -= self.fac_sig_sym[s];
            let (mut n, mut g) = (0.0, 0.0);
            for (c, ty) in row.iter().enumerate() {
                if ty.is_fac() {
                    n += min_dist4(cells[c].sig) * cells[c].chan;
                    g += cells[c].chan;
                }
            }
            self.fac_noise_sym[s] = n;
            self.fac_sig_sym[s] = g;
            self.fac_noise_sum += n;
            self.fac_sig_sum += g;
            iir1(&mut self.noise_est, self.fac_noise_sum, self.lam_fast);
            iir1(&mut self.sig_est, self.fac_sig_sum, self.lam_fast);
            self.snr_estimate = bound_snr(self.sig_est, self.noise_est) * self.snr_fac_corr;
            let nom = self.snr_estimate * self.sys_to_nom_bw;
            self.stats.snr_db = Some(if nom > 1.0 { 10.0 * nom.log10() } else { 0.0 });
        }

        for (c, ty) in row.iter().enumerate() {
            if ty.is_fac() {
                self.fac_err_acc += min_dist4(cells[c].sig);
                self.fac_pow_acc += cells[c].chan;
                self.fac_cnt += 1;
            }
        }

        // MSC MER / WMER.
        if let Some(mapping) = self.msc_mapping {
            let pam: &[Real] = if mapping == Mapping::Qam16 { &QAM16 } else { &QAM64_SM };
            for (c, ty) in row.iter().enumerate() {
                if ty.is_msc() {
                    let e = nearest_err(cells[c].sig.re, pam).powi(2) + nearest_err(cells[c].sig.im, pam).powi(2);
                    iir1(&mut self.noise_msc[c], e * cells[c].chan, self.lam_msc);
                    iir1(&mut self.sig_msc[c], cells[c].chan, self.lam_msc);
                    self.mer_acc += e;
                    self.mer_cnt += 1;
                    self.wmm_noise += e * cells[c].chan;
                    self.wmm_sig += cells[c].chan;
                }
            }
        }
        if s == map.symbols_per_frame - 1 {
            if self.fac_cnt > 0 {
                let e = self.fac_err_acc / self.fac_cnt as Real;
                self.stats.fac_mer_db = Some(-10.0 * e.max(1e-12).log10());
                self.stats.fac_chan_pow = self.fac_pow_acc / self.fac_cnt as Real;
            }
            self.fac_err_acc = 0.0;
            self.fac_pow_acc = 0.0;
            self.fac_cnt = 0;
            if self.mer_cnt > 0 {
                let mer = bound_snr(DATA_CELL_POWER, self.mer_acc / self.mer_cnt as Real);
                self.stats.mer_db = Some(10.0 * mer.log10());
                let wmer = DATA_CELL_POWER * bound_snr(self.wmm_sig, self.wmm_noise);
                self.stats.wmer_db = Some(10.0 * wmer.log10());
            }
            self.mer_acc = 0.0;
            self.mer_cnt = 0;
            self.wmm_noise = 0.0;
            self.wmm_sig = 0.0;
        }
        self.stats.doppler_hz = 2.0 * self.tw.sigma();
        let ir_sample_ms = map.mode().fft_size() as Real / (Real::from(SAMPLE_RATE) * (self.num_pil * self.x) as Real) * 1000.0;
        let (gn, gd) = map.mode().guard_ratio();
        let symbol_s = map.mode().fft_size() as Real * (1.0 + gn as Real / gd as Real) / Real::from(SAMPLE_RATE);
        let keep = (1.0 / symbol_s).ceil() as usize;
        self.delay_hist.push_back((self.last_track.pds_len * ir_sample_ms).max(0.0));
        while self.delay_hist.len() > keep {
            self.delay_hist.pop_front();
        }
        self.stats.delay_ms = self.delay_hist.iter().copied().fold(Real::INFINITY, Real::min);
    }

    /// Per-carrier SNR (dB) of the MSC cells, for plotting.
    pub fn snr_profile(&self) -> Vec<(i32, Real)> {
        (0..self.n_car)
            .filter(|&c| self.sig_msc[c] != 0.0)
            .map(|c| {
                let v = bound_snr(self.sig_msc[c], self.noise_msc[c]) * self.snr_fac_corr * self.sys_to_nom_bw;
                (self.map.carrier_index(c), 10.0 * v.log10())
            })
            .collect()
    }
}

fn nearest_err(v: Real, pam: &[Real]) -> Real {
    pam.iter().map(|p| (v - p).abs()).fold(Real::INFINITY, Real::min)
}

fn bound_snr(sig: Real, noise: Real) -> Real {
    let r = if noise.abs() > Real::EPSILON { sig / noise } else { 1.0 };
    r.max(1.0)
}
