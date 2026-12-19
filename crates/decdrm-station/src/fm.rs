//! DRM30 over FM: an ordinary FM multiplex at 192 kHz that carries both an analogue
//! mono programme and a DRM30 signal.
//!
//! The multiplex is
//!
//! ```text
//!   0 ... 15 kHz        analogue mono (pre-emphasis, 15 kHz band limit)
//!   19 kHz              no pilot tone
//!   23 ... 53 kHz       no FM stereo subcarrier
//!   28.4 ... 47.6 kHz   DRM30 mode A, spectrum occupancy 5 (20 kHz), DC carrier at 33 kHz
//! ```
//!
//! Spectrum occupancy 5 of mode A has carriers from k = −110 to k = 350 with a spacing
//! of 41.667 Hz: −4.583 ... +14.583 kHz around the DRM DC carrier, which is put at
//! 33 kHz — where the FM stereo difference signal would be. A receiver built for FM
//! stereo therefore hears the DRM signal in its difference channel, while an ordinary
//! mono FM receiver passes the 0–15 kHz programme. This module holds the analogue
//! half: mono downmix, resampling to 192 kHz, pre-emphasis, the 15 kHz band limit and
//! the delay that lines the programme up with the audio the DRM receiver decodes.

use std::collections::VecDeque;

use decdrm_core::dsp::fir::lowpass;
use decdrm_core::fac::Interleaving;
use decdrm_core::params::RobustnessMode;
use decdrm_io::{Resampler, ResamplerQuality};

/// Frequency of the DRM DC carrier in DRM30 over FM mode, Hz.
pub const DRM30_OVER_FM_IF_HZ: f64 = 33_000.0;

/// Working sample rate of DRM30 over FM mode, Hz.
pub const DRM30_OVER_FM_RATE: u32 = 192_000;

/// Bandwidth of the analogue mono programme, Hz.
pub const FM_MONO_BANDWIDTH_HZ: f64 = 15_000.0;

/// Pre-emphasis of the analogue programme assumed when none is configured, µs
/// (Europe; the Americas use 75 µs).
pub const DEFAULT_PREEMPHASIS_US: f64 = 50.0;

/// The pre-emphasis values a DRM30-over-FM station accepts, µs: off, Europe, the
/// Americas.
pub const PREEMPHASIS_US: [f64; 3] = [0.0, 50.0, 75.0];

/// Stop-band attenuation of the analogue band-limit filter, dB.
const FILTER_ATTEN_DB: f64 = 70.0;

/// Width of the transition band of the band-limit filter, Hz.
const FILTER_TRANSITION_HZ: f64 = 1_500.0;

/// How long the analogue FM programme is held back so that the same audio comes out of
/// an FM receiver and a DRM receiver at the same moment, seconds.
///
/// ES 201 980 Annex R, Table R.1 puts the analogue AM/FM broadcast time at d5 = 3000 ms
/// after the common reference. DRM modes A–D with long interleaving are the reference
/// itself (delay 0), short interleaving has d1 = 1600 ms and mode E d2 = 2050 ms. FM as
/// the only analogue partner therefore needs d5 − 0 = 3000 ms, 3000 − 1600 = 1400 ms or
/// 3000 − 2050 = 950 ms. (The receiver-side delays cancel out: both receivers are
/// assumed to decode at their minimum delay.)
pub fn analogue_delay_seconds(mode: RobustnessMode, interleaving: Interleaving) -> f64 {
    let drm_ms = match mode {
        RobustnessMode::E => 2_050.0,
        _ => match interleaving {
            Interleaving::Short => 1_600.0,
            Interleaving::Long => 0.0,
        },
    };
    (3_000.0 - drm_ms) / 1_000.0
}

/// A real FIR low-pass that keeps its history between blocks. The taps are symmetric,
/// so the newest sample can be written straight into a ring without reversing them.
struct RealLowpass {
    taps: Vec<f64>,
    ring: Vec<f64>,
    pos: usize,
}

impl RealLowpass {
    fn new(taps: Vec<f64>) -> Self {
        let n = taps.len();
        Self { taps, ring: vec![0.0; n], pos: 0 }
    }

    /// Group delay in samples.
    fn delay(&self) -> usize {
        (self.taps.len() - 1) / 2
    }

    fn process(&mut self, x: f64) -> f64 {
        let n = self.taps.len();
        self.pos = (self.pos + 1) % n;
        self.ring[self.pos] = x;
        // The oldest sample is the one after the newest; walk the ring from there.
        let mut idx = self.pos + 1;
        if idx == n {
            idx = 0;
        }
        let mut acc = 0.0;
        for t in &self.taps {
            acc += t * self.ring[idx];
            idx += 1;
            if idx == n {
                idx = 0;
            }
        }
        acc
    }
}

/// The taps of the 15 kHz band-limit filter at `DRM30_OVER_FM_RATE`: a Kaiser-windowed
/// low-pass whose pass band reaches 15 kHz and whose stop band starts after the
/// transition band.
fn band_limit_taps() -> Vec<f64> {
    let fs = f64::from(DRM30_OVER_FM_RATE);
    let n = (((FILTER_ATTEN_DB - 7.95) / (14.36 * FILTER_TRANSITION_HZ / fs)).ceil() as usize + 1) | 1;
    let fc = (FM_MONO_BANDWIDTH_HZ + FILTER_TRANSITION_HZ / 2.0) / fs;
    lowpass(n, fc, FILTER_ATTEN_DB)
}

/// The analogue half of a DRM30-over-FM multiplex.
///
/// Feed it the primary audio service's PCM (one super frame per call, interleaved at
/// the input rate, exactly as the audio encoder got it), then take one frame's worth
/// of 192 kHz mono samples per transmitted frame and add them to the DRM output.
pub(crate) struct FmAudio {
    input_channels: usize,
    resampler: Option<Resampler>,
    /// Pre-emphasis time constant, seconds.
    tau_s: f64,
    /// Linear gain of the analogue programme.
    gain: f32,
    /// Previous input and output of the pre-emphasis filter (bilinear form).
    x_prev: f64,
    y_prev: f64,
    filter: RealLowpass,
    /// The delay line that makes the analogue programme wait for the DRM audio.
    line: VecDeque<f32>,
    delay: usize,
    ready: VecDeque<f32>,
    mono: Vec<f32>,
    raw: Vec<f32>,
    missing: u64,
}

impl FmAudio {
    /// Creates the analogue path for PCM at `input_rate` Hz with `input_channels`
    /// interleaved channels, pre-emphasis `preemphasis_us` µs and a linear gain of
    /// `gain_db` dB.
    ///
    /// `delay_samples` is how many 192 kHz samples the programme is held back:
    /// [`analogue_delay_seconds`]'s broadcast delay plus the output filter's latency, so
    /// the analogue audio and the DRM audio the receiver decodes come out together.
    pub(crate) fn new(
        input_rate: u32,
        input_channels: usize,
        preemphasis_us: f64,
        gain_db: f64,
        delay_samples: usize,
    ) -> Result<Self, String> {
        let resampler = if input_rate == DRM30_OVER_FM_RATE {
            None
        } else {
            Some(
                Resampler::new(input_rate, DRM30_OVER_FM_RATE, 1, ResamplerQuality::Balanced)
                    .map_err(|e| format!("cannot resample the analogue programme to 192 kHz: {e}"))?,
            )
        };
        let filter = RealLowpass::new(band_limit_taps());
        // Account for the filter's own group delay: delay_samples is measured at the
        // point where the filtered programme leaves the path.
        let delay = delay_samples.saturating_sub(filter.delay());
        // The line starts full of silence, so the first `delay` outputs are zeros and the
        // programme really is held back by that many samples (a zero fill at the end of
        // each frame would not delay anything).
        let mut line = VecDeque::with_capacity(delay + 1);
        line.resize(delay, 0.0);
        Ok(Self {
            input_channels: input_channels.max(1),
            resampler,
            tau_s: preemphasis_us * 1e-6,
            gain: 10f32.powf(gain_db as f32 / 20.0),
            x_prev: 0.0,
            y_prev: 0.0,
            filter,
            line,
            delay,
            ready: VecDeque::with_capacity(delay + 1),
            mono: Vec::new(),
            raw: Vec::new(),
            missing: 0,
        })
    }

    /// Feeds one block of interleaved PCM at the input rate into the analogue path.
    pub(crate) fn push(&mut self, pcm: &[f32]) {
        let channels = self.input_channels;
        self.mono.clear();
        if channels <= 1 {
            self.mono.extend_from_slice(pcm);
        } else {
            let scale = 1.0 / channels as f32;
            self.mono.extend(pcm.chunks_exact(channels).map(|c| c.iter().sum::<f32>() * scale));
        }
        self.raw.clear();
        if let Some(rs) = &mut self.resampler {
            let out = rs.process(&self.mono);
            self.raw.extend_from_slice(&out);
        } else {
            self.raw.extend_from_slice(&self.mono);
        }
        // Pre-emphasis H(s) = 1 + sτ through the bilinear transform (s = 2fs(1−z⁻¹)/(1+z⁻¹)):
        //   y[n] = (1+k)·x[n] + (1−k)·x[n−1] − y[n−1],  k = 2·fs·τ.
        // k is 0, 19.2 or 28.8 for 0, 50 and 75 µs at 192 kHz. It matches the analogue
        // curve within 0.2 dB up to 15 kHz (the first-difference form is 0.4 dB off at 10 kHz).
        let k = 2.0 * f64::from(DRM30_OVER_FM_RATE) * self.tau_s;
        let (a, b) = (1.0 + k, 1.0 - k);
        for &x in &self.raw {
            let x = f64::from(x);
            let y = a * x + b * self.x_prev - self.y_prev;
            self.x_prev = x;
            self.y_prev = y;
            let v = self.filter.process(y) as f32 * self.gain;
            self.line.push_back(v);
            if self.line.len() > self.delay
                && let Some(old) = self.line.pop_front()
            {
                self.ready.push_back(old);
            }
        }
    }

    /// Appends exactly `len` 192 kHz mono samples to `out`, zero-filling while the delay
    /// line is still filling (or the resampler has not produced a full block yet).
    /// `out` is cleared first.
    pub(crate) fn take(&mut self, out: &mut Vec<f32>, len: usize) {
        out.clear();
        out.reserve(len);
        for _ in 0..len {
            match self.ready.pop_front() {
                Some(v) => out.push(v),
                None => {
                    self.missing += 1;
                    out.push(0.0);
                }
            }
        }
    }

    /// Samples that had to be zero-filled since creation (the delay line filling at the
    /// start; zero after that in a healthy run).
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn missing(&self) -> u64 {
        self.missing
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RMS of the second half of `samples`, after the filters have settled.
    fn settled_rms(samples: &[f32]) -> f64 {
        let tail = &samples[samples.len() / 2..];
        (tail.iter().map(|&v| f64::from(v) * f64::from(v)).sum::<f64>() / tail.len() as f64).sqrt()
    }

    /// A sine at `hz` at 48 kHz, stereo, `seconds` long.
    fn sine(hz: f64, seconds: f64) -> Vec<f32> {
        let frames = (48_000.0 * seconds) as usize;
        let mut pcm = Vec::with_capacity(frames * 2);
        for i in 0..frames {
            let v = (2.0 * std::f64::consts::PI * hz * i as f64 / 48_000.0).sin() as f32 * 0.5;
            pcm.push(v);
            pcm.push(v);
        }
        pcm
    }

    fn render(preemphasis_us: f64, hz: f64) -> Vec<f32> {
        let mut fm = FmAudio::new(48_000, 2, preemphasis_us, 0.0, 0).unwrap();
        let pcm = sine(hz, 0.5);
        fm.push(&pcm);
        let n = fm.ready.len();
        let mut out = Vec::new();
        fm.take(&mut out, n);
        out
    }

    #[test]
    fn preemphasis_boosts_the_top_of_the_band() {
        let flat_1k = settled_rms(&render(0.0, 1_000.0));
        let boosted_1k = settled_rms(&render(50.0, 1_000.0));
        let flat_10k = settled_rms(&render(0.0, 10_000.0));
        let boosted_10k = settled_rms(&render(50.0, 10_000.0));
        // Bilinear transform of H(s) = 1 + sτ: h = sqrt(1 + (2·fs·τ·tan(ω/2))²).
        let w = 2.0 * std::f64::consts::PI * 10_000.0 / f64::from(DRM30_OVER_FM_RATE);
        let k = 2.0 * f64::from(DRM30_OVER_FM_RATE) * 50e-6;
        let expect_10k = (1.0 + (k * (w / 2.0).tan()).powi(2)).sqrt();
        let got_10k = boosted_10k / flat_10k;
        let got_db = 20.0 * got_10k.log10();
        let expect_db = 20.0 * expect_10k.log10();
        assert!(
            (got_10k - expect_10k).abs() < 0.05,
            "50 µs pre-emphasis at 10 kHz: {got_db:.2} dB, expected {expect_db:.2} dB"
        );
        assert!(boosted_1k / flat_1k > 1.02 && boosted_1k / flat_1k < 1.08);
    }

    #[test]
    fn the_programme_is_band_limited_at_15_khz() {
        let inside = settled_rms(&render(0.0, 12_000.0));
        let outside = settled_rms(&render(0.0, 19_000.0));
        let ratio_db = 20.0 * (outside / inside).log10();
        assert!(ratio_db < -60.0, "19 kHz is only {ratio_db:.1} dB below 12 kHz");
    }

    #[test]
    fn the_programme_waits_for_the_delay_line() {
        let mut fm = FmAudio::new(192_000, 1, 0.0, 0.0, 1_000).unwrap();
        fm.push(&vec![0.25f32; 192_000]);
        let mut out = Vec::new();
        fm.take(&mut out, 1_000);
        assert_eq!(out.len(), 1_000);
        // The line was primed with silence, so the first 723 outputs are zeros (the
        // 1000-sample delay less the filter's own 277 samples) and the programme
        // starts at sample 723. A full frame is more than enough to fill the line.
        assert!(out[..723].iter().all(|&v| v.abs() < 1e-6));
        assert!(out[723..].iter().any(|&v| v.abs() > 0.1));
        assert_eq!(fm.missing(), 0, "a full frame covers the whole delay");
    }

    #[test]
    fn the_analogue_delay_comes_from_the_simulcast_table() {
        // ES 201 980 Table R.1: analogue AM/FM is 3000 ms after the common reference;
        // DRM A–D long is the reference, short interleaving is 1600 ms, mode E 2050 ms.
        assert_eq!(analogue_delay_seconds(RobustnessMode::A, Interleaving::Long), 3.0);
        assert_eq!(analogue_delay_seconds(RobustnessMode::B, Interleaving::Long), 3.0);
        assert_eq!(analogue_delay_seconds(RobustnessMode::A, Interleaving::Short), 1.4);
        assert_eq!(analogue_delay_seconds(RobustnessMode::E, Interleaving::Long), 0.95);
    }
}
