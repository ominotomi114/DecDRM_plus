//! Modes A–D at every working sample rate, and mode detection behind a quiet lead-in.
//!
//! Modes A–D are *specified* at 48 kHz, but the chains take the working rate as a parameter
//! and a recording carries its own rate (`WorkingRate::closest`, so a 192 kHz DRM30 capture is
//! demodulated at 192 kHz rather than resampled). Nothing tested that until this file did:
//! `loopback.rs` runs everything at the 48 kHz default and `mode_e_rx.rs` only mode E.
//!
//! Both tests here are loopbacks through the real transmit chain (the output stage's channel
//! filter included), received **unpinned** — the receiver has to find the mode itself, which
//! is the part that is rate-sensitive:
//!
//! * [`drm30_modes_decode_at_every_working_rate`] — the four DRM30 modes at 48, 96, 120 and
//!   192 kHz. 96 and 120 kHz are not what a DRM30 recording would normally carry, but they are
//!   what `WorkingRate::closest` picks for a 88.2/96/100/110 kHz stream, so they must work.
//! * [`a_quiet_lead_in_is_not_detected_as_a_mode`] — **the regression test for a
//!   real bug**: silence gives every mode a guard-correlation score of exactly zero, the ratio
//!   between the best and the second-best score is then 0/0 = ∞, and `max_by` returns the last
//!   maximum on a tie — which is mode E. A 192 kHz recording that starts with a fraction of a
//!   second of silence (every real recording does) was therefore "detected" as DRM+, which
//!   threw away the acquisition and cost several seconds of audio before the right mode came
//!   back. Mode E's 100 ms frames made its detection window short enough (16 symbols = 41 ms)
//!   to fire inside the pre-signal buffer; at 48 kHz the window is 16 mode-B symbols = 0.43 s
//!   and the buffer only holds 0.45 s, which is why the bug only ever showed above 48 kHz.
//! * [`a_strong_drm30_signal_is_not_a_drm_plus_plateau`] — the second one: at 120/192 kHz
//!   the mode E plateau detector (the only way to find DRM+, which has no pilots) fired on a
//!   strong DRM30 signal too, because a 10 kHz band inside its 94 kHz window lifts the
//!   window's mean above the noise outside it. The acquisition then came from the band edge
//!   (wrong carrier for narrow occupancies) and never inverted, so nothing decoded.

use decdrm_core::channel::{ChannelConfig, ChannelSimulator, Rng};
use decdrm_core::fac::{ChannelParams, Fac, Interleaving, MscMode, SdcMode, ServiceParams};
use decdrm_core::fec::mlc::MscProtection;
use decdrm_core::params::{RobustnessMode, SpectrumOccupancy, WorkingRate};
use decdrm_core::rx::{InputFormat, MscConfig, Receiver, ReceiverConfig, ReceiverEvent};
use decdrm_core::tx::output::{OutputConfig, OutputStage};
use decdrm_core::tx::{Transmitter, TxConfig};
use decdrm_core::{Cplx, Real};

/// A transmission in `mode` at `rate` with `occupancy`, one 16-QAM stream.
fn tx_config(mode: RobustnessMode, rate: WorkingRate, occupancy: SpectrumOccupancy) -> TxConfig {
    TxConfig {
        mode,
        occupancy,
        msc_mode: MscMode::Qam16Sm,
        sdc_mode: SdcMode::Qam4,
        interleaving: Interleaving::Long,
        protection: MscProtection { part_a: 0, part_b: 0, hierarchical: 0 },
        part_a_bytes: 0,
        afs_index: 0,
        working_rate: rate,
    }
}

fn test_fac(occupancy: SpectrumOccupancy) -> Fac {
    Fac {
        channel: ChannelParams {
            enhancement: false,
            frame_index: 0,
            afs_valid: false,
            occupancy,
            interleaving: Interleaving::Long,
            msc_mode: MscMode::Qam16Sm,
            sdc_mode: SdcMode::Qam4,
            num_audio: 1,
            num_data: 0,
            reconfiguration_index: 0,
            toggle: false,
        },
        service: ServiceParams {
            service_id: 0xD0D001,
            short_id: 0,
            audio_ca: false,
            language: 9,
            is_data: false,
            descriptor: 5,
            data_ca: false,
        },
    }
}

/// What the receiver made of the transmission.
#[derive(Default, Debug)]
struct Result {
    /// FAC blocks with a good CRC.
    fac: usize,
    /// SDC blocks with a good CRC.
    sdc: usize,
    /// Modes reported by mode detection, in order.
    modes: Vec<RobustnessMode>,
}

impl Result {
    fn collect(&mut self, rx: &mut Receiver, samples: &[f32]) {
        for ev in rx.push(samples) {
            match ev {
                ReceiverEvent::Fac(_) => self.fac += 1,
                ReceiverEvent::Sdc(s) if s.crc_ok => self.sdc += 1,
                ReceiverEvent::ModeDetected(m) => self.modes.push(m),
                _ => {}
            }
        }
    }
}

/// How the link between transmitter and receiver is set up. The default is a centred,
/// uninverted 10 kHz (SO 3) transmission with no channel and no lead-in.
struct Link {
    /// Carrier offset in the complex spectrum, Hz.
    offset_hz: Real,
    /// The spectrum is inverted (Q comes first, as in an `iq-swapped` stream).
    swap: bool,
    /// Seconds of lead-in before the signal.
    lead_s: Real,
    /// Amplitude of the noise in the lead-in (0 = digital silence).
    lead_noise: Real,
    /// Impairment between the transmitter and the output stage.
    channel: Option<ChannelConfig>,
    occupancy: SpectrumOccupancy,
}

impl Default for Link {
    fn default() -> Self {
        Self {
            offset_hz: 0.0,
            swap: false,
            lead_s: 0.0,
            lead_noise: 0.0,
            channel: None,
            occupancy: SpectrumOccupancy::SO_3,
        }
    }
}

/// Decode `seconds` of `mode` at `rate` over the link described by `link`.
fn run(mode: RobustnessMode, rate: WorkingRate, seconds: Real, link: Link) -> Result {
    let cfg = tx_config(mode, rate, link.occupancy);
    let mut tx = Transmitter::new(cfg).expect("transmitter");
    tx.set_fixed_fac_identity(Some(3));
    let layout = tx.layout();
    let mut channel = link.channel.map(|c| ChannelSimulator::new_at(layout, rate, c));
    let mut out = OutputStage::new(
        layout,
        OutputConfig { band_limit: true, ..OutputConfig::iq_at(link.offset_hz, rate) },
    )
    .expect("output stage");
    let mut rx = Receiver::new(ReceiverConfig {
        input: InputFormat::Iq { swap: link.swap },
        channels: 2,
        working_rate: rate,
        ..Default::default()
    });
    rx.set_msc_config(Some(MscConfig {
        mode: cfg.msc_mode,
        protection: cfg.protection,
        part_a_bytes: 0,
        interleaving: cfg.interleaving,
    }));

    let mut res = Result::default();
    // The lead-in: a noise floor 50 dB below full scale, the way a recording of an empty
    // channel or of the seconds before the transmitter keys up starts.
    let mut rng = Rng::new(7);
    let mut lead = Vec::new();
    for _ in 0..(link.lead_s * f64::from(rate.hz())) as usize {
        let z = if link.lead_noise > 0.0 { rng.complex_gaussian() * link.lead_noise } else { Cplx::new(0.0, 0.0) };
        lead.push(z.re as f32);
        lead.push(z.im as f32);
    }
    res.collect(&mut rx, &lead);
    assert!(res.modes.is_empty(), "the quiet lead-in alone reported {:?}", res.modes);

    let frame_s = tx.samples_per_frame() as f64 / f64::from(rate.hz());
    let frames = (seconds / frame_s).ceil() as usize;
    let cap = tx.msc_capacity();
    let mut msc = vec![0u8; cap.total_bits()];
    let mut pcm: Vec<f32> = Vec::new();
    let mut impaired: Vec<Cplx> = Vec::new();
    for f in 0..frames {
        for (i, b) in msc.iter_mut().enumerate() {
            *b = (((f * 7 + i) >> 3) & 1) as u8;
        }
        let sdc = (tx.frame_index() == 0).then(|| vec![0u8; tx.sdc_capacity_bytes()]);
        let baseband = tx.transmit_frame(&test_fac(link.occupancy), &msc, sdc.as_deref()).expect("transmit");
        pcm.clear();
        match channel.as_mut() {
            Some(ch) => {
                impaired.clear();
                ch.process(&baseband, &mut impaired);
                out.process(&impaired, &mut pcm);
            }
            None => out.process(&baseband, &mut pcm),
        }
        res.collect(&mut rx, &pcm);
    }
    res
}

/// Every DRM30 mode decodes at every working rate the receiver accepts.
#[test]
fn drm30_modes_decode_at_every_working_rate() {
    for rate in WorkingRate::ALL {
        for mode in RobustnessMode::DRM30 {
            let r = run(
                mode,
                rate,
                6.0,
                Link { channel: Some(ChannelConfig::awgn(20.0)), ..Default::default() },
            );
            eprintln!(
                "mode {mode} at {rate}: FAC {}, SDC {}, detected {:?}",
                r.fac, r.sdc, r.modes
            );
            assert_eq!(r.modes.first().copied(), Some(mode), "mode {mode} at {rate}: detected {:?}", r.modes);
            assert!(r.fac >= 8, "mode {mode} at {rate}: only {} FAC blocks", r.fac);
            assert!(r.sdc >= 1, "mode {mode} at {rate}: no SDC block");
        }
    }
}

/// A quiet lead-in must not be detected as a mode — least of all mode E, whose short
/// detection window (16 symbols = 41 ms) and last position in `RobustnessMode::ALL` made it
/// the default answer for silence at any rate above mode E's 100 kHz minimum.
///
/// Digital silence is the sharp case: the frequency search hands time sync the ~0.45 s of
/// buffered samples that preceded the acquisition, and if that buffer begins inside the
/// silence, mode detection decides on zeros alone. Which lead lengths land there depends on
/// where the acquisition fires (0.5–0.55 s does at 192 kHz), so this sweeps a few.
#[test]
fn a_quiet_lead_in_is_not_detected_as_a_mode() {
    for lead in [0.45, 0.5, 0.55, 0.6] {
        let r = run(RobustnessMode::A, WorkingRate::R192, 6.0, Link { lead_s: lead, ..Default::default() });
        eprintln!("mode A at 192 kHz behind {lead} s of silence: detected {:?}, FAC {}", r.modes, r.fac);
        assert_eq!(
            r.modes.first().copied(),
            Some(RobustnessMode::A),
            "mode A at 192 kHz behind {lead} s of silence: detected {:?}",
            r.modes
        );
        assert!(r.fac > 0, "mode A at 192 kHz behind {lead} s of silence: no FAC");
    }
    // The same with a noise floor instead of digital silence, and every DRM30 mode at both
    // rates mode E can run at (below 100 kHz, mode E is not a candidate at all).
    for rate in [WorkingRate::R120, WorkingRate::R192] {
        for mode in RobustnessMode::DRM30 {
            let r = run(
                mode,
                rate,
                6.0,
                Link { lead_s: 1.0, lead_noise: 0.003, ..Default::default() },
            );
            eprintln!("mode {mode} at {rate} behind 1 s of quiet: detected {:?}, FAC {}", r.modes, r.fac);
            assert_eq!(
                r.modes.first().copied(),
                Some(mode),
                "mode {mode} at {rate} behind a quiet lead-in: detected {:?}",
                r.modes
            );
            assert!(r.fac > 0, "mode {mode} at {rate}: no FAC");
        }
    }
}

/// Regression: the quiet lead-in must not steer the frequency tracking off the signal.
///
/// The frequency search hands over its ~0.45 s analysis window, so the first symbols the
/// symbol chain sees can be the noise before the signal. Its pilot-based frequency tracking
/// runs on those anyway — the "continuous pilots" of the provisional mode B layout are
/// noise or data cells — and makes random corrections. Measured at 96 kHz: by the time the
/// first real symbol came the mixer had been dragged +65 Hz off, the pilots no longer
/// correlated and no FAC ever decoded (FAC 0, bad 1). The same bug at 192 kHz pulled mode A
/// 40 Hz off through a provisional mode B. The fix starts the tracking afresh when time sync
/// reports the mode — the first moment the receiver knows the signal is there — whether the
/// mode changed or not.
#[test]
fn a_noisy_lead_in_does_not_steer_the_frequency_tracking() {
    let lead = 0.8;
    let r = run(
        RobustnessMode::B,
        WorkingRate::R96,
        2.0,
        Link {
            lead_s: lead,
            lead_noise: 0.003,
            occupancy: SpectrumOccupancy::SO_0,
            ..Default::default()
        },
    );
    eprintln!("mode B at 96 kHz behind {lead} s of quiet: detected {:?}, FAC {}", r.modes, r.fac);
    assert_eq!(
        r.modes.first().copied(),
        Some(RobustnessMode::B),
        "mode B at 96 kHz behind {lead} s of quiet: detected {:?}",
        r.modes
    );
    assert!(r.fac > 0, "mode B at 96 kHz behind {lead} s of quiet: no FAC (the lead-in steered the tracking)");
}

/// Regression: a strong DRM30 signal in a 192 kHz I/Q stream must not be acquired as a
/// mode E plateau.
///
/// The plateau detector compares the mean power of a 94 kHz window with what surrounds it.
/// At 40 dB SNR a 10 kHz mode B signal raises that ratio by a factor of millions, so the
/// window was accepted as mode E and the acquisition came from the band's edge centre
/// instead of the pilots: a 20 kHz offset was reported as 22.17 kHz for SO 0, and an
/// inverted spectrum was reported uninverted (the receiver cannot demodulate its mirror
/// image) — FAC ok 0. At 48 kHz, or with a real (not I/Q) input, the plateau detector does
/// not run, so this only showed in wide I/Q streams.
#[test]
fn a_strong_drm30_signal_is_not_a_drm_plus_plateau() {
    let cases = [
        (RobustnessMode::B, SpectrumOccupancy::SO_3, 20_000.0, false),
        (RobustnessMode::B, SpectrumOccupancy::SO_3, 20_000.0, true),
        (RobustnessMode::B, SpectrumOccupancy::SO_0, 20_000.0, false),
        (RobustnessMode::A, SpectrumOccupancy::SO_3, 20_000.0, false),
    ];
    for (mode, occupancy, offset_hz, swap) in cases {
        let r = run(
            mode,
            WorkingRate::R192,
            6.0,
            Link {
                offset_hz,
                swap,
                occupancy,
                channel: Some(ChannelConfig::awgn(40.0)),
                ..Default::default()
            },
        );
        eprintln!(
            "mode {mode} {occupancy} at 192 kHz, offset {offset_hz} Hz, swap {swap}: FAC {}, SDC {}, detected {:?}",
            r.fac, r.sdc, r.modes
        );
        assert_eq!(
            r.modes.first().copied(),
            Some(mode),
            "mode {mode} {occupancy} at 192 kHz, offset {offset_hz} Hz, swap {swap}: detected {:?}",
            r.modes
        );
        assert!(r.fac >= 8, "mode {mode} {occupancy} at 192 kHz, swap {swap}: only {} FAC blocks", r.fac);
        assert!(r.sdc >= 1, "mode {mode} {occupancy} at 192 kHz, swap {swap}: no SDC block");
    }
}
