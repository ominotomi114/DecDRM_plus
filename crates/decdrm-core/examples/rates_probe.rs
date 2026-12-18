//! Diagnostic: un-pinned reception at a given working rate, with a carrier offset, an
//! AWGN channel, a real or I/Q output and an optional noise lead-in before the signal.
//!
//! `cargo run -p decdrm-core --example rates_probe -- <rate_hz> <mode> <offset_hz>
//!  <snr_db> <real|iq|iqswap> <seconds> [occupancy 0..=4] [lead_s] [lead_amp]`
//!
//! Prints the acquisition events and the final FAC / SDC counts. For example the case that
//! showed the lead-in steering the frequency tracking (`FAC 0 bad 1` before the fix):
//! `-- 96000 B 0 -1 iq 2 0 0.8 0.003` (mode B, SO 0, I/Q, 2 s, 0.8 s of lead-in noise at
//! amplitude 0.003). Modes C and D have no SO 0 layout and a real output at SO 3 lies
//! outside the output band; `DECDRM_PROBE_STATUS=1` adds the per-frame receiver status.

use decdrm_core::channel::{ChannelConfig, ChannelSimulator, Rng};
use decdrm_core::fac::{ChannelParams, Fac, Interleaving, MscMode, SdcMode, ServiceParams};
use decdrm_core::fec::mlc::MscProtection;
use decdrm_core::params::{RobustnessMode, SpectrumOccupancy, WorkingRate};
use decdrm_core::rx::input::RealChannel;
use decdrm_core::rx::{InputFormat, MscConfig, Receiver, ReceiverConfig, ReceiverEvent};
use decdrm_core::tx::output::{OutputConfig, OutputStage};
use decdrm_core::tx::{Transmitter, TxConfig};
use decdrm_core::{Cplx, Real};

fn tx_config(mode: RobustnessMode, rate: WorkingRate, occ: SpectrumOccupancy) -> TxConfig {
    TxConfig {
        mode,
        occupancy: occ,
        msc_mode: MscMode::Qam16Sm,
        sdc_mode: SdcMode::Qam4,
        interleaving: Interleaving::Long,
        protection: MscProtection { part_a: 0, part_b: 0, hierarchical: 0 },
        part_a_bytes: 0,
        afs_index: 0,
        working_rate: rate,
    }
}

fn test_fac(occ: SpectrumOccupancy) -> Fac {
    Fac {
        channel: ChannelParams {
            enhancement: false,
            frame_index: 0,
            afs_valid: false,
            occupancy: occ,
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

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let rate = WorkingRate::new(a.get(1).and_then(|s| s.parse().ok()).unwrap_or(192000)).expect("rate");
    let mode = match a.get(2).map(String::as_str).unwrap_or("B") {
        "A" => RobustnessMode::A,
        "B" => RobustnessMode::B,
        "C" => RobustnessMode::C,
        "D" => RobustnessMode::D,
        "E" => RobustnessMode::E,
        other => panic!("unknown mode {other}"),
    };
    let offset: Real = a.get(3).and_then(|s| s.parse().ok()).unwrap_or(0.0);
    let snr: Real = a.get(4).and_then(|s| s.parse().ok()).unwrap_or(20.0);
    let kind = a.get(5).map(String::as_str).unwrap_or("iq").to_string();
    let real = kind == "real";
    let swap = kind == "iqswap";
    let seconds: Real = a.get(6).and_then(|s| s.parse().ok()).unwrap_or(6.0);
    let occ_idx: usize = a.get(7).and_then(|s| s.parse().ok()).unwrap_or(3);
    let occ = SpectrumOccupancy::new(occ_idx as u8).unwrap();
    let lead_s: Real = a.get(8).and_then(|s| s.parse().ok()).unwrap_or(0.0);
    let lead_amp: Real = a.get(9).and_then(|s| s.parse().ok()).unwrap_or(0.0);

    let cfg = tx_config(mode, rate, occ);
    let mut tx = Transmitter::new(cfg).expect("transmitter");
    tx.set_fixed_fac_identity(Some(3));
    let layout = tx.layout();
    let mut channel = (snr >= 0.0).then(|| ChannelSimulator::new_at(layout, rate, ChannelConfig::awgn(snr)));
    let outcfg = if real { OutputConfig::real_at(offset, rate) } else { OutputConfig::iq_at(offset, rate) };
    let mut out = OutputStage::new(layout, OutputConfig { band_limit: true, ..outcfg }).expect("output stage");
    let mut rx = Receiver::new(ReceiverConfig {
        input: if real { InputFormat::Real(RealChannel::Mix) } else { InputFormat::Iq { swap } },
        channels: if real { 1 } else { 2 },
        working_rate: rate,
        ..Default::default()
    });
    rx.set_msc_config(Some(MscConfig {
        mode: cfg.msc_mode,
        protection: cfg.protection,
        part_a_bytes: 0,
        interleaving: cfg.interleaving,
    }));

    let frame_s = tx.samples_per_frame() as f64 / f64::from(rate.hz());
    let frames = (seconds / frame_s).ceil() as usize;
    let cap = tx.msc_capacity();
    let mut msc = vec![0u8; cap.total_bits()];
    let mut pcm: Vec<f32> = Vec::new();
    let mut impaired: Vec<Cplx> = Vec::new();
    let (mut fac, mut fac_bad, mut sdc) = (0usize, 0usize, 0usize);
    if lead_s > 0.0 {
        let mut rng = Rng::new(7);
        let mut lead: Vec<f32> = Vec::new();
        for _ in 0..(lead_s * f64::from(rate.hz())) as usize {
            let z = if lead_amp > 0.0 { rng.complex_gaussian() * lead_amp } else { Cplx::new(0.0, 0.0) };
            lead.push(z.re as f32);
            lead.push(z.im as f32);
        }
        for ev in rx.push(&lead) {
            match ev {
                ReceiverEvent::SignalFound { dc_hz, inverted } => {
                    println!("lead SignalFound dc {dc_hz:.1} inverted {inverted}")
                }
                ReceiverEvent::ModeDetected(m) => println!("lead ModeDetected {m:?}"),
                ReceiverEvent::Fac(_) => fac += 1,
                ReceiverEvent::FacError => fac_bad += 1,
                ReceiverEvent::Sdc(s) if s.crc_ok => sdc += 1,
                ReceiverEvent::Restarted => println!("lead Restarted"),
                _ => {}
            }
        }
    }
    for f in 0..frames {
        for (i, b) in msc.iter_mut().enumerate() {
            *b = (((f * 7 + i) >> 3) & 1) as u8;
        }
        let sdcb = (tx.frame_index() == 0).then(|| vec![0u8; tx.sdc_capacity_bytes()]);
        let baseband = tx.transmit_frame(&test_fac(occ), &msc, sdcb.as_deref()).expect("transmit");
        pcm.clear();
        impaired.clear();
        match channel.as_mut() {
            Some(ch) => {
                ch.process(&baseband, &mut impaired);
                out.process(&impaired, &mut pcm);
            }
            None => out.process(&baseband, &mut pcm),
        }
        for ev in rx.push(&pcm) {
            match ev {
                ReceiverEvent::SignalFound { dc_hz, inverted } => {
                    println!("{:.3}s SignalFound dc {dc_hz:.3} inverted {inverted}", (f as f64 + 1.0) * frame_s)
                }
                ReceiverEvent::ModeDetected(m) => println!("{:.3}s ModeDetected {m:?}", (f as f64 + 1.0) * frame_s),
                ReceiverEvent::Fac(_) => fac += 1,
                ReceiverEvent::FacError => fac_bad += 1,
                ReceiverEvent::Sdc(s) if s.crc_ok => sdc += 1,
                ReceiverEvent::Restarted => println!("{:.3}s Restarted", (f as f64 + 1.0) * frame_s),
                _ => {}
            }
        }
        if std::env::var_os("DECDRM_PROBE_STATUS").is_some() {
            let st = rx.status();
            if st.mode.is_some() {
                println!(
                    "{:.3}s state {:?} snr {:?} mer {:?} fac_mer {:?} doppler {:.2} delay {:.3} sro {:.4} fac_ok {} bad {} sync {:?} dc {:?} inv {}",
                    (f as f64 + 1.0) * frame_s,
                    st.state,
                    st.snr_db,
                    st.mer_db,
                    st.fac_mer_db,
                    st.doppler_hz,
                    st.delay_ms,
                    st.sro_hz,
                    st.fac_ok,
                    st.fac_bad,
                    st.frame_sync,
                    st.dc_frequency_hz,
                    st.inverted
                );
            }
        }
    }
    println!(
        "mode {mode} at {rate} offset {offset} snr {snr} {}: FAC {fac} bad {fac_bad} SDC {sdc}",
        if real { "real" } else { "iq" }
    );
}
