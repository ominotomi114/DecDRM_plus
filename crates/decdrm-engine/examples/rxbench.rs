//! Timing probe for the PHY receiver: pushes a recording through `Receiver::push` alone
//! (no audio decoding) and reports how long the demodulation takes.
//!
//! `cargo run -p decdrm-engine --example rxbench -- <file> [iq] [pin]` — `iq` for an
//! I/Q recording, `pin` to skip mode detection (pinned mode E, spectrum occupancy 0).
//! With `DECDRM_RX_PROFILE=1` set, a stage-by-stage breakdown is printed as well.

use decdrm_core::params::{RobustnessMode, WorkingRate};
use decdrm_core::rx::{InputFormat, Receiver, ReceiverConfig};
use decdrm_io::FileReader;
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 {
        eprintln!("usage: rxbench <file> [iq]");
        return;
    }
    let iq = args.get(2).is_some_and(|a| a == "iq");
    let mut reader = FileReader::open(&args[1]).expect("open");
    let rate_hz = reader.format().sample_rate;
    let working_rate = WorkingRate::closest(rate_hz);
    let channels = reader.format().channels;
    println!("file {} rate {rate_hz} ch {channels} -> working {working_rate}", args[1]);
    let all = reader.read_all().expect("read");
    let frames = all.len() / channels;
    let secs = frames as f64 / rate_hz as f64;
    let mut cfg = ReceiverConfig {
        input: if iq { InputFormat::Iq { swap: false } } else { InputFormat::Real(decdrm_core::rx::RealChannel::Mix) },
        channels: if iq { 2 } else { 1 },
        working_rate,
        pinned: None,
        ..Default::default()
    };
    // optional pin via 3rd arg: "pin" pins mode E SO0.
    if args.get(3).is_some_and(|a| a == "pin") {
        cfg.pinned = Some((RobustnessMode::E, decdrm_core::params::SpectrumOccupancy::SO_0));
    }
    let mut rx = Receiver::new(cfg);
    let t = Instant::now();
    let mut ev = 0usize;
    let block = 4096 * if iq { 2 } else { 1 };
    let mut samples = 0u64;
    for chunk in all.chunks(block) {
        samples += chunk.len() as u64 / if iq { 2 } else { 1 };
        ev += rx.push(chunk).len();
    }
    let dt = t.elapsed().as_secs_f64();
    println!(
        "pushed {} s of signal through Receiver::push in {:.2} s ({:.1}x real time); {ev} events",
        samples as f64 / rate_hz as f64,
        dt,
        secs / dt
    );
    let st = rx.status();
    println!("status: {st:?}");
    let p = rx.profile();
    if p.push_s > 0.0 {
        let parts = [
            ("push", p.push_s),
            ("input", p.input_s),
            ("spectrum", p.spectrum_s),
            ("resampler", p.resampler_s),
            ("acq", p.acq_s),
            ("power", p.power_s),
            ("mix", p.mix_s),
            ("timesync", p.timesync_s),
            ("window", p.window_s),
            ("  ofdm", p.ofdm_s),
            ("  framesync", p.framesync_s),
            ("  chanest", p.chanest_s),
            ("  remember", p.remember_s),
            ("  capture", p.capture_s),
            ("  demap", p.demap_s),
            ("  tw", p.tw_s),
            ("  track", p.track_s),
            ("  freqqwiener", p.freqwiener_s),
            ("  interp", p.interp_s),
            ("  equalise", p.equalise_s),
            ("  quality", p.quality_s),
        ];
        let sum: f64 = [p.input_s, p.spectrum_s, p.resampler_s, p.acq_s, p.power_s, p.mix_s, p.timesync_s, p.window_s]
            .iter()
            .sum();
        for (name, s) in parts {
            println!("  {name:<10} {s:8.3} s  {:5.1} %", 100.0 * s / p.push_s);
        }
        println!("  {:<10} {:8.3} s  {:5.1} %", "glue", p.push_s - sum, 100.0 * (p.push_s - sum) / p.push_s);
        println!("  frequency-Wiener rebuilds: {}", p.fw_updates);
    }
    // Diagnostic: the plot data the engine publishes with every snapshot (100 ms by
    // default) costs this much per call.
    let mut items = 0usize;
    let t = Instant::now();
    let v = rx.visuals();
    let first_ms = t.elapsed().as_secs_f64() * 1000.0;
    items += v.spectrum_db.len() + v.waterfall_rows.len() + v.chain.msc.len() + v.chain.chan_rows.len();
    let t = Instant::now();
    for _ in 0..49 {
        let v = rx.visuals();
        items += v.spectrum_db.len() + v.waterfall_rows.len() + v.chain.msc.len() + v.chain.chan_rows.len();
    }
    let avg_ms = t.elapsed().as_secs_f64() * 1000.0 / 49.0;
    println!("visuals: first {first_ms:.3} ms (map rebuild), then {avg_ms:.3} ms per call ({} items)", items / 50);
}
