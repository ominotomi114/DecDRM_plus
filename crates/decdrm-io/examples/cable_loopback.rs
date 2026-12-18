//! Sound-card loopback probe: plays a known full-band noise signal into one device
//! and captures what comes out of another, dumping the capture as raw interleaved f32
//! for offline analysis.
//!
//! `cargo run -p decdrm-io --example cable_loopback -- <out-device> <in-device> <rate> <seconds> <raw-file>`

use decdrm_io::{
    list_input_devices, list_output_devices, InputOptions, InputStream, OutputOptions, OutputStream,
};
use std::time::{Duration, Instant};

struct Rng(u32);
impl Rng {
    fn next(&mut self) -> f32 {
        // xorshift32
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        (x >> 8) as f32 / (1u32 << 23) as f32 - 1.0
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 {
        eprintln!("usage: cable_loopback <out-device> <in-device> <rate> <seconds> <raw-file>");
        return;
    }
    if args[1] == "info" {
        {
            use cpal::traits::{DeviceTrait, HostTrait};
            let host = cpal::default_host();
            for (dir, devs) in [
                ("OUT", host.output_devices().map(|d| d.collect::<Vec<_>>()).unwrap_or_default()),
                ("IN", host.input_devices().map(|d| d.collect::<Vec<_>>()).unwrap_or_default()),
            ] {
                for d in devs {
                    let name = d.description().map(|x| x.name().to_string()).unwrap_or_default();
                    let low = name.to_lowercase();
                    if !low.contains("vb-audio") {
                        continue;
                    }
                    println!("{dir} {name:?}");
                    if dir == "OUT" {
                        if let Ok(c) = d.default_output_config() {
                            println!("   default: {:?} {} ch {} Hz", c.sample_format(), c.channels(), c.sample_rate());
                        }
                    } else if let Ok(c) = d.default_input_config() {
                        println!("   default: {:?} {} ch {} Hz", c.sample_format(), c.channels(), c.sample_rate());
                    }
                }
            }
        }
        for d in list_output_devices().unwrap_or_default() {
            if d.name.to_lowercase().contains("cable-a") {
                println!("OUT {} default={:?} rates={:?}", d.name, d.default_format, d.sample_rates());
                for c in &d.configs {
                    println!("     ch {} {}..{} {} {}", c.channels, c.min_sample_rate, c.max_sample_rate, c.sample_format, "");
                }
            }
        }
        for d in list_input_devices().unwrap_or_default() {
            if d.name.to_lowercase().contains("cable-a") {
                println!("IN  {} default={:?} rates={:?}", d.name, d.default_format, d.sample_rates());
                for c in &d.configs {
                    println!("     ch {} {}..{} {}", c.channels, c.min_sample_rate, c.max_sample_rate, c.sample_format);
                }
            }
        }
        return;
    }
    let out_dev = &args[1];
    let in_dev = &args[2];
    let rate: u32 = args[3].parse().unwrap();
    let secs: f64 = args[4].parse().unwrap();
    let path = &args[5];

    let mut output = match OutputStream::open(&OutputOptions {
        device: Some(out_dev.clone()),
        sample_rate: Some(rate),
        channels: Some(2),
        buffer: Duration::from_secs(1),
        start_threshold: Duration::from_millis(50),
    }) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("open output failed: {e}");
            return;
        }
    };
    println!("output: {} {:?}", output.device_name(), output.format());

    let mut input = match InputStream::open(&InputOptions {
        device: Some(in_dev.clone()),
        sample_rate: Some(rate),
        channels: Some(2),
        buffer: Duration::from_secs(3),
    }) {
        Ok(i) => i,
        Err(e) => {
            eprintln!("open input failed: {e}");
            return;
        }
    };
    println!("input:  {} {:?}", input.device_name(), input.format());

    let total = (secs * rate as f64) as usize;
    // White noise, different sequence per channel.
    let mut rng_l = Rng(0x1234_5678);
    let mut rng_r = Rng(0x9abc_def1);
    let mut signal = Vec::with_capacity(total * 2);
    for _ in 0..total {
        signal.push(0.25 * rng_l.next());
        signal.push(0.25 * rng_r.next());
    }

    std::thread::sleep(Duration::from_millis(200));
    let mut captured: Vec<f32> = Vec::with_capacity(total * 2 * 2);
    let chunk = 4800usize;
    let mut done = 0usize;
    let mut last_stats = Instant::now();
    let frame_bytes = 8usize;
    while done < total {
        let n = chunk.min(total - done);
        let written = output.write_blocking(&signal[done * 2..(done + n) * 2], Duration::from_secs(5)).unwrap_or(0);
        done += written;
        loop {
            let got = input.read_into(&mut captured, 1 << 20);
            if got == 0 {
                break;
            }
        }
        if last_stats.elapsed() > Duration::from_secs(2) {
            last_stats = Instant::now();
            println!("progress: {} / {} frames written, captured {} frames", done, total, captured.len() / 2);
        }
    }
    output.drain(Duration::from_secs(2));
    // Keep capturing for a moment after playback drained.
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_millis(500) {
        input.read_into(&mut captured, 1 << 20);
        std::thread::sleep(Duration::from_millis(20));
    }
    let istats = input.stats();
    let ostats = output.stats();
    println!("input stats: {:?}", istats);
    println!("output stats: {:?}", ostats);
    println!("captured {} frames = {:.3} s, raw bytes per frame {}", captured.len() / 2, captured.len() as f64 / 2.0 / rate as f64, frame_bytes);
    let bytes: Vec<u8> = captured.iter().flat_map(|f| f.to_le_bytes()).collect();
    std::fs::write(path, &bytes).unwrap();
    println!("wrote {} bytes to {}", bytes.len(), path);
    let _ = &mut input;
}
