//! Configuration parsing, validation and multiplex planning (no signal generated).

use decdrm_core::fac::MscMode;
use decdrm_core::mux::sdc::StreamLengths;
use decdrm_core::mux::service::{AudioCodec, AudioMode};
use decdrm_core::params::{RobustnessMode, SpectrumOccupancy, WorkingRate};
use decdrm_core::tx::output::OutputFormat;
use decdrm_station::{AppKind, Codec, PaprLaw, Part, StationConfig, StationError, StreamContent};
use std::path::Path;

/// A minimal valid configuration: one HE-AAC tone service, output to `out.wav`.
fn base() -> String {
    r#"
    [output]
    file = "out.wav"
    [time]
    start = "2026-09-29T18:00:00Z"
    [[service]]
    label = "Test Radio"
    id = 0x123456
    [service.audio]
    codec = "he-aac"
    input = { tone_hz = 1000.0 }
    "#
    .to_string()
}

fn parse(text: &str) -> StationConfig {
    StationConfig::from_toml_str(text).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

/// The validation problems of `text` (which must be invalid).
fn problems(text: &str) -> Vec<String> {
    match parse(text).validate() {
        Ok(plan) => panic!("expected problems, got a valid plan:\n{}", plan.describe(&parse(text))),
        Err(e) => {
            let p = e.problems().to_vec();
            assert!(!p.is_empty(), "not a configuration error: {e}");
            p
        }
    }
}

fn has(problems: &[String], needle: &str) -> bool {
    problems.iter().any(|p| p.contains(needle))
}

#[test]
fn example_configuration_is_valid() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/station.toml");
    let cfg = StationConfig::load(&path).unwrap();
    let plan = cfg.validate().unwrap_or_else(|e| panic!("{e}"));
    println!("{}", plan.describe(&cfg));
    assert_eq!(cfg.services.len(), 2);
    // Audio stream 0, one data stream shared by Journaline and EPG (packet ids 0, 1).
    assert_eq!(plan.streams.len(), 2);
    let StreamContent::Data { apps, packet_len } = &plan.streams[1].content else { panic!() };
    assert_eq!(*packet_len, 48);
    assert_eq!(apps.iter().map(|a| a.packet_id).collect::<Vec<_>>(), [0, 1]);
    assert_eq!(plan.services[1].apps.iter().map(|a| a.kind).collect::<Vec<_>>(), [AppKind::Journaline, AppKind::Epg]);
    // The news service carries the guide of the radio service.
    assert_eq!((cfg.epg_scope(0), cfg.epg_scope(1)), (0xD0D001, 0xD0D001));
    // Round trip through TOML text.
    let again = StationConfig::from_toml_str(&cfg.to_toml_string().unwrap()).unwrap();
    assert_eq!(again.services, cfg.services);
}

/// Data streams get whole packets for their bit rate, the audio stream the rest of the
/// multiplex frame, and the encoder runs at 97 % of the audio payload.
#[test]
fn allocation_fills_the_msc() {
    let text = base()
        + r#"
    text = ["Hello"]
    [[service.app]]
    type = "epg"
    bitrate = 3000
    packet_length = 60
    [[service.app.programme]]
    title = "News"
    start = "2026-09-29T18:00:00Z"
    duration_min = 30
    "#;
    let cfg = parse(&text);
    let plan = cfg.validate().unwrap();
    // Mode B / SO 3 / 64-QAM / protection 1: 1048 bytes per multiplex frame.
    assert_eq!(plan.capacity.total_bits() / 8, 1048);
    let data = &plan.streams[1];
    // 3000 bit/s = 150 bytes per 400 ms -> 3 packets of 63 bytes.
    assert_eq!(data.lengths, StreamLengths { part_a: 0, part_b: 189 });
    let audio = &plan.streams[0];
    assert_eq!(audio.bytes() + data.bytes(), 1048);
    let a = plan.services[0].audio.as_ref().unwrap();
    assert_eq!((a.codec, a.core_rate, a.frames_per_super_frame, a.input_rate), (Codec::HeAac, 12_000, 5, 24_000));
    assert!(a.text);
    assert_eq!(a.super_frame_len, audio.bytes() - 4);
    // Header of 4 borders (6 bytes) and 5 CRC bytes.
    assert_eq!(a.payload_len, a.super_frame_len - 6 - 5);
    // The encoder runs just below the payload rate (HE-AAC mono: at the 97 % cap).
    let payload_rate = a.payload_len as f64 * 8.0 / 0.4;
    let fill = f64::from(a.encoder_bitrate) / payload_rate;
    assert!((0.95..=0.97).contains(&fill), "encoder at {:.1} % of the payload", 100.0 * fill);
    assert_eq!(
        (a.params.codec, a.params.sbr, a.params.mode, a.params.sample_rate_hz, a.params.text_flag),
        (AudioCodec::Aac, true, AudioMode::Mono, 12_000, true)
    );
    assert!((plan.service_bitrate(0) - 1048.0 * 8.0 / 0.4).abs() < 1e-6);
    // The FDK encoder reports the same SDC type 9 bytes the plan will send.
    let enc = decdrm_codecs::FdkDrmEncoder::new(decdrm_codecs::FdkEncoderConfig::new(
        decdrm_codecs::AacProfile::HeAac,
        12_000,
        a.encoder_bitrate,
    ))
    .unwrap();
    assert_eq!(enc.audio_info().with_text_flag(true).to_type9_bytes(), a.params.type9_bytes);
}

/// Several audio services split the rest by `share`; shared data streams multiplex
/// packet ids; the FAC/SDC service counts follow.
#[test]
fn shares_and_shared_streams() {
    let text = r#"
    [channel]
    mode = "A"
    occupancy = 5
    [output]
    file = "out.flac"
    format = "iq"
    [[service]]
    label = "One"
    id = 1
    [service.audio]
    codec = "aac"
    share = 2
    input = { tone_hz = 500.0 }
    [[service]]
    label = "Two"
    id = 2
    [service.audio]
    codec = "opus"
    stereo = true
    input = { tone_hz = 700.0 }
    [[service]]
    label = "Data"
    id = 3
    [service.data]
    type = "epg"
    stream = "shared"
    packet_id = 3
    [[service.data.programme]]
    title = "X"
    start = "2026-01-01T00:00:00Z"
    duration_min = 10
    [[service.app]]
    type = "epg"
    stream = "shared"
    [[service.app.programme]]
    title = "Y"
    start = "2026-01-01T00:00:00Z"
    duration_min = 10
    "#;
    let cfg = parse(text);
    let plan = cfg.validate().unwrap();
    println!("{}", plan.describe(&cfg));
    assert_eq!(plan.streams.len(), 3);
    let (a, b) = (plan.streams[0].bytes(), plan.streams[1].bytes());
    assert!((a as f64 / b as f64 - 2.0).abs() < 0.01, "{a} vs {b}");
    let StreamContent::Data { apps, .. } = &plan.streams[2].content else { panic!() };
    // The explicit id 3 is kept, the other application takes the first free id.
    assert_eq!(apps.iter().map(|a| a.packet_id).collect::<Vec<_>>(), [3, 0]);
    // 2 × 2000 bit/s = 200 bytes -> 5 packets of 48 bytes.
    assert_eq!(plan.streams[2].bytes(), 240);
    assert_eq!(plan.streams.iter().map(|s| s.bytes()).sum::<usize>(), plan.capacity.total_bits() / 8);
    let opus = plan.services[1].audio.as_ref().unwrap();
    assert_eq!((opus.frames_per_super_frame, opus.input_channels), (20, 2));
    assert_eq!(opus.opus_packet_bytes, (b - 30 - 20) / 20);
}

/// Unequal error protection: a stream in part A changes the MLC's split, and the
/// plan's part A length matches the multiplex description.
#[test]
fn unequal_error_protection() {
    let text = base()
        + r#"
    [[service.app]]
    type = "epg"
    part = "A"
    bitrate = 4000
    [[service.app.programme]]
    title = "News"
    start = "2026-09-29T18:00:00Z"
    duration_min = 30
    "#;
    let text = text.replace("[output]", "[channel]\nprotection_a = 0\nprotection_b = 2\n[output]");
    let cfg = parse(&text);
    let plan = cfg.validate().unwrap();
    let data = &plan.streams[1];
    assert_eq!(data.lengths.part_b, 0);
    assert_eq!(plan.tx.part_a_bytes, data.lengths.part_a);
    assert_eq!(plan.multiplex.part_a_bytes(false), plan.tx.part_a_bytes);
    let total: usize = plan.streams.iter().map(|s| s.bytes()).sum();
    assert!(8 * total <= plan.capacity.hpp_bits + plan.capacity.lpp_bits);
    assert!(8 * plan.tx.part_a_bytes <= plan.capacity.hpp_bits);
    // Nearly nothing is wasted.
    assert!(plan.capacity.hpp_bits + plan.capacity.lpp_bits - 8 * total < 8 * 8, "{:?} vs {total}", plan.capacity);
}

/// Hierarchical modulation: the marked stream is stream 0 and fills the VSPP.
#[test]
fn hierarchical_stream_is_stream_zero() {
    let text = base().replace("[output]", "[channel]\nmsc_mode = \"HMsym\"\nprotection_hierarchical = 1\n[output]")
        + r#"
    [[service.app]]
    type = "epg"
    hierarchical = true
    [[service.app.programme]]
    title = "News"
    start = "2026-09-29T18:00:00Z"
    duration_min = 30
    "#;
    let cfg = parse(&text);
    let plan = cfg.validate().unwrap();
    assert_eq!(plan.tx.msc_mode, MscMode::Qam64HmSym);
    assert!(plan.streams[0].hierarchical);
    assert!(matches!(plan.streams[0].content, StreamContent::Data { .. }));
    assert!(8 * plan.streams[0].bytes() <= plan.capacity.vspp_bits);
    assert!(8 * (plan.streams[0].bytes() + 48) > plan.capacity.vspp_bits, "whole packets fill the VSPP");
    assert_eq!(plan.multiplex.hierarchical_protection(), 1);
    assert_eq!(plan.services[0].audio.as_ref().unwrap().stream, 1);
    // Without a marked stream the mode is rejected.
    let p = problems(&base().replace("[output]", "[channel]\nmsc_mode = \"HMmix\"\n[output]"));
    assert!(has(&p, "hierarchical"), "{p:?}");
}

/// Audio can also be the hierarchical stream, or sit in part A.
#[test]
fn audio_in_hierarchical_stream_or_part_a() {
    let text = base()
        .replace("[output]", "[channel]\nmsc_mode = \"HMsym\"\nprotection_hierarchical = 3\n[output]")
        .replace("codec = \"he-aac\"", "codec = \"aac\"\ncore_rate = 12000\nhierarchical = true");
    let plan = parse(&text).validate().unwrap_or_else(|e| panic!("{e}"));
    assert!(plan.streams[0].hierarchical);
    assert!(matches!(plan.streams[0].content, StreamContent::Audio { service: 0 }));
    assert_eq!(plan.multiplex.streams(true)[0].part_b, plan.streams[0].bytes());
    // With HMmix and the strongest protection the hierarchical part is too small for AAC.
    let p = problems(&text.replace("HMsym", "HMmix").replace("protection_hierarchical = 3", "protection_hierarchical = 0"));
    assert!(has(&p, "the hierarchical stream's length is fixed by the channel"), "{p:?}");
    // Part A: the audio stream fills part A, with the higher protection.
    let text = base().replace("[output]", "[channel]\nprotection_a = 0\nprotection_b = 3\n[output]").replace(
        "codec = \"he-aac\"",
        "codec = \"he-aac\"\npart = \"A\"",
    ) + r#"
    [[service.app]]
    type = "epg"
    bitrate = 2000
    [[service.app.programme]]
    title = "N"
    start = "2026-09-29T18:00:00Z"
    duration_min = 5
    "#;
    let plan = parse(&text).validate().unwrap();
    let audio = &plan.streams[0];
    assert_eq!((audio.lengths.part_b, audio.lengths.part_a), (0, plan.tx.part_a_bytes));
    let total: usize = plan.streams.iter().map(|s| s.bytes()).sum();
    assert!(8 * total <= plan.capacity.hpp_bits + plan.capacity.lpp_bits);
    // One more byte of audio would not fit (the bisection found the maximum).
    let mut lens: Vec<StreamLengths> = plan.streams.iter().map(|s| s.lengths).collect();
    lens[0].part_a += 1;
    let cells = decdrm_core::cellmap::CellMap::new(plan.tx.mode, plan.tx.occupancy).unwrap().msc_cells_per_frame;
    let p = decdrm_core::fec::mlc::MlcParams::msc(plan.tx.msc_mode.mapping(), cells, plan.tx.protection, lens[0].part_a);
    assert!(8 * (total + 1) > p.bits_hpp + p.bits_lpp || p.n1 == 0);
}

/// Part A must be the more strongly protected part. Without a stream in part A its
/// level is neither used nor checked, and the SDC sends 0 (§6.4.3.1).
#[test]
fn part_a_protection_level() {
    let with_part_a = |channel: &str| {
        base()
            .replace("[output]", &format!("[channel]\n{channel}\n[output]"))
            .replace("codec = \"he-aac\"", "codec = \"he-aac\"\npart = \"A\"")
    };
    let p = problems(&with_part_a("protection_a = 1\nprotection_b = 1"));
    assert!(has(&p, "protection_a (1) must be below protection_b (1)"), "{p:?}");
    // 16-QAM with part B at the most robust level leaves nothing stronger for part A.
    let p = problems(&with_part_a("msc_mode = \"16-QAM\"\nprotection_a = 0\nprotection_b = 0"));
    assert!(has(&p, "raise protection_b"), "{p:?}");
    // Equal error protection: a stale part A level out of 16-QAM's range is ignored.
    let text = base().replace("[output]", "[channel]\nmsc_mode = \"16-QAM\"\nprotection_a = 3\nprotection_b = 1\n[output]");
    let plan = parse(&text).validate().unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(plan.tx.part_a_bytes, 0);
    assert_eq!((plan.multiplex.protection_a, plan.multiplex.protection_b), (0, 1));
    assert_eq!(plan.tx.protection.part_a, 0);
}

#[test]
fn settings_that_would_be_ignored_are_rejected() {
    let p = problems(&base().replace("id = 0x123456", "id = 0x123456\nfac_app_id = 3"));
    assert!(has(&p, "fac_app_id is only used by data services"), "{p:?}");
    let text = r#"
    [output]
    file = "x.wav"
    [[service]]
    label = "Data"
    id = 1
    programme_type = "News"
    [service.data]
    type = "epg"
    [[service.data.programme]]
    title = "N"
    start = "2026-09-29T18:00:00Z"
    duration_min = 5
    "#;
    let p = problems(text);
    assert!(has(&p, "programme_type is only used by audio services"), "{p:?}");
}

/// Raw applications need a user application type that DecDRM does not interpret;
/// alternative frequencies are checked against the services and the system's rules.
#[test]
fn raw_applications_and_alternative_frequencies_are_checked() {
    let text = base()
        + r#"
    [[service.app]]
    type = "raw"
    path = "missing.bin"
    [[service.app]]
    type = "raw"
    app_id = 2
    path = "missing.bin"
    [[service.app]]
    type = "tpeg"
    app_id = 0x123
    path = "missing.bin"
    [[afs.other]]
    service = 3
    system = "dab"
    channels = ["12B"]
    [[afs.multiplex]]
    khz = [5990]
    schedule = 4
    "#;
    let p = problems(&text);
    for needle in [
        "application 0 (raw): needs `app_id`",
        "application 1 (raw): app_id 0x002 is an application DecDRM interprets",
        "application 2 (tpeg): app_id is only used with type = \"raw\"",
        "missing.bin",
        "afs.other 0: there is no service 3",
        "afs.other 0: a DAB service needs its `id`",
        "afs.multiplex 0: schedule 4 is not defined",
    ] {
        assert!(has(&p, needle), "{needle}: {p:#?}");
    }
    let p = problems(&(base() + "
    [simulate]
    channel = 7
    snr_db = 100
    sample_rate_offset_ppm = 9000
"));
    for needle in ["channel 7 is not a DRM channel model", "snr_db 100", "sample_rate_offset_ppm 9000"] {
        assert!(has(&p, needle), "{needle}: {p:#?}");
    }
    // Written back as TOML, the [afs] section survives; an empty one is left out.
    let cfg = parse(&text);
    let again = parse(&cfg.to_toml_string().unwrap());
    assert_eq!(again.afs, cfg.afs);
    assert!(!parse(&base()).to_toml_string().unwrap().contains("afs"));
}

#[test]
fn every_problem_is_reported() {
    let text = r#"
    [channel]
    mode = "C"
    occupancy = 2
    protection_b = 3
    [output]
    [time]
    start = "tomorrow"
    [[service]]
    label = "A label that is far too long"
    id = 0x1000000
    iso_language = "english"
    [service.audio]
    codec = "aac"
    core_rate = 48000
    text = ["€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€€"]
    input = { tone_hz = 1000.0, file = "missing.wav" }
    [[service]]
    label = "No content"
    id = 5
    "#;
    let p = problems(text);
    for needle in [
        "is not defined with occupancy 2 (mode E uses 0; modes C and D use 3 or 5)",
        "set `file` and/or `device`",
        "not an ISO 8601 time",
        "longer than 16 characters",
        "does not fit in 24 bits",
        "ISO 639-2",
        "core_rate 48000",
        "text message 0 has 138 bytes",
        "exactly one of `file`, `device`, `url` and `tone_hz`",
        "missing.wav",
        "needs [service.audio]",
    ] {
        assert!(has(&p, needle), "missing \"{needle}\" in {p:#?}");
    }
    // 16-QAM allows protection levels 0-1 only.
    let p = problems(&base().replace("[output]", "[channel]\nmsc_mode = \"16-QAM\"\nprotection_b = 2\n[output]"));
    assert!(has(&p, "protection_b 2 is out of range 0-1"), "{p:?}");
}

/// A web stream input is checked without connecting: the URL's form, and
/// `stream_titles` only with a URL. Its titles need the text message bytes even without
/// configured messages.
#[test]
fn web_stream_input() {
    let with_input = |input: &str| base().replace("input = { tone_hz = 1000.0 }", input);
    for (input, problem) in [
        ("input = { url = \"ftp://radio.example/live\" }", "not an http:// or https:// URL"),
        ("input = { url = \"http://\" }", "has no host name"),
        ("input = { url = \"https://radio.example:99999/\" }", "bad port"),
        ("input = { tone_hz = 1000.0, stream_titles = false }", "stream_titles is only used with a web stream input"),
        ("input = { url = \"http://radio.example/\", device = \"default\" }", "exactly one of"),
    ] {
        let p = problems(&with_input(input));
        assert!(has(&p, problem), "{input}: {p:?}");
    }
    // Titles on (the default): the audio stream carries text.
    let cfg = parse(&with_input("input = { url = \"http://radio.example:8000/live.mp3\" }"));
    assert!(cfg.services[0].audio.as_ref().unwrap().input.sends_titles());
    let plan = cfg.validate().unwrap_or_else(|e| panic!("{e}"));
    assert!(plan.services[0].audio.as_ref().unwrap().text, "text bytes for the titles");
    assert!(!cfg.inputs_finite(), "a web stream does not end");
    // Titles off and no messages: no text bytes.
    let cfg = parse(&with_input("input = { url = \"http://radio.example/live\", stream_titles = false }"));
    assert!(!cfg.validate().unwrap().services[0].audio.as_ref().unwrap().text);
    // `stream_titles` is written back only when set.
    assert!(!parse(&base()).to_toml_string().unwrap().contains("stream_titles"));
    assert!(cfg.to_toml_string().unwrap().contains("stream_titles = false"));
}

#[test]
fn capacity_problems() {
    // Data asking for more than the MSC holds.
    let p = problems(
        &(base()
            + r#"
    [[service.app]]
    type = "epg"
    bitrate = 50000
    [[service.app.programme]]
    title = "News"
    start = "2026-09-29T18:00:00Z"
    duration_min = 30
    "#),
    );
    assert!(has(&p, "the data applications need"), "{p:?}");
    // HE-AAC stereo does not fit a 4.5 kHz 16-QAM channel.
    let text = base()
        .replace("[output]", "[channel]\noccupancy = 0\nmsc_mode = \"16-QAM\"\nsdc_mode = \"4-QAM\"\n[output]")
        .replace("codec = \"he-aac\"", "codec = \"he-aac\"\nstereo = true");
    let p = problems(&text);
    assert!(has(&p, "HE-AAC with a 12 kHz core in stereo needs at least"), "{p:?}");
    // Mode B / 4.5 kHz / 4-QAM SDC: 13 bytes cannot hold the multiplex description and
    // a 16-byte label.
    let mut text = base()
        .replace("[output]", "[channel]\noccupancy = 0\nmsc_mode = \"16-QAM\"\nsdc_mode = \"4-QAM\"\n[output]")
        .replace("Test Radio", "Sixteen chars ok")
        .replace("codec = \"he-aac\"", "codec = \"aac\"\ncore_rate = 12000");
    text += r#"
    [[service.app]]
    type = "epg"
    bitrate = 100
    packet_length = 10
    [[service.app.programme]]
    title = "News"
    start = "2026-09-29T18:00:00Z"
    duration_min = 30
    "#;
    let p = problems(&text);
    assert!(has(&p, "the SDC holds 13 bytes per super frame"), "{p:?}");
}

#[test]
fn stream_and_service_limits() {
    let mut text = String::from("[output]\nfile = \"x.wav\"\n");
    for i in 0..5 {
        text += &format!(
            "[[service]]\nlabel = \"S{i}\"\nid = {i}\n[service.audio]\ncodec = \"aac\"\ninput = {{ tone_hz = 440.0 }}\n"
        );
    }
    let p = problems(&text);
    assert!(has(&p, "at most 4"), "{p:?}");
    // Three audio services and two data applications: five streams.
    let mut text = String::from("[channel]\nmode = \"A\"\noccupancy = 5\n[output]\nfile = \"x.wav\"\n");
    for i in 0..3 {
        text += &format!(
            "[[service]]\nlabel = \"S{i}\"\nid = {i}\n[service.audio]\ncodec = \"aac\"\ninput = {{ tone_hz = 440.0 }}\n"
        );
    }
    for _ in 0..2 {
        text += "[[service.app]]\ntype = \"epg\"\n[[service.app.programme]]\ntitle = \"N\"\nstart = \"2026-09-29T18:00:00Z\"\nduration_min = 5\n";
    }
    let p = problems(&text);
    assert!(has(&p, "5 streams needed"), "{p:?}");
    // Shared stream with different packet lengths and a duplicate packet id.
    let text = base()
        + r#"
    [[service.app]]
    type = "epg"
    stream = "s"
    packet_id = 1
    [[service.app.programme]]
    title = "N"
    start = "2026-09-29T18:00:00Z"
    duration_min = 5
    [[service.app]]
    type = "epg"
    stream = "s"
    packet_id = 1
    packet_length = 50
    [[service.app.programme]]
    title = "N"
    start = "2026-09-29T18:00:00Z"
    duration_min = 5
    "#;
    let p = problems(&text);
    assert!(has(&p, "45-byte packets, this application asks for 50"), "{p:?}");
    assert!(has(&p, "packet id 1"), "{p:?}");
}

#[test]
fn data_content_is_checked() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("pages.toml"), "[[page]]\nid = 0\ntitle = \"Root\"\nmenu = [{ link = 7, text = \"x\" }]\n")
        .unwrap();
    std::fs::create_dir(dir.path().join("empty")).unwrap();
    let text = base()
        + r#"
    [[service.app]]
    type = "journaline"
    path = "pages.toml"
    [[service.app]]
    type = "slideshow"
    path = "empty"
    [[service.app]]
    type = "website"
    path = "nowhere"
    "#;
    let mut cfg = parse(&text);
    cfg.base_dir = Some(dir.path().to_path_buf());
    let p = cfg.validate().unwrap_err().problems().to_vec();
    assert!(has(&p, "links to page 7"), "{p:?}");
    assert!(has(&p, "no JPEG or PNG images"), "{p:?}");
    assert!(has(&p, "does not exist"), "{p:?}");
}

#[test]
fn parse_errors_name_the_problem() {
    let e = StationConfig::from_toml_str("[[service]]\nlabel = \"x\"\nid = 1\n[service.audio]\ncodec = \"mp3\"\ninput = {}\n")
        .unwrap_err();
    assert!(matches!(e, StationError::Parse { .. }));
    assert!(e.to_string().contains("unknown codec \"mp3\""), "{e}");
    let e = StationConfig::from_toml_str("[[service]]\nlabel = \"x\"\nid = 1\nlanguage = \"Klingon\"\n").unwrap_err();
    assert!(e.to_string().contains("English"), "{e}");
    let cfg = parse(&base().replace("codec = \"he-aac\"", "codec = \"he-aac\"\npart = \"A\""));
    assert_eq!(cfg.services[0].audio.as_ref().unwrap().part, Part::A);
}

/// A modulator (`[mdi]`): the input is checked, the channel and services are not used;
/// a TOML round trip keeps the section.
#[test]
fn modulator_section() {
    let text = format!("{}\n[mdi]\ninput = \"239.1.2.3:8000\"\n", base());
    let cfg = parse(&text);
    assert_eq!(cfg.mdi.as_ref().map(|m| (m.input.as_str(), m.buffer_frames)), Some(("239.1.2.3:8000", 3)));
    let plan = cfg.validate().unwrap();
    assert_eq!(plan.mdi.as_deref(), Some("UDP multicast 239.1.2.3:8000"));
    assert!(plan.describe(&cfg).contains("the file's services are not used"), "{}", plan.describe(&cfg));
    assert!(plan.services.is_empty() && plan.streams.is_empty());
    assert!(!cfg.inputs_finite(), "UDP has no end");
    let back = parse(&cfg.to_toml_string().unwrap());
    assert_eq!(back.mdi, cfg.mdi);

    let bad = "[output]\nfile = \"out.wav\"\n[mdi]\ninput = \"missing.rsM\"\nbuffer_frames = 99\n";
    let mut cfg = parse(bad);
    cfg.base_dir = Some(Path::new(env!("CARGO_MANIFEST_DIR")).to_path_buf());
    let p = match cfg.validate() {
        Err(e) => e.problems().to_vec(),
        Ok(_) => panic!("expected problems"),
    };
    assert!(p.iter().any(|x| x.contains("missing.rsM") && x.contains("does not exist")), "{p:?}");
    assert!(p.iter().any(|x| x.contains("buffer_frames 99")), "{p:?}");
    assert!(problems("[mdi]\ninput = \"8000\"\n").iter().any(|x| x.contains("output: set")));
    assert!(problems("[output]\nfile = \"o.wav\"\n[mdi]\ninput = \"nonsense\"\n").iter().any(|x| x.starts_with("mdi: input")));
}

/// The plan warns when a channel simulator is combined with too little output headroom:
/// the fading adds gain on top of the signal's own peaks (at the default −15 dBFS, a mode E
/// VHF station clipped ~2000 samples in 30 s).
#[test]
fn simulator_headroom_warning() {
    let default_level = parse(&format!("{}\n[simulate]\nsnr_db = 20\n", base()));
    let text = default_level.validate().unwrap().describe(&default_level);
    assert!(text.contains("headroom"), "{text}");
    assert!(text.contains("level_dbfs"), "{text}");
    // 6 dB lower: the warning goes away.
    let low = base().replace("file = \"out.wav\"", "file = \"out.wav\"\nlevel_dbfs = -21");
    let low = parse(&format!("{low}\n[simulate]\nsnr_db = 20\n"));
    assert!(!low.validate().unwrap().describe(&low).contains("headroom"));
    // A peak limiter holds the peaks down: no warning even at the default level.
    let limited = base().replace("file = \"out.wav\"", "file = \"out.wav\"\npapr_db = 6");
    let limited = parse(&format!("{limited}\n[simulate]\nsnr_db = 20\n"));
    assert!(!limited.validate().unwrap().describe(&limited).contains("headroom"));
    // Without a simulator the default level is not warned about.
    assert!(!parse(&base()).validate().unwrap().describe(&parse(&base())).contains("headroom"));
}

/// `[output] papr_db` / `papr_law`: the PAPR limiter. Optional, off by default, the law
/// defaults to a hard clip, range-checked and round-tripped through TOML.
#[test]
fn papr_limiter_setting() {
    assert_eq!(parse(&base()).output.papr_db, None, "off unless asked for");
    assert_eq!(parse(&base()).output.papr_law, PaprLaw::Clip, "clip is the default law");
    let cfg = parse(&base().replace("file = \"out.wav\"", "file = \"out.wav\"\npapr_db = 6.0"));
    assert_eq!(cfg.output.papr_db, Some(6.0));
    let plan = cfg.validate().unwrap();
    assert_eq!(plan.output.peak_limit, Some(decdrm_core::tx::output::PeakLimit::clip(6.0)));
    let back = parse(&cfg.to_toml_string().unwrap());
    assert_eq!(back.output.papr_db, Some(6.0));

    let tanh = parse(&base().replace("file = \"out.wav\"", "file = \"out.wav\"\npapr_db = 6.0\npapr_law = \"tanh\""));
    assert_eq!(tanh.output.papr_law, PaprLaw::Tanh);
    assert_eq!(tanh.validate().unwrap().output.peak_limit, Some(decdrm_core::tx::output::PeakLimit::tanh(6.0)));

    for db in ["1.0", "21.0"] {
        let text = base().replace("file = \"out.wav\"", &format!("file = \"out.wav\"\npapr_db = {db}"));
        assert!(has(&problems(&text), "papr_db"), "{db} must be refused");
    }
    let bad_law = base().replace("file = \"out.wav\"", "file = \"out.wav\"\npapr_law = \"softish\"");
    assert!(StationConfig::from_toml_str(&bad_law).unwrap_err().to_string().contains("unknown PAPR limiter law"));
}

/// The VHF presets (`[simulate] vhf = ...`): COST 207 taps for DRM+, with the speed and
/// band validated and the annex B `channel` number left unused.
#[test]
fn vhf_simulation_presets() {
    let cfg = parse(&format!(
        "{}\n[simulate]\nvhf = \"tu6\"\nspeed_kmh = 100\ncarrier_mhz = 200\nsnr_db = 20\n",
        base()
    ));
    let sim = cfg.simulate.clone().unwrap();
    assert_eq!(sim.vhf, Some(decdrm_station::VhfProfile::Tu6));
    let c = sim.channel_config().unwrap();
    assert_eq!(c.model.paths.len(), 6, "TU6 has six taps");
    assert!(c.model.paths.iter().all(|p| p.doppler_spread_hz > 0.0), "100 km/h fades");
    assert_eq!(c.snr_db, Some(20.0));
    let text = sim.describe();
    assert!(text.contains("VHF tu6") && text.contains("100 km/h"), "{text}");

    // Parked: the multipath stays, the fading goes.
    let parked = parse(&format!("{}\n[simulate]\nvhf = \"ht\"\n", base()));
    let c = parked.simulate.unwrap().channel_config().unwrap();
    assert_eq!(c.model.paths.len(), 8, "HT has eight taps");
    assert!(c.model.paths.iter().all(|p| p.doppler_spread_hz == 0.0));

    // A VHF preset ignores `channel`, so a stale number is not an error; speed and band are
    // checked.
    let stale = parse(&format!(
        "{}\n[simulate]\nchannel = 9\nvhf = \"ra\"\nspeed_kmh = 400\ncarrier_mhz = 10\n",
        base()
    ));
    let p = match stale.validate() {
        Err(e) => e.problems().to_vec(),
        Ok(_) => panic!("expected problems"),
    };
    assert!(p.iter().any(|x| x.contains("speed_kmh 400")), "{p:?}");
    assert!(p.iter().any(|x| x.contains("carrier_mhz 10")), "{p:?}");
    assert!(!p.iter().any(|x| x.contains("channel 9")), "a VHF preset does not use channel: {p:?}");
}

/// A valid DRM30-over-FM configuration, with extra `[channel]` and `[output]` keys.
fn dof(channel: &str, output: &str) -> String {
    base()
        .replace(
            "[output]",
            &format!(
                "[channel]\nmode = \"A\"\noccupancy = 5\nworking_sample_rate = \"192kHz\"\ndrm30_over_fm = true\n{channel}\n[output]"
            ),
        )
        .replace("file = \"out.wav\"", &format!("file = \"out.wav\"\n{output}"))
}

/// The fixed shape of DRM30 over FM: mode A / 20 kHz / 192 kHz, a real output with its
/// DRM carrier at 33 kHz, and mode A's 400 ms frames.
#[test]
fn drm30_over_fm_plans_a_real_output_at_33_khz() {
    for output in ["", "if_hz = 33000.0\n"] {
        let cfg = parse(&dof("", output));
        let plan = cfg.validate().unwrap_or_else(|e| panic!("{e}"));
        assert!(plan.drm30_over_fm);
        assert_eq!(plan.layout.mode, RobustnessMode::A);
        assert_eq!(plan.layout.occupancy, SpectrumOccupancy::SO_5);
        assert_eq!(plan.output.working_rate, WorkingRate::R192);
        assert!(
            matches!(plan.output.format, OutputFormat::Real { if_hz } if (if_hz - 33_000.0).abs() < 0.5),
            "{:?}",
            plan.output.format
        );
        assert_eq!(plan.frame_seconds(), 0.4);
    }
}

/// Every value that DRM30 over FM locks is refused when it differs, with a message that
/// names the fixed value.
#[test]
fn drm30_over_fm_refuses_anything_but_its_fixed_shape() {
    let p = problems(&dof("", "").replace("mode = \"A\"", "mode = \"B\""));
    assert!(has(&p, "DRM30 over FM carries a DRM30 mode A signal"), "{p:?}");

    let p = problems(&dof("", "").replace("occupancy = 5", "occupancy = 3"));
    assert!(has(&p, "uses the 20 kHz spectrum occupancy"), "{p:?}");

    let p = problems(&dof("", "").replace("working_sample_rate = \"192kHz\"", "working_sample_rate = \"120kHz\""));
    assert!(has(&p, "needs the 192 kHz working sample rate"), "{p:?}");

    let p = problems(&dof("", "format = \"iq\"\n"));
    assert!(has(&p, "needs a real output"), "{p:?}");

    let p = problems(&dof("", "if_hz = 40000.0\n"));
    assert!(has(&p, "puts the DRM carrier at a fixed 33 kHz"), "{p:?}");

    let p = problems(&dof("", "preemphasis_us = 25.0\n"));
    assert!(has(&p, "is not an FM pre-emphasis"), "{p:?}");

    let p = problems(&dof("", "fm_gain_db = 30.0\n"));
    assert!(has(&p, "is outside -60..20 dB"), "{p:?}");

    // Without the flag the same document is an ordinary mode A station.
    let plain = dof("", "").replace("drm30_over_fm = true\n", "");
    let plan = parse(&plain).validate().unwrap_or_else(|e| panic!("{e}"));
    assert!(!plan.drm30_over_fm);
}
