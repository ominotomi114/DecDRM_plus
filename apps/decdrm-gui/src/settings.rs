//! Persistent GUI settings: the last source, input format, audio and view choices,
//! stored as TOML in the per-user configuration directory:
//! `%APPDATA%\decdrm\gui.toml` on Windows, `$XDG_CONFIG_HOME/decdrm/gui.toml` (or
//! `~/.config/decdrm/gui.toml`) elsewhere.
//!
//! Rust notes: `#[derive(Serialize, Deserialize)]` makes serde generate the TOML
//! (de)serialisation code at compile time. `#[serde(default)]` on the struct fills
//! every field missing from the file with its `Default` value, so settings files
//! written by older versions still load after new fields are added (and unknown fields
//! from newer versions are ignored).

use decdrm_core::params::{ChannelLayout, RobustnessMode, SpectrumOccupancy, WorkingRate};
use decdrm_engine::{EngineConfig, InputFormat, InputSpec, RealChannel, ReceiverConfig};
use serde::{Deserialize, Serialize};
use std::ffi::OsString;
use std::path::{Path, PathBuf};

/// Where the signal comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SourceKind {
    /// A WAV/FLAC recording.
    #[default]
    File,
    /// A sound-card input (e.g. a virtual audio cable fed by a web SDR).
    Device,
    /// A KiwiSDR on the internet, tuned by DecDRM (its I/Q).
    Kiwi,
    /// MDI or RSCI over UDP (or a recording): a multiplex decoded elsewhere.
    Mdi,
}

/// The MDI/RSCI source (an `[mdi]` table in the file).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct MdiSourceSettings {
    /// Where it comes from: a UDP port, `group:port`, `interface:group:port` or
    /// `source:interface:group:port` (Dream's syntax), or a recording.
    pub origin: String,
    /// Send RCI commands (tune, select a service) to the RSCI receiver here
    /// (`port`, `host:port`); empty: none.
    pub rci: String,
    /// Frequency to tune the RSCI receiver to by RCI, kHz (0: not set).
    pub freq_khz: f64,
}

impl MdiSourceSettings {
    /// The engine input, or what is wrong.
    pub fn input(&self, realtime: bool) -> Result<decdrm_engine::InputSpec, String> {
        use decdrm_engine::decdrm_mdi::source::MdiOrigin;
        if self.origin.trim().is_empty() {
            return Err("enter the UDP port the MDI/RSCI comes to (or group:port), or a recording".into());
        }
        let origin = MdiOrigin::parse(&self.origin).map_err(|e| format!("MDI/RSCI: {e}"))?;
        let rci = match self.rci.trim() {
            "" => None,
            r => Some(r.parse().map_err(|e| format!("RCI address: {e}"))?),
        };
        Ok(decdrm_engine::InputSpec::Mdi(decdrm_engine::MdiSpec { origin, realtime, rci }))
    }
}

/// The KiwiSDR source.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct KiwiSettings {
    /// Address as typed: host, host:port or a URL copied from the browser.
    pub address: String,
    /// Diversity reception: a second KiwiSDR on the same frequency, combined with the
    /// first (empty: one KiwiSDR).
    pub address2: String,
    /// Frequency to tune, kHz (0: not set yet).
    pub freq_khz: f64,
    /// Addresses used before, newest first.
    pub recent: Vec<String>,
    /// Name shown in the KiwiSDR's user list.
    pub name: String,
    /// Password of a KiwiSDR whose channels need one; kept for this run only.
    #[serde(skip)]
    pub password: String,
}

impl Default for KiwiSettings {
    fn default() -> Self {
        Self {
            address: String::new(),
            address2: String::new(),
            freq_khz: 0.0,
            recent: Vec::new(),
            name: "DecDRM".into(),
            password: String::new(),
        }
    }
}

impl KiwiSettings {
    /// How many addresses [`Self::recent`] keeps.
    pub const MAX_RECENT: usize = 8;

    /// Put the current addresses at the top of [`Self::recent`].
    pub fn remember(&mut self) {
        for a in [self.address2.trim().to_string(), self.address.trim().to_string()] {
            if a.is_empty() {
                continue;
            }
            self.recent.retain(|r| !r.eq_ignore_ascii_case(&a));
            self.recent.insert(0, a);
        }
        self.recent.truncate(Self::MAX_RECENT);
    }

    /// Diversity reception from two KiwiSDRs.
    pub fn diversity(&self) -> bool {
        !self.address2.trim().is_empty()
    }

    /// The input: one KiwiSDR, or two for diversity reception; or what is missing.
    pub fn input(&self) -> Result<decdrm_engine::InputSpec, String> {
        use decdrm_engine::InputSpec;
        let first = InputSpec::Kiwi(self.config()?);
        if !self.diversity() {
            return Ok(first);
        }
        let second = self.config_for(&self.address2).map_err(|e| format!("second {e}"))?;
        Ok(InputSpec::Diversity(Box::new([first, InputSpec::Kiwi(second)])))
    }

    /// The connection to make, or what is missing.
    pub fn config(&self) -> Result<decdrm_engine::decdrm_kiwi::KiwiConfig, String> {
        self.config_for(&self.address)
    }

    /// The connection to the KiwiSDR at `address`, or what is missing.
    fn config_for(&self, address: &str) -> Result<decdrm_engine::decdrm_kiwi::KiwiConfig, String> {
        use decdrm_engine::decdrm_kiwi::{AddressError, KiwiAddress, KiwiConfig};
        let address = KiwiAddress::parse(address).map_err(|e| match e {
            AddressError::Empty => "enter a KiwiSDR address (host, host:port or its URL), or use \"Find…\"".to_string(),
            e => format!("KiwiSDR address: {e}"),
        })?;
        if !self.freq_khz.is_finite() || self.freq_khz <= 0.0 {
            return Err("enter the frequency to tune the KiwiSDR to (kHz)".into());
        }
        let mut cfg = KiwiConfig::new(address, self.freq_khz);
        cfg.password = self.password.clone();
        let name = self.name.trim();
        cfg.ident = if name.is_empty() { "DecDRM".into() } else { name.to_string() };
        Ok(cfg)
    }
}

/// How the input samples represent the signal (maps to [`InputFormat`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SignalFormat {
    /// Real IF / audio signal on one channel (or a mix of two).
    #[default]
    Real,
    /// I/Q, I on the left channel.
    Iq,
    /// I/Q, I on the right channel (mirrors the spectrum).
    IqSwapped,
}

impl SignalFormat {
    pub const ALL: [SignalFormat; 3] = [Self::Real, Self::Iq, Self::IqSwapped];

    pub fn label(self) -> &'static str {
        match self {
            Self::Real => "Real (IF)",
            Self::Iq => "I/Q",
            Self::IqSwapped => "I/Q swapped",
        }
    }

    pub fn is_iq(self) -> bool {
        !matches!(self, Self::Real)
    }
}

/// Which channel of a real input carries the signal (maps to [`RealChannel`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ChannelChoice {
    Left,
    Right,
    /// (L + R) / 2 — also right for mono sources.
    #[default]
    Mix,
    /// (L − R) / 2.
    Diff,
}

impl ChannelChoice {
    pub const ALL: [ChannelChoice; 4] = [Self::Left, Self::Right, Self::Mix, Self::Diff];

    pub fn label(self) -> &'static str {
        match self {
            Self::Left => "Left",
            Self::Right => "Right",
            Self::Mix => "L+R",
            Self::Diff => "L−R",
        }
    }

    pub fn real_channel(self) -> RealChannel {
        match self {
            Self::Left => RealChannel::Left,
            Self::Right => RealChannel::Right,
            Self::Mix => RealChannel::Mix,
            Self::Diff => RealChannel::Diff,
        }
    }
}

/// Colour theme.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ThemeChoice {
    /// Follow the operating system.
    #[default]
    System,
    Dark,
    Light,
}

impl ThemeChoice {
    pub const ALL: [ThemeChoice; 3] = [Self::System, Self::Dark, Self::Light];

    pub fn label(self) -> &'static str {
        match self {
            Self::System => "System theme",
            Self::Dark => "Dark",
            Self::Light => "Light",
        }
    }

    pub fn preference(self) -> eframe::egui::ThemePreference {
        use eframe::egui::ThemePreference;
        match self {
            Self::System => ThemePreference::System,
            Self::Dark => ThemePreference::Dark,
            Self::Light => ThemePreference::Light,
        }
    }
}

/// Tab of the plot area.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum PlotTab {
    #[default]
    Overview,
    Spectrum,
    Waterfall,
    Constellations,
    /// Spectrum of the decoded audio.
    Audio,
    Channel,
    /// The channel's gain per carrier over time.
    Fading,
    Impulse,
    /// The channel's scattering function: propagation paths by delay and Doppler.
    DelayDoppler,
    Snr,
    /// Diversity reception: how the two KiwiSDRs' signals are combined (shown while
    /// diversity reception runs).
    Diversity,
    /// Reception figures and error rates of the last minutes.
    History,
    /// Broadcast schedule: the DRM stations on the air (not a plot; see
    /// `panels::schedule`).
    Schedule,
}

impl PlotTab {
    pub const ALL: [PlotTab; 13] = [
        Self::Overview,
        Self::Spectrum,
        Self::Waterfall,
        Self::Constellations,
        Self::Audio,
        Self::Channel,
        Self::Fading,
        Self::Impulse,
        Self::DelayDoppler,
        Self::Snr,
        Self::Diversity,
        Self::History,
        Self::Schedule,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Overview => "Overview",
            Self::Spectrum => "Spectrum",
            Self::Waterfall => "Waterfall",
            Self::Constellations => "Constellations",
            Self::Audio => "Audio",
            Self::Channel => "Channel",
            Self::Fading => "Fading",
            Self::Impulse => "Impulse response",
            Self::DelayDoppler => "Delay–Doppler",
            Self::Snr => "SNR per carrier",
            Self::Diversity => "Diversity",
            Self::History => "History",
            Self::Schedule => "Schedule",
        }
    }
}

/// Tab of the data-service area.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum DataTab {
    #[default]
    Slideshow,
    Journaline,
    /// MOT Broadcast Website files.
    Website,
    Epg,
    Info,
}

impl DataTab {
    pub const ALL: [DataTab; 5] = [
        Self::Slideshow,
        Self::Journaline,
        Self::Website,
        Self::Epg,
        Self::Info,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Slideshow => "Slideshow",
            Self::Journaline => "Journaline",
            Self::Website => "Website",
            Self::Epg => "EPG",
            Self::Info => "Data info",
        }
    }
}

/// Top-level page.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Page {
    #[default]
    Receiver,
    Transmitter,
}

/// Which robustness mode the receiver decodes.
///
/// The automatic search covers the DRM30 modes A–D and reads their spectrum occupancy from
/// the FAC. At 120/192 kHz it finds DRM+ (mode E) too: the plateau of its spectrum, then the
/// mode, then its carrier from the guard interval. Pinning mode E is a shortcut — it skips
/// that search, at the price of having to know where the carrier is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ReceiverMode {
    /// Search for a signal (modes A–D any occupancy, and mode E at 120/192 kHz).
    #[default]
    Auto,
    /// Pin mode E (DRM+); its occupancy is always 0.
    ModeE,
    /// DRM30 over FM: the mode A DRM30 signal that shares a 192 kHz FM multiplex
    /// output with a 15 kHz mono programme. Its layout is mode A at 20 kHz and its DC
    /// carrier sits at a fixed 33 kHz (see `decdrm_station::fm`).
    #[serde(rename = "drm30-over-fm")]
    Drm30OverFm,
}

impl ReceiverMode {
    pub const ALL: [ReceiverMode; 3] = [Self::Auto, Self::ModeE, Self::Drm30OverFm];

    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "Auto",
            Self::ModeE => "Mode E (DRM+)",
            Self::Drm30OverFm => "DRM30 over FM",
        }
    }

    /// The mode to pin, or `None` to search. Mode E's only occupancy is 0 (§8.1).
    pub fn pinned(self) -> Option<(RobustnessMode, SpectrumOccupancy)> {
        match self {
            Self::Auto => None,
            Self::ModeE => Some((RobustnessMode::E, SpectrumOccupancy::SO_0)),
            Self::Drm30OverFm => Some((RobustnessMode::A, SpectrumOccupancy::SO_5)),
        }
    }

    /// The DC carrier the mode is defined at, for the modes that have a fixed one.
    /// DRM30 over FM puts its mode A signal at 33 kHz in a 192 kHz FM multiplex.
    pub fn fixed_dc_hz(self) -> Option<f64> {
        match self {
            Self::Drm30OverFm => Some(decdrm_station::fm::DRM30_OVER_FM_IF_HZ),
            _ => None,
        }
    }
}

/// Where the transmitter's signal goes, overriding the station file's `[output]`
/// without editing it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum TxOutput {
    /// As the station file says.
    #[default]
    Config,
    /// Only to [`Settings::tx_output_file`].
    File,
    /// Only to the sound card [`Settings::tx_output_device`].
    Device,
}

impl TxOutput {
    pub const ALL: [TxOutput; 3] = [Self::Config, Self::File, Self::Device];

    pub fn label(self) -> &'static str {
        match self {
            Self::Config => "As configured",
            Self::File => "File",
            Self::Device => "Sound card",
        }
    }
}

/// Everything the GUI remembers between runs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub source: SourceKind,
    /// Last recording.
    pub file: Option<PathBuf>,
    /// Sound-card input by name (`None` = system default).
    pub input_device: Option<String>,
    pub format: SignalFormat,
    pub real_channel: ChannelChoice,
    /// Working sample rate of the receiver, Hz. Modes A–D are demodulated at 48 kHz;
    /// robustness mode E (DRM+) needs 96/120/192 kHz, because its 213 carriers reach
    /// ±47.11 kHz. The input is resampled to it (see [`Self::engine_config`]).
    pub working_rate_hz: u32,
    /// Mirror the spectrum.
    pub flip: bool,
    /// Also accept spectrally inverted signals during acquisition.
    pub auto_flip: bool,
    /// Decode this robustness mode instead of searching for one (see
    /// [`ReceiverConfig::pinned`]). Not needed for mode E (DRM+): at 120/192 kHz the search
    /// finds it, identifies it and tracks its carrier from the guard interval. Pinning skips
    /// that, which is a shortcut on a weak signal. Modes A–D are found (and their occupancy
    /// read from the FAC) anyway, so there is nothing to pin for them.
    pub receiver_mode: ReceiverMode,
    /// Pace recordings to real time (otherwise decode as fast as possible).
    pub realtime: bool,
    /// DC carrier frequency of the input, Hz, for a pinned receiver (see
    /// [`ReceiverConfig::dc_hz`]). A pinned receiver does not search for the carrier, so a
    /// DRM+ recording whose carrier is off centre needs it; the guard interval then corrects
    /// a few tens of Hz of residual.
    pub dc_hz: f64,
    pub play_audio: bool,
    /// Sound-card output by name (`None` = system default).
    pub output_device: Option<String>,
    /// Playback volume, percent (0–100; see [`volume_gain`]).
    pub volume: f32,
    /// Folder of the last audio recording (the *Record…* dialog opens there).
    pub record_dir: Option<PathBuf>,
    /// Stations whose SBR band is smoothed (the Audio panel's *Smooth SBR*), by DRM
    /// service ID.
    pub smooth_sbr_services: Vec<u32>,
    /// Mask audio dropouts (the Audio panel's *Conceal dropouts*): the last clean audio is
    /// repeated at a falling level while the audio is lost. On by default.
    pub conceal_dropouts: bool,
    /// Save received data objects (slides, website files, programme guides) below this
    /// directory (the engine's `data_dir`); `None` saves nothing but the website files
    /// the browser needs (see `website`).
    pub data_dir: Option<PathBuf>,
    pub theme: ThemeChoice,
    pub plot_tab: PlotTab,
    pub data_tab: DataTab,
    pub show_log: bool,
    /// The waterfall's frequency axis fits the DRM signal (once one is found).
    pub waterfall_fit: bool,
    pub page: Page,
    /// Last station configuration file of the Transmitter tab (`None`: the example).
    pub station_config: Option<PathBuf>,
    pub tx_output: TxOutput,
    /// Output file for [`TxOutput::File`].
    pub tx_output_file: Option<PathBuf>,
    /// Sound card for [`TxOutput::Device`] (`None` = system default).
    pub tx_output_device: Option<String>,
    /// Stop transmitting after [`Settings::tx_duration_s`] seconds of signal.
    pub tx_duration_enabled: bool,
    pub tx_duration_s: f64,
    /// The Schedule tab's options (a `[schedule]` table in the file).
    pub schedule: crate::schedule::ScheduleSettings,
    /// The KiwiSDR source (a `[kiwi]` table in the file).
    pub kiwi: KiwiSettings,
    /// The MDI/RSCI source.
    pub mdi: MdiSourceSettings,
    /// Remote control: listen for RCI commands here (a UDP port, or `address:port`);
    /// empty: off.
    pub rci_listen: String,
}

pub use decdrm_engine::volume_gain;

impl Default for Settings {
    fn default() -> Self {
        Self {
            source: SourceKind::File,
            file: None,
            input_device: None,
            format: SignalFormat::Real,
            real_channel: ChannelChoice::Mix,
            working_rate_hz: WorkingRate::R48.hz(),
            flip: false,
            auto_flip: true,
            receiver_mode: ReceiverMode::Auto,
            realtime: true,
            dc_hz: 0.0,
            play_audio: true,
            output_device: None,
            volume: 100.0,
            record_dir: None,
            smooth_sbr_services: Vec::new(),
            conceal_dropouts: true,
            data_dir: None,
            theme: ThemeChoice::System,
            plot_tab: PlotTab::Overview,
            data_tab: DataTab::Slideshow,
            show_log: true,
            waterfall_fit: true,
            page: Page::Receiver,
            station_config: None,
            tx_output: TxOutput::Config,
            tx_output_file: None,
            tx_output_device: None,
            tx_duration_enabled: true,
            tx_duration_s: 60.0,
            schedule: crate::schedule::ScheduleSettings::default(),
            kiwi: KiwiSettings::default(),
            mdi: MdiSourceSettings::default(),
            rci_listen: String::new(),
        }
    }
}

impl Settings {
    /// The receiver's working rate: the rate it demodulates at, which the input is
    /// resampled to. A file's own rate does not matter; this is what the OFDM chain runs
    /// at, and robustness mode E (DRM+) needs more than 48 kHz.
    pub fn working_rate(&self) -> WorkingRate {
        // DRM30 over FM is defined in a 192 kHz FM multiplex; whatever rate the picker
        // last said, that mode always runs at 192 kHz.
        if self.receiver_mode == ReceiverMode::Drm30OverFm {
            return WorkingRate::R192;
        }
        WorkingRate::new(self.working_rate_hz).unwrap_or(WorkingRate::R48)
    }

    /// The receiver's input format.
    pub fn input_format(&self) -> InputFormat {
        match self.format {
            SignalFormat::Real => InputFormat::Real(self.real_channel.real_channel()),
            SignalFormat::Iq => InputFormat::Iq { swap: false },
            SignalFormat::IqSwapped => InputFormat::Iq { swap: true },
        }
    }

    /// Whether the receiver gets a real (positive-band only) input. A KiwiSDR brings
    /// I/Q and the MDI source carries no signal, whatever the format picker says.
    pub fn receiver_real_input(&self) -> bool {
        matches!(self.source, SourceKind::File | SourceKind::Device)
            && matches!(self.format, SignalFormat::Real)
    }

    /// The channel layout of the pinned mode (mode and occupancy), if a mode is pinned.
    pub fn pinned_layout(&self) -> Option<ChannelLayout> {
        let (mode, occupancy) = self.receiver_mode.pinned()?;
        ChannelLayout::new(mode, occupancy)
    }

    /// Where the DC carrier may sit for the pinned mode, the working rate and the input
    /// format (Hz): the signal has to fall inside the band the rate gives us. `None`
    /// while searching (the receiver finds the carrier itself) or when the signal does
    /// not fit at all.
    pub fn dc_range_hz(&self) -> Option<(f64, f64)> {
        self.pinned_layout()?.dc_range_hz(self.working_rate(), self.receiver_real_input())
    }

    /// The DC carrier the pinned receiver actually gets: a value left over from before
    /// a rate or format change is brought into the range that mode accepts, instead of
    /// mixing the signal out of the band.
    pub fn effective_dc_hz(&self) -> f64 {
        if let Some(hz) = self.receiver_mode.fixed_dc_hz() {
            return hz;
        }
        match self.dc_range_hz() {
            Some((min, max)) => self.dc_hz.clamp(min, max),
            None => self.dc_hz,
        }
    }

    /// Engine configuration for the selected source, or why none can be built.
    pub fn engine_config(&self) -> Result<EngineConfig, String> {
        let input = match self.source {
            SourceKind::File => {
                let path = self
                    .file
                    .clone()
                    .ok_or("no recording selected — use \"Open…\" first")?;
                // A recording of MDI/RSCI packets rather than of a signal.
                if decdrm_engine::decdrm_mdi::file::has_recording_extension(&path) {
                    let origin = decdrm_engine::decdrm_mdi::source::MdiOrigin::File { path, port: None };
                    InputSpec::Mdi(decdrm_engine::MdiSpec { origin, realtime: self.realtime, rci: None })
                } else {
                    InputSpec::File {
                        path,
                        realtime: self.realtime,
                    }
                }
            }
            SourceKind::Device => InputSpec::Device {
                name: self.input_device.clone(),
                // I/Q needs both channels; a real signal uses the device default.
                channels: self.format.is_iq().then_some(2),
            },
            // Always I/Q: the engine sets the receiver's format itself.
            SourceKind::Kiwi => self.kiwi.input()?,
            SourceKind::Mdi => self.mdi.input(self.realtime)?,
        };
        let rci_listen = match self.rci_listen.trim() {
            "" => None,
            r => Some(r.parse().map_err(|e| format!("remote control (RCI) address: {e}"))?),
        };
        // A pinned mode needs its whole signal inside the band the working rate gives
        // us. Without room for it the receiver could only see part of the carriers and
        // silently never acquire; say so instead.
        if self.source != SourceKind::Mdi
            && self.pinned_layout().is_some()
            && self.dc_range_hz().is_none()
        {
            let layout = self.pinned_layout().expect("checked just above");
            let (lo, hi) = layout.span_hz();
            let band = if self.receiver_real_input() { "real" } else { "I/Q" };
            return Err(format!(
                "the pinned mode spans {:.1} kHz, which does not fit a {band} input at {} kHz — \
                 raise the working rate or switch the input format",
                (hi - lo) / 1000.0,
                self.working_rate().hz() as f64 / 1000.0
            ));
        }
        // `..EngineConfig::default()` ("struct update syntax") takes every field not
        // named here from the engine's defaults, so this keeps compiling when the
        // engine gains new options.
        Ok(EngineConfig {
            input,
            receiver: ReceiverConfig {
                input: self.input_format(),
                flip: self.flip,
                auto_flip: self.auto_flip,
                // The rate the OFDM chain demodulates at. Modes A–D are fine at 48 kHz;
                // mode E needs 120 kHz or more (see `WorkingRate`).
                working_rate: self.working_rate(),
                // A pinned mode needs its occupancy too. Mode E exists at occupancy 0 only
                // (§8.1; its 213 carriers at 4.444 kHz spacing), which is why the picker
                // offers no other mode to pin: A–D are expressed by the FAC and found by
                // the search, so there is nothing to gain by pinning them.
                pinned: self.receiver_mode.pinned(),
                dc_hz: self.effective_dc_hz(),
                ..ReceiverConfig::default()
            },
            play_audio: self.play_audio,
            output_device: self.output_device.clone(),
            volume: volume_gain(self.volume),
            data_dir: self.data_dir.clone(),
            publish_interval: crate::receiver::PUBLISH_INTERVAL,
            rci_listen,
            ..EngineConfig::default()
        })
    }

    /// One-line description of the selected source for the log.
    pub fn source_label(&self) -> String {
        let fmt = match self.format {
            SignalFormat::Real => format!("real, {}", self.real_channel.label()),
            f => f.label().to_string(),
        };
        match self.source {
            SourceKind::File => {
                let name = self
                    .file
                    .as_deref()
                    .and_then(Path::file_name)
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "(no file)".into());
                format!(
                    "{name} ({fmt}{})",
                    if self.realtime { ", real time" } else { "" }
                )
            }
            SourceKind::Device => {
                format!(
                    "{} ({fmt})",
                    self.input_device.as_deref().unwrap_or("default input")
                )
            }
            SourceKind::Kiwi if self.kiwi.diversity() => format!(
                "KiwiSDR {} + {} at {:.1} kHz (I/Q, diversity)",
                self.kiwi.address.trim(),
                self.kiwi.address2.trim(),
                self.kiwi.freq_khz
            ),
            SourceKind::Kiwi => format!("KiwiSDR {} at {:.1} kHz (I/Q)", self.kiwi.address.trim(), self.kiwi.freq_khz),
            SourceKind::Mdi => {
                let rci = if self.mdi.rci.trim().is_empty() { String::new() } else { format!(", RCI to {}", self.mdi.rci.trim()) };
                format!("MDI/RSCI {}{rci}", self.mdi.origin.trim())
            }
        }
    }

    /// Select a newly opened recording and guess its signal format from the name
    /// (DecDRM/Dream recordings of I/Q signals carry an `IQ` token, e.g.
    /// `Test_Mode_B_10kHz_IQ_Pos_26dB_SNR.flac`). Returns the guessed format.
    ///
    /// The working sample rate follows the file's own rate, rounded to one DecDRM
    /// demodulates, whenever the header can be read — which is what makes a 192 kHz DRM+
    /// recording decode without touching the rate picker (at the 48 kHz default its 100 kHz
    /// signal would be resampled away). An MDI recording has no rate of its own and leaves
    /// the picker alone.
    pub fn open_file(&mut self, path: PathBuf) -> SignalFormat {
        if let Some(rate) = decdrm_io::probe_sample_rate(&path) {
            self.working_rate_hz = WorkingRate::closest(rate).hz();
        }
        let iq = path
            .file_stem()
            .is_some_and(|s| name_has_iq_token(&s.to_string_lossy()));
        self.format = match (iq, self.format) {
            (true, SignalFormat::Real) => SignalFormat::Iq,
            (true, f) => f,
            (false, _) => SignalFormat::Real,
        };
        self.file = Some(path);
        self.source = SourceKind::File;
        self.format
    }
}

/// `true` if `name` contains `IQ` as a separate token (split at anything that is not a
/// letter or digit), case-insensitively.
pub fn name_has_iq_token(name: &str) -> bool {
    name.split(|c: char| !c.is_ascii_alphanumeric())
        .any(|t| t.eq_ignore_ascii_case("iq"))
}

/// Default settings-file location (see the module docs).
pub fn default_config_path() -> Option<PathBuf> {
    config_path_for(cfg!(windows), |key| std::env::var_os(key))
}

/// Settings-file location for a platform, with the environment passed in as a lookup
/// function so tests do not depend on the real environment. (`impl Fn(&str) -> …` is a
/// generic parameter: any closure taking a `&str` works.)
fn config_path_for(windows: bool, env: impl Fn(&str) -> Option<OsString>) -> Option<PathBuf> {
    let non_empty = |key: &str| env(key).filter(|v| !v.is_empty()).map(PathBuf::from);
    let base = if windows {
        non_empty("APPDATA")?
    } else {
        non_empty("XDG_CONFIG_HOME").or_else(|| non_empty("HOME").map(|h| h.join(".config")))?
    };
    Some(base.join("decdrm").join("gui.toml"))
}

/// Parse a settings file's text.
pub fn parse(text: &str) -> Result<Settings, String> {
    toml::from_str(text).map_err(|e| e.to_string())
}

/// Serialise settings to TOML text.
pub fn to_toml(settings: &Settings) -> Result<String, String> {
    toml::to_string_pretty(settings).map_err(|e| e.to_string())
}

/// Loads and saves [`Settings`], writing only when they changed.
pub struct SettingsStore {
    path: Option<PathBuf>,
    saved: Option<Settings>,
}

impl SettingsStore {
    /// Load from `path` (or the default location). A missing file gives the defaults;
    /// an unreadable one gives the defaults plus a warning for the log.
    pub fn load(path: Option<PathBuf>) -> (Self, Settings, Option<String>) {
        let path = path.or_else(default_config_path);
        let Some(p) = path.clone() else {
            return (
                Self { path, saved: None },
                Settings::default(),
                Some("no settings directory found".into()),
            );
        };
        match std::fs::read_to_string(&p) {
            Ok(text) => match parse(&text) {
                Ok(s) => (
                    Self {
                        path,
                        saved: Some(s.clone()),
                    },
                    s,
                    None,
                ),
                Err(e) => {
                    let warn = format!("ignoring unreadable settings file {}: {e}", p.display());
                    (Self { path, saved: None }, Settings::default(), Some(warn))
                }
            },
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                (Self { path, saved: None }, Settings::default(), None)
            }
            Err(e) => {
                let warn = format!("cannot read settings file {}: {e}", p.display());
                (Self { path, saved: None }, Settings::default(), Some(warn))
            }
        }
    }

    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// `true` if `settings` differ from what was last loaded or saved.
    pub fn is_dirty(&self, settings: &Settings) -> bool {
        self.saved.as_ref() != Some(settings)
    }

    /// Write `settings` if they changed. The file is written to a temporary name and
    /// then renamed over the old one, so a crash cannot leave a truncated file.
    pub fn save_if_changed(&mut self, settings: &Settings) -> Result<(), String> {
        if !self.is_dirty(settings) {
            return Ok(());
        }
        let Some(path) = self.path.clone() else {
            return Ok(());
        };
        // Remember the attempt even if it fails, so a read-only directory does not
        // cause a retry (and an error message) on every frame.
        self.saved = Some(settings.clone());
        let text = to_toml(settings)?;
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("creating {}: {e}", dir.display()))?;
        }
        let tmp = path.with_extension("toml.tmp");
        std::fs::write(&tmp, text).map_err(|e| format!("writing {}: {e}", tmp.display()))?;
        std::fs::rename(&tmp, &path).map_err(|e| format!("replacing {}: {e}", path.display()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toml_round_trip() {
        let s = Settings {
            source: SourceKind::Device,
            file: Some(PathBuf::from("samples/DW_ModeB_10kHz.flac")),
            input_device: Some("CABLE-A Output".into()),
            format: SignalFormat::IqSwapped,
            real_channel: ChannelChoice::Diff,
            working_rate_hz: 120_000,
            flip: true,
            auto_flip: false,
            receiver_mode: ReceiverMode::ModeE,
            realtime: false,
            dc_hz: 20_000.0,
            play_audio: false,
            output_device: Some("Speakers".into()),
            volume: 35.0,
            record_dir: Some(PathBuf::from("recordings")),
            smooth_sbr_services: vec![1, 0xD0D003],
            conceal_dropouts: false,
            data_dir: Some(PathBuf::from("received")),
            theme: ThemeChoice::Light,
            plot_tab: PlotTab::History,
            data_tab: DataTab::Website,
            show_log: false,
            waterfall_fit: false,
            page: Page::Transmitter,
            station_config: Some(PathBuf::from("stations/test.toml")),
            tx_output: TxOutput::Device,
            tx_output_file: Some(PathBuf::from("out.wav")),
            tx_output_device: Some("CABLE-A Input".into()),
            tx_duration_enabled: false,
            tx_duration_s: 12.5,
            schedule: crate::schedule::ScheduleSettings {
                source: "dream".into(),
                show_all: true,
                all_broadcasts: true,
                filter: "korean".into(),
                freq: "6140".into(),
            },
            kiwi: KiwiSettings {
                address: "kiwi.example:8074".into(),
                address2: "second.example".into(),
                freq_khz: 6140.0,
                recent: vec!["kiwi.example:8074".into(), "other.example".into()],
                name: "Listener".into(),
                // Not saved.
                password: String::new(),
            },
            mdi: MdiSourceSettings { origin: "239.1.2.3:8000".into(), rci: "192.168.1.9:8001".into(), freq_khz: 6030.0 },
            rci_listen: "8002".into(),
        };
        let text = to_toml(&s).unwrap();
        assert!(text.contains("format = \"iq-swapped\""), "{text}");
        assert!(text.contains("tx_output = \"device\""), "{text}");
        assert!(text.contains("plot_tab = \"history\""), "{text}");
        assert!(text.contains("volume = 35.0"), "{text}");
        assert!(text.contains("smooth_sbr_services = ["), "{text}");
        assert!(text.contains("conceal_dropouts = false"), "{text}");
        assert!(text.contains("[schedule]"), "{text}");
        assert_eq!(parse(&text).unwrap(), s);
        let partial = parse("[schedule]\nfreq = \"6140\"\n").unwrap();
        assert_eq!(
            partial.schedule.source, "eibi",
            "missing schedule options take their defaults"
        );
    }

    #[test]
    fn missing_and_unknown_fields_are_tolerated() {
        let s = parse("flip = true\nsome_future_option = 3\n").unwrap();
        assert!(s.flip);
        assert_eq!(s.format, SignalFormat::Real);
        assert!(s.auto_flip, "defaults fill missing fields");
        assert!(parse("flip = \"yes\"").is_err());
    }

    #[test]
    fn engine_config_mapping() {
        let mut s = Settings {
            file: Some("a.flac".into()),
            ..Settings::default()
        };
        let cfg = s.engine_config().unwrap();
        assert!(matches!(cfg.input, InputSpec::File { realtime: true, .. }));
        assert_eq!(cfg.receiver.input, InputFormat::Real(RealChannel::Mix));
        assert!(cfg.receiver.auto_flip && !cfg.receiver.flip);
        // Modes A–D run at 48 kHz; the setting reaches the receiver, so DRM+ can be received.
        assert_eq!(cfg.receiver.working_rate, WorkingRate::R48);
        s.working_rate_hz = WorkingRate::R120.hz();
        assert_eq!(s.engine_config().unwrap().receiver.working_rate, WorkingRate::R120);
        s.working_rate_hz = 123_456; // not a rate DecDRM supports
        assert_eq!(s.working_rate(), WorkingRate::R48, "an unknown rate falls back to 48 kHz");
        s.working_rate_hz = WorkingRate::R48.hz();
        // The automatic search leaves the receiver to find the mode and its occupancy.
        assert_eq!(cfg.receiver.pinned, None);
        // Pinning DRM+ is how a mode E signal becomes reachable: the search cannot find it.
        // Its occupancy is always 0, so the GUI derives that rather than storing it.
        s.receiver_mode = ReceiverMode::ModeE;
        s.working_rate_hz = WorkingRate::R192.hz();
        assert_eq!(
            s.engine_config().unwrap().receiver.pinned,
            Some((RobustnessMode::E, SpectrumOccupancy::SO_0))
        );
        s.receiver_mode = ReceiverMode::Auto;
        assert_eq!(cfg.data_dir, None);
        s.data_dir = Some("received".into());
        assert_eq!(
            s.engine_config().unwrap().data_dir,
            Some(PathBuf::from("received"))
        );

        s.source = SourceKind::Device;
        s.format = SignalFormat::IqSwapped;
        s.flip = true;
        s.input_device = Some("CABLE-B Output".into());
        let cfg = s.engine_config().unwrap();
        match cfg.input {
            InputSpec::Device { name, channels } => {
                assert_eq!(name.as_deref(), Some("CABLE-B Output"));
                assert_eq!(channels, Some(2));
            }
            other => panic!("unexpected input {other:?}"),
        }
        assert_eq!(cfg.receiver.input, InputFormat::Iq { swap: true });
        assert!(cfg.receiver.flip);

        s.format = SignalFormat::Real;
        assert!(matches!(
            s.engine_config().unwrap().input,
            InputSpec::Device { channels: None, .. }
        ));

        let no_file = Settings::default();
        assert!(no_file.engine_config().is_err());
    }

    #[test]
    fn the_dc_range_comes_from_the_pinned_layout_rate_and_format() {
        let mut s = Settings::default();
        assert_eq!(s.dc_range_hz(), None, "a searching receiver has no DC range");
        s.receiver_mode = ReceiverMode::ModeE;
        s.working_rate_hz = WorkingRate::R192.hz();
        s.format = SignalFormat::Real;
        let (min, max) = s.dc_range_hz().unwrap();
        assert!(min > 47_000.0 && max < 49_000.0, "{min}..{max}");
        // A carrier outside the band is pulled back in, not passed on to the receiver.
        s.dc_hz = -20_000.0;
        assert_eq!(s.effective_dc_hz(), min);
        assert_eq!(s.engine_config().unwrap().receiver.dc_hz, min);
        // A value inside the range is left alone: the reference recordings carry +20 kHz,
        // which I/Q at 120 kHz still accepts.
        s.format = SignalFormat::Iq;
        s.working_rate_hz = WorkingRate::R120.hz();
        s.dc_hz = 20_000.0;
        assert_eq!(s.engine_config().unwrap().receiver.dc_hz, 20_000.0);
        // At 120 kHz a real input cannot hold mode E at all: refused with a reason instead
        // of starting a receiver that could only see part of the carriers.
        s.format = SignalFormat::Real;
        assert!(s.engine_config().unwrap_err().contains("does not fit"), "{:?}", s.engine_config());
        // A KiwiSDR brings I/Q whatever the format picker says.
        s.source = SourceKind::Kiwi;
        s.kiwi.address = "http://kiwi.example:8074/?f=6140iqz10".into();
        s.kiwi.freq_khz = 6140.0;
        assert!(!s.receiver_real_input());
        assert!(s.engine_config().is_ok());
        // Searching needs no DC range.
        s.receiver_mode = ReceiverMode::Auto;
        assert_eq!(s.dc_range_hz(), None);
    }

    #[test]
    fn drm30_over_fm_pins_mode_a_at_33_khz() {
        let mut s = Settings {
            file: Some("dof.wav".into()),
            working_rate_hz: WorkingRate::R48.hz(),
            ..Settings::default()
        };
        s.receiver_mode = ReceiverMode::Drm30OverFm;
        s.dc_hz = 12_345.0;
        // The mode has its own fixed rate and DC carrier: what was saved before does not
        // matter, and the picker entry brings both along.
        assert_eq!(s.working_rate(), WorkingRate::R192);
        let cfg = s.engine_config().unwrap();
        assert_eq!(cfg.receiver.pinned, Some((RobustnessMode::A, SpectrumOccupancy::SO_5)));
        assert_eq!(cfg.receiver.working_rate, WorkingRate::R192);
        assert_eq!(cfg.receiver.dc_hz, 33_000.0);
        assert_eq!(s.effective_dc_hz(), 33_000.0);
        assert_eq!(s.receiver_mode.fixed_dc_hz(), Some(33_000.0));
        assert_eq!(s.receiver_mode.label(), "DRM30 over FM");
        // A real input at 192 kHz can hold the 20 kHz mode A signal at 33 kHz.
        assert!(s.engine_config().is_ok());
        // The settings name is stable and readable back.
        let text = toml::to_string(&s).unwrap();
        assert!(text.contains("drm30-over-fm"), "{text}");
        assert_eq!(parse(&text).unwrap().receiver_mode, ReceiverMode::Drm30OverFm);
    }

    #[test]
    fn kiwi_source() {
        let mut s = Settings { source: SourceKind::Kiwi, ..Settings::default() };
        assert!(s.engine_config().unwrap_err().contains("KiwiSDR address"));
        s.kiwi.address = "http://kiwi.example:8074/?f=6140iqz10".into();
        assert!(s.engine_config().unwrap_err().contains("frequency"));
        s.kiwi.freq_khz = 6140.0;
        s.kiwi.password = "secret".into();
        s.kiwi.name = "  ".into();
        let cfg = s.engine_config().unwrap();
        let InputSpec::Kiwi(k) = cfg.input else { panic!("not a Kiwi input") };
        assert_eq!((k.address.host.as_str(), k.address.port, k.freq_khz), ("kiwi.example", 8074, 6140.0));
        assert_eq!((k.password.as_str(), k.ident.as_str()), ("secret", "DecDRM"));
        assert!(s.source_label().starts_with("KiwiSDR http://kiwi.example:8074"));
        // A second Kiwi: diversity reception from both, on the same frequency.
        s.kiwi.address2 = "bad address".into();
        assert!(s.engine_config().unwrap_err().starts_with("second KiwiSDR address"));
        s.kiwi.address2 = "far.example".into();
        let cfg = s.engine_config().unwrap();
        let InputSpec::Diversity(b) = cfg.input else { panic!("not a diversity input") };
        let [InputSpec::Kiwi(k1), InputSpec::Kiwi(k2)] = *b else { panic!("not two Kiwis") };
        assert_eq!((k1.address.host.as_str(), k2.address.host.as_str(), k2.address.port), ("kiwi.example", "far.example", 8073));
        assert_eq!((k2.freq_khz, k2.password.as_str()), (6140.0, "secret"));
        assert!(s.source_label().contains("+ far.example") && s.source_label().contains("diversity"));
        s.kiwi.remember();
        assert_eq!(&s.kiwi.recent[..2], ["http://kiwi.example:8074/?f=6140iqz10", "far.example"]);
        s.kiwi.address2.clear();
        // Recent addresses: newest first, no duplicates, at most MAX_RECENT.
        for i in 0..10 {
            s.kiwi.address = format!("k{i}.example");
            s.kiwi.remember();
        }
        s.kiwi.address = "K5.example".into();
        s.kiwi.remember();
        assert_eq!(s.kiwi.recent.len(), KiwiSettings::MAX_RECENT);
        assert_eq!(s.kiwi.recent[0], "K5.example");
        assert_eq!(s.kiwi.recent.iter().filter(|r| r.eq_ignore_ascii_case("k5.example")).count(), 1);
        // The password is never written to the settings file.
        let text = toml::to_string(&s).unwrap();
        assert!(!text.contains("secret"), "{text}");
    }

    #[test]
    fn iq_guess_from_file_name() {
        assert!(name_has_iq_token("Test_Mode_B_10kHz_IQ_Pos_26dB_SNR"));
        assert!(name_has_iq_token("rec-iq"));
        assert!(!name_has_iq_token("DW_ModeB_10kHz"));
        assert!(!name_has_iq_token("LIQUID_ModeA")); // only whole tokens count

        let mut s = Settings::default();
        assert_eq!(
            s.open_file("x/Test_Mode_B_10kHz_IQ_Pos.flac".into()),
            SignalFormat::Iq
        );
        s.format = SignalFormat::IqSwapped;
        assert_eq!(
            s.open_file("y/Other_IQ.flac".into()),
            SignalFormat::IqSwapped,
            "keeps the I/Q flavour"
        );
        assert_eq!(
            s.open_file("z/DW_ModeB_10kHz.flac".into()),
            SignalFormat::Real
        );
        assert_eq!(s.source, SourceKind::File);
    }

    #[test]
    fn config_paths() {
        let env = |pairs: &'static [(&'static str, &'static str)]| {
            move |k: &str| {
                pairs
                    .iter()
                    .find(|(key, _)| *key == k)
                    .map(|(_, v)| OsString::from(*v))
            }
        };
        assert_eq!(
            config_path_for(true, env(&[("APPDATA", r"C:\Users\me\AppData\Roaming")])),
            Some(
                PathBuf::from(r"C:\Users\me\AppData\Roaming")
                    .join("decdrm")
                    .join("gui.toml")
            )
        );
        assert_eq!(config_path_for(true, env(&[])), None);
        assert_eq!(
            config_path_for(
                false,
                env(&[("XDG_CONFIG_HOME", "/cfg"), ("HOME", "/home/me")])
            ),
            Some(PathBuf::from("/cfg/decdrm/gui.toml"))
        );
        assert_eq!(
            config_path_for(false, env(&[("XDG_CONFIG_HOME", ""), ("HOME", "/home/me")])),
            Some(PathBuf::from("/home/me/.config/decdrm/gui.toml"))
        );
    }

    #[test]
    fn store_saves_only_changes() {
        let dir = std::env::temp_dir().join(format!("decdrm-gui-test-{}", std::process::id()));
        let path = dir.join("gui.toml");
        let _ = std::fs::remove_file(&path);
        let (mut store, mut s, warn) = SettingsStore::load(Some(path.clone()));
        assert!(warn.is_none());
        assert!(store.is_dirty(&s), "nothing saved yet");
        s.flip = true;
        store.save_if_changed(&s).unwrap();
        assert!(!store.is_dirty(&s));
        let (_, loaded, _) = SettingsStore::load(Some(path.clone()));
        assert_eq!(loaded, s);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A minimal 16-bit stereo PCM WAV: enough for the reader to report the rate.
    fn write_wav(path: &Path, sample_rate: u32) {
        let (channels, bits) = (2u16, 16u16);
        let block = channels * bits / 8; // block alignment, bytes per frame (a u16 field)
        let data = u32::from(block) * 480;
        let mut v = Vec::with_capacity(44 + data as usize);
        v.extend_from_slice(b"RIFF");
        v.extend_from_slice(&(36 + data).to_le_bytes());
        v.extend_from_slice(b"WAVEfmt ");
        v.extend_from_slice(&16u32.to_le_bytes());
        v.extend_from_slice(&1u16.to_le_bytes());
        v.extend_from_slice(&channels.to_le_bytes());
        v.extend_from_slice(&sample_rate.to_le_bytes());
        v.extend_from_slice(&(sample_rate * u32::from(block)).to_le_bytes());
        v.extend_from_slice(&block.to_le_bytes());
        v.extend_from_slice(&bits.to_le_bytes());
        v.extend_from_slice(b"data");
        v.extend_from_slice(&data.to_le_bytes());
        v.extend(std::iter::repeat_n(0u8, data as usize));
        std::fs::write(path, &v).unwrap();
    }

    /// Opening a recording demodulates it at its own rate: a 192 kHz DRM+ file would lose
    /// its 100 kHz signal at the 48 kHz default, and a DRM30 file at 44.1 kHz has no reason
    /// to be resampled up to 96.
    #[test]
    fn opening_a_recording_takes_its_own_rate() {
        let dir = std::env::temp_dir().join(format!("decdrm-rate-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();

        let mut s = Settings::default();
        s.working_rate_hz = WorkingRate::R48.hz();
        let wide = dir.join("drmplus_IQ_192k.wav");
        write_wav(&wide, 192_000);
        assert_eq!(
            decdrm_io::probe_sample_rate(&wide),
            Some(192_000),
            "the reader must see the file's rate"
        );
        s.open_file(wide);
        assert_eq!(s.working_rate_hz, 192_000, "a 192 kHz recording is demodulated at 192 kHz");

        let narrow = dir.join("drm30_44k.wav");
        write_wav(&narrow, 44_100);
        s.open_file(narrow);
        assert_eq!(s.working_rate_hz, 48_000, "44.1 kHz rounds to 48, not up to 96");

        // A file the reader cannot open (an MDI recording) leaves the picker alone.
        s.working_rate_hz = 120_000;
        s.open_file(dir.join("recording.mdi"));
        assert_eq!(s.working_rate_hz, 120_000);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
