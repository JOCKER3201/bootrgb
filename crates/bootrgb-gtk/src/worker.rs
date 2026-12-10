// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The device worker: one thread that owns every detected device and does
//! all hardware and file I/O, so the GTK main loop never blocks. The window
//! sends [`Request`]s over a std channel and receives [`Event`]s over an
//! async channel that the main loop awaits.

use std::path::PathBuf;
use std::sync::mpsc::{self, RecvTimeoutError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bootrgb_core::config::{self, user_config_path};
use bootrgb_core::profiles;
use bootrgb_core::{detect, drivers, openrgb, Config, DetectContext, Device, DeviceInfo};

use crate::gui_state::{self, GuiState};
use crate::model::{ApplyRequest, DeviceModes, LiveOptions};
use crate::processes;

/// Colour changes are collected this long and then sent together, so a
/// dragged slider does not flood slow SMBus devices.
pub const COALESCE: Duration = Duration::from_millis(100);

/// The same for devices that store every write in flash or EEPROM
/// ([`drivers::PERSISTENT_WRITE_DRIVERS`], and modes with
/// [`bootrgb_core::ModeFlags::AUTOMATIC_SAVE`]): a dragged colour picker
/// reaches them at most this often, and the last colour always arrives.
pub const PERSISTENT_COALESCE: Duration = Duration::from_secs(2);

pub enum Request {
    /// Load the saved files, then detect with the saved driver selection.
    Start,
    /// Detect with the driver selection, network endpoints and driver
    /// settings of `config` (which need not be saved yet).
    Detect {
        config: Config,
    },
    Apply(ApplyRequest),
    /// Write one option of one device now.
    SetOption {
        id: String,
        key: String,
        value: String,
    },
    /// Ask one device for the LED counts of its zones.
    DetectLeds {
        id: String,
    },
    /// BootRGB's own profiles (never OpenRGB's).
    ListProfiles,
    SaveProfile {
        name: String,
        config: Config,
    },
    LoadProfile {
        name: String,
    },
    DeleteProfile {
        name: String,
    },
    Save {
        config: Config,
        gui: GuiState,
    },
    Import {
        path: PathBuf,
    },
    CheckProcesses,
    /// Send pending colours and stop.
    Shutdown,
}

#[derive(Debug)]
pub struct Detection {
    pub devices: Vec<DeviceInfo>,
    /// Per device and zone, the driver's LED names (empty when it has none).
    pub led_names: Vec<Vec<Vec<String>>>,
    /// Per device, its options and whether another controller drives it.
    pub live: Vec<LiveOptions>,
    /// Per device, its lighting modes and those of its zones.
    pub modes: Vec<DeviceModes>,
    /// Devices or buses that could not be opened for lack of permission.
    pub permission_problems: Vec<String>,
    pub messages: Vec<String>,
}

#[derive(Debug)]
pub enum Event {
    /// The saved files; a broken configuration is moved aside, reported
    /// and replaced by an empty one.
    Loaded {
        config: Config,
        gui: GuiState,
        error: Option<String>,
    },
    Detecting,
    Detected(Detection),
    /// A request reached the device; `warnings` are the mode parameters
    /// that were clamped or ignored ([`config::mode_warnings`]).
    Applied {
        id: String,
        name: String,
        warnings: Vec<String>,
    },
    ApplyFailed {
        id: String,
        name: String,
        message: String,
    },
    /// The profile names, after [`Request::ListProfiles`] and after every
    /// save or delete.
    ProfileList(Vec<String>),
    ProfileSaved {
        name: String,
        result: Result<(), String>,
    },
    ProfileLoaded {
        name: String,
        result: Result<Config, String>,
    },
    ProfileDeleted {
        name: String,
        result: Result<(), String>,
    },
    /// The answer to [`Request::DetectLeds`]: one entry per zone.
    LedsDetected {
        id: String,
        name: String,
        result: Result<Vec<Option<usize>>, String>,
    },
    /// The answer to [`Request::SetOption`]: what the device reports now,
    /// and the error when the option was not changed.
    OptionSet {
        id: String,
        name: String,
        key: String,
        live: LiveOptions,
        error: Option<String>,
    },
    Saved {
        config: Config,
        gui: GuiState,
        result: Result<(), String>,
    },
    Imported(Result<(Config, usize), String>),
    OpenRgbRunning(bool),
}

/// Colour requests waiting to be sent; the newest request per device wins.
#[derive(Debug, Default)]
pub struct Pending {
    requests: Vec<ApplyRequest>,
    since: Option<Instant>,
    persistent: bool,
}

impl Pending {
    /// `persistent`: the device stores every write; the collected requests
    /// then wait [`PERSISTENT_COALESCE`].
    pub fn push(&mut self, request: ApplyRequest, now: Instant, persistent: bool) {
        self.persistent |= persistent;

        match self
            .requests
            .iter_mut()
            .find(|known| known.id == request.id)
        {
            Some(known) => *known = request,
            None => self.requests.push(request),
        }

        self.since.get_or_insert(now);
    }

    /// When the collected requests are due.
    pub fn deadline(&self) -> Option<Instant> {
        let wait = if self.persistent {
            PERSISTENT_COALESCE
        } else {
            COALESCE
        };

        self.since.map(|since| since + wait)
    }

    pub fn take(&mut self) -> Vec<ApplyRequest> {
        self.since = None;
        self.persistent = false;
        std::mem::take(&mut self.requests)
    }
}

/// The handle `main` keeps to stop the worker after the window is gone.
pub struct WorkerHandle {
    sender: mpsc::Sender<Request>,
    thread: Option<JoinHandle<()>>,
}

impl WorkerHandle {
    pub fn sender(&self) -> mpsc::Sender<Request> {
        self.sender.clone()
    }

    /// Sends the pending colours and waits for the thread to end.
    pub fn shutdown(mut self) {
        let _ = self.sender.send(Request::Shutdown);

        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

pub fn spawn() -> (WorkerHandle, async_channel::Receiver<Event>) {
    let (sender, requests) = mpsc::channel();
    let (events, receiver) = async_channel::unbounded();

    let thread = thread::Builder::new()
        .name("bootrgb-devices".into())
        .spawn(move || Worker::new(events).run(requests))
        .expect("cannot start the device thread");

    (
        WorkerHandle {
            sender,
            thread: Some(thread),
        },
        receiver,
    )
}

struct Worker {
    events: async_channel::Sender<Event>,
    devices: Vec<Box<dyn Device>>,
    pending: Pending,
}

impl Worker {
    fn new(events: async_channel::Sender<Event>) -> Worker {
        Worker {
            events,
            devices: Vec::new(),
            pending: Pending::default(),
        }
    }

    fn emit(&self, event: Event) {
        // The window may already be gone during shutdown.
        let _ = self.events.send_blocking(event);
    }

    fn run(mut self, requests: mpsc::Receiver<Request>) {
        loop {
            let request = match self.pending.deadline() {
                None => requests.recv().map_err(|_| RecvTimeoutError::Disconnected),
                Some(deadline) => {
                    requests.recv_timeout(deadline.saturating_duration_since(Instant::now()))
                }
            };

            match request {
                Ok(Request::Apply(request)) => {
                    let persistent = self.devices.iter().any(|device| {
                        let info = device.info();
                        info.id == request.id
                            && (drivers::PERSISTENT_WRITE_DRIVERS.contains(&info.driver.as_str())
                                || saves_automatically(&**device, &request))
                    });
                    self.pending.push(request, Instant::now(), persistent);

                    if self
                        .pending
                        .deadline()
                        .is_some_and(|deadline| Instant::now() >= deadline)
                    {
                        self.flush();
                    }
                }
                Ok(Request::ListProfiles) => self.emit(Event::ProfileList(profile_names())),
                Ok(Request::SaveProfile { name, config }) => {
                    let result = with_profiles(|dir| profiles::save(dir, &name, &config));
                    self.emit(Event::ProfileSaved { name, result });
                    self.emit(Event::ProfileList(profile_names()));
                }
                Ok(Request::LoadProfile { name }) => {
                    let result = with_profiles(|dir| profiles::load(dir, &name));
                    self.emit(Event::ProfileLoaded { name, result });
                }
                Ok(Request::DeleteProfile { name }) => {
                    let result = with_profiles(|dir| profiles::delete(dir, &name));
                    self.emit(Event::ProfileDeleted { name, result });
                    self.emit(Event::ProfileList(profile_names()));
                }
                Ok(Request::DetectLeds { id }) => {
                    self.flush();
                    self.detect_leds(id);
                }
                Ok(Request::SetOption { id, key, value }) => {
                    // Colours waiting for this device go out first
                    self.flush();
                    self.set_option(id, key, value);
                }
                Ok(Request::Start) => {
                    let config = self.load();
                    self.detect(&config);
                }
                Ok(Request::Detect { config }) => {
                    self.flush();
                    self.detect(&config);
                }
                Ok(Request::Save { config, gui }) => {
                    let result = save(&config, &gui);
                    self.emit(Event::Saved {
                        config,
                        gui,
                        result,
                    });
                }
                Ok(Request::Import { path }) => {
                    let result = import(&path);
                    self.emit(Event::Imported(result));
                }
                Ok(Request::CheckProcesses) => {
                    self.emit(Event::OpenRgbRunning(processes::openrgb_running()));
                }
                Ok(Request::Shutdown) | Err(RecvTimeoutError::Disconnected) => {
                    self.flush();
                    return;
                }
                Err(RecvTimeoutError::Timeout) => self.flush(),
            }
        }
    }

    fn load(&self) -> Config {
        let (config, gui, error) = load();
        self.emit(Event::Loaded {
            config: config.clone(),
            gui,
            error,
        });
        config
    }

    fn detect(&mut self, config: &Config) {
        self.emit(Event::Detecting);

        // Close the old devices (and their buses) before probing again.
        self.devices.clear();

        // OpenRGB takes no lock on the buses: while it runs, leave the
        // I2C/SMBus and Super I/O devices alone (HID, USB and network
        // devices are still detected) and say so on the banner. Checked
        // before every detection, the first one included.
        let openrgb = processes::openrgb_running();
        self.emit(Event::OpenRgbRunning(openrgb));

        let mut ctx = DetectContext::new(false);
        ctx.set_config(config);

        if openrgb {
            ctx.exclude_shared_buses("OpenRGB is running");
        }
        let drivers = drivers::enabled(&config.effective_disabled_drivers());
        self.devices = detect::detect(&mut ctx, &drivers);

        let mut permission_problems: Vec<String> = ctx
            .unopened_adapters()
            .iter()
            .filter(|(_, reason)| is_permission_error(reason))
            .map(|(info, _)| format!("{} ({})", info.dev_path.display(), info.name))
            .collect();

        permission_problems.extend(
            ctx.messages()
                .iter()
                .filter(|message| {
                    is_permission_error(message) && !message.starts_with("core: cannot open")
                })
                .cloned(),
        );

        let detection = Detection {
            devices: self
                .devices
                .iter()
                .map(|device| device.info().clone())
                .collect(),
            led_names: self
                .devices
                .iter()
                .map(|device| led_names(&**device))
                .collect(),
            live: self.devices.iter().map(|device| live(&**device)).collect(),
            modes: self
                .devices
                .iter()
                .map(|device| device_modes(&**device))
                .collect(),
            permission_problems,
            messages: ctx.messages().to_vec(),
        };

        self.emit(Event::Detected(detection));
    }

    fn detect_leds(&mut self, id: String) {
        let Some(device) = self
            .devices
            .iter_mut()
            .find(|device| device.info().id == id)
        else {
            self.emit(Event::LedsDetected {
                id,
                name: String::new(),
                result: Err("the device is gone; detect again".into()),
            });
            return;
        };

        let result =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| device.detect_led_counts()))
                .unwrap_or_else(|_| {
                    Err(bootrgb_core::Error::protocol(
                        "the driver panicked while reading the LED counts",
                    ))
                })
                .map_err(|err| err.to_string());

        let name = device.info().name.clone();
        self.emit(Event::LedsDetected { id, name, result });
    }

    fn set_option(&mut self, id: String, key: String, value: String) {
        let Some(device) = self
            .devices
            .iter_mut()
            .find(|device| device.info().id == id)
        else {
            self.emit(Event::OptionSet {
                id,
                name: String::new(),
                key,
                live: LiveOptions::default(),
                error: Some("the device is gone; detect again".into()),
            });
            return;
        };

        let error = config::apply_option(&mut **device, &key, &value)
            .err()
            .map(|err| err.to_string());
        let event = Event::OptionSet {
            name: device.info().name.clone(),
            live: live(&**device),
            id,
            key,
            error,
        };
        self.emit(event);
    }

    fn flush(&mut self) {
        for request in self.pending.take() {
            match self.show(&request) {
                Ok(warnings) => self.emit(Event::Applied {
                    id: request.id,
                    name: request.name,
                    warnings,
                }),
                Err(message) => self.emit(Event::ApplyFailed {
                    id: request.id,
                    name: request.name,
                    message,
                }),
            }
        }
    }

    /// Shows one request the way `bootrgb apply` shows an entry: the zone
    /// sizes ([`config::resize_zones`]), then the modes and colours
    /// ([`config::apply_modes`]), nothing while another controller drives
    /// the LEDs. Returns the warnings, or the errors as one message.
    fn show(&mut self, request: &ApplyRequest) -> Result<Vec<String>, String> {
        let gone = || "the device is gone; detect again".to_string();
        let entry = request.to_entry();
        let device = self
            .devices
            .iter_mut()
            .find(|device| device.info().id == request.id)
            .ok_or_else(gone)?;

        config::resize_zones(&mut **device, &entry.zone_sizes).map_err(|err| err.to_string())?;

        if device.external_control().is_some() {
            return Ok(Vec::new());
        }

        let report = config::apply_modes(&mut **device, &entry);

        if report.errors.is_empty() {
            Ok(report.warnings)
        } else {
            let errors: Vec<String> = report.errors.iter().map(ToString::to_string).collect();
            Err(errors.join("; "))
        }
    }
}

/// Whether a mode of `request` makes `device` store every change itself
/// ([`bootrgb_core::ModeFlags::AUTOMATIC_SAVE`], see [`config::saved_modes`]).
fn saves_automatically(device: &dyn Device, request: &ApplyRequest) -> bool {
    !config::saved_modes(device, &request.to_entry()).is_empty()
}

/// The modes of a device and of its zones (no I/O: drivers build them from
/// tables and from what detection read).
fn device_modes(device: &dyn Device) -> DeviceModes {
    DeviceModes {
        modes: device.modes(),
        zones: (0..device.info().zones.len())
            .map(|zone| device.zone_modes(zone))
            .collect(),
    }
}

/// Runs `action` on the profile folder of the user's configuration.
fn with_profiles<T>(
    action: impl FnOnce(&std::path::Path) -> Result<T, bootrgb_core::Error>,
) -> Result<T, String> {
    let path = user_config_path().ok_or("neither XDG_CONFIG_HOME nor HOME is set")?;
    action(&profiles::profiles_dir(&path)).map_err(|err| err.to_string())
}

fn profile_names() -> Vec<String> {
    user_config_path()
        .map(|path| profiles::list(&profiles::profiles_dir(&path)))
        .unwrap_or_default()
}

/// The options of a device and whether another controller drives it.
fn live(device: &dyn Device) -> LiveOptions {
    LiveOptions {
        options: device.options(),
        external: device.external_control(),
        detects_led_counts: device.can_detect_led_counts(),
    }
}

/// The LED names of every zone; a zone without names gets an empty list.
fn led_names(device: &dyn Device) -> Vec<Vec<String>> {
    (0..device.info().zones.len())
        .map(|zone| device.led_names(zone).unwrap_or_default())
        .collect()
}

pub fn is_permission_error(text: &str) -> bool {
    text.contains("Permission denied") || text.contains("os error 13")
}

fn load() -> (Config, GuiState, Option<String>) {
    let Some(path) = user_config_path() else {
        return (
            Config::default(),
            GuiState::default(),
            Some("neither XDG_CONFIG_HOME nor HOME is set".into()),
        );
    };

    let gui = GuiState::load(&gui_state::path_next_to(&path)).unwrap_or_default();

    if !path.exists() {
        // Start from what the boot service uses (for example a configuration
        // `bootrgb sync` imported from OpenRGB), so the first save keeps
        // every device and zone size instead of only the edited ones.
        return (starting_config(&config::system_config_path()), gui, None);
    }

    match Config::load(&path) {
        Ok(config) => (config, gui, None),
        Err(err) => {
            // Never let a later Save overwrite a file the GUI cannot read:
            // move it aside first and say where it went.
            let message = match set_aside(&path) {
                Ok(kept) => format!("{err}; the file was moved to {}", kept.display()),
                Err(move_error) => {
                    format!("{err}; it could not be moved aside ({move_error}), so do not save")
                }
            };
            (Config::default(), gui, Some(message))
        }
    }
}

/// Renames an unreadable configuration to `<name>.broken-<unix seconds>`.
/// The configuration a first start begins with: the readable boot
/// configuration at `system`, else an empty one.
fn starting_config(system: &std::path::Path) -> Config {
    Config::load(system).unwrap_or_default()
}

fn set_aside(path: &std::path::Path) -> std::io::Result<PathBuf> {
    let seconds = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|since| since.as_secs())
        .unwrap_or(0);
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(format!(".broken-{seconds}"));
    let kept = path.with_file_name(name);

    std::fs::rename(path, &kept)?;
    Ok(kept)
}

fn save(config: &Config, gui: &GuiState) -> Result<(), String> {
    let path = user_config_path().ok_or("neither XDG_CONFIG_HOME nor HOME is set")?;
    config.save(&path).map_err(|err| err.to_string())?;
    // The GUI extras are a convenience; a failure there still saved the
    // colours that matter at boot, but is reported all the same.
    gui.save(&gui_state::path_next_to(&path))
        .map_err(|err| err.to_string())
}

fn import(path: &PathBuf) -> Result<(Config, usize), String> {
    let text = std::fs::read_to_string(path)
        .map_err(|err| format!("cannot read {}: {err}", path.display()))?;
    let imported = openrgb::import(&text, &drivers::all()).map_err(|err| err.to_string())?;
    Ok((imported.config, imported.skipped.len()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use bootrgb_core::{ModeChoice, ModeInfo, Rgb};

    fn request(id: &str, color: Rgb) -> ApplyRequest {
        ApplyRequest {
            id: id.into(),
            name: id.into(),
            zone_sizes: Vec::new(),
            colors: vec![color],
            mode: None,
            zone_modes: Vec::new(),
        }
    }

    #[test]
    fn pending_coalesces_per_device() {
        let start = Instant::now();
        let mut pending = Pending::default();
        assert_eq!(pending.deadline(), None);

        pending.push(request("a", Rgb::BLACK), start, false);
        pending.push(
            request("b", Rgb::BLACK),
            start + Duration::from_millis(30),
            false,
        );
        pending.push(
            request("a", Rgb::WHITE),
            start + Duration::from_millis(60),
            false,
        );

        assert_eq!(pending.deadline(), Some(start + COALESCE));

        let requests = pending.take();
        assert_eq!(requests.len(), 2);
        assert_eq!(requests[0].id, "a");
        assert_eq!(requests[0].colors, vec![Rgb::WHITE]);
        assert!(pending.take().is_empty());
        assert_eq!(pending.deadline(), None);

        // One device that stores every write slows the whole batch down
        pending.push(request("a", Rgb::BLACK), start, false);
        pending.push(request("dram", Rgb::WHITE), start, true);
        assert_eq!(pending.deadline(), Some(start + PERSISTENT_COALESCE));
        assert_eq!(pending.take().len(), 2);

        pending.push(request("a", Rgb::BLACK), start, false);
        assert_eq!(pending.deadline(), Some(start + COALESCE));
    }

    struct Keyboard(DeviceInfo);

    impl Device for Keyboard {
        fn info(&self) -> &DeviceInfo {
            &self.0
        }

        fn set_colors(&mut self, _: &[Rgb]) -> Result<(), bootrgb_core::Error> {
            Ok(())
        }

        fn led_names(&self, zone: usize) -> Option<Vec<String>> {
            (zone == 1).then(|| vec!["Key: Escape".into(), "Key: F1".into()])
        }
    }

    #[test]
    fn collects_led_names_per_zone() {
        let keyboard = Keyboard(DeviceInfo {
            id: "hid:1:2:3".into(),
            name: "Keyboard".into(),
            vendor: "Test".into(),
            kind: bootrgb_core::DeviceKind::Keyboard,
            location: "/dev/hidraw0".into(),
            driver: "test".into(),
            zones: vec![
                bootrgb_core::ZoneInfo::fixed("Logo", 1),
                bootrgb_core::ZoneInfo::fixed("Keys", 2),
            ],
        });

        assert_eq!(
            led_names(&keyboard),
            vec![
                Vec::<String>::new(),
                vec!["Key: Escape".to_string(), "Key: F1".to_string()]
            ]
        );
    }

    #[test]
    fn a_first_start_begins_with_the_boot_configuration() {
        let dir = std::env::temp_dir().join(format!("bootrgb-gui-start-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let system = dir.join("config.json");

        // No boot configuration: empty, with the default-disabled drivers
        assert_eq!(starting_config(&system), Config::default());

        let mut boot = Config::default();
        let mut entry = bootrgb_core::DeviceConfig::new("dev", "Dev", vec![Rgb::WHITE]);
        entry.zone_sizes = vec![99, 1];
        boot.devices.push(entry);
        boot.save(&system).unwrap();
        assert_eq!(starting_config(&system), boot);

        // An unreadable boot configuration is not an error for the GUI
        std::fs::write(&system, "{").unwrap();
        assert_eq!(starting_config(&system), Config::default());

        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn permission_errors() {
        assert!(is_permission_error("Permission denied (os error 13)"));
        assert!(is_permission_error("cannot open /dev/hidraw3: os error 13"));
        assert!(!is_permission_error("No such device (os error 19)"));
    }

    #[test]
    fn worker_starts_and_stops() {
        // No detection: only the process check and an apply without devices.
        let (handle, events) = spawn();
        let sender = handle.sender();
        sender.send(Request::CheckProcesses).unwrap();
        sender
            .send(Request::Apply(request("missing", Rgb::WHITE)))
            .unwrap();
        handle.shutdown();

        let events: Vec<Event> = std::iter::from_fn(|| events.try_recv().ok()).collect();
        assert!(matches!(events[0], Event::OpenRgbRunning(_)));
        assert!(matches!(&events[1], Event::ApplyFailed { id, .. } if id == "missing"));
    }

    /// A device that records what it is sent.
    struct Recorder {
        info: DeviceInfo,
        log: std::sync::Arc<std::sync::Mutex<Vec<String>>>,
    }

    impl Device for Recorder {
        fn info(&self) -> &DeviceInfo {
            &self.info
        }

        fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), bootrgb_core::Error> {
            self.log
                .lock()
                .unwrap()
                .push(format!("colors {}", colors.len()));
            Ok(())
        }

        fn modes(&self) -> Vec<ModeInfo> {
            vec![
                ModeInfo::new("Direct", 0).with_per_led_colors(),
                ModeInfo::new("Breathing", 2).with_speed(4, 0, 2),
                ModeInfo::new("Cycle", 3)
                    .with_flags(bootrgb_core::ModeFlags::REQUIRES_ENTIRE_DEVICE),
                ModeInfo::new("Flash", 4).with_flags(bootrgb_core::ModeFlags::AUTOMATIC_SAVE),
            ]
        }

        fn set_mode(
            &mut self,
            index: usize,
            settings: &bootrgb_core::ModeSettings,
            colors: &[Rgb],
        ) -> Result<(), bootrgb_core::Error> {
            self.log.lock().unwrap().push(format!(
                "mode {index} speed {} leds {}",
                settings.speed,
                colors.len()
            ));
            Ok(())
        }

        fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
            if zone == 1 {
                vec![ModeInfo::new("Static", 1).with_per_led_colors()]
            } else {
                Vec::new()
            }
        }

        fn set_zone_mode(
            &mut self,
            zone: usize,
            index: usize,
            _: &bootrgb_core::ModeSettings,
            colors: &[Rgb],
        ) -> Result<(), bootrgb_core::Error> {
            self.log
                .lock()
                .unwrap()
                .push(format!("zone {zone} mode {index} leds {}", colors.len()));
            Ok(())
        }
    }

    fn recorder() -> (
        Box<dyn Device>,
        std::sync::Arc<std::sync::Mutex<Vec<String>>>,
    ) {
        let log = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let device = Recorder {
            info: DeviceInfo {
                id: "hid:board".into(),
                name: "Board".into(),
                vendor: "Test".into(),
                kind: bootrgb_core::DeviceKind::Motherboard,
                location: "/dev/hidraw0".into(),
                driver: "test".into(),
                zones: vec![
                    bootrgb_core::ZoneInfo::fixed("Logo", 1),
                    bootrgb_core::ZoneInfo::fixed("Header", 3),
                ],
            },
            log: log.clone(),
        };
        (Box::new(device), log)
    }

    fn mode_request(mode: Option<&str>, zone: Option<&str>) -> ApplyRequest {
        ApplyRequest {
            id: "hid:board".into(),
            name: "Board".into(),
            zone_sizes: Vec::new(),
            colors: vec![Rgb::WHITE; 4],
            mode: mode.map(|name| ModeChoice {
                speed: Some(1),
                ..ModeChoice::new(name)
            }),
            zone_modes: vec![None, zone.map(ModeChoice::new)],
        }
    }

    #[test]
    fn modes_go_through_set_mode() {
        let (events, received) = async_channel::unbounded();
        let mut worker = Worker::new(events);
        let (device, log) = recorder();
        worker.devices.push(device);
        let take = || std::mem::take(&mut *log.lock().unwrap());

        // Device mode with its settings, then the zone mode with its LEDs.
        assert_eq!(
            worker.show(&mode_request(Some("breathing"), Some("Static"))),
            Ok(Vec::new())
        );
        assert_eq!(take(), ["mode 1 speed 1 leds 4", "zone 1 mode 0 leds 3"]);

        // A mode that covers the whole device skips the zone modes; a
        // parameter the mode does not have is a warning.
        assert_eq!(
            worker.show(&mode_request(Some("Cycle"), Some("Static"))),
            Ok(vec!["mode: `Cycle` has no speed".to_string()])
        );
        assert_eq!(take(), ["mode 2 speed 0 leds 4"]);

        // Without a device mode the colours go out as before.
        assert_eq!(
            worker.show(&mode_request(None, Some("Static"))),
            Ok(Vec::new())
        );
        assert_eq!(take(), ["colors 4", "zone 1 mode 0 leds 3"]);
        assert_eq!(worker.show(&mode_request(None, None)), Ok(Vec::new()));
        assert_eq!(take(), ["colors 4"]);

        // Unknown names are reported and the colours shown, like `bootrgb
        // apply` does; the zone modes still run.
        let error = worker
            .show(&mode_request(Some("Rainbow"), Some("Static")))
            .unwrap_err();
        assert!(error.contains("Rainbow"), "{error}");
        assert_eq!(take(), ["colors 4", "zone 1 mode 0 leds 3"]);

        // An entry with a mode and no colours: the mode with white LEDs,
        // no plain colours.
        let mut bare = mode_request(Some("Breathing"), None);
        bare.colors.clear();
        assert_eq!(worker.show(&bare), Ok(Vec::new()));
        assert_eq!(take(), ["mode 1 speed 1 leds 4"]);

        // Zone sizes go through the core as well.
        let gone = ApplyRequest {
            id: "hid:other".into(),
            ..mode_request(None, None)
        };
        assert!(worker.show(&gone).unwrap_err().contains("gone"));

        // Self-saving modes slow the writes down like persistent drivers.
        let device = &*worker.devices[0];
        assert!(saves_automatically(
            device,
            &mode_request(Some("Flash"), None)
        ));
        assert!(!saves_automatically(
            device,
            &mode_request(Some("Breathing"), None)
        ));
        assert!(!saves_automatically(
            device,
            &mode_request(None, Some("Static"))
        ));

        let modes = device_modes(device);
        assert_eq!(modes.modes.len(), 4);
        assert_eq!(modes.zones.len(), 2);
        assert!(modes.zones[0].is_empty());
        drop(received);
    }
}
