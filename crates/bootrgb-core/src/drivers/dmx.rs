// SPDX-License-Identifier: GPL-2.0-or-later
//
//! DMX512 fixtures driven through an OpenDMX-style USB serial interface
//! (FTDI and compatible adapters that expose one DMX universe as a serial
//! port).
//!
//! Ported from OpenRGB's `DMXController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the settings schema, the
//! channel assignment and the frame. DMX fixtures cannot be discovered;
//! OpenRGB reads them from its settings (`DMXDevices.devices[]`). This
//! driver reads the same fields from the bootrgb configuration file.
//!
//! # Configuration
//!
//! The system configuration (`/etc/bootrgb/config.json`) is tried first,
//! then the user configuration; the first file that has the key wins (the
//! same rule as the other drivers with configured endpoints). The key is
//! `network.dmx`, although DMX is not a network:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "network": {
//!     "dmx": [
//!       { "name": "Par can", "port": "/dev/ttyUSB0",
//!         "red_channel": 1, "green_channel": 2, "blue_channel": 3,
//!         "brightness_channel": 4 },
//!       { "name": "Strip", "port": "/dev/ttyUSB0",
//!         "red_channel": 10, "green_channel": 11, "blue_channel": 12 }
//!     ]
//!   }
//! }
//! ```
//!
//! The fields are OpenRGB's. `port` is required (a serial device node);
//! the channels are DMX channel numbers 1 to 512, 0 or absent meaning "not
//! used"; `name` defaults to `DMX Device`. `keepalive_time` (milliseconds)
//! is accepted for compatibility but ignored (see below). An invalid entry
//! is logged and skipped.
//!
//! Fixtures that share a port form one controller, one device with one
//! single-LED zone per fixture, named after the fixtures. A controller with
//! one fixture takes the fixture's name, otherwise it is `DMX Device
//! Group`. The device id is `dmx:<port>`.
//!
//! Stricter than OpenRGB, whose grouping code (`if(1)`) puts every fixture
//! on the port of the first one: fixtures are grouped by their own port,
//! and channels above 512 (which would write past OpenRGB's buffer) are
//! invalid.
//!
//! # Protocol
//!
//! Detection does nothing but read the configuration and check that the
//! port node exists; the port is not touched before the first colour write.
//! [`Device::set_colors`] opens the port at 250000 baud, 8N2 with an
//! exclusive advisory lock (a port in use by another program is an error),
//! clears RTS (the OpenDMX driver-enable line, as OpenRGB does) and sends
//! one frame: a 1 ms break, then the start code 0 and 512 channel bytes. A
//! fixture's colour goes to its R, G, B channels; a configured brightness
//! channel is set to 255 (OpenRGB's Direct mode at full brightness).
//!
//! Modes: OpenRGB has one, "Direct" (per-LED colours, brightness 0 to 255,
//! initially 255); its `DeviceUpdateMode` does nothing. The brightness is
//! only the value written to the brightness channels of the frame, so
//! [`Device::set_mode`] sends the colour frame with that value.
//!
//! Nothing is stored anywhere. bootrgb exits after applying the
//! configuration, so there is no keepalive: fixtures that fall dark without
//! a continuous refresh (many do after a second or so) need a resident
//! sender. See the risks reported with the driver.

use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::arctic::serial::SerialPort;

const CONFIG_KEY: &str = "dmx";
const DEFAULT_NAME: &str = "DMX Device";
const GROUP_NAME: &str = "DMX Device Group";
const VENDOR: &str = "DMX";

const BAUD_RATE: u32 = 250_000;
/// Start code plus 512 channels.
const FRAME_LEN: usize = 513;
const MAX_CHANNEL: usize = 512;
/// OpenRGB's Direct mode brightness range and initial value.
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 255;
const BRIGHTNESS: u8 = 255;
/// Time for the interface to put the break on the wire and settle.
const OPEN_SETTLE: Duration = Duration::from_millis(10);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Dmx { groups: None })]
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// One DMX fixture of the settings.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Fixture {
    name: String,
    port: String,
    keepalive_time: u64,
    /// 1 to 512, 0 = unused.
    red: usize,
    green: usize,
    blue: usize,
    brightness: usize,
}

fn channel_field(entry: &Value, key: &str) -> Result<usize, String> {
    let Some(value) = entry.get(key) else {
        return Ok(0);
    };
    let number = value
        .as_f64()
        .ok_or_else(|| format!("`{key}` must be a number"))?;

    if number.fract() != 0.0 || !(0.0..=MAX_CHANNEL as f64).contains(&number) {
        return Err(format!("`{key}` must be a channel from 0 to {MAX_CHANNEL}"));
    }

    Ok(number as usize)
}

fn parse_fixture(entry: &Value) -> Result<Fixture, String> {
    let port = entry
        .get("port")
        .and_then(Value::as_str)
        .filter(|port| !port.is_empty())
        .ok_or("`port` is required")?;
    let name = match entry.get("name") {
        None => DEFAULT_NAME.to_string(),
        Some(value) => value.as_str().ok_or("`name` must be a string")?.to_string(),
    };
    let keepalive_time = match entry.get("keepalive_time") {
        None => 0,
        Some(value) => {
            let number = value.as_f64().ok_or("`keepalive_time` must be a number")?;

            if number < 0.0 || number.fract() != 0.0 {
                return Err("`keepalive_time` must be a whole number of milliseconds".into());
            }

            number as u64
        }
    };

    let fixture = Fixture {
        name,
        port: port.to_string(),
        keepalive_time,
        red: channel_field(entry, "red_channel")?,
        green: channel_field(entry, "green_channel")?,
        blue: channel_field(entry, "blue_channel")?,
        brightness: channel_field(entry, "brightness_channel")?,
    };

    if fixture.red + fixture.green + fixture.blue + fixture.brightness == 0 {
        return Err("no channel is assigned".into());
    }

    Ok(fixture)
}

/// The fixtures of a configuration document, or `None` when it has no
/// `network.dmx` list. Invalid entries go to `problems`.
fn fixtures_from_config(root: &Value, problems: &mut Vec<String>) -> Option<Vec<Fixture>> {
    let list = root.get("network")?.get(CONFIG_KEY)?.as_array()?;
    let mut fixtures = Vec::new();

    for (index, entry) in list.iter().enumerate() {
        match parse_fixture(entry) {
            Ok(fixture) => fixtures.push(fixture),
            Err(problem) => problems.push(format!("entry {}: {problem}", index + 1)),
        }
    }

    Some(fixtures)
}

/// The fixtures of the first configuration file that lists some, system
/// configuration before the user's.
fn load_fixtures(problems: &mut Vec<String>) -> Vec<Fixture> {
    let paths = [config::system_config_path()]
        .into_iter()
        .chain(config::user_config_path());

    for path in paths {
        let text = match fs::read_to_string(&path) {
            Ok(text) => text,
            Err(err) if err.kind() == ErrorKind::NotFound => continue,
            Err(err) => {
                problems.push(format!("cannot read {}: {err}", path.display()));
                continue;
            }
        };

        match json::parse(&text) {
            Ok(root) => {
                if let Some(fixtures) = fixtures_from_config(&root, problems) {
                    return fixtures;
                }
            }
            Err(err) => problems.push(format!("{}: {err}", path.display())),
        }
    }

    Vec::new()
}

/// Groups fixtures by port, in order of first appearance.
fn group_by_port(fixtures: Vec<Fixture>) -> Vec<Vec<Fixture>> {
    let mut groups: Vec<Vec<Fixture>> = Vec::new();

    for fixture in fixtures {
        match groups
            .iter_mut()
            .find(|group| group[0].port == fixture.port)
        {
            Some(group) => group.push(fixture),
            None => groups.push(vec![fixture]),
        }
    }

    groups
}

// ---------------------------------------------------------------------------
// Frames
// ---------------------------------------------------------------------------

/// The 513-byte frame (start code, 512 channels) for the fixtures of one
/// port and one colour per fixture; `brightness` goes to the fixtures'
/// brightness channels.
fn dmx_frame(fixtures: &[Fixture], colors: &[Rgb], brightness: u8) -> [u8; FRAME_LEN] {
    let mut frame = [0u8; FRAME_LEN];

    for (fixture, color) in fixtures.iter().zip(colors) {
        for (channel, value) in [
            (fixture.brightness, brightness),
            (fixture.red, color.r),
            (fixture.green, color.g),
            (fixture.blue, color.b),
        ] {
            if channel > 0 {
                frame[channel] = value;
            }
        }
    }

    frame
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

fn device_id(port: &str) -> String {
    format!("dmx:{port}")
}

struct Dmx {
    /// The parsed settings, read once.
    groups: Option<Vec<Vec<Fixture>>>,
}

impl Driver for Dmx {
    fn name(&self) -> &'static str {
        "dmx"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut problems = Vec::new();
        let groups = match &self.groups {
            Some(groups) => groups.clone(),
            None => group_by_port(load_fixtures(&mut problems)),
        };

        for problem in problems {
            ctx.log(problem);
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for group in groups {
            let port = group[0].port.clone();

            if !Path::new(&port).exists() {
                ctx.log(format!("{port} does not exist, skipping its fixtures"));
                continue;
            }

            if !ctx.claim(port.clone()) {
                continue;
            }

            if group.iter().any(|fixture| fixture.keepalive_time > 0) {
                ctx.log(format!(
                    "{port}: keepalive_time is ignored, the frame is sent once"
                ));
            }

            let name = if group.len() == 1 {
                group[0].name.clone()
            } else {
                GROUP_NAME.to_string()
            };

            devices.push(Box::new(DmxDevice {
                info: DeviceInfo {
                    id: device_id(&port),
                    name,
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::LedStrip,
                    location: format!("DMX: {port}"),
                    driver: self.name().to_string(),
                    zones: group
                        .iter()
                        .map(|fixture| ZoneInfo::fixed(fixture.name.clone(), 1))
                        .collect(),
                },
                port: PathBuf::from(&port),
                fixtures: group,
                open: None,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != "DMX Device" {
            return None;
        }

        let port = controller.location.strip_prefix("DMX: ")?.trim();
        let colors = controller.effective_colors();

        if port.is_empty() || colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            device_id(port),
            controller.name.clone(),
            colors,
        ))
    }
}

struct DmxDevice {
    info: DeviceInfo,
    port: PathBuf,
    fixtures: Vec<Fixture>,
    /// The port, opened by the first colour write.
    open: Option<SerialPort>,
}

impl DmxDevice {
    fn open_port(&mut self) -> Result<&mut SerialPort, Error> {
        if self.open.is_none() {
            let context = format!("{}: cannot set up {}", self.info.name, self.port.display());
            let mut port = SerialPort::open(&self.port, BAUD_RATE, true)
                .map_err(|err| Error::io(context.clone(), err))?;

            // The OpenDMX interface enables its RS-485 driver while RTS is low
            port.set_rts(false).map_err(|err| Error::io(context, err))?;
            thread::sleep(OPEN_SETTLE);
            self.open = Some(port);
        }

        Ok(self.open.as_mut().expect("opened above"))
    }
}

impl DmxDevice {
    /// Sends one frame (break, start code, 512 channels).
    fn send_frame(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        if colors.len() != self.fixtures.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.fixtures.len(),
                colors.len()
            )));
        }

        let frame = dmx_frame(&self.fixtures, colors, brightness);
        let name = self.info.name.clone();
        let port = self.open_port()?;

        port.send_break()
            .map_err(|err| Error::io(format!("{name}: cannot send the break"), err))?;
        port.write_all(&frame)
            .map_err(|err| Error::io(format!("{name}: cannot write the frame"), err))
    }
}

/// `RGBController_DMX`: "Direct" (value 0) with per-LED colours and a
/// brightness from 0 to 255, initially 255.
fn dmx_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0)
        .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
        .with_per_led_colors()]
}

impl Device for DmxDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_frame(colors, BRIGHTNESS)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        dmx_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.send_frame(colors, settings.brightness.min(BRIGHTNESS_MAX) as u8),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture(name: &str, port: &str, channels: [usize; 4]) -> Fixture {
        Fixture {
            name: name.into(),
            port: port.into(),
            keepalive_time: 0,
            red: channels[0],
            green: channels[1],
            blue: channels[2],
            brightness: channels[3],
        }
    }

    fn parse(text: &str) -> (Option<Vec<Fixture>>, Vec<String>) {
        let mut problems = Vec::new();
        let root = json::parse(text).expect("json");
        (fixtures_from_config(&root, &mut problems), problems)
    }

    #[test]
    fn parses_the_settings_fields() {
        let (fixtures, problems) = parse(
            r#"{"network": {"dmx": [
                {"name": "Par", "port": "/dev/ttyUSB0", "keepalive_time": 200,
                 "red_channel": 1, "green_channel": 2, "blue_channel": 3,
                 "brightness_channel": 4},
                {"port": "/dev/ttyUSB0", "red_channel": 10}
            ]}}"#,
        );

        assert!(problems.is_empty(), "{problems:?}");
        let fixtures = fixtures.unwrap();
        assert_eq!(fixtures.len(), 2);
        assert_eq!(fixtures[0].name, "Par");
        assert_eq!(fixtures[0].keepalive_time, 200);
        assert_eq!(
            (
                fixtures[0].red,
                fixtures[0].green,
                fixtures[0].blue,
                fixtures[0].brightness
            ),
            (1, 2, 3, 4)
        );
        assert_eq!(fixtures[1].name, DEFAULT_NAME);
        assert_eq!(fixtures[1].red, 10);
        assert_eq!(fixtures[1].green, 0);
    }

    #[test]
    fn rejects_invalid_entries_and_keeps_the_rest() {
        let (fixtures, problems) = parse(
            r#"{"network": {"dmx": [
                {"name": "no port", "red_channel": 1},
                {"port": "/dev/ttyUSB0", "red_channel": 513},
                {"port": "/dev/ttyUSB0", "red_channel": 1.5},
                {"port": "/dev/ttyUSB0"},
                {"port": "/dev/ttyUSB0", "name": 3, "red_channel": 1},
                {"port": "/dev/ttyUSB0", "green_channel": 512}
            ]}}"#,
        );

        assert_eq!(fixtures.unwrap().len(), 1);
        assert_eq!(problems.len(), 5);
        assert!(problems[0].starts_with("entry 1:"));
    }

    #[test]
    fn documents_without_the_key_are_not_ours() {
        assert!(parse(r#"{"version": 1}"#).0.is_none());
        assert!(parse(r#"{"network": {}}"#).0.is_none());
        assert_eq!(parse(r#"{"network": {"dmx": []}}"#).0, Some(Vec::new()));
    }

    #[test]
    fn groups_by_port_in_order() {
        let groups = group_by_port(vec![
            fixture("a", "/dev/ttyUSB1", [1, 2, 3, 0]),
            fixture("b", "/dev/ttyUSB0", [1, 2, 3, 0]),
            fixture("c", "/dev/ttyUSB1", [4, 5, 6, 0]),
        ]);

        assert_eq!(groups.len(), 2);
        assert_eq!(groups[0].len(), 2);
        assert_eq!(groups[0][1].name, "c");
        assert_eq!(groups[1][0].port, "/dev/ttyUSB0");
    }

    #[test]
    fn frame_places_channels_and_brightness() {
        let fixtures = vec![
            fixture("a", "p", [1, 2, 3, 4]),
            fixture("b", "p", [512, 0, 7, 0]),
        ];
        let frame = dmx_frame(
            &fixtures,
            &[Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)],
            255,
        );

        assert_eq!(frame.len(), 513);
        assert_eq!(frame[0], 0, "start code");
        assert_eq!(&frame[1..5], [10, 20, 30, 255]);
        assert_eq!(frame[7], 60);
        assert_eq!(frame[512], 40);
        assert_eq!(frame[6], 0, "unused channels stay 0");
        assert_eq!(frame.iter().filter(|&&byte| byte != 0).count(), 6);
    }

    #[test]
    fn brightness_goes_to_the_brightness_channel() {
        let fixtures = vec![fixture("a", "p", [1, 2, 3, 4])];
        let frame = dmx_frame(&fixtures, &[Rgb::new(10, 20, 30)], 100);
        assert_eq!(&frame[1..5], [10, 20, 30, 100]);
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = dmx_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(
            (
                modes[0].brightness_min,
                modes[0].brightness_max,
                modes[0].defaults.brightness
            ),
            (0, 255, 255)
        );
        assert_eq!(modes[0].defaults.color_mode, crate::ColorMode::PerLed);
        assert!(modes[0].has_brightness());
    }

    #[test]
    fn mode_rejects_unknown_index_and_wrong_colour_count() {
        let mut device = DmxDevice {
            info: DeviceInfo {
                id: device_id("/nonexistent/tty"),
                name: "Par".into(),
                vendor: VENDOR.into(),
                kind: DeviceKind::LedStrip,
                location: "DMX: /nonexistent/tty".into(),
                driver: "dmx".into(),
                zones: vec![ZoneInfo::fixed("Par", 1)],
            },
            port: PathBuf::from("/nonexistent/tty"),
            fixtures: vec![fixture("Par", "/nonexistent/tty", [1, 2, 3, 4])],
            open: None,
        };
        let settings = dmx_modes()[0].defaults.clone();

        assert!(device.set_mode(1, &settings, &[Rgb::BLACK]).is_err());
        // Checked before the port is opened
        assert!(device.set_mode(0, &settings, &[]).is_err());
    }

    #[test]
    fn detection_builds_one_device_per_port() {
        let existing = std::env::temp_dir();
        let port = existing.to_string_lossy().to_string();
        let driver = Dmx {
            groups: Some(group_by_port(vec![
                fixture("Left", &port, [1, 2, 3, 0]),
                fixture("Right", &port, [4, 5, 6, 0]),
                fixture("Gone", "/nonexistent/ttyUSB9", [1, 2, 3, 0]),
            ])),
        };
        let mut ctx =
            DetectContext::with_parts(Vec::new(), Vec::new(), crate::dmi::DmiInfo::default(), true);
        let devices = driver.detect(&mut ctx);

        assert_eq!(devices.len(), 1);
        let info = devices[0].info();
        assert_eq!(info.name, GROUP_NAME);
        assert_eq!(info.id, format!("dmx:{port}"));
        assert_eq!(info.location, format!("DMX: {port}"));
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[1].name, "Right");
        assert_eq!(info.led_count(), 2);
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("does not exist")));
    }

    #[test]
    fn a_single_fixture_gives_its_name_to_the_device() {
        let port = std::env::temp_dir().to_string_lossy().to_string();
        let driver = Dmx {
            groups: Some(group_by_port(vec![fixture("Par", &port, [1, 2, 3, 0])])),
        };
        let mut ctx =
            DetectContext::with_parts(Vec::new(), Vec::new(), crate::dmi::DmiInfo::default(), true);
        let devices = driver.detect(&mut ctx);

        assert_eq!(devices[0].info().name, "Par");
    }

    #[test]
    fn imports_openrgb_controllers() {
        let driver = Dmx { groups: None };
        let controller = OpenRgbController {
            name: "Par".into(),
            description: "DMX Device".into(),
            location: "DMX: /dev/ttyUSB0".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = driver.import_openrgb(&controller).expect("import");

        assert_eq!(config.id, "dmx:/dev/ttyUSB0");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);

        let other = OpenRgbController {
            description: "Serial LED strip".into(),
            ..controller
        };
        assert!(driver.import_openrgb(&other).is_none());
    }
}
