// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Linux sysfs LEDs (`/sys/class/leds`): RGB LEDs of phones, boards and
//! laptops, either three single-colour LEDs or one multicolour LED.
//!
//! Ported from OpenRGB 1.1 `Controllers/LinuxLEDController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `LinuxLEDControllerDetect_Linux.cpp`, `LinuxLEDController_Linux` and
//! `RGBController_LinuxLED_Linux`.
//!
//! sysfs LEDs cannot be discovered by OpenRGB either: they are listed in
//! its settings (`LinuxLEDDevices`). bootrgb reads the key `linux_led` of
//! its configuration file (the system file `/etc/bootrgb/config.json`
//! first, then the user's `~/.config/bootrgb/config.json`; the first one
//! that lists devices wins; the OpenRGB spelling `LinuxLEDDevices` is
//! accepted too), with OpenRGB's member names:
//!
//! ```json
//! {
//!   "linux_led": {
//!     "devices": [
//!       {
//!         "name": "Phone LED",
//!         "red_path": "/sys/class/leds/red/",
//!         "green_path": "/sys/class/leds/green/",
//!         "blue_path": "/sys/class/leds/blue/"
//!       },
//!       { "name": "Status LED", "rgb_path": "/sys/class/leds/rgb:status/" }
//!     ]
//!   }
//! }
//! ```
//!
//! - With `rgb_path` (a multicolour LED, kernel `led_classdev_mc`):
//!   `brightness` is set to 255 and `multi_intensity` to `"R G B"`.
//! - Otherwise all of `red_path`, `green_path` and `blue_path` are
//!   required; each channel's `brightness` gets its 0-255 value. OpenRGB
//!   writes 1 instead of 0 because "my phone LED shuts down if you set
//!   zero"; so does bootrgb.
//! - `name` defaults to `Linux LED <n>` (position in the list from 1).
//!
//! The directory paths are used with `brightness` (and `multi_intensity`)
//! appended, so they should end in `/`; bootrgb adds the slash. A path must
//! be absolute and under `/sys/` without `..`, which OpenRGB does not
//! check; bootrgb writes as root at boot and must not be steered to other
//! files by a configuration typo. An entry whose files do not exist is
//! skipped with a message (OpenRGB would create a device that writes
//! nowhere).
//!
//! Modes: OpenRGB offers only "Direct" (per-LED colours) and its
//! `DeviceUpdateMode` does nothing, so `set_mode` is `set_colors`.
//!
//! The device has one zone "RGB Light" with one LED. Id:
//! `sysfs-led:<rgb_path>` or `sysfs-led:<red>+<green>+<blue>` (paths
//! without the trailing slash). Detection only looks at the files; it
//! writes nothing.
//!
//! Core change wanted: `Config` should keep unknown top-level members when
//! the GUI saves, and `DetectContext` should hand drivers their settings,
//! so this module needs no file reading of its own. `wait_for_devices`
//! treats `sysfs-led:` ids as present at once (unknown scheme).

use std::fs::{self, OpenOptions};
use std::io::{ErrorKind, Write};
use std::path::{Component, Path, PathBuf};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "linux_led";
const SETTINGS_KEYS: [&str; 2] = ["linux_led", "LinuxLEDDevices"];
/// The description OpenRGB gives these controllers.
const OPENRGB_DESCRIPTION: &str = "Linux Sysfs LED Device";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LinuxLed)]
}

/// How the LED is driven.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Target {
    /// A multicolour LED directory.
    Multicolor(PathBuf),
    /// Three single-colour LED directories.
    Channels {
        red: PathBuf,
        green: PathBuf,
        blue: PathBuf,
    },
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct LedSpec {
    name: String,
    target: Target,
}

impl LedSpec {
    fn id(&self) -> String {
        fn trimmed(path: &Path) -> String {
            let text = path.display().to_string();
            text.trim_end_matches('/').to_string()
        }

        match &self.target {
            Target::Multicolor(dir) => format!("sysfs-led:{}", trimmed(dir)),
            Target::Channels { red, green, blue } => format!(
                "sysfs-led:{}+{}+{}",
                trimmed(red),
                trimmed(green),
                trimmed(blue)
            ),
        }
    }

    fn files(&self) -> Vec<PathBuf> {
        match &self.target {
            Target::Multicolor(dir) => {
                vec![dir.join("brightness"), dir.join("multi_intensity")]
            }
            Target::Channels { red, green, blue } => vec![
                red.join("brightness"),
                green.join("brightness"),
                blue.join("brightness"),
            ],
        }
    }
}

/// A directory path from the configuration: absolute, under `/sys/`, no
/// `..`, with a trailing slash added.
fn led_directory(text: &str) -> Option<PathBuf> {
    let path = Path::new(text.trim());

    if !path.is_absolute()
        || !path.starts_with("/sys")
        || path
            .components()
            .any(|component| matches!(component, Component::ParentDir | Component::CurDir))
    {
        return None;
    }

    // `join` of the file name later handles the slash; normalise the text
    Some(PathBuf::from(text.trim().trim_end_matches('/')))
}

fn string_member<'a>(entry: &'a Value, key: &str) -> &'a str {
    entry.get(key).and_then(Value::as_str).unwrap_or("").trim()
}

/// The entries of one settings object (`{"devices": [...]}`); problems are
/// returned as messages.
fn parse_entries(settings: &Value) -> (Vec<LedSpec>, Vec<String>) {
    let mut specs = Vec::new();
    let mut problems = Vec::new();
    let entries = settings
        .get("devices")
        .and_then(Value::as_array)
        .unwrap_or(&[]);

    for (index, entry) in entries.iter().enumerate() {
        let number = index + 1;
        let name = match string_member(entry, "name") {
            "" => format!("Linux LED {number}"),
            name => name.to_string(),
        };
        let rgb = string_member(entry, "rgb_path");

        let target = if !rgb.is_empty() {
            led_directory(rgb).map(Target::Multicolor)
        } else {
            let red = led_directory(string_member(entry, "red_path"));
            let green = led_directory(string_member(entry, "green_path"));
            let blue = led_directory(string_member(entry, "blue_path"));

            match (red, green, blue) {
                (Some(red), Some(green), Some(blue)) => Some(Target::Channels { red, green, blue }),
                _ => None,
            }
        };

        match target {
            Some(target) => specs.push(LedSpec { name, target }),
            None => problems.push(format!(
                "entry {number} (`{name}`) needs `rgb_path` or all of `red_path`, `green_path` \
                 and `blue_path`, absolute paths under /sys/"
            )),
        }
    }

    (specs, problems)
}

/// The settings object of a whole configuration file.
fn settings_of(root: &Value) -> Option<&Value> {
    SETTINGS_KEYS.iter().find_map(|key| root.get(key))
}

/// The LEDs of the first configuration file that lists some, system file
/// before the user's. Problems go to `problems`.
fn load_specs(problems: &mut Vec<String>) -> Vec<LedSpec> {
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

        let root = match json::parse(&text) {
            Ok(root) => root,
            Err(err) => {
                problems.push(format!("{}: {err}", path.display()));
                continue;
            }
        };

        if let Some(settings) = settings_of(&root) {
            let (specs, found) = parse_entries(settings);
            problems.extend(
                found
                    .into_iter()
                    .map(|line| format!("{}: {line}", path.display())),
            );

            if !specs.is_empty() {
                return specs;
            }
        }
    }

    Vec::new()
}

/// The sysfs writes that show `color`, as `(file, text)` pairs.
fn writes(target: &Target, color: Rgb) -> Vec<(PathBuf, String)> {
    match target {
        Target::Multicolor(dir) => vec![
            // `brightness` of a multicolour LED only scales the intensities
            (dir.join("brightness"), "255".to_string()),
            (
                dir.join("multi_intensity"),
                format!("{} {} {}", color.r, color.g, color.b),
            ),
        ],
        Target::Channels { red, green, blue } => {
            [(red, color.r), (green, color.g), (blue, color.b)]
                .into_iter()
                // The LED OpenRGB was written for switches off at zero
                .map(|(dir, value)| (dir.join("brightness"), value.max(1).to_string()))
                .collect()
        }
    }
}

fn write_file(path: &Path, text: &str) -> std::io::Result<()> {
    OpenOptions::new()
        .write(true)
        .open(path)?
        .write_all(text.as_bytes())
}

struct LinuxLed;

impl Driver for LinuxLed {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut problems = Vec::new();
        let specs = load_specs(&mut problems);

        for problem in problems {
            ctx.log(problem);
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for spec in specs {
            if let Some(missing) = spec.files().into_iter().find(|file| !file.exists()) {
                ctx.log(format!(
                    "`{}`: {} does not exist, skipping",
                    spec.name,
                    missing.display()
                ));
                continue;
            }

            if !ctx.claim(spec.id()) {
                continue;
            }

            devices.push(Box::new(SysfsLed::new(spec)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != OPENRGB_DESCRIPTION {
            return None;
        }

        let mut problems = Vec::new();
        let spec = load_specs(&mut problems)
            .into_iter()
            .find(|spec| spec.name == controller.name)?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(spec.id(), spec.name, colors))
    }
}

struct SysfsLed {
    info: DeviceInfo,
    target: Target,
}

impl SysfsLed {
    fn new(spec: LedSpec) -> SysfsLed {
        let location = match &spec.target {
            Target::Multicolor(dir) => dir.display().to_string(),
            Target::Channels { red, green, blue } => format!(
                "R: {}, G: {}, B: {}",
                red.display(),
                green.display(),
                blue.display()
            ),
        };

        SysfsLed {
            info: DeviceInfo {
                id: spec.id(),
                name: spec.name.clone(),
                vendor: "Linux".to_string(),
                kind: DeviceKind::LedStrip,
                location,
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("RGB Light", 1)],
            },
            target: spec.target,
        }
    }
}

impl Device for SysfsLed {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol(format!("{} takes one colour", self.info.name)))?;

        for (file, text) in writes(&self.target, color) {
            write_file(&file, &text)
                .map_err(|err| Error::io(format!("writing {}", file.display()), err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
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

    fn settings(text: &str) -> Value {
        json::parse(text).unwrap()
    }

    #[test]
    fn parses_both_kinds_of_entries() {
        let root = settings(
            r#"{ "linux_led": { "devices": [
                { "name": "Phone", "red_path": "/sys/class/leds/red/",
                  "green_path": "/sys/class/leds/green/", "blue_path": "/sys/class/leds/blue" },
                { "rgb_path": "/sys/class/leds/rgb:status/" }
            ] } }"#,
        );
        let (specs, problems) = parse_entries(settings_of(&root).unwrap());

        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(specs.len(), 2);
        assert_eq!(specs[0].name, "Phone");
        assert_eq!(
            specs[0].id(),
            "sysfs-led:/sys/class/leds/red+/sys/class/leds/green+/sys/class/leds/blue"
        );
        assert_eq!(specs[1].name, "Linux LED 2");
        assert_eq!(specs[1].id(), "sysfs-led:/sys/class/leds/rgb:status");
    }

    #[test]
    fn accepts_the_openrgb_key_and_rejects_bad_paths() {
        let root = settings(
            r#"{ "LinuxLEDDevices": { "devices": [
                { "name": "a", "rgb_path": "/etc/" },
                { "name": "b", "rgb_path": "/sys/class/../../etc/" },
                { "name": "c", "red_path": "/sys/class/leds/r/" },
                { "name": "d", "rgb_path": "leds/rgb/" }
            ] } }"#,
        );
        let (specs, problems) = parse_entries(settings_of(&root).unwrap());

        assert!(specs.is_empty());
        assert_eq!(problems.len(), 4);
    }

    #[test]
    fn multicolor_writes_full_brightness_and_intensity() {
        let target = Target::Multicolor(PathBuf::from("/sys/class/leds/rgb:status"));

        assert_eq!(
            writes(&target, Rgb::new(1, 2, 3)),
            [
                (
                    PathBuf::from("/sys/class/leds/rgb:status/brightness"),
                    "255".to_string()
                ),
                (
                    PathBuf::from("/sys/class/leds/rgb:status/multi_intensity"),
                    "1 2 3".to_string()
                ),
            ]
        );
    }

    #[test]
    fn channels_never_write_zero() {
        let target = Target::Channels {
            red: PathBuf::from("/sys/class/leds/r"),
            green: PathBuf::from("/sys/class/leds/g"),
            blue: PathBuf::from("/sys/class/leds/b"),
        };
        let texts: Vec<String> = writes(&target, Rgb::new(0, 200, 255))
            .into_iter()
            .map(|(_, text)| text)
            .collect();

        assert_eq!(texts, ["1", "200", "255"]);
    }

    #[test]
    fn device_info_and_import() {
        let root = settings(
            r#"{ "linux_led": { "devices": [ { "name": "Bar", "rgb_path": "/sys/class/leds/x/" } ] } }"#,
        );
        let (specs, _) = parse_entries(settings_of(&root).unwrap());
        let led = SysfsLed::new(specs[0].clone());

        assert_eq!(led.info().led_count(), 1);
        assert_eq!(led.info().kind, DeviceKind::LedStrip);
        assert_eq!(led.info().location, "/sys/class/leds/x");
    }

    #[test]
    fn direct_is_the_only_mode_and_writes_like_set_colors() {
        use crate::mode::check_modes;

        let dir =
            std::env::temp_dir().join(format!("bootrgb-linux-led-mode-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("brightness"), "0").unwrap();
        fs::write(dir.join("multi_intensity"), "0 0 0").unwrap();
        let spec = LedSpec {
            name: "Test".to_string(),
            target: Target::Multicolor(dir.clone()),
        };
        let mut led = SysfsLed::new(spec);
        let modes = led.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        led.set_mode(0, &modes[0].defaults, &[Rgb::new(4, 5, 6)])
            .unwrap();
        assert_eq!(
            fs::read_to_string(dir.join("multi_intensity")).unwrap(),
            "4 5 6"
        );
        assert_eq!(fs::read_to_string(dir.join("brightness")).unwrap(), "255");
        assert!(led.set_mode(1, &modes[0].defaults, &[]).is_err());

        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn writes_go_to_real_files_only_when_they_exist() {
        let base = std::env::temp_dir();
        let base = if base.is_absolute() {
            base
        } else {
            PathBuf::from("/tmp")
        };
        let dir = base.join(format!("bootrgb-linux-led-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let file = dir.join("brightness");
        fs::write(&file, "0").unwrap();

        write_file(&file, "42").unwrap();
        assert_eq!(fs::read_to_string(&file).unwrap(), "42");
        assert!(write_file(&dir.join("missing"), "1").is_err());
        assert!(!dir.join("missing").exists());

        fs::remove_dir_all(&dir).unwrap();
    }
}
