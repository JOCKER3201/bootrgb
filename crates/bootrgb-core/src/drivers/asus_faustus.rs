// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS TUF laptop keyboard backlight through the out-of-tree `faustus`
//! kernel driver (sysfs attributes under
//! `/sys/devices/platform/faustus/kbbl`).
//!
//! Ported from OpenRGB 1.1 `Controllers/FaustusController`
//! (`RGBController_Faustus_Linux`, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB). One detector,
//! `REGISTER_DETECTOR("Faustus", ...)`.
//!
//! # Detection
//!
//! The directory must exist and contain all six attributes `kbbl_red`,
//! `kbbl_green`, `kbbl_blue`, `kbbl_mode`, `kbbl_flags` and `kbbl_set`.
//! Detection only lists the directory; nothing is written.
//!
//! # Writing a colour
//!
//! As OpenRGB's `DeviceUpdateLEDs`, in this order, each value in lower-case
//! hexadecimal without a prefix: `kbbl_red`, `kbbl_green`, `kbbl_blue` (the
//! colour), `kbbl_mode` = 0 (Static), `kbbl_flags` = 0x2a ("all of them":
//! mode, colour and speed) and `kbbl_set` = 2, which applies the settings.
//! The value 2 is what OpenRGB writes on every live update, so it is the
//! driver's non-persistent "set"; the speed attribute is never written.
//!
//! The keyboard has one zone with one LED. The device kind is `Keyboard`
//! (OpenRGB: laptop). OpenRGB's udev rule that makes the attributes
//! world-writable is not needed: bootrgb runs as root.
//!
//! # Modes
//!
//! The four modes of `RGBController_Faustus_Linux` (Static, Breathing, Color
//! Cycle, Strobe; there is no Direct mode). Selecting one is OpenRGB's
//! `DeviceUpdateMode()`, which is `DeviceUpdateLEDs()`: the same six writes
//! as a colour, with `kbbl_mode` set to the mode's value and the LED colour
//! in `kbbl_red`/`kbbl_green`/`kbbl_blue` (also for Color Cycle, as OpenRGB
//! does). Like OpenRGB, the speed is never written (the `kbbl_speed`
//! attribute stays untouched), so the Breathing and Color Cycle speed
//! settings have no effect. No mode has OpenRGB's automatic-save flag.

use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const BASE_PATH: &str = "/sys/devices/platform/faustus/kbbl";
const ATTRIBUTES: [&str; 6] = [
    "kbbl_red",
    "kbbl_green",
    "kbbl_blue",
    "kbbl_mode",
    "kbbl_flags",
    "kbbl_set",
];

const MODE_STATIC: u32 = 0;
const MODE_BREATHING: u32 = 1;
const MODE_COLOR_CYCLE: u32 = 2;
const MODE_STROBE: u32 = 3;

const SPEED_SLOWEST: u32 = 0;
const SPEED_NORMAL: u32 = 1;
const SPEED_FASTEST: u32 = 2;

const FLAGS_ALL: u32 = 0x2a;
const SET_APPLY: u32 = 2;

const DEVICE_NAME: &str = "ASUS TUF Laptop Keyboard";
const DEVICE_ID: &str = "platform:faustus:kbbl";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Faustus {
        base: PathBuf::from(BASE_PATH),
    })]
}

/// Where attribute values go, so the sequence can be tested.
trait Sink: Send {
    fn write_attribute(&mut self, name: &str, value: &str) -> std::io::Result<()>;
}

struct SysfsSink {
    base: PathBuf,
}

impl Sink for SysfsSink {
    fn write_attribute(&mut self, name: &str, value: &str) -> std::io::Result<()> {
        let mut file = OpenOptions::new()
            .write(true)
            .truncate(true)
            .open(self.base.join(name))?;
        file.write_all(value.as_bytes())
    }
}

/// The modes of `RGBController_Faustus_Linux`, in OpenRGB's order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Static", MODE_STATIC).with_per_led_colors(),
        ModeInfo::new("Breathing", MODE_BREATHING)
            .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
            .with_per_led_colors(),
        ModeInfo::new("Color Cycle", MODE_COLOR_CYCLE).with_speed(
            SPEED_SLOWEST,
            SPEED_FASTEST,
            SPEED_NORMAL,
        ),
        ModeInfo::new("Strobe", MODE_STROBE).with_per_led_colors(),
    ]
}

/// The attribute writes for one colour in `mode`, in OpenRGB's order.
fn attribute_writes(color: Rgb, mode: u32) -> [(&'static str, String); 6] {
    [
        (ATTRIBUTES[0], format!("{:x}", color.r)),
        (ATTRIBUTES[1], format!("{:x}", color.g)),
        (ATTRIBUTES[2], format!("{:x}", color.b)),
        (ATTRIBUTES[3], format!("{mode:x}")),
        (ATTRIBUTES[4], format!("{FLAGS_ALL:x}")),
        (ATTRIBUTES[5], format!("{SET_APPLY:x}")),
    ]
}

/// True when `names` contains every required attribute.
fn has_all_attributes<'a>(names: impl IntoIterator<Item = &'a str>) -> bool {
    let found: Vec<&str> = names.into_iter().collect();
    ATTRIBUTES.iter().all(|attribute| found.contains(attribute))
}

struct FaustusDevice {
    info: DeviceInfo,
    sink: Box<dyn Sink>,
}

impl FaustusDevice {
    fn new(base: &Path, sink: Box<dyn Sink>, driver: &str) -> FaustusDevice {
        FaustusDevice {
            info: DeviceInfo {
                id: DEVICE_ID.to_string(),
                name: DEVICE_NAME.to_string(),
                vendor: "ASUS".to_string(),
                kind: DeviceKind::Keyboard,
                location: base.display().to_string(),
                driver: driver.to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard Backlight zone", 1)],
            },
            sink,
        }
    }
}

impl FaustusDevice {
    /// OpenRGB's `DeviceUpdateLEDs` with `active_mode` = `mode`.
    fn write_mode(&mut self, mode: u32, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        for (name, value) in attribute_writes(color, mode) {
            self.sink
                .write_attribute(name, &value)
                .map_err(|err| Error::io(format!("faustus {name}"), err))?;
        }

        Ok(())
    }
}

impl Device for FaustusDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.write_mode(MODE_STATIC, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .get(index)
            .map(|mode| mode.value)
            .ok_or_else(|| Error::unsupported(format!("faustus: no mode {index}")))?;
        self.write_mode(mode, colors)
    }
}

struct Faustus {
    base: PathBuf,
}

impl Driver for Faustus {
    fn name(&self) -> &'static str {
        "asus_faustus"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let Ok(entries) = fs::read_dir(&self.base) else {
            return Vec::new();
        };
        let names: Vec<String> = entries
            .filter_map(Result::ok)
            .map(|entry| entry.file_name().to_string_lossy().into_owned())
            .collect();

        if !has_all_attributes(names.iter().map(String::as_str)) {
            ctx.log(format!(
                "{} exists but lacks some of the six kbbl attributes",
                self.base.display()
            ));
            return Vec::new();
        }

        if !ctx.claim(self.base.display().to_string()) {
            return Vec::new();
        }

        ctx.log(format!("keyboard backlight at {}", self.base.display()));
        vec![Box::new(FaustusDevice::new(
            &self.base,
            Box::new(SysfsSink {
                base: self.base.clone(),
            }),
            self.name(),
        ))]
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import(controller)
    }
}

fn import(controller: &OpenRgbController) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.len() != 1 {
        return None;
    }

    Some(DeviceConfig::new(
        DEVICE_ID,
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::sync::{Arc, Mutex};

    type Log = Arc<Mutex<Vec<(String, String)>>>;

    struct Fake(Log);

    impl Sink for Fake {
        fn write_attribute(&mut self, name: &str, value: &str) -> std::io::Result<()> {
            self.0
                .lock()
                .unwrap()
                .push((name.to_string(), value.to_string()));
            Ok(())
        }
    }

    #[test]
    fn writes_in_openrgb_order() {
        let log = Log::default();
        let mut device = FaustusDevice::new(
            Path::new(BASE_PATH),
            Box::new(Fake(log.clone())),
            "asus_faustus",
        );

        assert_eq!(device.info().led_count(), 1);
        assert_eq!(device.info().kind, DeviceKind::Keyboard);

        device.set_colors(&[Rgb::new(255, 0, 10)]).unwrap();

        let expected: Vec<(String, String)> = [
            ("kbbl_red", "ff"),
            ("kbbl_green", "0"),
            ("kbbl_blue", "a"),
            ("kbbl_mode", "0"),
            ("kbbl_flags", "2a"),
            ("kbbl_set", "2"),
        ]
        .iter()
        .map(|(name, value)| (name.to_string(), value.to_string()))
        .collect();
        assert_eq!(*log.lock().unwrap(), expected);
    }

    fn written(log: &Log) -> Vec<(String, String)> {
        std::mem::take(&mut *log.lock().unwrap())
    }

    fn device(log: &Log) -> FaustusDevice {
        FaustusDevice::new(
            Path::new(BASE_PATH),
            Box::new(Fake(log.clone())),
            "asus_faustus",
        )
    }

    #[test]
    fn modes_follow_openrgb() {
        let device = device(&Log::default());
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Static", "Breathing", "Color Cycle", "Strobe"]);
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 1, 2, 3]
        );

        assert!(!modes[0].has_speed());
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(modes[1].has_speed());
        assert_eq!(
            (
                modes[1].speed_min,
                modes[1].speed_max,
                modes[1].defaults.speed
            ),
            (0, 2, 1)
        );
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn set_mode_writes_the_mode_value() {
        let log = Log::default();
        let mut device = device(&log);
        let modes = device.modes();
        let color = [Rgb::new(16, 32, 48)];

        for (index, mode) in modes.iter().enumerate() {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            device.set_mode(index, &settings, &color).unwrap();

            let expected: Vec<(String, String)> = [
                ("kbbl_red", "10".to_string()),
                ("kbbl_green", "20".to_string()),
                ("kbbl_blue", "30".to_string()),
                ("kbbl_mode", format!("{:x}", mode.value)),
                ("kbbl_flags", "2a".to_string()),
                ("kbbl_set", "2".to_string()),
            ]
            .into_iter()
            .map(|(name, value)| (name.to_string(), value))
            .collect();
            assert_eq!(written(&log), expected, "{}", mode.name);
        }

        assert!(device
            .set_mode(4, &ModeSettings::default(), &color)
            .is_err());
        assert!(written(&log).is_empty());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let log = Log::default();
        let color = [Rgb::new(16, 32, 48)];

        let mut fresh = device(&log);
        fresh.set_colors(&color).unwrap();
        let expected = written(&log);

        for index in 1..device(&log).modes().len() {
            let mut device = device(&log);
            let mode = device.modes()[index].clone();
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            device.set_mode(index, &settings, &color).unwrap();
            written(&log);

            // Every write carries the mode register, so the static mode is
            // selected again with the colour
            device.set_colors(&color).unwrap();
            assert_eq!(written(&log), expected, "{}", mode.name);
        }
    }

    #[test]
    fn speed_is_not_written() {
        let log = Log::default();
        let mut device = device(&log);
        let mode = device.modes()[1].clone();
        let settings = mode.settings(&ModeChoice {
            name: mode.name.clone(),
            speed: Some(SPEED_FASTEST),
            ..ModeChoice::default()
        });
        assert_eq!(settings.speed, SPEED_FASTEST);

        device.set_mode(1, &settings, &[Rgb::WHITE]).unwrap();
        assert!(written(&log)
            .iter()
            .all(|(name, _)| name != "kbbl_speed" && ATTRIBUTES.contains(&name.as_str())));
    }

    #[test]
    fn needs_all_six_attributes() {
        assert!(has_all_attributes(ATTRIBUTES));
        assert!(has_all_attributes(
            ATTRIBUTES.iter().copied().chain(["kbbl_speed", "power"])
        ));
        assert!(!has_all_attributes(ATTRIBUTES.iter().copied().take(5)));
        assert!(!has_all_attributes([]));
    }

    #[test]
    fn imports_the_keyboard() {
        let controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = import(&controller).unwrap();

        assert_eq!(config.id, "platform:faustus:kbbl");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);

        let mut other = controller.clone();
        other.name = "Other".into();
        assert!(import(&other).is_none());
    }
}
