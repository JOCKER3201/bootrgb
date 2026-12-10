// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS TUF laptop keyboard backlight through the kernel's `asus-nb-wmi`
//! LED class device (`asus::kbd_backlight`).
//!
//! Ported from OpenRGB release 1.1, `Controllers/AsusTUFLaptopController`
//! (the `_Linux` files). The `_Windows` files talk to the ASUS ACPI WMI
//! interface and are not ported (Windows only).
//!
//! # Detection
//!
//! OpenRGB's detector registers one controller when
//! `/sys/devices/platform/asus-nb-wmi/leds/asus::kbd_backlight/kbd_rgb_mode`
//! exists (kernel 6.1 or newer with TUF RGB support). Detection here is the
//! same existence check; nothing is read or written. The device id is
//! `sysfs:asus-nb-wmi:kbd_backlight`.
//!
//! # Writing colours
//!
//! The whole keyboard is one LED. OpenRGB's "Direct" mode writes, in this
//! order:
//!
//! 1. `kbd_rgb_mode`: `<save> <mode> <red> <green> <blue> <speed>` with
//!    `save = 0`, `mode = 0` (static) and `speed = 0`, as a single
//!    `write(2)`. `save = 0` keeps the setting volatile.
//! 2. `brightness`: the maximum level 3, OpenRGB's default for Direct mode.
//!    The keyboard level is a kernel LED-class setting, not a firmware
//!    flash write; it overrides a dimmed level so the colour is visible.
//!
//! # Lighting modes
//!
//! The five modes of OpenRGB's `RGBController_AsusTUFLaptop_Linux`, in its
//! order: Direct (value 4), Static (0), Breathing (1), Spectrum Cycle (2)
//! and Flashing (0x0A). Every mode has a brightness 0..=3 (default 3); the
//! two moving ones have a speed 0..=2 (default 1). `set_mode` sends what
//! OpenRGB's `DeviceUpdateLEDs()` sends: the `kbd_rgb_mode` line
//! `<save> <mode> <red> <green> <blue> <speed>` (the speed only for
//! Breathing and Spectrum Cycle, else 0), then the `brightness` level.
//! The keyboard is one LED, so the colour is its per-LED colour; Spectrum
//! Cycle sends it too, as OpenRGB does, and the firmware ignores it.
//!
//! Deviation from OpenRGB, on the safe side: OpenRGB sends `save = 1` for
//! every mode except Direct, which makes the firmware keep the effect
//! across power cycles. `save` is always 0 here, so the effects only run
//! until the next boot or until another tool changes them.

use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const BASE_PATH: &str = "/sys/devices/platform/asus-nb-wmi/leds/asus::kbd_backlight";
const MODE_FILE: &str = "kbd_rgb_mode";
const BRIGHTNESS_FILE: &str = "brightness";

/// `ASUS_KBD_BACKLIGHT_BRIGHTNESS_MIN`, `_MAX` and the default
/// (`ASUS_KBD_BACKLIGHT_BRIGHTNESS`, the highest level).
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 3;
const BRIGHTNESS: u32 = 3;

/// `ASUS_KBD_BACKLIGHT_SPEED_MIN`, `_MAX` and the default.
const SPEED_MIN: u32 = 0;
const SPEED_MAX: u32 = 2;
const SPEED: u32 = 1;

/// The `kbd_rgb_mode` mode numbers; "Direct" (4) is sent as static.
const MODE_STATIC: u32 = 0;
const MODE_BREATHING: u32 = 1;
const MODE_SPECTRUM_CYCLE: u32 = 2;
const MODE_DIRECT: u32 = 4;
const MODE_FLASHING: u32 = 0x0A;

const DEVICE_ID: &str = "sysfs:asus-nb-wmi:kbd_backlight";
const DEVICE_NAME: &str = "ASUS TUF Laptop Keyboard";
const VENDOR: &str = "ASUS";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsusTufLaptop {
        base: PathBuf::from(BASE_PATH),
    })]
}

/// The `kbd_rgb_mode` line of OpenRGB's `SendUpdate`:
/// `save mode red green blue speed`, with `save` always 0 (volatile).
fn mode_line(mode: u8, color: Rgb, speed: u8) -> String {
    format!("0 {mode} {} {} {} {speed}", color.r, color.g, color.b)
}

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS);

    vec![
        brightness(ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()),
        brightness(ModeInfo::new("Static", MODE_STATIC).with_per_led_colors()),
        brightness(
            ModeInfo::new("Breathing", MODE_BREATHING)
                .with_speed(SPEED_MIN, SPEED_MAX, SPEED)
                .with_per_led_colors(),
        ),
        brightness(
            ModeInfo::new("Spectrum Cycle", MODE_SPECTRUM_CYCLE)
                .with_speed(SPEED_MIN, SPEED_MAX, SPEED),
        ),
        brightness(ModeInfo::new("Flashing", MODE_FLASHING).with_per_led_colors()),
    ]
}

fn write_attribute(path: &Path, text: &str) -> Result<(), Error> {
    let mut file = OpenOptions::new()
        .write(true)
        .open(path)
        .map_err(|source| Error::io(format!("opening {}", path.display()), source))?;

    // One write(2): sysfs attributes parse each write as a whole.
    file.write_all(text.as_bytes())
        .map_err(|source| Error::io(format!("writing {}", path.display()), source))
}

struct AsusTufLaptop {
    base: PathBuf,
}

impl Driver for AsusTufLaptop {
    fn name(&self) -> &'static str {
        "asus_tuf_laptop"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mode_path = self.base.join(MODE_FILE);

        if !mode_path.exists() {
            return Vec::new();
        }

        if !ctx.claim(mode_path.display().to_string()) {
            return Vec::new();
        }

        vec![Box::new(AsusKeyboard {
            info: DeviceInfo {
                id: DEVICE_ID.to_string(),
                name: DEVICE_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: self.base.display().to_string(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard Backlight zone", 1)],
            },
            base: self.base.clone(),
        })]
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != DEVICE_NAME || controller.vendor != VENDOR {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.len() != 1 {
            return None;
        }

        Some(DeviceConfig::new(DEVICE_ID, DEVICE_NAME, colors))
    }
}

struct AsusKeyboard {
    info: DeviceInfo,
    base: PathBuf,
}

impl AsusKeyboard {
    /// OpenRGB's `DeviceUpdateLEDs()`: the mode line, then the brightness.
    fn send(&self, mode: u8, color: Rgb, speed: u8, brightness: u32) -> Result<(), Error> {
        write_attribute(&self.base.join(MODE_FILE), &mode_line(mode, color, speed))?;
        write_attribute(&self.base.join(BRIGHTNESS_FILE), &brightness.to_string())
    }
}

impl Device for AsusKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors
            .first()
            .copied()
            .ok_or_else(|| Error::protocol("no colour given for the keyboard backlight"))?;

        self.send(MODE_STATIC as u8, color, 0, BRIGHTNESS)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;
        // OpenRGB always sends the LED's colour, whatever the colour mode.
        let color = colors
            .first()
            .copied()
            .ok_or_else(|| Error::protocol("no colour given for the keyboard backlight"))?;

        // Direct is the static mode without saving; the speed only counts
        // for Breathing and Spectrum Cycle.
        let value = if mode.value == MODE_DIRECT {
            MODE_STATIC
        } else {
            mode.value
        };
        let speed = if matches!(mode.value, MODE_BREATHING | MODE_SPECTRUM_CYCLE) {
            settings.speed
        } else {
            0
        };

        self.send(value as u8, color, speed as u8, settings.brightness)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::mode::{check_modes, ColorMode};
    use std::fs;

    fn scratch_dir(label: &str) -> PathBuf {
        // Inside the cargo target directory; $TMPDIR may be unusable.
        let exe = std::env::current_exe().expect("test executable path");
        let dir = exe
            .parent()
            .expect("target directory")
            .join(format!("asus_tuf_laptop_{label}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create scratch directory");
        dir
    }

    fn context() -> DetectContext {
        DetectContext::with_parts(Vec::new(), Vec::new(), DmiInfo::default(), true)
    }

    #[test]
    fn mode_line_matches_openrgb_send_update() {
        // save=0 mode=0 red green blue speed=0
        assert_eq!(mode_line(0, Rgb::new(255, 128, 1), 0), "0 0 255 128 1 0");
        assert_eq!(mode_line(0, Rgb::BLACK, 0), "0 0 0 0 0 0");
        assert_eq!(mode_line(1, Rgb::new(1, 2, 3), 2), "0 1 1 2 3 2");
    }

    fn keyboard(label: &str) -> (Box<dyn Device>, PathBuf) {
        let dir = scratch_dir(label);
        fs::write(dir.join(MODE_FILE), "").unwrap();
        fs::write(dir.join(BRIGHTNESS_FILE), "").unwrap();

        let driver = AsusTufLaptop { base: dir.clone() };
        let mut devices = driver.detect(&mut context());
        (devices.remove(0), dir)
    }

    fn settings_for(device: &dyn Device, name: &str) -> (usize, ModeSettings) {
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].settings(&Default::default()))
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Breathing",
                "Spectrum Cycle",
                "Flashing"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [4, 0, 1, 2, 0x0A]);

        for mode in &modes {
            assert!(mode.has_brightness());
            assert_eq!((mode.brightness_min, mode.brightness_max), (0, 3));
            assert_eq!(mode.defaults.brightness, 3);
            assert!(!mode.saves_automatically());
        }
        assert!(modes[2].has_speed() && modes[3].has_speed());
        assert!(!modes[0].has_speed() && !modes[1].has_speed() && !modes[4].has_speed());
        assert_eq!(modes[3].defaults.speed, 1);
        assert_eq!(modes[3].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn modes_send_the_openrgb_line_without_saving() {
        let (mut device, dir) = keyboard("modes");
        let colors = [Rgb::new(10, 20, 30)];
        let read = |name: &str| fs::read_to_string(dir.join(name)).unwrap();

        // Direct: static, speed 0, brightness from the settings.
        let (index, mut settings) = settings_for(device.as_ref(), "Direct");
        settings.brightness = 2;
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(read(MODE_FILE), "0 0 10 20 30 0");
        assert_eq!(read(BRIGHTNESS_FILE), "2");

        // Static ignores the speed field.
        let (index, mut settings) = settings_for(device.as_ref(), "Static");
        settings.speed = 2;
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(read(MODE_FILE), "0 0 10 20 30 0");
        assert_eq!(read(BRIGHTNESS_FILE), "3");

        // Breathing: mode 1 with the speed.
        let (index, mut settings) = settings_for(device.as_ref(), "Breathing");
        settings.speed = 2;
        settings.brightness = 1;
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(read(MODE_FILE), "0 1 10 20 30 2");
        assert_eq!(read(BRIGHTNESS_FILE), "1");

        // Spectrum Cycle: mode 2, speed, the per-LED colour goes along.
        let (index, settings) = settings_for(device.as_ref(), "Spectrum Cycle");
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(read(MODE_FILE), "0 2 10 20 30 1");

        // Flashing: mode 0x0A = 10, no speed.
        let (index, settings) = settings_for(device.as_ref(), "Flashing");
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(read(MODE_FILE), "0 10 10 20 30 0");

        assert!(device.set_mode(5, &settings, &colors).is_err());
        assert!(device.set_mode(index, &settings, &[]).is_err());
        assert!(device.zone_modes(0).is_empty());

        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let (mut device, dir) = keyboard("colors_after_mode");
        let read = |name: &str| fs::read_to_string(dir.join(name)).unwrap();
        let colors = [Rgb::new(10, 20, 30)];

        for name in ["Breathing", "Spectrum Cycle", "Flashing"] {
            let (index, mut settings) = settings_for(device.as_ref(), name);
            settings.speed = 2;
            settings.brightness = 1;
            device.set_mode(index, &settings, &colors).unwrap();
            assert_ne!(read(MODE_FILE), "0 0 10 20 30 0", "{name}");

            // Static (mode 0, speed 0) at full brightness, as on a fresh
            // device; a sysfs attribute holds the last write only, a plain
            // file keeps the tail of a longer earlier one
            fs::write(dir.join(MODE_FILE), "").unwrap();
            device.set_colors(&colors).unwrap();
            assert_eq!(read(MODE_FILE), "0 0 10 20 30 0", "{name}");
            assert_eq!(read(BRIGHTNESS_FILE), "3", "{name}");
        }

        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn detects_only_when_the_attribute_exists() {
        let dir = scratch_dir("detect");
        let driver = AsusTufLaptop { base: dir.clone() };

        assert!(driver.detect(&mut context()).is_empty());

        fs::write(dir.join(MODE_FILE), "").unwrap();
        let devices = driver.detect(&mut context());

        assert_eq!(devices.len(), 1);
        let info = devices[0].info();
        assert_eq!(info.id, "sysfs:asus-nb-wmi:kbd_backlight");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.led_count(), 1);

        // A second driver run in the same context must not find it again.
        let mut ctx = context();
        assert_eq!(driver.detect(&mut ctx).len(), 1);
        assert!(driver.detect(&mut ctx).is_empty());

        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn writes_colour_then_brightness() {
        let dir = scratch_dir("write");
        fs::write(dir.join(MODE_FILE), "").unwrap();
        fs::write(dir.join(BRIGHTNESS_FILE), "").unwrap();

        let driver = AsusTufLaptop { base: dir.clone() };
        let mut devices = driver.detect(&mut context());
        devices[0].set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        assert_eq!(
            fs::read_to_string(dir.join(MODE_FILE)).unwrap(),
            "0 0 1 2 3 0"
        );
        assert_eq!(fs::read_to_string(dir.join(BRIGHTNESS_FILE)).unwrap(), "3");
        assert!(devices[0].set_colors(&[]).is_err());

        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let driver = AsusTufLaptop {
            base: PathBuf::from(BASE_PATH),
        };
        let controller = OpenRgbController {
            name: DEVICE_NAME.to_string(),
            vendor: VENDOR.to_string(),
            colors: vec![Rgb::new(9, 8, 7)],
            ..OpenRgbController::default()
        };
        let config = driver.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, DEVICE_ID);
        assert_eq!(config.colors, vec![Rgb::new(9, 8, 7)]);

        let other = OpenRgbController {
            name: "Something else".to_string(),
            ..controller
        };
        assert!(driver.import_openrgb(&other).is_none());
    }
}
