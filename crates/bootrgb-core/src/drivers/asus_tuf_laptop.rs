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
//!    `write(2)`. `save = 0` keeps the setting volatile; OpenRGB only
//!    sends `save = 1` for its non-Direct modes, which this driver never
//!    uses.
//! 2. `brightness`: the maximum level 3, OpenRGB's default for Direct mode.
//!    The keyboard level is a kernel LED-class setting, not a firmware
//!    flash write; it overrides a dimmed level so the colour is visible.
//!
//! OpenRGB's other modes (Breathing, Spectrum Cycle, Flashing) are not
//! exposed: a boot colour tool only needs the static colour.

use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;

const BASE_PATH: &str = "/sys/devices/platform/asus-nb-wmi/leds/asus::kbd_backlight";
const MODE_FILE: &str = "kbd_rgb_mode";
const BRIGHTNESS_FILE: &str = "brightness";

/// `ASUS_KBD_BACKLIGHT_BRIGHTNESS`, the highest level (`..._MAX`).
const BRIGHTNESS: u8 = 3;

const DEVICE_ID: &str = "sysfs:asus-nb-wmi:kbd_backlight";
const DEVICE_NAME: &str = "ASUS TUF Laptop Keyboard";
const VENDOR: &str = "ASUS";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsusTufLaptop {
        base: PathBuf::from(BASE_PATH),
    })]
}

/// The `kbd_rgb_mode` line of OpenRGB's `SendUpdate` for a volatile static
/// colour: `save mode red green blue speed`.
fn mode_line(color: Rgb) -> String {
    format!("0 0 {} {} {} 0", color.r, color.g, color.b)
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

impl Device for AsusKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors
            .first()
            .copied()
            .ok_or_else(|| Error::protocol("no colour given for the keyboard backlight"))?;

        write_attribute(&self.base.join(MODE_FILE), &mode_line(color))?;
        write_attribute(&self.base.join(BRIGHTNESS_FILE), &BRIGHTNESS.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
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
        assert_eq!(mode_line(Rgb::new(255, 128, 1)), "0 0 255 128 1 0");
        assert_eq!(mode_line(Rgb::BLACK), "0 0 0 0 0 0");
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
