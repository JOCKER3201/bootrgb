// SPDX-License-Identifier: GPL-2.0-or-later
//
//! AOC AGON AMM700 RGB mousemat.
//!
//! Ported from OpenRGB release 1.1 `Controllers/AOCMousematController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectAOCMousematControllers`, the feature report of
//! `AOCMousematController::SendPacket` and the single "Mousemat" LED of
//! `RGBController_AOCMousemat`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IPU`: vendor 0x3938,
//! product 0x1162, USB interface 1, usage page 0xFF19, usage 0xFF19.
//! Detection only opens the node; it writes nothing.
//!
//! `set_colors` sends OpenRGB's "Direct" mode, a 32 byte feature report
//! (report id 0x20) with the static single-colour effect, brightness 3
//! (maximum), speed 2 and clockwise direction. The lighting modes are
//! those of `RGBController_AOCMousemat` (Direct, Spectrum Cycle, Breathing,
//! Flashing, Wave, Rainbow Wave); each is the same feature report with the
//! mode, brightness, speed, direction and the LED colour filled in. The
//! mousemat has one LED and no save command.
//!
//! Device id: `hid:3938:1162:<serial or port path>`.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "aoc_mousemat";
const DEVICE_NAME: &str = "AOC AGON AMM700";
const VENDOR: &str = "AOC";
const ZONE_NAME: &str = "Mousemat";

const VENDOR_ID: u16 = 0x3938;
const PRODUCT_ID: u16 = 0x1162;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF19;
const USAGE: u16 = 0xFF19;

const REPORT_LEN: usize = 32;
const REPORT_ID: u8 = 0x20;

/// `AOC_MOUSEMAT_MODE_STATIC_SINGLE_COLOR`.
const MODE_STATIC: u8 = 0x00;
/// `AOC_MOUSEMAT_MODE_STATIC_RANDOM`.
const MODE_STATIC_RANDOM: u32 = 0x80;
/// `AOC_MOUSEMAT_MODE_BREATHING_SINGLE_COLOR`.
const MODE_BREATHING: u32 = 0x01;
/// `AOC_MOUSEMAT_MODE_BREATHING_RANDOM`.
const MODE_BREATHING_RANDOM: u32 = 0x81;
/// `AOC_MOUSEMAT_MODE_BLINK_SINGLE_COLOR`.
const MODE_BLINK: u32 = 0x02;
/// `AOC_MOUSEMAT_MODE_BLINK_RANDOM`.
const MODE_BLINK_RANDOM: u32 = 0x82;
/// `AOC_MOUSEMAT_MODE_WAVE_SINGLE_COLOR`.
const MODE_WAVE: u32 = 0x03;
/// `AOC_MOUSEMAT_MODE_WAVE_RANDOM`.
const MODE_WAVE_RANDOM: u32 = 0x83;

const SPEED_SLOW: u32 = 0x03;
const SPEED_MEDIUM: u32 = 0x02;
const SPEED_FAST: u32 = 0x01;

const BRIGHTNESS_OFF: u32 = 0x00;
const BRIGHTNESS_HIGH: u32 = 0x03;

const DIRECTION_CLOCKWISE: u8 = 0x00;
const DIRECTION_COUNTERCLOCKWISE: u8 = 0x01;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AocMousematDriver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// `AOCMousematController::SendPacket`.
fn report(mode: u8, brightness: u8, speed: u8, direction: u8, color: Rgb) -> [u8; REPORT_LEN] {
    let mut buffer = [0u8; REPORT_LEN];

    buffer[0x00] = REPORT_ID;
    buffer[0x01] = brightness;
    buffer[0x02] = speed;
    buffer[0x03] = direction;
    buffer[0x04] = 0x01;
    buffer[0x05] = mode;
    buffer[0x06] = color.r;
    buffer[0x07] = color.g;
    buffer[0x08] = color.b;
    buffer[0x09] = 0xFF;
    buffer[0x0C] = 0xFF;
    buffer[0x0D] = 0x3F;
    buffer[0x0F] = 0xFF;
    buffer[0x10] = 0xFF;
    buffer[0x13] = 0xFF;
    buffer[0x17] = 0xFF;
    buffer[0x19] = 0xFF;
    buffer[0x1A] = 0xFF;
    buffer[0x1B] = 0xFF;
    buffer[0x1D] = 0xFF;
    buffer[0x1E] = 0x32;
    buffer[0x1F] = 0x32;
    buffer
}

fn direct_report(color: Rgb) -> [u8; REPORT_LEN] {
    report(
        MODE_STATIC,
        BRIGHTNESS_HIGH as u8,
        SPEED_MEDIUM as u8,
        DIRECTION_CLOCKWISE,
        color,
    )
}

/// The `RGBController_AOCMousemat` constructor: every mode has brightness,
/// all but "Direct" run in the firmware.
fn mode_list() -> Vec<ModeInfo> {
    let timed = |mode: ModeInfo| {
        mode.with_brightness(BRIGHTNESS_OFF, BRIGHTNESS_HIGH, BRIGHTNESS_HIGH)
            .with_speed(SPEED_SLOW, SPEED_FAST, SPEED_MEDIUM)
    };

    vec![
        ModeInfo::new("Direct", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_brightness(BRIGHTNESS_OFF, BRIGHTNESS_HIGH, BRIGHTNESS_HIGH),
        timed(ModeInfo::new("Spectrum Cycle", MODE_STATIC_RANDOM).with_random_colors()),
        timed(
            ModeInfo::new("Breathing", MODE_BREATHING)
                .with_per_led_colors()
                .with_random_colors(),
        ),
        timed(
            ModeInfo::new("Flashing", MODE_BLINK)
                .with_per_led_colors()
                .with_random_colors(),
        ),
        timed(
            ModeInfo::new("Wave", MODE_WAVE)
                .with_per_led_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        ),
        timed(
            ModeInfo::new("Rainbow Wave", MODE_WAVE_RANDOM)
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        ),
    ]
}

/// `RGBController_AOCMousemat::DeviceUpdateMode` for the effect modes: the
/// random colour mode sets the 0x80 bit of breathing and flashing, a left
/// direction runs counter-clockwise, and the LED colour is sent as it is.
fn mode_report(value: u32, settings: &ModeSettings, color: Rgb) -> [u8; REPORT_LEN] {
    let direction = if settings.direction == Direction::Left {
        DIRECTION_COUNTERCLOCKWISE
    } else {
        DIRECTION_CLOCKWISE
    };
    let value = match (settings.color_mode, value) {
        (ColorMode::Random, MODE_BREATHING) => MODE_BREATHING_RANDOM,
        (ColorMode::Random, MODE_BLINK) => MODE_BLINK_RANDOM,
        _ => value,
    };

    report(
        value as u8,
        settings.brightness as u8,
        settings.speed as u8,
        direction,
        color,
    )
}

/// Feature report output, so the write sequences can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }
}

/// The mousemat keeps no host-side state: every report carries the whole
/// lighting state (mode, brightness, speed, direction, colour), so the
/// next `set_colors` after an effect mode replaces the effect.
struct AocMousemat<S = HidDevice> {
    info: DeviceInfo,
    device: S,
}

impl<S: Sink + Send> Device for AocMousemat<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{}: expected 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.device
            .send_feature(&direct_report(*color))
            .map_err(|err| Error::io(format!("{}: sending the colour", self.info.name), err))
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
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        if mode.value == u32::from(MODE_STATIC) {
            return self.set_colors(colors);
        }

        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        self.device
            .send_feature(&mode_report(mode.value, settings, color))
            .map_err(|err| Error::io(format!("{}: sending the mode", self.info.name), err))
    }
}

/// `base` for the first device with that id, then `base#2`, `base#3`, ...
fn unique_id(base: String, used: &mut Vec<String>) -> String {
    let count = used.iter().filter(|id| **id == base).count();
    used.push(base.clone());

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

fn device_info(info: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, 1)],
    }
}

/// The hidraw node a profile's `HID: /dev/hidrawN` location names, as it is
/// now.
fn resolve_node(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

struct AocMousematDriver;

impl Driver for AocMousematDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut used = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            match info.open() {
                Ok(device) => {
                    let id = unique_id(info.stable_id(), &mut used);

                    devices.push(Box::new(AocMousemat {
                        info: device_info(info, id),
                        device,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {}: {err}", info.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let info = resolve_node(controller).filter(is_supported)?;
        let colors = controller.effective_colors();

        (colors.len() == 1)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_only_the_lighting_interface() {
        assert!(is_supported(&node(Some(1), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(0), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(1), 0xFF19, 0x0001)));
        assert!(!is_supported(&node(None, 0xFF19, 0xFF19)));

        let mut other = node(Some(1), 0xFF19, 0xFF19);
        other.product_id = 0x1163;
        assert!(!is_supported(&other));
    }

    #[test]
    fn direct_report_layout() {
        let report = direct_report(Rgb::new(0x12, 0x34, 0x56));

        assert_eq!(
            report,
            [
                0x20, 0x03, 0x02, 0x00, 0x01, 0x00, 0x12, 0x34, 0x56, 0xFF, 0x00, 0x00, 0xFF, 0x3F,
                0x00, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0xFF, 0xFF, 0xFF,
                0x00, 0xFF, 0x32, 0x32
            ]
        );
    }

    fn settings_of(mode: &ModeInfo) -> ModeSettings {
        mode.settings(&crate::mode::ModeChoice::new(mode.name.clone()))
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            modes.iter().map(|m| m.name.as_str()).collect::<Vec<_>>(),
            [
                "Direct",
                "Spectrum Cycle",
                "Breathing",
                "Flashing",
                "Wave",
                "Rainbow Wave"
            ]
        );
        assert_eq!(
            modes.iter().map(|m| m.value).collect::<Vec<_>>(),
            [0x00, 0x80, 0x01, 0x02, 0x03, 0x83]
        );
        assert!(!modes[0].has_speed() && modes[0].has_brightness());
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::Random);
        assert_eq!((modes[2].speed_min, modes[2].speed_max), (3, 1));
        assert_eq!(modes[4].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(modes[4].defaults.direction, Direction::Left);
        assert!(!modes.iter().any(ModeInfo::saves_automatically));
    }

    #[test]
    fn breathing_uses_the_random_bit_only_in_random_colour_mode() {
        let modes = mode_list();
        let breathing = &modes[2];
        let mut settings = settings_of(breathing);
        settings.speed = 1;
        settings.brightness = 2;
        settings.direction = Direction::Right;

        let report = mode_report(breathing.value, &settings, Rgb::new(1, 2, 3));
        assert_eq!(&report[..9], &[0x20, 0x02, 0x01, 0x00, 0x01, 0x01, 1, 2, 3]);

        settings.color_mode = ColorMode::Random;
        let report = mode_report(breathing.value, &settings, Rgb::new(1, 2, 3));
        assert_eq!(report[5], 0x81);

        let flashing = &modes[3];
        settings.color_mode = ColorMode::Random;
        assert_eq!(mode_report(flashing.value, &settings, Rgb::BLACK)[5], 0x82);
    }

    #[test]
    fn wave_direction_left_is_counter_clockwise() {
        let modes = mode_list();
        let wave = &modes[4];
        let settings = settings_of(wave);

        assert_eq!(settings.direction, Direction::Left);
        let report = mode_report(wave.value, &settings, Rgb::new(9, 8, 7));
        assert_eq!(&report[..9], &[0x20, 0x03, 0x02, 0x01, 0x01, 0x03, 9, 8, 7]);

        let mut settings = settings;
        settings.direction = Direction::Right;
        assert_eq!(mode_report(wave.value, &settings, Rgb::BLACK)[3], 0x00);
    }

    #[test]
    fn spectrum_and_rainbow_wave_keep_their_values() {
        let modes = mode_list();
        let spectrum = mode_report(modes[1].value, &settings_of(&modes[1]), Rgb::BLACK);
        let rainbow = mode_report(modes[5].value, &settings_of(&modes[5]), Rgb::BLACK);

        assert_eq!(spectrum[5], 0x80);
        assert_eq!(rainbow[5], 0x83);
        assert_eq!(rainbow[3], 0x01);
    }

    #[test]
    fn effect_report_carries_mode_speed_and_direction() {
        let report = report(0x83, 0x01, 0x03, 0x01, Rgb::BLACK);

        assert_eq!(&report[..6], &[0x20, 0x01, 0x03, 0x01, 0x01, 0x83]);
    }

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(data.to_vec());
            Ok(())
        }
    }

    fn mousemat() -> AocMousemat<Recorder> {
        AocMousemat {
            info: device_info(&node(Some(1), 0xFF19, 0xFF19), "hid:test".into()),
            device: Recorder::default(),
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = [Rgb::new(10, 20, 30)];
        let mut fresh = mousemat();
        fresh.set_colors(&color).unwrap();

        for index in 1..mode_list().len() {
            let mut mat = mousemat();
            let modes = mat.modes();
            let settings = settings_of(&modes[index]);

            mat.set_mode(index, &settings, &[Rgb::WHITE]).unwrap();
            assert_ne!(
                mat.device.sent[0], fresh.device.sent[0],
                "{}",
                modes[index].name
            );

            mat.device.sent.clear();
            mat.set_colors(&color).unwrap();
            assert_eq!(mat.device.sent, fresh.device.sent, "{}", modes[index].name);
        }

        // The colour path is the static single-colour mode
        assert_eq!(fresh.device.sent[0][5], MODE_STATIC);
    }

    #[test]
    fn direct_mode_behaves_like_set_colors() {
        let color = [Rgb::new(1, 2, 3)];
        let mut mat = mousemat();
        let settings = settings_of(&mat.modes()[0]);

        mat.set_mode(0, &settings, &color).unwrap();
        assert_eq!(mat.device.sent, [direct_report(color[0]).to_vec()]);
    }

    #[test]
    fn numbers_duplicate_ids() {
        let mut used = Vec::new();

        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#2");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#3");
        assert_eq!(unique_id("hid:b".into(), &mut used), "hid:b");
    }

    #[test]
    fn describes_the_device() {
        let info = node(Some(1), 0xFF19, 0xFF19);
        let described = device_info(&info, info.stable_id());

        assert_eq!(described.id, "hid:3938:1162:usb-0000:0d:00.0-3");
        assert_eq!(described.name, "AOC AGON AMM700");
        assert_eq!(described.location, "HID: /dev/hidraw3");
        assert_eq!(described.led_count(), 1);
    }

    #[test]
    fn ignores_foreign_profiles() {
        let controller = OpenRgbController {
            vendor: "Other".into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };

        assert!(AocMousematDriver.import_openrgb(&controller).is_none());
    }
}
