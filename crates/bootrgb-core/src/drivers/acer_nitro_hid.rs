// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Acer Nitro laptop keyboard backlight and extra LED (ENEK embedded
//! controller, USB HID 0cf2:5130).
//!
//! Ported from OpenRGB release 1.1, `Controllers/AcerNitroHidKeyboardController`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU("AcerNitroHidKeyboardController", ...,
//! 0x0CF2, 0x5130, 0xFF5A, 0x01)`: vendor 0x0CF2, product 0x5130, usage
//! page 0xFF5A, usage 0x01, any interface. The node is only opened;
//! nothing is written during detection (OpenRGB does not write either).
//! One node yields two devices that share the handle, like OpenRGB's two
//! RGB controllers: the four-zone keyboard backlight (device id 0x21) and
//! the single LED (device id 0x65). The first keeps the plain HID id, the
//! second gets the `#2` suffix.
//!
//! # Writing colours
//!
//! OpenRGB "Direct" mode: one 11-byte feature report per LED,
//! `A4 <device id> 02 <brightness 100> 00 01 R G B <1 << led> 00`, i.e. the
//! controller's static effect on one zone at a time. No effect, save or
//! brightness-persist command is sent.
//!
//! # Modes
//!
//! Both devices list OpenRGB's modes: Direct (1), Static (2), Breathing
//! (4), Neon (5) and, on the keyboard, Wave (7), Shifting (8), Zoom (9),
//! Meteor (10) and Twinkling (11); the extra LED has Direct, Static,
//! Breathing and Neon only, and a narrower speed range (1-5 instead of
//! 1-9). Direct sends the per-LED reports above with the mode's
//! brightness. Every other mode is one all-zones report
//! `A4 <device id> <mode> <brightness> <speed> <direction> R G B 0F 00`
//! (`SetAllLEDs`): the colour is the mode colour (Static, Breathing; black
//! for the modes without one, as in OpenRGB), the direction byte is 1, or 2
//! for Wave running right. The effects that bring their own colours carry
//! `MODE_FLAG_REQUIRES_ENTIRE_DEVICE`. Nothing is saved.

use std::io;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0CF2;
const PRODUCT_ID: u16 = 0x5130;
const USAGE_PAGE: u16 = 0xFF5A;
const USAGE: u16 = 0x01;

const VENDOR: &str = "Acer";
const DRIVER: &str = "acer_nitro_hid";

const PACKET_SIZE: usize = 11;
const REPORT_ID: u8 = 0xA4;
const MODE_STATIC: u8 = 0x02;
const BRIGHTNESS: u8 = 100;
/// Zone select byte of "all zones" (`SetAllLEDs`).
const ALL_ZONES: u8 = 0x0F;

/// OpenRGB `ACER_HID_MODE_*` values.
const MODE_DIRECT: u8 = 1;
const MODE_BREATHING: u8 = 4;
const MODE_NEON: u8 = 5;
const MODE_WAVE: u8 = 7;
const MODE_SHIFTING: u8 = 8;
const MODE_ZOOM: u8 = 9;
const MODE_METEOR: u8 = 10;
const MODE_TWINKLING: u8 = 11;
/// Zones of the keyboard backlight (`ACER_HID_NUM_ZONES`).
const KEYBOARD_ZONES: usize = 4;

/// The two logical devices behind the one HID node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    Keyboard,
    Led,
}

impl Part {
    const ALL: [Part; 2] = [Part::Keyboard, Part::Led];

    /// OpenRGB `device_id`.
    fn device_id(self) -> u8 {
        match self {
            Part::Keyboard => 0x21,
            Part::Led => 0x65,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Part::Keyboard => "Acer Nitro HID Keyboard",
            Part::Led => "Acer Nitro HID LED Device",
        }
    }

    fn kind(self) -> DeviceKind {
        match self {
            Part::Keyboard => DeviceKind::Keyboard,
            Part::Led => DeviceKind::Other,
        }
    }

    /// Fastest effect speed (OpenRGB `speed_max`); the LED device is
    /// slower than the keyboard.
    fn speed_max(self) -> u32 {
        match self {
            Part::Keyboard => 9,
            Part::Led => 5,
        }
    }

    /// OpenRGB's mode list of this part.
    fn modes(self) -> Vec<ModeInfo> {
        let brightness = |mode: ModeInfo| mode.with_brightness(0, 100, 100);
        let speed = |mode: ModeInfo| mode.with_speed(1, self.speed_max(), 4);
        let entire = ModeFlags::REQUIRES_ENTIRE_DEVICE;

        let mut modes = vec![
            brightness(ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors()),
            brightness(
                ModeInfo::new("Static", u32::from(MODE_STATIC)).with_mode_colors(
                    1,
                    1,
                    &[Rgb::BLACK],
                ),
            ),
            speed(brightness(
                ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_mode_colors(
                    1,
                    1,
                    &[Rgb::BLACK],
                ),
            )),
            speed(brightness(
                ModeInfo::new("Neon", u32::from(MODE_NEON)).with_flags(entire),
            )),
        ];

        if self == Part::Keyboard {
            modes.push(speed(brightness(
                ModeInfo::new("Wave", u32::from(MODE_WAVE))
                    .with_flags(entire)
                    .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
            )));

            for (name, value) in [
                ("Shifting", MODE_SHIFTING),
                ("Zoom", MODE_ZOOM),
                ("Meteor", MODE_METEOR),
                ("Twinkling", MODE_TWINKLING),
            ] {
                let mut mode = speed(brightness(
                    ModeInfo::new(name, u32::from(value)).with_flags(entire),
                ));

                if value == MODE_TWINKLING {
                    // OpenRGB sets a colour range here without offering colours
                    mode.colors_min = 1;
                    mode.colors_max = 1;
                }

                modes.push(mode);
            }
        }

        modes
    }

    fn zones(self) -> Vec<ZoneInfo> {
        match self {
            Part::Keyboard => vec![ZoneInfo::fixed("Keyboard Backlight Zone", KEYBOARD_ZONES)],
            Part::Led => vec![ZoneInfo::fixed("LED", 1)],
        }
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AcerNitroHid)]
}

/// The feature report that sets one LED to a static colour.
fn led_report(device_id: u8, led: usize, brightness: u8, color: Rgb) -> [u8; PACKET_SIZE] {
    [
        REPORT_ID,
        device_id,
        MODE_STATIC,
        brightness,
        0,
        1,
        color.r,
        color.g,
        color.b,
        1 << led,
        0,
    ]
}

/// The feature report of an effect on all zones (OpenRGB `SetAllLEDs`).
fn mode_report(
    device_id: u8,
    mode: u8,
    brightness: u8,
    speed: u8,
    direction: u8,
    color: Rgb,
) -> [u8; PACKET_SIZE] {
    [
        REPORT_ID, device_id, mode, brightness, speed, direction, color.r, color.g, color.b,
        ALL_ZONES, 0,
    ]
}

/// One report per LED, at most four (OpenRGB `ACER_HID_NUM_ZONES`).
fn frames(device_id: u8, brightness: u8, colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    colors
        .iter()
        .take(KEYBOARD_ZONES)
        .enumerate()
        .map(|(led, color)| led_report(device_id, led, brightness, *color))
        .collect()
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID) && info.has_usage(USAGE_PAGE, USAGE)
}

/// Feature-report output, so tests can record the traffic.
trait FeatureLink: Send {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl FeatureLink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

struct AcerNitroHid;

impl Driver for AcerNitroHid {
    fn name(&self) -> &'static str {
        DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => Arc::new(Mutex::new(hid)),
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();

            for part in Part::ALL {
                let taken = devices.len();
                let id = if taken == 0 {
                    base_id.clone()
                } else {
                    format!("{base_id}#{}", taken + 1)
                };

                devices.push(Box::new(NitroDevice {
                    info: DeviceInfo {
                        id,
                        name: part.name().to_string(),
                        vendor: VENDOR.to_string(),
                        kind: part.kind(),
                        location: info.location(),
                        driver: DRIVER.to_string(),
                        zones: part.zones(),
                    },
                    part,
                    hid: Arc::clone(&hid),
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let part = Part::ALL
            .into_iter()
            .find(|part| part.name() == controller.name)?;
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !is_supported(&info) {
            return None;
        }

        let leds: usize = part.zones().iter().map(|zone| zone.led_count).sum();
        let static_color = controller
            .active_mode
            .and_then(|index| controller.modes.get(index))
            .filter(|mode| mode.name == "Static")
            .and_then(|mode| mode.colors.first().copied());
        let colors = match static_color {
            Some(color) => vec![color; leds],
            None => controller.effective_colors(),
        };

        if colors.len() != leds {
            return None;
        }

        let base_id = info.stable_id();
        let id = match part {
            Part::Keyboard => base_id,
            Part::Led => format!("{base_id}#2"),
        };

        Some(DeviceConfig::new(id, part.name(), colors))
    }
}

struct NitroDevice<H: FeatureLink> {
    info: DeviceInfo,
    part: Part,
    hid: Arc<Mutex<H>>,
}

impl<H: FeatureLink> Device for NitroDevice<H> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        // The mutex is shared with the sibling device so that the reports of
        // both never interleave
        let mut hid = self
            .hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());

        // Every report selects the static effect for its zone, so the
        // colours also end an effect set by `set_mode`: there is no state
        // to reset
        for frame in frames(self.part.device_id(), BRIGHTNESS, colors) {
            hid.send_feature(&frame)
                .map_err(|err| Error::io("sending a lighting report", err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.part.modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.part.modes().into_iter().nth(index).ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;
        let device_id = self.part.device_id();
        let brightness = settings.brightness as u8;

        let reports = if mode.value == u32::from(MODE_DIRECT) {
            if colors.len() != self.info.led_count() {
                return Err(Error::protocol(format!(
                    "{} takes {} colours, got {}",
                    self.info.name,
                    self.info.led_count(),
                    colors.len()
                )));
            }

            frames(device_id, brightness, colors)
        } else {
            vec![mode_report(
                device_id,
                mode.value as u8,
                brightness,
                settings.speed as u8,
                effect_direction(&mode, settings),
                settings.colors.first().copied().unwrap_or(Rgb::BLACK),
            )]
        };

        // The mutex is shared with the sibling device, see `set_colors`
        let mut hid = self
            .hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());

        for report in reports {
            hid.send_feature(&report)
                .map_err(|err| Error::io("sending a lighting report", err))?;
        }

        Ok(())
    }
}

/// The direction byte of an effect: 1, or 2 for a mode with left/right
/// directions that runs right.
fn effect_direction(mode: &ModeInfo, settings: &ModeSettings) -> u8 {
    if mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Right {
        2
    } else {
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode, ModeChoice};

    #[test]
    fn report_layout() {
        let report = led_report(0x21, 2, 100, Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(
            report,
            [0xA4, 0x21, 0x02, 100, 0, 1, 0xAA, 0xBB, 0xCC, 0b0100, 0]
        );
    }

    #[test]
    fn keyboard_sends_four_reports_with_zone_masks() {
        let colors = [Rgb::new(1, 0, 0); 4];
        let frames = frames(0x21, 100, &colors);
        let masks: Vec<u8> = frames.iter().map(|frame| frame[9]).collect();

        assert_eq!(masks, [1, 2, 4, 8]);
        assert!(frames.iter().all(|frame| frame[1] == 0x21));
    }

    #[test]
    fn led_device_uses_its_own_id_and_one_report() {
        let frames = frames(0x65, 100, &[Rgb::new(9, 8, 7)]);

        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0][1], 0x65);
        assert_eq!(frames[0][9], 1);
        assert_eq!(&frames[0][6..9], &[9, 8, 7]);
    }

    #[test]
    fn extra_colors_are_ignored() {
        assert_eq!(frames(0x21, 100, &[Rgb::BLACK; 6]).len(), 4);
    }

    #[test]
    fn detection_needs_the_vendor_usage() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage {
                page: 0x01,
                usage: 0x06,
            }],
        };

        assert!(!is_supported(&info));
        info.usages.push(HidUsage {
            page: USAGE_PAGE,
            usage: USAGE,
        });
        assert!(is_supported(&info));
        info.product_id = 0x5131;
        assert!(!is_supported(&info));
    }

    #[test]
    fn zone_layout() {
        assert_eq!(Part::Keyboard.zones()[0].led_count, 4);
        assert_eq!(Part::Led.zones()[0].led_count, 1);
        assert_eq!(Part::Keyboard.device_id(), 0x21);
        assert_eq!(Part::Led.device_id(), 0x65);
    }

    fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    #[test]
    fn keyboard_modes_match_openrgb() {
        let modes = Part::Keyboard.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            names(&modes),
            [
                "Direct",
                "Static",
                "Breathing",
                "Neon",
                "Wave",
                "Shifting",
                "Zoom",
                "Meteor",
                "Twinkling"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [1, 2, 4, 5, 7, 8, 9, 10, 11]
        );
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        assert!(!modes[1].has_speed());
        assert_eq!(
            (
                modes[2].speed_min,
                modes[2].speed_max,
                modes[2].defaults.speed
            ),
            (1, 9, 4)
        );
        assert!(!modes[2].requires_entire_device());
        assert!(modes[3..].iter().all(ModeInfo::requires_entire_device));
        assert_eq!(modes[4].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(modes[3].color_modes(), [ColorMode::None]);
    }

    #[test]
    fn led_modes_match_openrgb() {
        let modes = Part::Led.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(names(&modes), ["Direct", "Static", "Breathing", "Neon"]);
        assert_eq!((modes[2].speed_min, modes[2].speed_max), (1, 5));
        assert_eq!((modes[3].speed_min, modes[3].speed_max), (1, 5));
        assert!(modes[3].requires_entire_device());
    }

    #[test]
    fn direct_mode_reports_carry_the_brightness() {
        let colors = [Rgb::new(1, 2, 3); 4];
        let frames = frames(0x21, 30, &colors);

        assert_eq!(frames.len(), 4);
        assert_eq!(frames[1], [0xA4, 0x21, 0x02, 30, 0, 1, 1, 2, 3, 0b0010, 0]);
    }

    #[test]
    fn breathing_report_layout() {
        let modes = Part::Keyboard.modes();
        let mode = &modes[2];
        let settings = mode.settings(&ModeChoice {
            name: "Breathing".into(),
            speed: Some(7),
            brightness: Some(60),
            colors: Some(vec![Rgb::new(10, 20, 30)]),
            ..ModeChoice::default()
        });
        let report = mode_report(
            0x21,
            mode.value as u8,
            settings.brightness as u8,
            settings.speed as u8,
            effect_direction(mode, &settings),
            settings.colors[0],
        );

        assert_eq!(report, [0xA4, 0x21, 4, 60, 7, 1, 10, 20, 30, 0x0F, 0]);
    }

    #[test]
    fn static_report_has_no_speed() {
        let modes = Part::Led.modes();
        let mode = &modes[1];
        let settings = mode.settings(&ModeChoice {
            name: "Static".into(),
            colors: Some(vec![Rgb::new(255, 0, 128)]),
            ..ModeChoice::default()
        });
        let report = mode_report(
            0x65,
            mode.value as u8,
            settings.brightness as u8,
            settings.speed as u8,
            effect_direction(mode, &settings),
            settings.colors[0],
        );

        assert_eq!(report, [0xA4, 0x65, 2, 100, 0, 1, 255, 0, 128, 0x0F, 0]);
    }

    #[test]
    fn wave_direction_byte() {
        let modes = Part::Keyboard.modes();
        let wave = &modes[4];
        let left = wave.settings(&ModeChoice::new("Wave"));
        let right = wave.settings(&ModeChoice {
            name: "Wave".into(),
            direction: Some(Direction::Right),
            ..ModeChoice::default()
        });

        assert_eq!(effect_direction(wave, &left), 1);
        assert_eq!(effect_direction(wave, &right), 2);
        // Modes without directions always send 1
        assert_eq!(effect_direction(&modes[3], &right), 1);

        // Colourless effects send black, like OpenRGB
        assert!(left.colors.is_empty());
        let report = mode_report(
            0x21,
            wave.value as u8,
            left.brightness as u8,
            left.speed as u8,
            effect_direction(wave, &left),
            left.colors.first().copied().unwrap_or(Rgb::BLACK),
        );

        assert_eq!(report, [0xA4, 0x21, 7, 100, 4, 1, 0, 0, 0, 0x0F, 0]);
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl FeatureLink for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn recording_device(part: Part) -> NitroDevice<Recorder> {
        NitroDevice {
            info: DeviceInfo {
                id: "hid:0cf2:5130:test".into(),
                name: part.name().into(),
                vendor: VENDOR.into(),
                kind: part.kind(),
                location: String::new(),
                driver: DRIVER.into(),
                zones: part.zones(),
            },
            part,
            hid: Arc::new(Mutex::new(Recorder::default())),
        }
    }

    fn take_reports(device: &NitroDevice<Recorder>) -> Vec<Vec<u8>> {
        std::mem::take(&mut device.hid.lock().unwrap().reports)
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for part in Part::ALL {
            let colors: Vec<Rgb> = (0..part.zones()[0].led_count as u8)
                .map(|led| Rgb::new(10 + led, 20 + led, 30 + led))
                .collect();
            let mut fresh = recording_device(part);
            let mut device = recording_device(part);

            fresh.set_colors(&colors).unwrap();
            let expected = take_reports(&fresh);

            // The colour path selects the static effect for every LED
            assert_eq!(expected.len(), colors.len());
            assert!(expected.iter().all(|report| report[2] == MODE_STATIC));

            for (index, mode) in part.modes().iter().enumerate() {
                let settings = mode.defaults.clone();

                device.set_mode(index, &settings, &colors).unwrap();
                take_reports(&device);
                device.set_colors(&colors).unwrap();

                assert_eq!(take_reports(&device), expected, "after {}", mode.name);
            }
        }
    }
}
