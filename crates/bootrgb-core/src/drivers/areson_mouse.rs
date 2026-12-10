// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Areson-chip mice (USB 25A7:xxxx): ZET GAMING Edge Air Pro and Edge Air
//! Elit, each wired and wireless, and the Redragon M914 NIX, wired and
//! wireless.
//!
//! Ported from OpenRGB's `AresonController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; original
//! driver by Morgan Guimard): the six detector registrations, the 17-byte
//! feature report with its checksum and the brightness table.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x25A7, one of the
//! product ids below, interface 1, usage page 0xFF02, usage 0x02.
//! Detection only opens the node.
//!
//! The mouse has no direct mode, so `set_colors` shows OpenRGB's "Static"
//! mode at the highest brightness with one feature report (report id 0x08,
//! 17 bytes):
//!
//! `08 07 00 00 A0 07 <mode 02> R G B <speed 00> <brightness FF> <crc> 00 00 00 4A`
//!
//! with `crc = 0x55 - mode - R - G - B - speed - brightness` (wrapping,
//! 8 bit). Static has no speed, so that byte is 0; brightness 10 of 10 maps
//! to 0xFF in OpenRGB's table. OpenRGB marks all modes "automatic save",
//! i.e. the mouse may keep the setting itself; no separate save command
//! exists and none is sent.
//!
//! Modes (OpenRGB's seven, in its order, all flagged "automatic save"):
//! Static, Rainbow Wave, Breathing, Spectrum Cycle, Single Color Wave,
//! Colorful Breathing and Off. Each is one report like the one above with
//! the mode's value in byte 6, the colour of the mode's single LED (black
//! for modes without per-LED colour, as in OpenRGB's `DeviceUpdateMode`),
//! the speed byte from OpenRGB's `GetSpeedValue` tables (speed 1 to 10;
//! Static and Off send 0) and the brightness byte from the brightness
//! table (Off sends 0). No save command exists and none is sent.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "areson_mouse";

const ARESON_VID: u16 = 0x25A7;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF02;
const USAGE: u16 = 0x02;

const PACKET_SIZE: usize = 17;
const REPORT_ID: u8 = 0x08;
const PACKET_END: u8 = 0x4A;

const MODE_RAINBOW_WAVE: u8 = 0x00;
const MODE_BREATHING: u8 = 0x01;
const MODE_STATIC: u8 = 0x02;
const MODE_SPECTRUM_CYCLE: u8 = 0x03;
const MODE_OFF: u8 = 0x04;
const MODE_SINGLE_COLOR_WAVE: u8 = 0x05;
const MODE_COLORFUL_BREATHING: u8 = 0x07;

/// OpenRGB's brightness range is 1 to 10.
const BRIGHTNESS_MIN: u8 = 1;
const BRIGHTNESS_MAX: u8 = 10;
/// OpenRGB's speed range is 1 to 10.
const SPEED_MIN: u8 = 1;
const SPEED_MAX: u8 = 10;
/// OpenRGB `speed_values_lookup_high` (Breathing, Spectrum Cycle, Single
/// Color Wave, Colorful Breathing).
const SPEED_VALUES_HIGH: [u8; 10] = [0xFF, 0xE6, 0xD2, 0xBE, 0xAA, 0x96, 0x82, 0x6E, 0x46, 0x28];
/// OpenRGB `speed_values_lookup_low` (Rainbow Wave).
const SPEED_VALUES_LOW: [u8; 10] = [0x2D, 0x28, 0x23, 0x1E, 0x19, 0x13, 0x0F, 0x0A, 0x05, 0x03];
/// OpenRGB `brightness_values`.
const BRIGHTNESS_VALUES: [u8; 10] = [0x19, 0x32, 0x4B, 0x64, 0x7D, 0x96, 0xAF, 0xC8, 0xE1, 0xFF];
/// `GetSpeedValue` answers 0 for modes that have no speed (Static).
const SPEED_NONE: u8 = 0;

/// One mouse the OpenRGB detector registers.
struct Model {
    name: &'static str,
    product_id: u16,
}

const MODELS: [Model; 6] = [
    Model {
        name: "ZET GAMING Edge Air Pro (Wireless)",
        product_id: 0xFA3F,
    },
    Model {
        name: "ZET GAMING Edge Air Pro",
        product_id: 0xFA40,
    },
    Model {
        name: "ZET GAMING Edge Air Elit (Wireless)",
        product_id: 0xFA48,
    },
    Model {
        name: "ZET GAMING Edge Air Elit",
        product_id: 0xFA49,
    },
    Model {
        name: "Redragon M914 NIX (Wireless)",
        product_id: 0xFA7C,
    },
    Model {
        name: "Redragon M914 NIX",
        product_id: 0xFA7B,
    },
];

impl Model {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(ARESON_VID, self.product_id)
            && info.interface_number == Some(INTERFACE)
            && info.has_usage(USAGE_PAGE, USAGE)
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AresonMouse)]
}

/// Where feature reports go; the hidraw node, or a recorder in tests.
trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

/// OpenRGB `GetSpeedValue`: the speed byte for a speed step (1 to 10); 0
/// for modes without speed.
fn speed_value(speed_step: u8, mode: u8) -> u8 {
    let index = usize::from(speed_step.clamp(SPEED_MIN, SPEED_MAX)) - 1;

    match mode {
        MODE_BREATHING | MODE_SPECTRUM_CYCLE | MODE_SINGLE_COLOR_WAVE | MODE_COLORFUL_BREATHING => {
            SPEED_VALUES_HIGH[index]
        }
        MODE_RAINBOW_WAVE => SPEED_VALUES_LOW[index],
        _ => 0,
    }
}

/// OpenRGB `SetMode` for a mode with a given brightness step (1 to 10).
/// The Off mode sends no brightness.
fn mode_report(color: Rgb, brightness_step: u8, speed: u8, mode: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    let brightness = if mode == MODE_OFF {
        0
    } else {
        BRIGHTNESS_VALUES[usize::from(brightness_step.clamp(BRIGHTNESS_MIN, BRIGHTNESS_MAX)) - 1]
    };

    packet[0x00] = REPORT_ID;
    packet[0x01] = 0x07;
    packet[0x04] = 0xA0;
    packet[0x05] = 0x07;
    packet[0x06] = mode;
    packet[0x07] = color.r;
    packet[0x08] = color.g;
    packet[0x09] = color.b;
    packet[0x0A] = speed;
    packet[0x0B] = brightness;
    packet[0x0C] = checksum(&packet);
    packet[0x10] = PACKET_END;
    packet
}

/// OpenRGB's "custom CRC": `0x55` minus bytes 6 to 11.
fn checksum(packet: &[u8; PACKET_SIZE]) -> u8 {
    packet[0x06..=0x0B]
        .iter()
        .fold(0x55u8, |crc, &byte| crc.wrapping_sub(byte))
}

fn show(sink: &mut dyn Sink, color: Rgb) -> io::Result<()> {
    sink.send_feature(&mode_report(color, BRIGHTNESS_MAX, SPEED_NONE, MODE_STATIC))
}

/// OpenRGB's mode list (`RGBController_Areson`), the same for every model.
fn mode_list() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(BRIGHTNESS_MIN),
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
    };
    let (slowest, fastest) = (u32::from(SPEED_MIN), u32::from(SPEED_MAX));

    vec![
        brightness(ModeInfo::new("Static", u32::from(MODE_STATIC)).with_per_led_colors())
            .with_flags(save),
        brightness(ModeInfo::new("Rainbow Wave", u32::from(MODE_RAINBOW_WAVE)))
            .with_speed(slowest, fastest, fastest)
            .with_flags(save),
        brightness(ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors())
            .with_speed(slowest, fastest, slowest)
            .with_flags(save),
        brightness(ModeInfo::new(
            "Spectrum Cycle",
            u32::from(MODE_SPECTRUM_CYCLE),
        ))
        .with_speed(slowest, fastest, fastest)
        .with_flags(save),
        brightness(
            ModeInfo::new("Single Color Wave", u32::from(MODE_SINGLE_COLOR_WAVE))
                .with_per_led_colors(),
        )
        .with_speed(slowest, fastest, fastest)
        .with_flags(save),
        brightness(ModeInfo::new(
            "Colorful Breathing",
            u32::from(MODE_COLORFUL_BREATHING),
        ))
        .with_speed(slowest, fastest, fastest)
        .with_flags(save),
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(save),
    ]
}

/// OpenRGB `DeviceUpdateMode`: one report for the mode `index` of
/// [`mode_list`]. Modes with per-LED colour show the LED's colour, the
/// others black.
fn send_mode(
    sink: &mut dyn Sink,
    index: usize,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode number {index}")))?;
    let value = mode.value as u8;

    let color = if mode.has(ModeFlags::PER_LED_COLOR) {
        colors.first().copied().unwrap_or(Rgb::BLACK)
    } else {
        Rgb::BLACK
    };
    let speed = if mode.has_speed() {
        speed_value(settings.speed as u8, value)
    } else {
        0
    };
    let brightness = if mode.has_brightness() {
        settings.brightness.min(u32::from(BRIGHTNESS_MAX)) as u8
    } else {
        0
    };

    sink.send_feature(&mode_report(color, brightness, speed, value))
        .map_err(|err| Error::io(format!("setting the {} mode", mode.name), err))
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: "Areson".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
    }
}

struct AresonMouse;

impl Driver for AresonMouse {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let Some(model) = MODELS.iter().find(|model| model.matches(&node)) else {
                continue;
            };

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            devices.push(Box::new(Mouse {
                info: build_info(&node, model),
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        import_with(controller, &info)
    }
}

fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.matches(node))?;

    if controller.name != model.name {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

struct Mouse {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for Mouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Some(&color) = colors.first() else {
            return Err(Error::protocol(format!(
                "{} takes one colour",
                self.info.name
            )));
        };

        show(&mut self.io, color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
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
        send_mode(&mut self.io, index, settings, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, Direction};
    use crate::openrgb;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(product_id: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw6".into(),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x25A7,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-5/input1".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let pids: Vec<u16> = MODELS.iter().map(|model| model.product_id).collect();
        assert_eq!(pids, [0xFA3F, 0xFA40, 0xFA48, 0xFA49, 0xFA7C, 0xFA7B]);
        assert_eq!(MODELS[4].name, "Redragon M914 NIX (Wireless)");
        assert_eq!(MODELS[5].name, "Redragon M914 NIX");

        for model in &MODELS {
            assert!(model.matches(&node(model.product_id, Some(1), &[(0xFF02, 0x02)])));
            assert!(!model.matches(&node(model.product_id, Some(0), &[(0xFF02, 0x02)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFF02, 0x01)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFF01, 0x02)])));
        }
    }

    #[test]
    fn brightness_table_ends_at_full() {
        assert_eq!(BRIGHTNESS_VALUES.len(), usize::from(BRIGHTNESS_MAX));
        assert_eq!(BRIGHTNESS_VALUES[0], 0x19);
        assert_eq!(BRIGHTNESS_VALUES[9], 0xFF);
    }

    #[test]
    fn static_packet_layout_and_checksum() {
        let packet = mode_report(Rgb::new(0x10, 0x20, 0x30), 10, 0, MODE_STATIC);

        // crc = 0x55 - 2 - 0x10 - 0x20 - 0x30 - 0 - 0xFF (mod 256)
        let crc = 0x55u8
            .wrapping_sub(2)
            .wrapping_sub(0x10)
            .wrapping_sub(0x20)
            .wrapping_sub(0x30)
            .wrapping_sub(0xFF);

        assert_eq!(packet.len(), 17);
        assert_eq!(
            packet,
            [
                0x08, 0x07, 0x00, 0x00, 0xA0, 0x07, 0x02, 0x10, 0x20, 0x30, 0x00, 0xFF, crc, 0x00,
                0x00, 0x00, 0x4A
            ]
        );
        assert_eq!(crc, 0x55u8.wrapping_sub(0x161u16 as u8));
    }

    #[test]
    fn black_and_brightness_steps() {
        let packet = mode_report(Rgb::BLACK, 1, 0, MODE_STATIC);
        assert_eq!(packet[0x0B], 0x19);
        assert_eq!(packet[0x0C], 0x55 - 2 - 0x19);

        // Steps outside 1..=10 are clamped instead of indexing out of range
        assert_eq!(mode_report(Rgb::BLACK, 0, 0, MODE_STATIC)[0x0B], 0x19);
        assert_eq!(mode_report(Rgb::BLACK, 99, 0, MODE_STATIC)[0x0B], 0xFF);
    }

    #[test]
    fn show_sends_one_static_report() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(recorder.reports.len(), 1);
        assert_eq!(recorder.reports[0][0], 0x08);
        assert_eq!(recorder.reports[0][6], 0x02);
        assert_eq!(&recorder.reports[0][7..10], [1, 2, 3]);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let mouse = node(0xFA7B, Some(1), &[(0xFF02, 0x02)]);
        let profile = r#"{"controllers": [
            {"name": "Redragon M914 NIX", "active_mode": 1,
             "modes": [{"name": "Static"}, {"name": "Off"}],
             "location": "HID: /dev/hidraw6", "colors": [255]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &mouse).unwrap();
        assert_eq!(config.id, "hid:25a7:fa7b:usb-0000:00:14.0-5");
        // The Off mode is imported as black
        assert_eq!(config.colors, vec![Rgb::BLACK]);

        // The wireless variant has another product id
        assert!(import_with(&controllers[0], &node(0xFA7C, Some(1), &[(0xFF02, 0x02)])).is_none());
    }

    fn settings_for(index: usize, speed: u32, brightness: u32) -> ModeSettings {
        let mut settings = mode_list()[index].defaults.clone();
        settings.speed = speed;
        settings.brightness = brightness;
        settings
    }

    fn sent(index: usize, settings: &ModeSettings, colors: &[Rgb]) -> Vec<Vec<u8>> {
        let mut recorder = Recorder::default();
        send_mode(&mut recorder, index, settings, colors).unwrap();
        recorder.reports
    }

    fn with_crc(mut packet: [u8; PACKET_SIZE]) -> Vec<u8> {
        packet[0x0C] = 0x55u8.wrapping_sub(
            packet[0x06..=0x0B]
                .iter()
                .fold(0u8, |sum, &byte| sum.wrapping_add(byte)),
        );
        packet.to_vec()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Static",
                "Rainbow Wave",
                "Breathing",
                "Spectrum Cycle",
                "Single Color Wave",
                "Colorful Breathing",
                "Off"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [2, 0, 1, 3, 5, 7, 4]);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));

        // Static: per-LED colour and brightness only
        assert!(!modes[0].has_speed());
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (1, 10));
        assert_eq!(modes[0].defaults.brightness, 10);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        // Initial speeds: Breathing the slowest, the others the fastest
        assert_eq!(modes[2].defaults.speed, 1);
        assert_eq!(modes[1].defaults.speed, 10);
        assert_eq!(modes[4].defaults.speed, 10);
        // No colours for the rainbow-like modes
        assert_eq!(modes[1].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[5].defaults.color_mode, ColorMode::None);
        // Off has nothing
        assert!(!modes[6].has_speed() && !modes[6].has_brightness());
        assert!(modes[6].directions().is_empty());
        assert_eq!(modes[0].defaults.direction, Direction::Left);
    }

    #[test]
    fn static_mode_equals_the_colour_path() {
        let settings = settings_for(0, 0, 10);
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(sent(0, &settings, &[Rgb::new(1, 2, 3)]), recorder.reports);
    }

    #[test]
    fn breathing_sends_colour_speed_and_brightness() {
        let reports = sent(2, &settings_for(2, 4, 5), &[Rgb::new(0x10, 0x20, 0x30)]);

        // speed step 4 -> 0xBE, brightness step 5 -> 0x7D
        let expected = with_crc([
            0x08, 0x07, 0x00, 0x00, 0xA0, 0x07, 0x01, 0x10, 0x20, 0x30, 0xBE, 0x7D, 0x00, 0x00,
            0x00, 0x00, 0x4A,
        ]);
        assert_eq!(reports, [expected]);
    }

    #[test]
    fn rainbow_wave_uses_the_low_speed_table_and_black() {
        // Rainbow Wave has no per-LED colour: black, whatever the LED shows
        let reports = sent(1, &settings_for(1, 10, 10), &[Rgb::new(9, 9, 9)]);
        let expected = with_crc([
            0x08, 0x07, 0x00, 0x00, 0xA0, 0x07, 0x00, 0, 0, 0, 0x03, 0xFF, 0x00, 0x00, 0x00, 0x00,
            0x4A,
        ]);
        assert_eq!(reports, [expected]);

        let reports = sent(1, &settings_for(1, 1, 1), &[]);
        assert_eq!(reports[0][0x0A], 0x2D);
        assert_eq!(reports[0][0x0B], 0x19);
    }

    #[test]
    fn spectrum_cycle_and_colorful_breathing_use_the_high_table() {
        assert_eq!(sent(3, &settings_for(3, 1, 10), &[])[0][0x0A], 0xFF);
        assert_eq!(sent(3, &settings_for(3, 10, 10), &[])[0][0x0A], 0x28);
        assert_eq!(sent(5, &settings_for(5, 2, 10), &[])[0][0x0A], 0xE6);
        assert_eq!(sent(5, &settings_for(5, 2, 10), &[])[0][0x06], 0x07);
    }

    #[test]
    fn single_color_wave_sends_the_colour() {
        let reports = sent(4, &settings_for(4, 3, 8), &[Rgb::new(7, 8, 9)]);
        assert_eq!(&reports[0][0x06..=0x0B], [0x05, 7, 8, 9, 0xD2, 0xC8]);
    }

    #[test]
    fn off_sends_no_brightness_and_no_colour() {
        let reports = sent(6, &settings_for(6, 0, 0), &[Rgb::WHITE]);
        let expected = with_crc([
            0x08, 0x07, 0x00, 0x00, 0xA0, 0x07, 0x04, 0, 0, 0, 0, 0, 0x00, 0x00, 0x00, 0x00, 0x4A,
        ]);
        assert_eq!(reports, [expected]);
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut recorder = Recorder::default();
        assert!(send_mode(&mut recorder, 7, &settings_for(0, 0, 10), &[]).is_err());
        assert!(recorder.reports.is_empty());
    }

    /// The colour path keeps no state: whatever mode ran before (in this
    /// process or another one), `set_colors` sends the same Static report.
    /// `Mouse` wraps a hidraw node, so the sink-level functions it calls are
    /// tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(0x10, 0x20, 0x30);
        let mut fresh = Recorder::default();
        show(&mut fresh, color).unwrap();
        assert_eq!(fresh.reports.len(), 1);
        assert_eq!(fresh.reports[0][0x06], MODE_STATIC);

        for (index, mode) in mode_list().iter().enumerate() {
            if mode.value == u32::from(MODE_STATIC) {
                continue;
            }

            let mut recorder = Recorder::default();
            send_mode(&mut recorder, index, &settings_for(index, 5, 5), &[color]).unwrap();
            let before = recorder.reports.len();
            show(&mut recorder, color).unwrap();

            assert_eq!(
                recorder.reports[before..],
                fresh.reports[..],
                "{} must be ended by the next colour write",
                mode.name
            );
        }
    }

    #[test]
    fn speed_steps_are_clamped() {
        assert_eq!(speed_value(0, MODE_BREATHING), 0xFF);
        assert_eq!(speed_value(200, MODE_BREATHING), 0x28);
        assert_eq!(speed_value(5, MODE_STATIC), 0);
        assert_eq!(speed_value(5, MODE_OFF), 0);
    }
}
