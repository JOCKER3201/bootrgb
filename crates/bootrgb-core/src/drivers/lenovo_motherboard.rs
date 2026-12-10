// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lenovo (Legion) motherboard RGB over USB HID with two LEDs, the CPU fan
//! zone and the rear fan zone; port of OpenRGB's
//! `LenovoMotherboardController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_PU`): vendor 0x17EF, product
//! 0xC955, usage page 0xFF89, usage 0xCC. Nothing is read or written while
//! detecting. The device is named "Lenovo <DMI board name>".
//!
//! Colours are shown in the firmware's Static mode at maximum brightness
//! with one 64-byte feature report per LED (report id 0xCC; zone id 0x12
//! for the CPU fan zone and 0x11 for the rear fan zone, mode, speed,
//! brightness, R, G, B).
//!
//! Deviation from OpenRGB: after every LED report OpenRGB sends a second
//! feature report with command 0x28/0x06 that repeats the same values at
//! offset 33. It is the profile "store" command (OpenRGB marks all modes of
//! this device "automatic save"), so it is never sent here, in the
//! lighting modes either.
//!
//! Lighting modes (OpenRGB order): Static, Sparkle, Breathing, Wave,
//! Specter, Rainbow wave and Random, all flagged `AUTOMATIC_SAVE` as in
//! OpenRGB, with brightness 1 to 4 (initially 4). Every mode except Static
//! has a speed of 1 to 4 (initially 1); Static sends speed 1. Each mode is
//! sent as one report per LED with that LED's colour, also by Wave,
//! Rainbow wave and Random, whose OpenRGB colour mode is "none" (a state
//! `check_modes` rejects next to the per-LED colour flag they also carry:
//! they start with per-LED colours here).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x17EF;
const PRODUCT_ID: u16 = 0xC955;
const USAGE_PAGE: u16 = 0xFF89;
const USAGE: u16 = 0xCC;

const VENDOR: &str = "Lenovo";
const REPORT_LEN: usize = 64;
const REPORT_ID: u8 = 0xCC;

/// OpenRGB `LENOVO_MB_*_MODE`.
const MODE_STATIC: u8 = 0x01;
const MODE_SPARKLE: u8 = 0x02;
const MODE_BREATHING: u8 = 0x03;
const MODE_WAVE: u8 = 0x04;
const MODE_SPECTER: u8 = 0x06;
const MODE_RAINBOW_WAVE: u8 = 0x09;
const MODE_RANDOM: u8 = 0x0A;

const BRIGHTNESS_MIN: u8 = 1;
const BRIGHTNESS_MAX: u8 = 4;
const SPEED_MIN: u8 = 1;
const SPEED_MAX: u8 = 4;

/// (zone name, zone id in the report), in LED order.
const ZONES: [(&str, u8); 2] = [("CPU FAN Zone", 0x12), ("Rear FAN Zone", 0x11)];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LenovoMotherboard)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID) && info.has_usage(USAGE_PAGE, USAGE)
}

/// The feature report that sets one LED.
fn led_report(zone_id: u8, mode: u8, speed: u8, brightness: u8, color: Rgb) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0] = REPORT_ID;
    report[1] = zone_id;
    report[2] = mode;
    report[3] = speed;
    report[4] = brightness;
    report[5] = color.r;
    report[6] = color.g;
    report[7] = color.b;

    report
}

trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

/// OpenRGB `DeviceUpdateLEDs`: one report per LED with the mode, speed,
/// brightness and the LED's colour.
fn show_mode(
    sink: &mut dyn Sink,
    mode: u8,
    speed: u8,
    brightness: u8,
    colors: &[Rgb],
) -> io::Result<()> {
    for (&(_, zone_id), &color) in ZONES.iter().zip(colors) {
        sink.send_feature(&led_report(zone_id, mode, speed, brightness, color))?;
    }

    Ok(())
}

/// The Static mode at maximum brightness.
fn show(sink: &mut dyn Sink, colors: &[Rgb]) -> io::Result<()> {
    show_mode(sink, MODE_STATIC, SPEED_MIN, BRIGHTNESS_MAX, colors)
}

/// One of OpenRGB's modes: brightness 1 to 4 (initially 4), speed 1 to 4
/// (initially 1) when `speed` is set, per-LED colours and automatic save.
/// OpenRGB gives Wave, Rainbow wave and Random the per-LED colour flag but
/// starts them with colour mode "none", which `check_modes` rejects (the
/// initial colour mode must be offered); they start in the per-LED colour
/// mode here. The reports are the same: OpenRGB sends the LED colours in
/// every mode.
fn lenovo_mode(name: &str, value: u8, speed: bool) -> ModeInfo {
    let mut mode = ModeInfo::new(name, u32::from(value))
        .with_brightness(
            u32::from(BRIGHTNESS_MIN),
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
        .with_per_led_colors()
        .with_flags(ModeFlags::AUTOMATIC_SAVE);

    if speed {
        mode.with_speed(
            u32::from(SPEED_MIN),
            u32::from(SPEED_MAX),
            u32::from(SPEED_MIN),
        )
    } else {
        // Static has no speed parameter but OpenRGB sends its initial speed
        mode.defaults.speed = u32::from(SPEED_MIN);
        mode
    }
}

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        lenovo_mode("Static", MODE_STATIC, false),
        lenovo_mode("Sparkle", MODE_SPARKLE, true),
        lenovo_mode("Breathing", MODE_BREATHING, true),
        lenovo_mode("Wave", MODE_WAVE, true),
        lenovo_mode("Specter", MODE_SPECTER, true),
        lenovo_mode("Rainbow wave", MODE_RAINBOW_WAVE, true),
        lenovo_mode("Random", MODE_RANDOM, true),
    ]
}

fn device_name(board_name: &str) -> String {
    format!("{VENDOR} {board_name}").trim_end().to_string()
}

struct LenovoMotherboard;

impl Driver for LenovoMotherboard {
    fn name(&self) -> &'static str {
        "lenovo_motherboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let board_name = ctx.dmi().board_name.clone();
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(LenovoDevice {
                    info: build_info(&node, &board_name),
                    io,
                })),
                Err(err) => ctx.log(format!("cannot open {}: {err}", node.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let path = controller.hid_path()?;
        let node = hid::enumerate()
            .into_iter()
            .find(|node| node.path.as_os_str() == path)?;

        import_with(controller, &node)
    }
}

fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || !is_supported(node) {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.len() != ZONES.len() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

fn build_info(node: &HidDeviceInfo, board_name: &str) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: device_name(board_name),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: "lenovo_motherboard".to_string(),
        zones: ZONES
            .iter()
            .map(|&(name, _)| ZoneInfo::fixed(name, 1))
            .collect(),
    }
}

struct LenovoDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for LenovoDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != ZONES.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                ZONES.len(),
                colors.len()
            )));
        }

        show(&mut self.io, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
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
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if colors.len() != ZONES.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                ZONES.len(),
                colors.len()
            )));
        }

        show_mode(
            &mut self.io,
            mode.value as u8,
            settings.speed as u8,
            settings.brightness as u8,
            colors,
        )
        .map_err(|err| {
            Error::io(
                format!("setting mode {} on {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ModeChoice};
    use crate::openrgb;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        sent: Vec<Vec<u8>>,
    }

    impl Sink for Fake {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.sent.push(report.to_vec());
            Ok(())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw8"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(2),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input2".to_string(),
            usages: vec![HidUsage {
                page: 0xFF89,
                usage: 0xCC,
            }],
        }
    }

    #[test]
    fn builds_the_led_report() {
        let report = led_report(0x12, 1, 1, 4, Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(report[..8], [0xCC, 0x12, 1, 1, 4, 0x11, 0x22, 0x33]);
        assert!(report[8..].iter().all(|&byte| byte == 0));
        assert_eq!(report.len(), 64);
    }

    #[test]
    fn writes_one_static_report_per_led_and_no_profile_command() {
        let mut fake = Fake::default();

        show(&mut fake, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]).unwrap();
        assert_eq!(fake.sent.len(), 2);
        assert_eq!(fake.sent[0][..8], [0xCC, 0x12, 1, 1, 4, 1, 2, 3]);
        assert_eq!(fake.sent[1][..8], [0xCC, 0x11, 1, 1, 4, 4, 5, 6]);
        assert!(fake.sent.iter().all(|report| report[1] != 0x28));
    }

    #[test]
    fn matches_usage_page_and_usage() {
        assert!(is_supported(&node()));

        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF89,
            usage: 0x01,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0xC956;
        assert!(!is_supported(&other));
    }

    #[test]
    fn names_the_device_after_the_board() {
        assert_eq!(device_name("LNVNB161216"), "Lenovo LNVNB161216");
        assert_eq!(device_name(""), "Lenovo");

        let info = build_info(&node(), "LNVNB161216");
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[1].name, "Rear FAN Zone");
        assert_eq!(info.led_count(), 2);
        assert_eq!(info.id, "hid:17ef:c955:usb-0000:0d:00.0-3");
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Lenovo LNVNB161216", "vendor": "Lenovo", "location": "HID: /dev/hidraw8",
             "active_mode": 0, "modes": [{"name": "Static"}], "colors": [255, 65280]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let config = import_with(&controllers[0], &node()).unwrap();

        assert_eq!(config.name, "Lenovo LNVNB161216");
        assert_eq!(
            config.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
    }

    /// What `set_mode` would send for mode `index` with the given choice.
    fn sent_for(
        index: usize,
        choice: impl FnOnce(&mut ModeChoice),
        colors: &[Rgb],
    ) -> Vec<Vec<u8>> {
        let mode = &mode_list()[index];
        let mut wanted = ModeChoice::new(mode.name.as_str());
        choice(&mut wanted);
        let settings = mode.settings(&wanted);
        let mut fake = Fake::default();

        show_mode(
            &mut fake,
            mode.value as u8,
            settings.speed as u8,
            settings.brightness as u8,
            colors,
        )
        .unwrap();

        fake.sent
    }

    #[test]
    fn the_mode_list_is_consistent_and_in_openrgb_order() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Static",
                "Sparkle",
                "Breathing",
                "Wave",
                "Specter",
                "Rainbow wave",
                "Random"
            ]
        );

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 2, 3, 4, 6, 9, 10]);

        for mode in &modes {
            assert!(mode.saves_automatically());
            assert!(mode.has(ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS));
            assert_eq!(
                (
                    mode.brightness_min,
                    mode.brightness_max,
                    mode.defaults.brightness
                ),
                (1, 4, 4)
            );
            assert_eq!(mode.defaults.speed, 1);
        }

        assert!(!modes[0].has_speed());
        assert!(modes[1..]
            .iter()
            .all(|mode| mode.has_speed() && (mode.speed_min, mode.speed_max) == (1, 4)));
        assert!(modes
            .iter()
            .all(|mode| mode.defaults.color_mode == crate::mode::ColorMode::PerLed));
    }

    #[test]
    fn static_through_the_mode_path_matches_set_colors() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut fake = Fake::default();

        show(&mut fake, &colors).unwrap();
        assert_eq!(sent_for(0, |_| {}, &colors), fake.sent);
    }

    #[test]
    fn speed_and_brightness_go_into_every_report() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let sent = sent_for(
            2,
            |choice| {
                choice.speed = Some(3);
                choice.brightness = Some(2);
            },
            &colors,
        );

        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0][..8], [0xCC, 0x12, 3, 3, 2, 1, 2, 3]);
        assert_eq!(sent[1][..8], [0xCC, 0x11, 3, 3, 2, 4, 5, 6]);
        assert!(sent.iter().all(|report| report.len() == 64));
        assert!(sent.iter().all(|report| report[1] != 0x28));
    }

    #[test]
    fn wave_modes_still_send_the_led_colours() {
        let sent = sent_for(5, |_| {}, &[Rgb::new(7, 8, 9), Rgb::new(1, 1, 1)]);

        // Rainbow wave: mode 9, default speed 1, default brightness 4
        assert_eq!(sent[0][..8], [0xCC, 0x12, 9, 1, 4, 7, 8, 9]);
        assert_eq!(sent[1][..8], [0xCC, 0x11, 9, 1, 4, 1, 1, 1]);
    }

    #[test]
    fn out_of_range_choices_are_clamped_before_they_reach_the_report() {
        let sent = sent_for(
            6,
            |choice| {
                choice.speed = Some(99);
                choice.brightness = Some(0);
            },
            &[Rgb::BLACK, Rgb::BLACK],
        );

        // Random: mode 0x0A, speed clamped to 4, brightness to 1
        assert_eq!(sent[0][2..5], [0x0A, 4, 1]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // `LenovoDevice` owns a hidraw node; set_mode runs `show_mode` and
        // set_colors runs `show`, stateless and always the Static mode, so
        // the result is the same as on a fresh instance.
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut fresh = Fake::default();
        show(&mut fresh, &colors).unwrap();

        for mode in &mode_list()[1..] {
            let settings = &mode.defaults;
            let mut fake = Fake::default();
            show_mode(
                &mut fake,
                mode.value as u8,
                settings.speed as u8,
                settings.brightness as u8,
                &colors,
            )
            .unwrap();
            let before = fake.sent.len();
            show(&mut fake, &colors).unwrap();

            assert_eq!(fake.sent[before..], fresh.sent[..], "{}", mode.name);
        }
        assert!(fresh.sent.iter().all(|report| report[2] == MODE_STATIC));
    }
}
