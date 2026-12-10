// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Laview Technology mice, sold as Glorious (Model I, wired); port of
//! OpenRGB's `LaviewTechnologyController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x22D4, product
//! 0x1503, interface 1, usage page 0xFF01, usage 0x02. Nothing is read or
//! written while detecting.
//!
//! The mouse has one LED and no direct mode: its colour is set with a
//! 64-byte feature report (id 0xA1, command 0x0C, profile 1) that selects
//! the Static effect. The firmware keeps the effect in its profile (OpenRGB
//! marks the mouse "automatic save"); there is no separate save command and
//! none is sent. Brightness is 50, the default of OpenRGB's "Custom" mode.
//!
//! Lighting modes (OpenRGB order): Custom (the static colour with a
//! brightness of 0 to 100, initially 50), Flashing, Chase, Wave, Spectrum
//! Cycle, Breathing (one colour of its own, initially red), Spectrum
//! Breathing, Rainbow Wave (all with speed 1 to 100, initially 50, and
//! brightness) and Off (flagged `AUTOMATIC_SAVE` as in OpenRGB). All use the
//! same feature report as above with the mode, brightness and speed filled
//! in; modes without a colour carry OpenRGB's seven default colours in the
//! colour bytes. OpenRGB clamps the brightness and speed bytes with a
//! `std::clamp` call whose arguments are in the wrong order, which leaves
//! them unchanged; the values are within 0 to 100 anyway.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x22D4;
const PRODUCT_ID_GLORIOUS_MODEL_I: u16 = 0x1503;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x02;

/// OpenRGB detector name; the controller takes it as its name.
const NAME: &str = "Glorious Model I";
const DEFAULT_VENDOR: &str = "Glorious";

const REPORT_LEN: usize = 64;

/// OpenRGB `LAVIEW_TECHNOLOGY_MODE_*`.
const MODE_OFF: u8 = 0x00;
const MODE_STATIC: u8 = 0x01;
const MODE_FLASHING: u8 = 0x02;
const MODE_BREATHING: u8 = 0x04;
const MODE_SPECTRUM_CYCLE: u8 = 0x06;
const MODE_RAINBOW_WAVE: u8 = 0x10;
const MODE_CHASE: u8 = 0x11;
const MODE_WAVE: u8 = 0x14;
const MODE_SPECTRUM_BREATHING: u8 = 0x15;

/// OpenRGB `LAVIEW_TECHNOLOGY_SPEED_*`: slowest, normal (initial), fastest.
const SPEED_SLOW: u32 = 1;
const SPEED_NORMAL: u32 = 50;
const SPEED_FAST: u32 = 100;
/// OpenRGB `LAVIEW_TECHNOLOGY_BRIGHTNESS_*`: dimmest, normal (initial),
/// brightest. 50 is the brightness `set_colors` uses.
const BRIGHTNESS_DIM: u32 = 0;
const BRIGHTNESS_NORMAL: u32 = 50;
const BRIGHTNESS_FULL: u32 = 100;
const BRIGHTNESS: u8 = BRIGHTNESS_NORMAL as u8;

/// The colour bytes (offset 17) of modes without a colour: OpenRGB injects
/// these seven default colours.
const DEFAULT_SCHEME: [u8; 21] = [
    0xFF, 0x00, 0x00, 0xFF, 0xA5, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x7F, 0xFF, 0x00,
    0x00, 0xFF, 0x8B, 0x00, 0xFF,
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LaviewTechnology)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID_GLORIOUS_MODEL_I)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB `SetMode`: `color` is the effect's colour, `None` for the
/// effects that have none (they get [`DEFAULT_SCHEME`]).
fn mode_report(mode: u8, brightness: u8, speed: u8, color: Option<Rgb>) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0] = 0xA1;
    report[1] = 0x0C;
    report[5] = 0x01; // profile
    report[16] = mode;

    match (mode, color) {
        (MODE_STATIC | MODE_BREATHING, Some(color)) => {
            report[17] = color.r;
            report[18] = color.g;
            report[19] = color.b;
        }
        _ => report[17..17 + DEFAULT_SCHEME.len()].copy_from_slice(&DEFAULT_SCHEME),
    }

    report[56] = brightness;
    report[58] = speed;
    report[60] = 0;

    report
}

/// OpenRGB `SetMode` for the Static effect (speed 0: it has none).
fn static_report(brightness: u8, color: Rgb) -> [u8; REPORT_LEN] {
    mode_report(MODE_STATIC, brightness, 0, Some(color))
}

/// The slow-to-fast and dim-to-bright ranges shared by the effects.
fn effect(name: &str, value: u8) -> ModeInfo {
    ModeInfo::new(name, u32::from(value))
        .with_brightness(BRIGHTNESS_DIM, BRIGHTNESS_FULL, BRIGHTNESS_NORMAL)
        .with_speed(SPEED_SLOW, SPEED_FAST, SPEED_NORMAL)
}

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Custom", u32::from(MODE_STATIC))
            .with_brightness(BRIGHTNESS_DIM, BRIGHTNESS_FULL, BRIGHTNESS_NORMAL)
            .with_per_led_colors(),
        effect("Flashing", MODE_FLASHING),
        effect("Chase", MODE_CHASE),
        effect("Wave", MODE_WAVE),
        effect("Spectrum Cycle", MODE_SPECTRUM_CYCLE),
        effect("Breathing", MODE_BREATHING).with_mode_colors(1, 1, &[Rgb::new(255, 0, 0)]),
        effect("Spectrum Breathing", MODE_SPECTRUM_BREATHING),
        effect("Rainbow Wave", MODE_RAINBOW_WAVE),
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
}

/// OpenRGB `DeviceUpdateMode`: the report for `mode` with `settings`; the
/// colour comes from `colors` (per-LED colour mode) or the settings (the
/// mode's own colour).
fn report_for(
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<[u8; REPORT_LEN], Error> {
    let color =
        match settings.color_mode {
            ColorMode::PerLed => Some(colors.first().copied().ok_or_else(|| {
                Error::protocol(format!("{} takes 1 colour, got none", mode.name))
            })?),
            ColorMode::ModeSpecific => {
                Some(settings.colors.first().copied().ok_or_else(|| {
                    Error::protocol(format!("{} needs its own colour", mode.name))
                })?)
            }
            ColorMode::None | ColorMode::Random => None,
        };

    Ok(mode_report(
        mode.value as u8,
        settings.brightness as u8,
        settings.speed as u8,
        color,
    ))
}

trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

struct LaviewTechnology;

impl Driver for LaviewTechnology {
    fn name(&self) -> &'static str {
        "laview_technology"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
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
                Ok(io) => devices.push(Box::new(LaviewDevice {
                    info: build_info(&node),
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
    if controller.name != NAME || !is_supported(node) {
        return None;
    }

    // Effect modes have no colour to import; "Off" imports as black
    let colors = if matches!(controller.active_mode_name(), Some("Custom" | "Off")) {
        controller.effective_colors()
    } else {
        Vec::new()
    };

    if colors.len() != 1 {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: if node.manufacturer.is_empty() {
            DEFAULT_VENDOR.to_string()
        } else {
            node.manufacturer.clone()
        },
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: "laview_technology".to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
    }
}

struct LaviewDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for LaviewDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.io
            .send_feature(&static_report(BRIGHTNESS, *color))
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
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let report = report_for(&mode, settings, colors)?;

        self.io.send_feature(&report).map_err(|err| {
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

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID_GLORIOUS_MODEL_I,
            interface_number: Some(1),
            serial: "0000000000".to_string(),
            name: String::new(),
            manufacturer: "Glorious".to_string(),
            product: "Model I".to_string(),
            physical_path: "usb-0000:0d:00.0-5/input1".to_string(),
            usages: vec![HidUsage {
                page: 0xFF01,
                usage: 0x02,
            }],
        }
    }

    #[test]
    fn builds_the_static_report() {
        let report = static_report(50, Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(report.len(), 64);
        assert_eq!(report[..6], [0xA1, 0x0C, 0, 0, 0, 1]);
        assert_eq!(report[16..20], [1, 0xAA, 0xBB, 0xCC]);
        assert_eq!(report[56], 50);
        assert_eq!(report[58], 0);
        assert_eq!(report.iter().filter(|&&byte| byte != 0).count(), 8);
    }

    #[test]
    fn matches_interface_and_usage() {
        assert!(is_supported(&node()));

        let mut other = node();
        other.interface_number = Some(0);
        assert!(!is_supported(&other));

        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF01,
            usage: 0x01,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0x1504;
        assert!(!is_supported(&other));
    }

    #[test]
    fn describes_the_mouse() {
        let info = build_info(&node());

        assert_eq!(info.name, "Glorious Model I");
        assert_eq!(info.vendor, "Glorious");
        assert_eq!(info.kind, DeviceKind::Mouse);
        assert_eq!(info.led_count(), 1);
        // An all-zero serial is not an identity
        assert_eq!(info.id, "hid:22d4:1503:usb-0000:0d:00.0-5");
    }

    #[test]
    fn imports_only_the_static_and_off_modes() {
        let profile = r#"{"controllers": [
            {"name": "Glorious Model I", "location": "HID: /dev/hidraw4",
             "active_mode": 0, "modes": [{"name": "Custom"}, {"name": "Wave"}], "colors": [16711680]},
            {"name": "Glorious Model I", "location": "HID: /dev/hidraw4",
             "active_mode": 1, "modes": [{"name": "Custom"}, {"name": "Wave"}], "colors": [16711680]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &node()).unwrap();
        assert_eq!(config.colors, vec![Rgb::new(0, 0, 255)]);
        assert!(import_with(&controllers[1], &node()).is_none());
    }

    fn report(index: usize, choice: impl FnOnce(&mut ModeChoice), colors: &[Rgb]) -> [u8; 64] {
        let mode = &mode_list()[index];
        let mut wanted = ModeChoice::new(mode.name.as_str());
        choice(&mut wanted);

        report_for(mode, &mode.settings(&wanted), colors).unwrap()
    }

    #[test]
    fn the_mode_list_is_consistent_and_in_openrgb_order() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Flashing",
                "Chase",
                "Wave",
                "Spectrum Cycle",
                "Breathing",
                "Spectrum Breathing",
                "Rainbow Wave",
                "Off"
            ]
        );

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0x01, 0x02, 0x11, 0x14, 0x06, 0x04, 0x15, 0x10, 0x00]
        );

        // Custom: brightness only
        assert!(modes[0].has_brightness() && !modes[0].has_speed());
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[0].defaults.brightness, 50);

        // The effects: brightness 0..100, speed 1..100, both initially 50
        for mode in &modes[1..8] {
            assert_eq!(
                (
                    mode.brightness_min,
                    mode.brightness_max,
                    mode.defaults.brightness
                ),
                (0, 100, 50)
            );
            assert_eq!(
                (mode.speed_min, mode.speed_max, mode.defaults.speed),
                (1, 100, 50)
            );
            assert!(!mode.saves_automatically());
        }

        assert_eq!(modes[3].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[5].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(modes[5].colors_min, 1);
        assert_eq!(modes[5].colors_max, 1);
        assert_eq!(modes[5].defaults.colors, vec![Rgb::new(255, 0, 0)]);

        // Off: no parameters, automatic save
        assert!(modes[8].saves_automatically());
        assert!(!modes[8].has_brightness() && !modes[8].has_speed());
    }

    #[test]
    fn custom_matches_set_colors_at_default_brightness() {
        let color = Rgb::new(0xAA, 0xBB, 0xCC);

        assert_eq!(
            report(0, |_| {}, &[color]),
            static_report(BRIGHTNESS, color)
        );
    }

    #[test]
    fn custom_takes_the_brightness_and_the_led_colour() {
        let report = report(
            0,
            |choice| choice.brightness = Some(80),
            &[Rgb::new(1, 2, 3)],
        );

        assert_eq!(report[..6], [0xA1, 0x0C, 0, 0, 0, 1]);
        assert_eq!(report[16..20], [0x01, 1, 2, 3]);
        assert_eq!(report[56], 80);
        assert_eq!(report[58], 0);
    }

    #[test]
    fn effects_carry_speed_brightness_and_the_default_colours() {
        let report = report(
            2,
            |choice| {
                choice.speed = Some(70);
                choice.brightness = Some(20);
            },
            &[Rgb::new(1, 2, 3)],
        );

        // Chase: mode 0x11, the led colour is not used
        assert_eq!(report[16], 0x11);
        assert_eq!(report[17..38], DEFAULT_SCHEME);
        assert_eq!(report[56], 20);
        assert_eq!(report[58], 70);
        assert_eq!(report[38..56], [0; 18]);
    }

    #[test]
    fn breathing_uses_its_own_colour() {
        let report = report(
            5,
            |choice| choice.colors = Some(vec![Rgb::new(9, 8, 7)]),
            &[Rgb::new(1, 2, 3)],
        );

        assert_eq!(report[16..20], [0x04, 9, 8, 7]);
        assert_eq!(report[20..38], [0; 18]);
        assert_eq!((report[56], report[58]), (50, 50));

        // The initial colour is red
        let report = report_for(
            &mode_list()[5],
            &mode_list()[5].settings(&ModeChoice::new("Breathing")),
            &[Rgb::BLACK],
        )
        .unwrap();

        assert_eq!(report[17..20], [255, 0, 0]);
    }

    #[test]
    fn off_sends_mode_zero_with_the_default_colours_and_no_levels() {
        let report = report(8, |_| {}, &[Rgb::WHITE]);

        assert_eq!(report[..6], [0xA1, 0x0C, 0, 0, 0, 1]);
        assert_eq!(report[16], 0x00);
        assert_eq!(report[17..38], DEFAULT_SCHEME);
        assert_eq!((report[56], report[58], report[60]), (0, 0, 0));
    }

    #[test]
    fn colour_modes_refuse_to_run_without_a_colour() {
        let mode = &mode_list()[0];

        assert!(report_for(mode, &mode.settings(&ModeChoice::new("Custom")), &[]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // `LaviewDevice` owns a hidraw node, so this checks the report it
        // sends: set_colors is stateless and always sends the Static report,
        // which is also what the "Custom" mode sends at its default
        // brightness; it differs from every effect report.
        let color = Rgb::new(1, 2, 3);
        let modes = mode_list();
        let custom = report_for(&modes[0], &modes[0].defaults, &[color]).unwrap();

        assert_eq!(custom, static_report(BRIGHTNESS, color));

        for mode in &modes[1..] {
            let settings = mode.defaults.clone();
            let report = report_for(mode, &settings, &[color]).unwrap();

            assert_ne!(report, custom, "{}", mode.name);
            assert_ne!(report[16], MODE_STATIC, "{}", mode.name);
        }
    }
}
