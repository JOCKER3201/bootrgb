// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI Vigor GK30 keyboard (USB id 0DB0:0B30), six lighting zones with a
//! seven-colour palette.
//!
//! Ported from OpenRGB 1.1 `Controllers/MSIVigorController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Matching, as `REGISTER_HID_DETECTOR_IPU("MSI Vigor GK30 controller",
//! ..., 0x0DB0, 0x0B30, 1, 0xFF01, 1)`: interface 1, usage page 0xFF01,
//! usage 1. Detection only opens the node; nothing is sent.
//!
//! The keyboard takes 8-byte feature reports with report id 7:
//! `07 FF <mode> <colours> <direction> <speed> <brightness>`. OpenRGB's
//! "Custom" mode (mode value 0x70, brightness 3) gives each of the six
//! zones its own colour, two zones per byte (zone 0 in the high nibble of
//! byte 3, zone 1 in the low one, zones 2/3 in byte 4, zones 4/5 in byte
//! 5). A colour is an index into the keyboard's palette (0 red, 1 yellow,
//! 2 green, 3 cyan, 4 blue, 5 magenta, 6 white), which OpenRGB picks with
//! its own rule: the channels that equal the brightest channel are "on"
//! (integer division, as in OpenRGB, so `(200, 100, 0)` is red and `(10,
//! 10, 200)` is blue). Black is not in the palette: when all six zones are
//! black the report selects the Off mode (0x00); a black zone next to
//! coloured ones becomes red, exactly as in OpenRGB.
//!
//! Lighting modes, as OpenRGB's eight (Custom, Static, Off, Breathing,
//! Rainbow, Meteor, Ripple, Dimming): every mode is one such report,
//! `07 FF <mode value> <colour> <direction> <speed> <brightness>`.
//! Custom takes the per-zone colours (above). Static, Breathing and
//! Dimming take one palette colour from the mode colour (black = Off), and
//! Breathing shifts the index by one because index 0 means "random";
//! Breathing with random colours sends 0. The direction byte (Rainbow and
//! Meteor), the speed byte and the brightness byte are written for the
//! modes that have them. There are no zone modes. "Custom" is the mode
//! `set_colors` uses.
//!
//! The keyboard stores the mode it was given (OpenRGB marks every mode
//! "automatic save"); there is no save command and none is sent.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "msi_vigor";
const DEVICE_NAME: &str = "MSI Vigor GK30 controller";
const VENDOR: &str = "MSI";

const VENDOR_ID: u16 = 0x0DB0;
const PRODUCT_ID: u16 = 0x0B30;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 1;

const REPORT_SIZE: usize = 8;
const REPORT_ID: u8 = 0x07;
const LED_COUNT: usize = 6;
const PAUSE: Duration = Duration::from_millis(10);

const MODE_OFF: u8 = 0x00;
const MODE_STATIC: u8 = 0x10;
const MODE_BREATHING: u8 = 0x20;
const MODE_RAINBOW: u8 = 0x30;
const MODE_METEOR: u8 = 0x40;
const MODE_RIPPLE: u8 = 0x50;
const MODE_DIMMING: u8 = 0x60;
const MODE_CUSTOM: u8 = 0x70;

const BRIGHTNESS_MIN: u32 = 0x01;
const BRIGHTNESS_MAX: u32 = 0x03;
const SPEED_MIN: u32 = 0x01;
const SPEED_MAX: u32 = 0x03;

/// `argb_colour_index_data[r][g][b]`, with r, g and b 0 or 1.
const PALETTE: [[[u8; 2]; 2]; 2] = [[[0x00, 0x04], [0x02, 0x03]], [[0x00, 0x05], [0x01, 0x06]]];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiVigor)]
}

/// `GetColourIndex`: the palette index of a colour.
fn colour_index(color: Rgb) -> u8 {
    let largest = color.r.max(color.g).max(color.b).max(1);
    // Integer division like OpenRGB: a channel is on only when it equals
    // the largest one
    let on = |channel: u8| usize::from(channel / largest);

    PALETTE[on(color.r)][on(color.g)][on(color.b)]
}

/// OpenRGB's mode list (`RGBController_MSIVigorGK30`). The mode colours
/// start black like OpenRGB's `colors.resize(1)`; one colour is all the
/// keyboard takes.
fn mode_list() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_MIN);
    let color = |mode: ModeInfo| mode.with_mode_colors(1, 1, &[Rgb::BLACK]);

    vec![
        brightness(ModeInfo::new("Custom", u32::from(MODE_CUSTOM)).with_per_led_colors())
            .with_flags(save),
        brightness(color(ModeInfo::new("Static", u32::from(MODE_STATIC)))).with_flags(save),
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(save),
        speed(brightness(
            color(ModeInfo::new("Breathing", u32::from(MODE_BREATHING))).with_random_colors(),
        ))
        .with_flags(save),
        speed(brightness(ModeInfo::new(
            "Rainbow",
            u32::from(MODE_RAINBOW),
        )))
        .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
        .with_flags(save),
        speed(brightness(ModeInfo::new("Meteor", u32::from(MODE_METEOR))))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
            .with_flags(save),
        speed(brightness(ModeInfo::new("Ripple", u32::from(MODE_RIPPLE)))).with_flags(save),
        speed(brightness(color(ModeInfo::new(
            "Dimming",
            u32::from(MODE_DIMMING),
        ))))
        .with_flags(save),
    ]
}

/// `MSIVigorGK30Controller::SetMode`: the report for `mode` with its
/// settings. `colors` are the six per-zone colours (Custom).
fn mode_report(mode: &ModeInfo, settings: &ModeSettings, colors: &[Rgb]) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    let color_at = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);

    report[0] = REPORT_ID;
    report[1] = 0xFF;
    report[2] = mode.value as u8;

    match settings.color_mode {
        // One colour; black is not a palette colour, so it selects Off
        ColorMode::ModeSpecific => {
            let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);

            if color == Rgb::BLACK {
                report[2] = MODE_OFF;
                return report;
            }

            report[3] = colour_index(color);
        }
        // Six zone colours, two per byte; all black selects Off
        ColorMode::PerLed => {
            if (0..LED_COUNT).all(|zone| color_at(zone) == Rgb::BLACK) {
                report[2] = MODE_OFF;
                return report;
            }

            for zone in 0..LED_COUNT {
                let index = colour_index(color_at(zone));

                report[3 + zone / 2] += if zone % 2 == 0 { index << 4 } else { index };
            }
        }
        ColorMode::None | ColorMode::Random => {}
    }

    // The palette index is shifted in Breathing: 0 means random
    if mode.value == u32::from(MODE_BREATHING) {
        if settings.color_mode == ColorMode::Random {
            report[3] = 0x00;
        } else {
            report[3] += 1;
        }
    }

    if mode.has(ModeFlags::DIRECTION_LR) {
        report[4] = settings.direction.openrgb_value() as u8;
    }

    if mode.has_speed() {
        report[5] = settings.speed as u8;
    }

    if mode.has_brightness() {
        report[6] = settings.brightness as u8;
    }

    report
}

/// `SetMode` for the Custom mode: the report for six zone colours.
fn custom_report(colors: &[Rgb; LED_COUNT]) -> [u8; REPORT_SIZE] {
    let custom = &mode_list()[0];

    mode_report(custom, &custom.defaults, colors)
}

/// The feature report channel, so reports can be checked in the tests.
trait Port {
    /// Sends one feature report (`report[0]` is the report id).
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Port for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        let result = self.send_feature_report(report).map(|_| ());

        thread::sleep(PAUSE);
        result
    }
}

struct VigorDevice<P: Port> {
    info: DeviceInfo,
    port: P,
}

impl<P: Port + Send> Device for VigorDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut zones = [Rgb::BLACK; LED_COUNT];

        for (zone, color) in zones.iter_mut().zip(colors) {
            *zone = *color;
        }

        self.port
            .send_feature(&custom_report(&zones))
            .map_err(|err| Error::io(format!("{DEVICE_NAME}: setting colours"), err))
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
            .ok_or_else(|| Error::unsupported(format!("{DEVICE_NAME}: no mode {index}")))?;

        self.port
            .send_feature(&mode_report(&mode, settings, colors))
            .map_err(|err| Error::io(format!("{DEVICE_NAME}: setting mode {}", mode.name), err))
    }
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

struct MsiVigor;

impl Driver for MsiVigor {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in candidates {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(port) => devices.push(Box::new(VigorDevice {
                    info: device_info(&node),
                    port,
                })),
                Err(err) => ctx.log(format!("cannot open {}: {err}", node.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// The colours OpenRGB shows: the mode colour on every zone in the Static
/// and the colour modes, otherwise the per-zone colours (all black in Off).
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode)
            if matches!(mode.name.as_str(), "Static" | "Breathing" | "Dimming")
                && !mode.colors.is_empty() =>
        {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    }
}

/// Maps an OpenRGB GK30 controller to the id of the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != VENDOR {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = import_colors(controller);

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Port for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn palette_indices() {
        let index = |r, g, b| colour_index(Rgb::new(r, g, b));

        assert_eq!(index(255, 0, 0), 0x00); // red
        assert_eq!(index(255, 255, 0), 0x01); // yellow
        assert_eq!(index(0, 255, 0), 0x02); // green
        assert_eq!(index(0, 255, 255), 0x03); // cyan
        assert_eq!(index(0, 0, 255), 0x04); // blue
        assert_eq!(index(255, 0, 255), 0x05); // magenta
        assert_eq!(index(255, 255, 255), 0x06); // white
    }

    #[test]
    fn palette_uses_openrgbs_integer_division() {
        let index = |r, g, b| colour_index(Rgb::new(r, g, b));

        // Only channels equal to the brightest one are on
        assert_eq!(index(200, 100, 0), 0x00);
        assert_eq!(index(10, 10, 200), 0x04);
        assert_eq!(index(30, 30, 30), 0x06);
        assert_eq!(index(1, 1, 0), 0x01);
        // Black is red in the table; the Off mode covers all-black
        assert_eq!(index(0, 0, 0), 0x00);
    }

    #[test]
    fn custom_report_packs_two_zones_per_byte() {
        let colors = [
            Rgb::new(255, 0, 0),     // 0 red
            Rgb::new(0, 255, 0),     // 2 green
            Rgb::new(0, 0, 255),     // 4 blue
            Rgb::new(255, 255, 255), // 6 white
            Rgb::new(255, 255, 0),   // 1 yellow
            Rgb::new(255, 0, 255),   // 5 magenta
        ];

        assert_eq!(
            custom_report(&colors),
            [0x07, 0xFF, 0x70, 0x02, 0x46, 0x15, 0x03, 0x00]
        );
    }

    #[test]
    fn all_black_selects_the_off_mode() {
        assert_eq!(
            custom_report(&[Rgb::BLACK; LED_COUNT]),
            [0x07, 0xFF, 0x00, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn a_black_zone_among_colours_is_red() {
        let mut colors = [Rgb::new(0, 0, 255); LED_COUNT];
        colors[1] = Rgb::BLACK;

        // Zone 1 is the low nibble of byte 3: index 0
        assert_eq!(custom_report(&colors)[3], 0x40);
        assert_eq!(custom_report(&colors)[2], 0x70);
    }

    #[test]
    fn device_sends_one_report() {
        let mut device = VigorDevice {
            info: device_info(&node(Some(1), 0xFF01, 1)),
            port: Recorder::default(),
        };

        assert_eq!(device.info().led_count(), 6);
        assert_eq!(device.info().id, "hid:0db0:0b30:usb-0000:00:14.0-3");

        device.set_colors(&[Rgb::new(0, 255, 0); 6]).unwrap();
        assert_eq!(device.port.reports.len(), 1);
        assert_eq!(
            device.port.reports[0],
            [0x07, 0xFF, 0x70, 0x22, 0x22, 0x22, 0x03, 0x00]
        );

        // Fewer colours than zones: the rest is black
        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(device.port.reports[1][3], 0x60);
        assert_eq!(device.port.reports[1][4], 0x00);
    }

    #[test]
    fn detection_requires_interface_and_usage() {
        assert!(is_candidate(&node(Some(1), 0xFF01, 1)));
        assert!(!is_candidate(&node(Some(0), 0xFF01, 1)));
        assert!(!is_candidate(&node(Some(1), 0xFF00, 1)));
        assert!(!is_candidate(&node(Some(1), 0xFF01, 2)));
        assert!(!is_candidate(&node(None, 0xFF01, 1)));
    }

    #[test]
    fn imports_a_profile_controller() {
        let nodes = [node(Some(1), 0xFF01, 1)];
        let controller = OpenRgbController {
            name: "MSI Vigor GK30 controller".to_string(),
            vendor: "MSI".to_string(),
            location: "HID: /dev/hidraw2".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Static".to_string(),
                colors: vec![Rgb::new(0, 255, 255)],
            }],
            colors: vec![Rgb::BLACK; 6],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:0db0:0b30:usb-0000:00:14.0-3");
        assert_eq!(config.colors, vec![Rgb::new(0, 255, 255); 6]);

        let custom = OpenRgbController {
            modes: vec![OpenRgbMode {
                name: "Custom".to_string(),
                colors: Vec::new(),
            }],
            colors: vec![Rgb::new(255, 0, 0); 6],
            ..controller.clone()
        };
        assert_eq!(
            import_with(&custom, &nodes).unwrap().colors,
            vec![Rgb::new(255, 0, 0); 6]
        );

        let moved = OpenRgbController {
            location: "HID: /dev/hidraw8".to_string(),
            ..controller
        };
        assert!(import_with(&moved, &nodes).is_none());
    }

    fn report_for(name: &str, choice: ModeChoice, colors: &[Rgb]) -> [u8; REPORT_SIZE] {
        let modes = mode_list();
        let mut device = VigorDevice {
            info: device_info(&node(Some(1), 0xFF01, 1)),
            port: Recorder::default(),
        };
        let index = crate::mode::find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);

        device.set_mode(index, &settings, colors).unwrap();
        assert_eq!(device.port.reports.len(), 1);
        device.port.reports[0].clone().try_into().unwrap()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Static",
                "Off",
                "Breathing",
                "Rainbow",
                "Meteor",
                "Ripple",
                "Dimming"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0x70, 0x10, 0x00, 0x20, 0x30, 0x40, 0x50, 0x60]);
        assert!(modes.iter().all(ModeInfo::saves_automatically));

        let custom = &modes[0];
        assert_eq!(custom.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(
            (
                custom.brightness_min,
                custom.brightness_max,
                custom.defaults.brightness
            ),
            (1, 3, 3)
        );

        let breathing = &modes[3];
        assert_eq!(
            breathing.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(breathing.defaults.speed, 1);

        assert_eq!(modes[4].directions(), [Direction::Left, Direction::Right]);
        assert!(modes[6].directions().is_empty());
        assert!(!modes[2].has_speed() && !modes[2].has_brightness());
    }

    #[test]
    fn custom_mode_is_what_set_colors_sends() {
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
            Rgb::WHITE,
            Rgb::new(255, 255, 0),
            Rgb::new(255, 0, 255),
        ];
        let report = report_for("Custom", ModeChoice::new("Custom"), &colors);

        assert_eq!(report, [0x07, 0xFF, 0x70, 0x02, 0x46, 0x15, 0x03, 0x00]);
        assert_eq!(report, custom_report(&colors));

        // Brightness is a parameter of Custom
        let dim = report_for(
            "Custom",
            ModeChoice {
                brightness: Some(1),
                ..ModeChoice::new("Custom")
            },
            &colors,
        );
        assert_eq!(dim[6], 1);
        assert_eq!(&dim[..6], &report[..6]);
    }

    #[test]
    fn static_sends_one_palette_colour() {
        let report = report_for(
            "Static",
            ModeChoice {
                colors: Some(vec![Rgb::new(0, 255, 255)]),
                brightness: Some(2),
                ..ModeChoice::new("Static")
            },
            &[Rgb::BLACK; 6],
        );

        // Cyan is index 3; no speed and no direction in Static
        assert_eq!(report, [0x07, 0xFF, 0x10, 0x03, 0x00, 0x00, 0x02, 0x00]);

        // A black mode colour selects Off, nothing else is sent
        let off = report_for("Static", ModeChoice::new("Static"), &[Rgb::WHITE; 6]);
        assert_eq!(off, [0x07, 0xFF, 0x00, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn off_has_no_parameters() {
        let report = report_for("Off", ModeChoice::new("Off"), &[Rgb::WHITE; 6]);

        assert_eq!(report, [0x07, 0xFF, 0x00, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn breathing_shifts_the_palette_index() {
        let red = report_for(
            "Breathing",
            ModeChoice {
                colors: Some(vec![Rgb::new(255, 0, 0)]),
                speed: Some(3),
                brightness: Some(2),
                ..ModeChoice::new("Breathing")
            },
            &[Rgb::BLACK; 6],
        );
        // Red (index 0) becomes 1; speed 3, brightness 2
        assert_eq!(red, [0x07, 0xFF, 0x20, 0x01, 0x00, 0x03, 0x02, 0x00]);

        let white = report_for(
            "Breathing",
            ModeChoice {
                colors: Some(vec![Rgb::WHITE]),
                ..ModeChoice::new("Breathing")
            },
            &[Rgb::BLACK; 6],
        );
        assert_eq!(white[3], 0x07);

        // Random colours: palette byte 0
        let random = report_for(
            "Breathing",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::new("Breathing")
            },
            &[Rgb::BLACK; 6],
        );
        assert_eq!(random, [0x07, 0xFF, 0x20, 0x00, 0x00, 0x01, 0x03, 0x00]);
    }

    #[test]
    fn rainbow_and_meteor_send_direction_speed_brightness() {
        let rainbow = report_for(
            "Rainbow",
            ModeChoice {
                direction: Some(Direction::Right),
                speed: Some(2),
                brightness: Some(1),
                ..ModeChoice::new("Rainbow")
            },
            &[Rgb::BLACK; 6],
        );
        assert_eq!(rainbow, [0x07, 0xFF, 0x30, 0x00, 0x01, 0x02, 0x01, 0x00]);

        let meteor = report_for("Meteor", ModeChoice::new("Meteor"), &[Rgb::BLACK; 6]);
        assert_eq!(meteor, [0x07, 0xFF, 0x40, 0x00, 0x00, 0x01, 0x03, 0x00]);
    }

    #[test]
    fn ripple_has_no_direction_and_dimming_a_colour() {
        let ripple = report_for(
            "Ripple",
            ModeChoice {
                direction: Some(Direction::Right),
                speed: Some(3),
                ..ModeChoice::new("Ripple")
            },
            &[Rgb::BLACK; 6],
        );
        assert_eq!(ripple, [0x07, 0xFF, 0x50, 0x00, 0x00, 0x03, 0x03, 0x00]);

        let dimming = report_for(
            "Dimming",
            ModeChoice {
                colors: Some(vec![Rgb::new(0, 0, 255)]),
                speed: Some(2),
                ..ModeChoice::new("Dimming")
            },
            &[Rgb::BLACK; 6],
        );
        // Blue is index 4, not shifted outside Breathing
        assert_eq!(dimming, [0x07, 0xFF, 0x60, 0x04, 0x00, 0x02, 0x03, 0x00]);
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
            Rgb::new(255, 255, 0),
            Rgb::new(0, 255, 255),
            Rgb::new(255, 0, 255),
        ];
        let mut fresh = VigorDevice {
            info: device_info(&node(Some(1), 0xFF01, 1)),
            port: Recorder::default(),
        };

        fresh.set_colors(&colors).unwrap();

        // The keyboard keeps no state here: every report names its mode, so
        // the colours are the Custom report whatever ran before
        for index in 1..mode_list().len() {
            let mut device = VigorDevice {
                info: device_info(&node(Some(1), 0xFF01, 1)),
                port: Recorder::default(),
            };
            let mode = device.modes()[index].clone();
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            device.set_colors(&colors).unwrap();
            device.set_mode(index, &settings, &colors).unwrap();
            device.set_colors(&colors).unwrap();

            assert_eq!(device.port.reports.len(), 3, "{}", mode.name);
            assert_eq!(
                device.port.reports[2], fresh.port.reports[0],
                "{}",
                mode.name
            );
            assert_eq!(device.port.reports[2][2], MODE_CUSTOM, "{}", mode.name);
        }
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut device = VigorDevice {
            info: device_info(&node(Some(1), 0xFF01, 1)),
            port: Recorder::default(),
        };

        assert!(device
            .set_mode(8, &ModeSettings::default(), &[Rgb::BLACK; 6])
            .is_err());
        assert!(device.port.reports.is_empty());
    }
}
