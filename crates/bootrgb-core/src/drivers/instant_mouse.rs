// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Mice with the Instant Microelectronics RGB chip (USB 30FA:xxxx): Advanced
//! GTA 250, Anko KM43243952 and KM43277483, Ant Esports GM600.
//!
//! Ported from OpenRGB's `InstantMouseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; original
//! driver by Morgan Guimard): the four detector registrations, the 8-byte
//! feature reports and the 4-bit inverted colour encoding.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x30FA, one of
//! the product ids below, interface 1, usage page 0xFF01, usage 0x01.
//! (OpenRGB's registration of the GM600 writes the usage as `0001`, an
//! octal literal equal to 1.) Detection only opens the node.
//!
//! Writing colours (`set_colors`) sends OpenRGB's "Direct" sequence, all
//! feature reports with report id 0x07:
//!
//! 1. mode: `07 13 FF A0 0B 00 A0 00` (mode 0x0A, speed 0, direction 0, LED
//!    mask 0xB, brightness 7 = full, which the protocol stores inverted);
//! 2. six colour reports `07 14 <slot<<4|G> <R<<4|B> 00 00 00 00` for the
//!    DPI slots 0, 2, 4, 6, 8 and 10. Each channel is reduced to 4 bits and
//!    inverted, `0xF - value / 16`.
//!
//! The mouse has no save command in this protocol and none is sent.
//!
//! Modes (OpenRGB's names, spelling and order): Direct, Rainbow wave,
//! Spectrum cycle, Breathing, Fill, Loop, then for the GM600 only
//! Enrpatured (sic), Flicker, Ripple and Star treck, and Off last. The
//! Breathing value is 0x08, or 0x09 on the GM600. `set_mode` ports
//! `DeviceUpdateMode`: Off sends the mode report of Direct with speed 0 and
//! brightness 0, then the colour black; every other mode sends the mode
//! report `07 13 FF <mode<<4|speed> <direction<<4|0B> <0F - brightness>
//! <mode & F0> 00` (speed 0 to 5; brightness 0 to 7; speed, brightness and
//! direction are 0 for modes without them, as OpenRGB's initial values),
//! followed by the six colour reports of the mode's own colour for
//! Breathing, the only mode with one. Direct sends the mode report with
//! its brightness setting and the six colour reports of the LED's colour.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "instant_mouse";

const INSTANT_MICROELECTRONICS_VID: u16 = 0x30FA;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

const REPORT_ID: u8 = 0x07;
const REPORT_SIZE: usize = 8;
const SET_MODE: u8 = 0x13;
const SET_COLOR: u8 = 0x14;

const MODE_DIRECT: u8 = 0x0A;
const MODE_OFF: u8 = 0xFF;
const MODE_FILL_DRAIN: u8 = 0x03;
const MODE_LOOP: u8 = 0x04;
const MODE_SPECTRUM_CYCLE: u8 = 0x06;
const MODE_RAINBOW_WAVE: u8 = 0x07;
const MODE_BREATHING: u8 = 0x08;
/// The GM600 breathes with another mode value.
const MODE_BREATHING_GM600: u8 = 0x09;
const MODE_ENRAPTURED: u8 = 0xBB;
const MODE_FLICKER: u8 = 0xB8;
const MODE_RIPPLE: u8 = 0xBA;
const MODE_STAR_TREK: u8 = 0xB9;

/// The Ant Esports GM600 (`ANTESPORTS_GM600_PID`), the only model with the
/// extra modes.
const GM600_PRODUCT_ID: u16 = 0x1040;

/// OpenRGB's speed range is 0 to 5, brightness 0 (off) to 7 (full).
const SPEED_MIN: u8 = 0x00;
const SPEED_MAX: u8 = 0x05;
const BRIGHTNESS_MIN: u8 = 0x00;
const BRIGHTNESS_MAX: u8 = 0x07;
/// OpenRGB's LED mask constant.
const LED_MASK: u8 = 0xB;

/// One mouse the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector name; OpenRGB also shows it as the vendor.
    name: &'static str,
    product_id: u16,
}

const MODELS: [Model; 4] = [
    Model {
        name: "Advanced GTA 250 USB Gaming Mouse",
        product_id: 0x1030,
    },
    Model {
        name: "Anko KM43243952 USB Gaming Mouse",
        product_id: 0x1440,
    },
    Model {
        name: "Anko KM43277483 USB Gaming Mouse",
        product_id: 0x1540,
    },
    Model {
        name: "AntEsports GM600 USB Gaming Mouse",
        product_id: 0x1040,
    },
];

impl Model {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(INSTANT_MICROELECTRONICS_VID, self.product_id)
            && info.interface_number == Some(INTERFACE)
            && info.has_usage(USAGE_PAGE, USAGE)
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(InstantMouse)]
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

/// OpenRGB `SetMode`.
fn mode_report(mode: u8, speed: u8, brightness: u8, direction: u8) -> [u8; REPORT_SIZE] {
    [
        REPORT_ID,
        SET_MODE,
        0xFF,
        (mode << 4) | (speed & 0xF),
        (direction << 4) | LED_MASK,
        0xF - (brightness & 0xF),
        mode & 0xF0,
        0x00,
    ]
}

/// A colour channel as the mouse takes it: 4 bits, inverted.
fn channel(value: u8) -> u8 {
    0xF - value / 16
}

/// OpenRGB `SendColor`: one report per DPI slot.
fn color_reports(color: Rgb) -> Vec<[u8; REPORT_SIZE]> {
    let (red, green, blue) = (channel(color.r), channel(color.g), channel(color.b));

    (0..=0xAu8)
        .step_by(2)
        .map(|slot| {
            [
                REPORT_ID,
                SET_COLOR,
                (slot << 4) | (green & 0xF),
                (red << 4) | (blue & 0xF),
                0x00,
                0x00,
                0x00,
                0x00,
            ]
        })
        .collect()
}

/// What OpenRGB sends when the Direct mode is selected and its colour set.
fn show(sink: &mut dyn Sink, color: Rgb) -> io::Result<()> {
    show_with_brightness(sink, color, BRIGHTNESS_MAX)
}

/// [`show`] with a Direct brightness setting (0 to 7).
fn show_with_brightness(sink: &mut dyn Sink, color: Rgb, brightness: u8) -> io::Result<()> {
    sink.send_feature(&mode_report(MODE_DIRECT, 0, brightness, 0))?;

    for report in color_reports(color) {
        sink.send_feature(&report)?;
    }

    Ok(())
}

/// OpenRGB's mode list (`RGBController_InstantMouse`); the GM600 has four
/// more modes and another Breathing value.
fn mode_list(product_id: u16) -> Vec<ModeInfo> {
    let gm600 = product_id == GM600_PRODUCT_ID;
    let (slowest, fastest) = (u32::from(SPEED_MIN), u32::from(SPEED_MAX));
    let speed_default = fastest / 2;
    let (dimmest, brightest) = (u32::from(BRIGHTNESS_MIN), u32::from(BRIGHTNESS_MAX));

    let speed = |mode: ModeInfo| mode.with_speed(slowest, fastest, speed_default);
    let brightness = |mode: ModeInfo| mode.with_brightness(dimmest, brightest, brightest);
    let left_right =
        |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);

    let breathing = if gm600 {
        MODE_BREATHING_GM600
    } else {
        MODE_BREATHING
    };

    let mut modes = vec![
        brightness(ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors()),
        left_right(speed(ModeInfo::new(
            "Rainbow wave",
            u32::from(MODE_RAINBOW_WAVE),
        ))),
        speed(ModeInfo::new(
            "Spectrum cycle",
            u32::from(MODE_SPECTRUM_CYCLE),
        )),
        speed(
            ModeInfo::new("Breathing", u32::from(breathing)).with_mode_colors(1, 1, &[Rgb::BLACK]),
        ),
        left_right(brightness(speed(ModeInfo::new(
            "Fill",
            u32::from(MODE_FILL_DRAIN),
        )))),
        left_right(brightness(speed(ModeInfo::new(
            "Loop",
            u32::from(MODE_LOOP),
        )))),
    ];

    if gm600 {
        modes.push(speed(ModeInfo::new(
            "Enrpatured",
            u32::from(MODE_ENRAPTURED),
        )));
        modes.push(speed(ModeInfo::new("Flicker", u32::from(MODE_FLICKER))));
        modes.push(left_right(speed(ModeInfo::new(
            "Ripple",
            u32::from(MODE_RIPPLE),
        ))));
        modes.push(ModeInfo::new("Star treck", u32::from(MODE_STAR_TREK)));
    }

    modes.push(ModeInfo::new("Off", u32::from(MODE_OFF)));
    modes
}

/// OpenRGB `DeviceUpdateMode` (and the colours of `DeviceUpdateLEDs` for
/// Direct) for the mode `index` of [`mode_list`].
fn send_mode(
    sink: &mut dyn Sink,
    product_id: u16,
    index: usize,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<(), Error> {
    let modes = mode_list(product_id);
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode number {index}")))?;
    let value = mode.value as u8;
    let speed = if mode.has_speed() {
        settings.speed.min(u32::from(SPEED_MAX)) as u8
    } else {
        0
    };
    let brightness = if mode.has_brightness() {
        settings.brightness.min(u32::from(BRIGHTNESS_MAX)) as u8
    } else {
        0
    };
    let direction = if mode.directions().is_empty() {
        0
    } else {
        settings.direction.openrgb_value() as u8
    };

    let result = if value == MODE_DIRECT {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        show_with_brightness(sink, color, brightness)
    } else if value == MODE_OFF {
        sink.send_feature(&mode_report(MODE_DIRECT, 0, 0, 0))
            .and_then(|()| {
                color_reports(Rgb::BLACK)
                    .iter()
                    .try_for_each(|report| sink.send_feature(report))
            })
    } else {
        let own_color = if mode.has_mode_colors() && settings.color_mode == ColorMode::ModeSpecific
        {
            settings.colors.first().copied()
        } else {
            None
        };

        sink.send_feature(&mode_report(value, speed, brightness, direction))
            .and_then(|()| {
                own_color.map_or(Ok(()), |color| {
                    color_reports(color)
                        .iter()
                        .try_for_each(|report| sink.send_feature(report))
                })
            })
    };

    result.map_err(|err| Error::io(format!("setting the {} mode", mode.name), err))
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: "Instant Microelectronics".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
    }
}

struct InstantMouse;

impl Driver for InstantMouse {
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
                product_id: model.product_id,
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

/// OpenRGB shows the detector name as the controller's *vendor* (the name
/// stays empty), so either field may carry it.
fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.matches(node))?;

    if controller.vendor != model.name && controller.name != model.name {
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
    product_id: u16,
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
        mode_list(self.product_id)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        send_mode(&mut self.io, self.product_id, index, settings, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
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
            path: "/dev/hidraw9".into(),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x30FA,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let pids: Vec<u16> = MODELS.iter().map(|model| model.product_id).collect();
        assert_eq!(pids, [0x1030, 0x1440, 0x1540, 0x1040]);

        for model in &MODELS {
            assert!(model.matches(&node(model.product_id, Some(1), &[(0xFF01, 0x01)])));
            // Wrong interface, usage page or usage
            assert!(!model.matches(&node(model.product_id, Some(0), &[(0xFF01, 0x01)])));
            assert!(!model.matches(&node(model.product_id, None, &[(0xFF01, 0x01)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFF00, 0x01)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFF01, 0x02)])));
        }

        // A product id of another model does not match
        assert!(!MODELS[0].matches(&node(0x1440, Some(1), &[(0xFF01, 0x01)])));
    }

    #[test]
    fn channels_are_inverted_nibbles() {
        assert_eq!(channel(0), 0xF);
        assert_eq!(channel(15), 0xF);
        assert_eq!(channel(16), 0xE);
        assert_eq!(channel(128), 0x7);
        assert_eq!(channel(255), 0x0);
    }

    #[test]
    fn direct_mode_report() {
        assert_eq!(
            mode_report(MODE_DIRECT, 0, BRIGHTNESS_MAX, 0),
            [0x07, 0x13, 0xFF, 0xA0, 0x0B, 0x08, 0x00, 0x00]
        );
        // Off is a direct mode at brightness 0
        assert_eq!(mode_report(0x0A, 0, 0, 0)[5], 0x0F);
        // Modes above 0x0F keep their high nibble in byte 6
        assert_eq!(
            mode_report(0xBB, 3, 7, 1),
            [0x07, 0x13, 0xFF, 0xB3, 0x1B, 0x08, 0xB0, 0x00]
        );
    }

    #[test]
    fn colour_reports_cover_six_slots() {
        let reports = color_reports(Rgb::new(255, 0, 128));

        assert_eq!(reports.len(), 6);
        // red 255 -> 0, green 0 -> F, blue 128 -> 7
        assert_eq!(reports[0], [0x07, 0x14, 0x0F, 0x07, 0, 0, 0, 0]);
        assert_eq!(reports[1][2], 0x2F);
        assert_eq!(reports[5][2], 0xAF);
        assert!(reports.iter().all(|report| report[3] == 0x07));
    }

    #[test]
    fn show_sends_mode_then_colours() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::WHITE).unwrap();

        assert_eq!(recorder.reports.len(), 7);
        assert_eq!(recorder.reports[0][1], SET_MODE);
        assert!(recorder.reports[1..]
            .iter()
            .all(|report| report[1] == SET_COLOR && report.len() == 8));
    }

    #[test]
    fn imports_by_vendor_or_name() {
        let mouse = node(0x1040, Some(1), &[(0xFF01, 0x01)]);

        // OpenRGB leaves the name empty and puts the detector name in the vendor
        let profile = r#"{"controllers": [
            {"name": "", "vendor": "AntEsports GM600 USB Gaming Mouse",
             "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "HID: /dev/hidraw9", "colors": [255]},
            {"name": "", "vendor": "Some Other Mouse", "location": "HID: /dev/hidraw9",
             "colors": [255]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &mouse).unwrap();
        assert_eq!(config.id, "hid:30fa:1040:usb-0000:0d:00.0-6");
        assert_eq!(config.name, "AntEsports GM600 USB Gaming Mouse");
        assert_eq!(config.colors, vec![Rgb::new(255, 0, 0)]);

        assert!(import_with(&controllers[1], &mouse).is_none());
        assert!(import_with(&controllers[0], &node(0x1040, Some(0), &[(0xFF01, 0x01)])).is_none());
    }

    const PLAIN: u16 = 0x1030;

    fn defaults(product_id: u16, index: usize) -> ModeSettings {
        mode_list(product_id)[index].defaults.clone()
    }

    fn sent(
        product_id: u16,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Vec<Vec<u8>> {
        let mut recorder = Recorder::default();
        send_mode(&mut recorder, product_id, index, settings, colors).unwrap();
        recorder.reports
    }

    fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    #[test]
    fn mode_lists_match_openrgb() {
        for model in &MODELS {
            assert!(check_modes(&mode_list(model.product_id)).is_empty());
        }

        let plain = mode_list(PLAIN);
        assert_eq!(
            names(&plain),
            [
                "Direct",
                "Rainbow wave",
                "Spectrum cycle",
                "Breathing",
                "Fill",
                "Loop",
                "Off"
            ]
        );
        let values: Vec<u32> = plain.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0x0A, 0x07, 0x06, 0x08, 0x03, 0x04, 0xFF]);

        let gm600 = mode_list(GM600_PRODUCT_ID);
        assert_eq!(
            names(&gm600),
            [
                "Direct",
                "Rainbow wave",
                "Spectrum cycle",
                "Breathing",
                "Fill",
                "Loop",
                "Enrpatured",
                "Flicker",
                "Ripple",
                "Star treck",
                "Off"
            ]
        );
        assert_eq!(gm600[3].value, 0x09);
        assert_eq!(gm600[6].value, 0xBB);
        assert_eq!(gm600[7].value, 0xB8);
        assert_eq!(gm600[8].value, 0xBA);
        assert_eq!(gm600[9].value, 0xB9);
    }

    #[test]
    fn mode_parameters_match_openrgb() {
        let modes = mode_list(PLAIN);

        // Direct: brightness 0..7 (initial 7), per-LED colour
        assert_eq!(modes[0].defaults.brightness, 7);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].has_speed());

        // Rainbow wave: speed 0..5 (initial 2), left/right
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (0, 5));
        assert_eq!(modes[1].defaults.speed, 2);
        assert_eq!(modes[1].directions(), [Direction::Left, Direction::Right]);
        assert!(!modes[2].has_brightness() && modes[2].directions().is_empty());

        // Breathing: exactly one colour of its own, initially black
        assert_eq!(modes[3].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((modes[3].colors_min, modes[3].colors_max), (1, 1));
        assert_eq!(modes[3].defaults.colors, [Rgb::BLACK]);

        // Fill and Loop also have brightness
        assert!(modes[4].has_brightness() && modes[5].has_brightness());
        assert_eq!(modes[5].directions(), [Direction::Left, Direction::Right]);

        // Off has nothing at all
        assert!(!modes[6].has_speed() && !modes[6].has_brightness());
        assert_eq!(modes[6].defaults.color_mode, ColorMode::None);
    }

    #[test]
    fn direct_mode_equals_the_colour_path() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(
            sent(PLAIN, 0, &defaults(PLAIN, 0), &[Rgb::new(1, 2, 3)]),
            recorder.reports
        );

        // A dimmer Direct changes only the brightness nibble of the mode report
        let mut settings = defaults(PLAIN, 0);
        settings.brightness = 3;
        let reports = sent(PLAIN, 0, &settings, &[Rgb::new(1, 2, 3)]);
        assert_eq!(reports[0], [0x07, 0x13, 0xFF, 0xA0, 0x0B, 0x0C, 0x00, 0x00]);
        assert_eq!(reports[1..], recorder.reports[1..]);
    }

    #[test]
    fn rainbow_wave_sends_speed_and_direction() {
        let mut settings = defaults(PLAIN, 1);
        settings.speed = 4;
        settings.direction = Direction::Right;

        // 07 13 FF <07<<4|4> <1<<4|B> <F-0> <07&F0> 00: no brightness mode
        assert_eq!(
            sent(PLAIN, 1, &settings, &[Rgb::WHITE]),
            [vec![0x07, 0x13, 0xFF, 0x74, 0x1B, 0x0F, 0x00, 0x00]]
        );
    }

    #[test]
    fn spectrum_cycle_has_no_direction() {
        let mut settings = defaults(PLAIN, 2);
        settings.speed = 5;
        settings.direction = Direction::Right;

        assert_eq!(
            sent(PLAIN, 2, &settings, &[]),
            [vec![0x07, 0x13, 0xFF, 0x65, 0x0B, 0x0F, 0x00, 0x00]]
        );
    }

    #[test]
    fn breathing_sends_the_mode_then_its_own_colour() {
        let mut settings = defaults(PLAIN, 3);
        settings.speed = 1;
        settings.colors = vec![Rgb::new(255, 0, 128)];

        let reports = sent(PLAIN, 3, &settings, &[Rgb::new(9, 9, 9)]);
        assert_eq!(reports.len(), 7);
        assert_eq!(reports[0], [0x07, 0x13, 0xFF, 0x81, 0x0B, 0x0F, 0x00, 0x00]);
        // The mode's colour, not the LED's
        let expected = color_reports(Rgb::new(255, 0, 128));
        assert_eq!(
            reports[1..],
            expected
                .iter()
                .map(|report| report.to_vec())
                .collect::<Vec<_>>()
        );

        // The GM600 uses mode 9
        let reports = sent(GM600_PRODUCT_ID, 3, &settings, &[]);
        assert_eq!(reports[0][3], 0x91);
    }

    #[test]
    fn fill_sends_brightness_and_direction() {
        let mut settings = defaults(PLAIN, 4);
        settings.speed = 0;
        settings.brightness = 7;
        settings.direction = Direction::Right;

        assert_eq!(
            sent(PLAIN, 4, &settings, &[]),
            [vec![0x07, 0x13, 0xFF, 0x30, 0x1B, 0x08, 0x00, 0x00]]
        );
    }

    #[test]
    fn gm600_extra_modes_use_the_high_mode_nibble() {
        // Enrpatured (0xBB), speed 2
        assert_eq!(
            sent(GM600_PRODUCT_ID, 6, &defaults(GM600_PRODUCT_ID, 6), &[]),
            [vec![0x07, 0x13, 0xFF, 0xB2, 0x0B, 0x0F, 0xB0, 0x00]]
        );
        // Star treck (0xB9) has no parameters at all
        assert_eq!(
            sent(GM600_PRODUCT_ID, 9, &defaults(GM600_PRODUCT_ID, 9), &[]),
            [vec![0x07, 0x13, 0xFF, 0x90, 0x0B, 0x0F, 0xB0, 0x00]]
        );
    }

    #[test]
    fn off_is_direct_at_brightness_zero_with_black() {
        let reports = sent(PLAIN, 6, &defaults(PLAIN, 6), &[Rgb::WHITE]);

        assert_eq!(reports.len(), 7);
        assert_eq!(reports[0], [0x07, 0x13, 0xFF, 0xA0, 0x0B, 0x0F, 0x00, 0x00]);
        let black = color_reports(Rgb::BLACK);
        assert_eq!(
            reports[1..],
            black
                .iter()
                .map(|report| report.to_vec())
                .collect::<Vec<_>>()
        );
    }

    /// The colour path keeps no state: after any mode, `show` sends the same
    /// Direct mode report and colours as on a fresh device. `Mouse` wraps a
    /// hidraw node, so the sink-level functions it calls are tested, for the
    /// plain and the GM600 mode list.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(0x40, 0x80, 0xC0);
        let mut fresh = Recorder::default();
        show(&mut fresh, color).unwrap();
        assert_eq!(fresh.reports.len(), 7);
        assert_eq!(
            fresh.reports[0],
            mode_report(MODE_DIRECT, 0, BRIGHTNESS_MAX, 0)
        );

        for product_id in [PLAIN, GM600_PRODUCT_ID] {
            for (index, mode) in mode_list(product_id).iter().enumerate() {
                if mode.value == u32::from(MODE_DIRECT) {
                    continue;
                }

                let mut recorder = Recorder::default();
                send_mode(
                    &mut recorder,
                    product_id,
                    index,
                    &defaults(product_id, index),
                    &[color],
                )
                .unwrap();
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
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut recorder = Recorder::default();
        assert!(send_mode(&mut recorder, PLAIN, 7, &defaults(PLAIN, 0), &[]).is_err());
        assert!(recorder.reports.is_empty());
    }
}
