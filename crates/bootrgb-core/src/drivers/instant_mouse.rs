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
//! Not ported: the effect modes (Rainbow wave, Spectrum cycle, Breathing,
//! Fill, Loop and the GM600's Enraptured, Flicker, Ripple, Star treck), and
//! the "Off" mode, because bootrgb only sets static colours (black is sent
//! as a black Direct colour). Those modes only differ in the mode byte of
//! the report in step 1.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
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
/// OpenRGB's brightness range is 0 (off) to 7 (full).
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
    sink.send_feature(&mode_report(MODE_DIRECT, 0, BRIGHTNESS_MAX, 0))?;

    for report in color_reports(color) {
        sink.send_feature(&report)?;
    }

    Ok(())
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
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
}
