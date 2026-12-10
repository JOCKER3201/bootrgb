// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HyperX RGB mouse mats: Fury Ultra, Pulsefire Mat and Pulsefire Mat RGB
//! Mouse Pad XL (USB, feature reports).
//!
//! Ported from OpenRGB's `HyperXMousematController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the three detector
//! registrations, the zone layout and the direct colour frames.
//!
//! Matching, as OpenRGB's registrations on Linux:
//!
//! | Product | Vendor:product | Interface | Usage page : usage |
//! |---|---|---|---|
//! | HyperX Fury Ultra | 0951:1705 | 0 | any |
//! | HyperX Pulsefire Mat | 03F0:0F8D | 1 | 0xFF90 : 0xFF00 |
//! | HyperX Pulsefire Mat RGB Mouse Pad XL | 0951:1741 | 0 | 0x000C : 0x0001 |
//!
//! (OpenRGB uses interface 1 and page 0xFF90 for the XL on Windows only.)
//! Detection only opens the hidraw node; it sends nothing.
//!
//! The Fury Ultra and the Pulsefire Mat have an `Underglow` zone of 15
//! LEDs and an `LED Strip` zone of 5 LEDs, the XL an `Underglow` zone of 2
//! LEDs. [`Device::set_colors`] sends OpenRGB's direct frames: a feature
//! report `00 04 F2 .. 02` (at offset 9) that selects the direct mode, then
//! two feature reports of 16 slots each (`81 R G B`), the colours of slots
//! 0 to 15 and 16 to 31. OpenRGB reads 32 colours although a mat has 20 or
//! 2 LEDs (it reads past its colour list); the unused slots are black here.
//! Nothing is stored in the mat.
//!
//! Modes: OpenRGB has one, "Direct" (value 0xFFFF, per-LED colours), and
//! its `DeviceUpdateMode` sends the colours, so [`Device::set_mode`] does
//! what [`Device::set_colors`] does.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const HYPERX_VID: u16 = 0x0951;
const HYPERX_FURY_ULTRA_PID: u16 = 0x1705;
const HYPERX_FURY_A_XL_PID: u16 = 0x1741;

const HYPERX_VID_2: u16 = 0x03F0;
const HYPERX_PULSEFIRE_PID: u16 = 0x0F8D;

/// OpenRGB's value of the Direct mode.
const DIRECT_MODE_VALUE: u32 = 0xFFFF;

const REPORT_LEN: usize = 65;
/// Colour slots in the two direct reports together.
const SLOTS: usize = 32;
const SLOTS_PER_REPORT: usize = 16;

/// One registered mat.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    interface: u8,
    usage: Option<(u16, u16)>,
    underglow: usize,
    strip: usize,
}

const MODELS: [Model; 3] = [
    Model {
        name: "HyperX Fury Ultra",
        vendor_id: HYPERX_VID,
        product_id: HYPERX_FURY_ULTRA_PID,
        interface: 0,
        usage: None,
        underglow: 15,
        strip: 5,
    },
    Model {
        name: "HyperX Pulsefire Mat",
        vendor_id: HYPERX_VID_2,
        product_id: HYPERX_PULSEFIRE_PID,
        interface: 1,
        usage: Some((0xFF90, 0xFF00)),
        underglow: 15,
        strip: 5,
    },
    Model {
        name: "HyperX Pulsefire Mat RGB Mouse Pad XL",
        vendor_id: HYPERX_VID,
        product_id: HYPERX_FURY_A_XL_PID,
        interface: 0,
        usage: Some((0x0C, 0x01)),
        underglow: 2,
        strip: 0,
    },
];

impl Model {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(self.vendor_id, self.product_id)
            && node.interface_number == Some(self.interface)
            && self
                .usage
                .is_none_or(|(page, usage)| node.has_usage(page, usage))
    }

    fn zones(&self) -> Vec<ZoneInfo> {
        let mut zones = vec![ZoneInfo::fixed("Underglow", self.underglow)];

        if self.strip > 0 {
            zones.push(ZoneInfo::fixed("LED Strip", self.strip));
        }

        zones
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyperxMousemat)]
}

/// The feature report that selects the direct mode.
fn select_report() -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];
    report[1] = 0x04;
    report[2] = 0xF2;
    report[9] = 0x02;
    report
}

/// One direct report: 16 slots of `81 R G B`, for `slots` of colours.
fn color_report(slots: &[Rgb]) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    for (index, color) in slots.iter().enumerate() {
        report[index * 4 + 1] = 0x81;
        report[index * 4 + 2] = color.r;
        report[index * 4 + 3] = color.g;
        report[index * 4 + 4] = color.b;
    }

    report
}

/// The three feature reports of a colour update.
fn update_reports(colors: &[Rgb]) -> [[u8; REPORT_LEN]; 3] {
    let mut slots = [Rgb::BLACK; SLOTS];

    for (slot, color) in slots.iter_mut().zip(colors) {
        *slot = *color;
    }

    [
        select_report(),
        color_report(&slots[..SLOTS_PER_REPORT]),
        color_report(&slots[SLOTS_PER_REPORT..]),
    ]
}

/// Where reports go, so the protocol can be tested without hardware.
trait Sink {
    fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, report).map(|_| ())
    }
}

struct HyperxMousemat;

impl Driver for HyperxMousemat {
    fn name(&self) -> &'static str {
        "hyperx_mousemat"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let Some(model) = MODELS.iter().find(|model| model.matches(&node)) else {
                continue;
            };

            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let handle = match node.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            devices.push(Box::new(Mousemat {
                info: DeviceInfo {
                    id: node.stable_id(),
                    name: model.name.to_string(),
                    vendor: "HyperX".to_string(),
                    kind: DeviceKind::Other,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: model.zones(),
                },
                sink: handle,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller to the id of the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.name == controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && model.matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

struct Mousemat<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

impl<S: Sink + Send> Device for Mousemat<S> {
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

        for report in update_reports(colors) {
            self.sink.send_feature_report(&report).map_err(|err| {
                Error::io(
                    format!("{}: cannot send a feature report", self.info.name),
                    err,
                )
            })?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mousemat_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // DeviceUpdateMode() sends the colours
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

/// `RGBController_HyperXMousemat`: "Direct" only, for every model.
fn mousemat_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", DIRECT_MODE_VALUE).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.push(report.to_vec());
            Ok(())
        }
    }

    fn mat(model: &Model) -> Mousemat<Recorder> {
        Mousemat {
            info: DeviceInfo {
                id: "hid:test".into(),
                name: model.name.into(),
                vendor: "HyperX".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "hyperx_mousemat".into(),
                zones: model.zones(),
            },
            sink: Recorder::default(),
        }
    }

    fn node(
        vendor: u16,
        product: u16,
        interface: Option<u8>,
        usage: Option<(u16, u16)>,
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw4".into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".into(),
            usages: usage
                .map(|(page, usage)| vec![HidUsage { page, usage }])
                .unwrap_or_default(),
        }
    }

    fn led_count(model: &Model) -> usize {
        model.underglow + model.strip
    }

    #[test]
    fn zones_follow_the_model() {
        let fury = MODELS[0].zones();
        assert_eq!(fury.len(), 2);
        assert_eq!(
            (fury[0].name.as_str(), fury[0].led_count),
            ("Underglow", 15)
        );
        assert_eq!((fury[1].name.as_str(), fury[1].led_count), ("LED Strip", 5));
        assert_eq!(led_count(&MODELS[0]), 20);
        assert_eq!(led_count(&MODELS[1]), 20);

        let xl = MODELS[2].zones();
        assert_eq!(xl.len(), 1);
        assert_eq!(xl[0].led_count, 2);
        assert_eq!(led_count(&MODELS[2]), 2);
    }

    #[test]
    fn matching_follows_the_linux_registrations() {
        let fury = node(0x0951, 0x1705, Some(0), None);
        assert!(MODELS[0].matches(&fury));
        assert!(!MODELS[0].matches(&node(0x0951, 0x1705, Some(1), None)));
        assert!(!MODELS[0].matches(&node(0x0951, 0x1705, None, None)));

        let pulsefire = node(0x03F0, 0x0F8D, Some(1), Some((0xFF90, 0xFF00)));
        assert!(MODELS[1].matches(&pulsefire));
        assert!(!MODELS[1].matches(&node(0x03F0, 0x0F8D, Some(1), Some((0xFF90, 0x01)))));
        assert!(!MODELS[1].matches(&node(0x03F0, 0x0F8D, Some(0), Some((0xFF90, 0xFF00)))));

        // Linux: interface 0, consumer-control usage
        let xl = node(0x0951, 0x1741, Some(0), Some((0x0C, 0x01)));
        assert!(MODELS[2].matches(&xl));
        assert!(!MODELS[2].matches(&node(0x0951, 0x1741, Some(1), Some((0xFF90, 0xFF00)))));

        assert!(!MODELS
            .iter()
            .any(|model| model.matches(&node(0x1234, 0x1705, Some(0), None))));
    }

    #[test]
    fn select_report_matches_openrgb() {
        let report = select_report();

        assert_eq!(report.len(), 65);
        assert_eq!(&report[..3], [0x00, 0x04, 0xF2]);
        assert_eq!(report[9], 0x02);
        assert_eq!(report.iter().filter(|&&byte| byte != 0).count(), 3);
    }

    #[test]
    fn colour_reports_hold_sixteen_slots_each() {
        let colors: Vec<Rgb> = (0..20)
            .map(|index| Rgb::new(index, index + 1, index + 2))
            .collect();
        let reports = update_reports(&colors);

        assert_eq!(&reports[1][..5], [0x00, 0x81, 0, 1, 2]);
        assert_eq!(&reports[1][61..65], [0x81, 15, 16, 17]);

        // Slot 16 is the first of the second report; slots 20 to 31 are black
        assert_eq!(&reports[2][1..5], [0x81, 16, 17, 18]);
        assert_eq!(&reports[2][13..17], [0x81, 19, 20, 21]);
        assert_eq!(&reports[2][17..21], [0x81, 0, 0, 0]);
        assert_eq!(&reports[2][61..65], [0x81, 0, 0, 0]);
    }

    #[test]
    fn sends_three_feature_reports_per_update() {
        let mut mat = mat(&MODELS[0]);
        mat.set_colors(&[Rgb::new(9, 8, 7); 20]).unwrap();

        assert_eq!(mat.sink.0.len(), 3);
        assert!(mat.sink.0.iter().all(|report| report.len() == 65));
        assert_eq!(&mat.sink.0[1][1..5], [0x81, 9, 8, 7]);
        assert_eq!(&mat.sink.0[2][17..21], [0x81, 0, 0, 0]);
    }

    #[test]
    fn direct_is_the_only_mode_and_sends_the_colours() {
        let modes = mousemat_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].defaults.color_mode, crate::ColorMode::PerLed);

        let mut mat = mat(&MODELS[0]);
        let colors = [Rgb::new(9, 8, 7); 20];
        mat.set_mode(0, &modes[0].defaults, &colors).unwrap();
        assert_eq!(mat.sink.0.len(), 3);
        assert_eq!(
            mat.sink.0,
            update_reports(&colors)
                .iter()
                .map(|report| report.to_vec())
                .collect::<Vec<_>>()
        );
        assert!(mat.set_mode(1, &modes[0].defaults, &colors).is_err());
        assert_eq!(mat.sink.0.len(), 3);
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let mut mat = mat(&MODELS[2]);
        assert!(mat.set_colors(&[Rgb::WHITE; 20]).is_err());
        assert!(mat.sink.0.is_empty());
        mat.set_colors(&[Rgb::WHITE; 2]).unwrap();
        assert_eq!(
            &mat.sink.0[1][1..9],
            [0x81, 255, 255, 255, 0x81, 255, 255, 255]
        );
    }

    #[test]
    fn imports_by_hid_path_and_model_name() {
        let nodes = vec![node(0x0951, 0x1705, Some(0), None)];
        let controller = OpenRgbController {
            name: "HyperX Fury Ultra".into(),
            location: "HID: /dev/hidraw4".into(),
            colors: vec![Rgb::new(1, 2, 3); 20],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).expect("import");

        assert_eq!(config.id, "hid:0951:1705:usb-0000:0d:00.0-3");
        assert_eq!(config.colors.len(), 20);

        let other_model = OpenRgbController {
            name: "HyperX Pulsefire Mat".into(),
            ..controller
        };
        assert!(import_with(&other_model, &nodes).is_none());
    }
}
