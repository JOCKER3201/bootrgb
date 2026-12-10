// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte AORUS ATC800 CPU cooler (fan ring and top cap) over hidraw.
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/GigabyteAorusCPUCoolerController` (Felipe Cavalcanti),
//! which is GPL-2.0-or-later like bootrgb.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU("Gigabyte AORUS ATC800", ...,
//! 0x1044, 0x7A42, interface 0, usage page 0xFF01, usage 1)`. The node is
//! opened; nothing is written or read during detection, so a dry run is
//! identical to a real one. (OpenRGB's `HOLTEK_VID` define for 0x1044 is
//! Gigabyte's own id.)
//!
//! # Layout
//!
//! Two single-LED zones: `Fan` (the four fan LED groups) and `Top`.
//!
//! # Protocol
//!
//! Every message is a 9-byte feature report with report id 0. `set_colors`
//! shows the colour in OpenRGB's "Custom" mode at full brightness (mode
//! 0x01, brightness `(5 + 1) * 0x0A = 0x3C`, speed 2), zone by zone like
//! OpenRGB's `DeviceUpdateLEDs` (fan first):
//!
//! * `Fan`: `C9 01 3C 02 00 01`, then `B0..B3 01 R G B R G B` (one report
//!   per LED group, the colour twice), then `B6` (OpenRGB `SendOk`).
//! * `Top`: `BE ... CC` (temperature/RPM indicator off), `C9 01 3C 02 00
//!   00`, `BC R G B`, then `B6`.
//!
//! # Persistence
//!
//! OpenRGB marks every mode of this cooler `MODE_FLAG_AUTOMATIC_SAVE`: the
//! firmware keeps the last mode itself, there is no separate save command
//! and no direct mode. bootrgb therefore cannot avoid that the colour
//! becomes the cooler's remembered state; it sends nothing beyond what
//! OpenRGB sends for a colour. The effect modes (breathing, gradient, ...)
//! are not ported.

use std::collections::HashSet;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_aorus_cpu_cooler";
const NAME: &str = "Gigabyte AORUS ATC800";
const VENDOR: &str = "Gigabyte";
const OPENRGB_DESCRIPTION: &str = "Aorus ATC800 CPU Cooler Device";

/// OpenRGB calls this `HOLTEK_VID`; it is Gigabyte's USB vendor id.
const VENDOR_ID: u16 = 0x1044;
const PRODUCT_ID: u16 = 0x7A42;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 1;

const MODE_CUSTOM: u8 = 0x01;
const BRIGHTNESS_MAX: u8 = 5;
/// `(brightness + 1) * 0x0A`
const BRIGHTNESS_BYTE: u8 = (BRIGHTNESS_MAX + 1) * 0x0A;
const SPEED_NORMAL: u8 = 0x02;

const FLAG_ZONE_FAN: u8 = 0x01;
const FLAG_ZONE_TOP: u8 = 0x00;

type Report = [u8; 9];

fn disable_temp_rpm_indicator() -> Report {
    [0x00, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCC]
}

fn send_mode(mode: u8, brightness: u8, speed: u8, mystery_flag: u8, zone: u8) -> Report {
    [
        0x00,
        0xC9,
        mode,
        brightness,
        speed,
        mystery_flag,
        zone,
        0x00,
        0x00,
    ]
}

fn send_one_color(flag: u8, color: Rgb) -> Report {
    [
        0x00, flag, color.r, color.g, color.b, 0x00, 0x00, 0x00, 0x00,
    ]
}

fn send_multi_color(flag: u8, mode: u8, first: Rgb, second: Rgb) -> Report {
    [
        0x00, flag, mode, first.r, first.g, first.b, second.r, second.g, second.b,
    ]
}

fn send_ok() -> Report {
    [0x00, 0xB6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
}

/// OpenRGB `SendCoolerMode` for the Custom mode, zone `Fan`.
fn fan_reports(color: Rgb) -> Vec<Report> {
    let mut reports = vec![send_mode(
        MODE_CUSTOM,
        BRIGHTNESS_BYTE,
        SPEED_NORMAL,
        0x00,
        FLAG_ZONE_FAN,
    )];

    reports.extend((0xB0..=0xB3).map(|flag| send_multi_color(flag, MODE_CUSTOM, color, color)));
    reports.push(send_ok());
    reports
}

/// OpenRGB `SendCoolerMode` for the Custom mode, zone `Top`.
fn top_reports(color: Rgb) -> Vec<Report> {
    vec![
        disable_temp_rpm_indicator(),
        send_mode(
            MODE_CUSTOM,
            BRIGHTNESS_BYTE,
            SPEED_NORMAL,
            0x00,
            FLAG_ZONE_TOP,
        ),
        send_one_color(0xBC, color),
        send_ok(),
    ]
}

/// What the cooler is written through.
trait Port: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }
}

struct Atc800<P: Port> {
    info: DeviceInfo,
    port: P,
}

impl<P: Port> Device for Atc800<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [fan, top] = colors else {
            return Err(Error::config(format!(
                "{} takes 2 colours, got {}",
                self.info.name,
                colors.len()
            )));
        };

        for report in fan_reports(*fan).into_iter().chain(top_reports(*top)) {
            self.port
                .send_feature_report(&report)
                .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        }

        Ok(())
    }
}

fn is_supported(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Fan", 1), ZoneInfo::fixed("Top", 1)],
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteAorusCpuCooler)]
}

struct GigabyteAorusCpuCooler;

impl Driver for GigabyteAorusCpuCooler {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    ctx.log(format!("{path}: {NAME}"));
                    found_ids.insert(id);
                    devices.push(Box::new(Atc800 {
                        info: build_info(&node),
                        port,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB ATC800 controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_supported(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Port for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.push(data.to_vec());
            Ok(data.len())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-5/input0".into(),
            usages: vec![HidUsage {
                page: USAGE_PAGE,
                usage: USAGE,
            }],
        }
    }

    #[test]
    fn matching_follows_the_openrgb_registration() {
        assert!(is_supported(&node()));

        let mut other = node();
        other.interface_number = Some(1);
        assert!(!is_supported(&other));

        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF01,
            usage: 2,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0x7A43;
        assert!(!is_supported(&other));
    }

    #[test]
    fn top_zone_sequence() {
        let reports = top_reports(Rgb::new(1, 2, 3));

        assert_eq!(
            reports,
            vec![
                [0x00, 0xBE, 0, 0, 0, 0, 0, 0, 0xCC],
                [0x00, 0xC9, 0x01, 0x3C, 0x02, 0x00, 0x00, 0, 0],
                [0x00, 0xBC, 1, 2, 3, 0, 0, 0, 0],
                [0x00, 0xB6, 0, 0, 0, 0, 0, 0, 0],
            ]
        );
    }

    #[test]
    fn fan_zone_sequence() {
        let reports = fan_reports(Rgb::new(10, 20, 30));

        assert_eq!(reports.len(), 6);
        assert_eq!(reports[0], [0x00, 0xC9, 0x01, 0x3C, 0x02, 0x00, 0x01, 0, 0]);

        for (index, report) in reports[1..5].iter().enumerate() {
            assert_eq!(
                *report,
                [0x00, 0xB0 + index as u8, 0x01, 10, 20, 30, 10, 20, 30]
            );
        }

        assert_eq!(reports[5][1], 0xB6);
    }

    #[test]
    fn writes_fan_then_top() {
        let mut device = Atc800 {
            info: build_info(&node()),
            port: Recorder::default(),
        };

        device
            .set_colors(&[Rgb::new(1, 1, 1), Rgb::new(2, 2, 2)])
            .unwrap();

        let writes = &device.port.0;
        assert_eq!(writes.len(), 10);
        assert!(writes.iter().all(|report| report.len() == 9));
        assert_eq!(writes[0][6], FLAG_ZONE_FAN);
        assert_eq!(writes[6][1], 0xBE);
        assert_eq!(writes[8][2..5], [2, 2, 2]);

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert_eq!(device.port.0.len(), 10);
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: VENDOR.into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(5, 6, 7), Rgb::new(8, 9, 10)],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &[node()]).unwrap();
        assert_eq!(config.id, "hid:1044:7a42:usb-0000:0d:00.0-5");
        assert_eq!(config.colors.len(), 2);

        let mut elsewhere = controller.clone();
        elsewhere.location = "HID: /dev/hidraw9".into();
        assert!(import_with(&elsewhere, &[node()]).is_none());
    }
}
