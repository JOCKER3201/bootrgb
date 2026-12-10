//! Gigabyte AORUS PC cases with a Holtek lighting controller (AORUS C300
//! GLASS, VID 0x1044 PID 0x7A30): one RGB zone for the whole case.
//!
//! Ported from OpenRGB 1.1 `Controllers/GigabyteAorusPCCaseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Matching, as OpenRGB's
//! `REGISTER_HID_DETECTOR_IPU("Gigabyte AORUS C300 GLASS", 0x1044, 0x7A30,
//! interface 0, usage page 0xFF01, usage 0x01)`: one device per matching
//! hidraw node. Detection opens the node and sends nothing (OpenRGB sends
//! nothing either).
//!
//! # Writing colours
//!
//! The controller has no direct mode. OpenRGB's `Custom` mode (a fixed
//! colour) is used, as three 9-byte feature reports (report id 0):
//!
//! 1. `00 01 C8 R G B 08 01 00` the colour,
//! 2. `00 01 C9 01 <brightness> <speed> 01 08 00` mode `Custom` (1), OpenRGB's
//!    maximum brightness 9 and normal speed 9,
//! 3. `00 01 B6 00 00 00 00 00 00` the "ok" that applies the settings.
//!
//! Black uses OpenRGB's `Off` mode: colour `00 00 00`, then mode `Custom`
//! with slowest speed 10 and brightness 10.
//!
//! OpenRGB marks every mode of this controller as automatically saved: the
//! firmware keeps the last mode and colour over a power cycle, and there is
//! no way to show a colour without it. This is the one place where the
//! "never persist" rule of the driver contract cannot be kept; bootrgb sends
//! no explicit save command (the protocol has none), only the three reports
//! above, and never the effect modes (breathing, spectrum cycle, flashing).

use std::path::PathBuf;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_aorus_pc_case";
const DEVICE_NAME: &str = "Gigabyte AORUS C300 GLASS";
const VENDOR: &str = "Gigabyte";

const VENDOR_ID: u16 = 0x1044;
const PRODUCT_ID: u16 = 0x7A30;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

const MODE_CUSTOM: u8 = 0x01;
const SPEED_SLOWEST: u8 = 0x0A;
const SPEED_NORMAL: u8 = 0x09;
const BRIGHTNESS_MAX: u8 = 0x09;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteAorusPcCase)]
}

/// OpenRGB `SendColor`.
fn color_report(color: Rgb) -> [u8; 9] {
    [
        0x00, 0x01, 0xC8, color.r, color.g, color.b, 0x08, 0x01, 0x00,
    ]
}

/// OpenRGB `SendMode`.
fn mode_report(mode: u8, speed: u8, brightness: u8) -> [u8; 9] {
    [0x00, 0x01, 0xC9, mode, brightness, speed, 0x01, 0x08, 0x00]
}

/// OpenRGB `SendOk`.
fn ok_report() -> [u8; 9] {
    [0x00, 0x01, 0xB6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
}

/// The feature reports that show `color` (OpenRGB `SetMode` for `Custom`
/// at full brightness, or for `Off` when the colour is black).
fn reports(color: Rgb) -> [[u8; 9]; 3] {
    if color == Rgb::BLACK {
        [
            color_report(Rgb::BLACK),
            mode_report(MODE_CUSTOM, SPEED_SLOWEST, BRIGHTNESS_MAX + 1),
            ok_report(),
        ]
    } else {
        [
            color_report(color),
            mode_report(MODE_CUSTOM, SPEED_NORMAL, BRIGHTNESS_MAX),
            ok_report(),
        ]
    }
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct GigabyteAorusPcCase;

impl Driver for GigabyteAorusPcCase {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut taken: Vec<String> = Vec::new();

        for node in nodes {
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

            let base_id = node.stable_id();
            let count = taken.iter().filter(|id| **id == base_id).count();
            taken.push(base_id.clone());
            let id = if count == 0 {
                base_id
            } else {
                format!("{base_id}#{}", count + 1)
            };

            ctx.log(format!("{DEVICE_NAME} on {path}"));
            devices.push(Box::new(CaseDevice {
                info: build_info(&node, id),
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Case", 1)],
    }
}

/// The colour an OpenRGB profile shows: the `Custom` mode's colour, or
/// black for `Off`. The other modes are effects without a static
/// equivalent.
fn import_color(controller: &OpenRgbController) -> Option<Rgb> {
    match controller.active_mode_name()? {
        "Off" => Some(Rgb::BLACK),
        "Custom" => controller
            .modes
            .get(controller.active_mode?)?
            .colors
            .first()
            .copied(),
        _ => None,
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = PathBuf::from(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_candidate(node))?;
    let color = import_color(controller)?;

    Some(DeviceConfig::new(
        node.stable_id(),
        DEVICE_NAME,
        vec![color],
    ))
}

struct CaseDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for CaseDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        for report in reports(color) {
            self.io
                .send_feature_report(&report)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::openrgb::OpenRgbMode;

    fn node(interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: "Holtek".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.3-2/input0".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn custom_colour_reports() {
        let [color, mode, ok] = reports(Rgb::new(1, 2, 3));

        assert_eq!(color, [0x00, 0x01, 0xC8, 1, 2, 3, 0x08, 0x01, 0x00]);
        // mode, brightness 9, speed 9
        assert_eq!(mode, [0x00, 0x01, 0xC9, 0x01, 0x09, 0x09, 0x01, 0x08, 0x00]);
        assert_eq!(ok, [0x00, 0x01, 0xB6, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn black_is_openrgb_off() {
        let [color, mode, ok] = reports(Rgb::BLACK);

        assert_eq!(color, [0x00, 0x01, 0xC8, 0, 0, 0, 0x08, 0x01, 0x00]);
        // Custom mode, brightness 10, slowest speed 10
        assert_eq!(mode, [0x00, 0x01, 0xC9, 0x01, 0x0A, 0x0A, 0x01, 0x08, 0x00]);
        assert_eq!(ok[2], 0xB6);
    }

    #[test]
    fn matches_openrgb_registration() {
        assert!(is_candidate(&node(Some(0), &[(0xFF01, 1)])));
        assert!(!is_candidate(&node(Some(1), &[(0xFF01, 1)])));
        assert!(!is_candidate(&node(Some(0), &[(0xFF00, 1)])));
        assert!(!is_candidate(&node(Some(0), &[(0xFF01, 2)])));
    }

    fn profile_controller(mode: &str, color: Option<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: VENDOR.into(),
            location: "HID: /dev/hidraw5".into(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.into(),
                colors: color.into_iter().collect(),
            }],
            colors: vec![Rgb::BLACK],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_custom_and_off() {
        let nodes = [node(Some(0), &[(0xFF01, 1)])];
        let green = Rgb::new(0, 255, 0);

        let config = import_with(&profile_controller("Custom", Some(green)), &nodes).unwrap();
        assert_eq!(config.colors, vec![green]);
        assert!(config.id.starts_with("hid:1044:7a30:"));

        let off = import_with(&profile_controller("Off", None), &nodes).unwrap();
        assert_eq!(off.colors, vec![Rgb::BLACK]);

        assert!(import_with(&profile_controller("Breathing", Some(green)), &nodes).is_none());
        assert!(import_with(&profile_controller("Custom", Some(green)), &[]).is_none());
    }
}
