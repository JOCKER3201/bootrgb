//! Gigabyte AORUS WATERFORCE X II 360 AIO coolers (Castor3 USB HID
//! controller, VID 0x0414 PID 0x7A5E): the LED ring on the pump head, which
//! the fans' lighting follows.
//!
//! Ported from OpenRGB 1.1 `Controllers/GigabyteCastor3Controller`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). The LCD
//! of the cooler is not handled by OpenRGB and not here either.
//!
//! Matching, as OpenRGB's
//! `REGISTER_HID_DETECTOR_IPU(0x0414, 0x7A5E, interface 0, usage page 0x0000,
//! usage 0x0002)`: one device per matching hidraw node.
//!
//! # Detection
//!
//! The node is opened (as `hid_open_path` does) and nothing is sent.
//! OpenRGB's controller constructor also sends a firmware version request
//! (`DE 00`, answer read for up to two seconds); the version is only a
//! label there, so bootrgb skips the request.
//!
//! # Writing colours
//!
//! The controller has no per-LED or direct mode; every lighting change is a
//! hardware effect. The colour is shown with OpenRGB's `Static` mode: three
//! 6144-byte output reports (report id `0x99`, payload zero-padded):
//!
//! 1. `C9 01 <speed*20> <brightness> 02 01` effect select, with OpenRGB's
//!    defaults speed 5 and brightness 10;
//! 2. `CD R G B` the colour;
//! 3. `B6` apply.
//!
//! Black uses OpenRGB's `Off` mode instead (`C9 01 00 0A 02 01`, `CD 00 00
//! 00`, `B6`). OpenRGB does not mark the Castor3 modes as saved, and bootrgb
//! sends nothing else (no palette registers, no other effects); whether the
//! firmware keeps the last effect over a power cycle is not documented.

use std::path::PathBuf;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_castor3";
const DEVICE_NAME: &str = "Gigabyte Aorus Waterforce X II 360";
const VENDOR: &str = "Gigabyte";

const VENDOR_ID: u16 = 0x0414;
const PRODUCT_ID: u16 = 0x7A5E;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0x0000;
const USAGE: u16 = 0x0002;

const REPORT_ID: u8 = 0x99;
/// Report id plus 6143 payload bytes.
const REPORT_LEN: usize = 6144;

const CMD_EFFECT: u8 = 0xC9;
const CMD_COLOR: u8 = 0xCD;
const CMD_APPLY: u8 = 0xB6;

const STYLE_STATIC: u8 = 0x01;
/// OpenRGB's default speed (1 to 5, sent as `speed * 20`).
const SPEED_DEFAULT: u8 = 5;
/// OpenRGB's default brightness (1 to 10).
const BRIGHTNESS_DEFAULT: u8 = 10;
/// The `b4`/`b5` bytes of the single-colour effects.
const EFFECT_B4: u8 = 0x02;
const EFFECT_B5: u8 = 0x01;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteCastor3)]
}

/// One 6144-byte output report carrying `payload`.
fn report(payload: &[u8]) -> Vec<u8> {
    let mut data = vec![0u8; REPORT_LEN];
    data[0] = REPORT_ID;
    let length = payload.len().min(REPORT_LEN - 1);
    data[1..=length].copy_from_slice(&payload[..length]);
    data
}

/// The reports that show `color` (OpenRGB `SetEffect` for `Static`, or
/// `SetOff` for black).
fn static_reports(color: Rgb) -> Vec<Vec<u8>> {
    let off = color == Rgb::BLACK;
    let speed = if off { 0 } else { SPEED_DEFAULT * 20 };

    vec![
        report(&[
            CMD_EFFECT,
            STYLE_STATIC,
            speed,
            BRIGHTNESS_DEFAULT,
            EFFECT_B4,
            EFFECT_B5,
        ]),
        report(&[CMD_COLOR, color.r, color.g, color.b]),
        report(&[CMD_APPLY]),
    ]
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct GigabyteCastor3;

impl Driver for GigabyteCastor3 {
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
            devices.push(Box::new(CastorDevice::new(build_info(&node, id), io)));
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
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("LED Ring", 1)],
    }
}

/// The colour an OpenRGB profile shows: the `Static` mode's colour, or
/// black for `Off`. Hardware effects have no static equivalent.
fn import_color(controller: &OpenRgbController) -> Option<Rgb> {
    match controller.active_mode_name()? {
        "Off" => Some(Rgb::BLACK),
        "Static" => controller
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

struct CastorDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl CastorDevice {
    fn new(info: DeviceInfo, io: HidDevice) -> CastorDevice {
        CastorDevice { info, io }
    }
}

impl Device for CastorDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        for data in static_reports(color) {
            self.io
                .write(&data)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    fn node(path: &str, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "ABC123".into(),
            name: "Castor3".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn reports_are_padded_to_6144_bytes() {
        let data = report(&[0xB6]);
        assert_eq!(data.len(), 6144);
        assert_eq!(&data[..3], &[0x99, 0xB6, 0x00]);
        assert!(data[2..].iter().all(|&byte| byte == 0));

        let long = report(&[0xAA; 7000]);
        assert_eq!(long.len(), 6144);
        assert!(long[1..].iter().all(|&byte| byte == 0xAA));
    }

    #[test]
    fn static_colour_sequence() {
        let reports = static_reports(Rgb::new(0x12, 0x34, 0x56));

        assert_eq!(reports.len(), 3);
        assert_eq!(
            &reports[0][..8],
            &[0x99, 0xC9, 0x01, 100, 10, 0x02, 0x01, 0x00]
        );
        assert_eq!(&reports[1][..6], &[0x99, 0xCD, 0x12, 0x34, 0x56, 0x00]);
        assert_eq!(&reports[2][..3], &[0x99, 0xB6, 0x00]);
    }

    #[test]
    fn black_is_openrgb_off() {
        let reports = static_reports(Rgb::BLACK);

        assert_eq!(&reports[0][..7], &[0x99, 0xC9, 0x01, 0, 10, 0x02, 0x01]);
        assert_eq!(&reports[1][..5], &[0x99, 0xCD, 0, 0, 0]);
        assert_eq!(&reports[2][..2], &[0x99, 0xB6]);
    }

    #[test]
    fn matches_openrgb_registration() {
        assert!(is_candidate(&node("/dev/hidraw3", Some(0), &[(0, 2)])));
        assert!(!is_candidate(&node("/dev/hidraw3", Some(1), &[(0, 2)])));
        assert!(!is_candidate(&node("/dev/hidraw3", None, &[(0, 2)])));
        assert!(!is_candidate(&node(
            "/dev/hidraw3",
            Some(0),
            &[(0xFF00, 2)]
        )));

        let mut other = node("/dev/hidraw3", Some(0), &[(0, 2)]);
        other.product_id = 0x7A5F;
        assert!(!is_candidate(&other));
    }

    fn profile_controller(mode: &str, mode_color: Option<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: VENDOR.into(),
            description: "Gigabyte Aorus Waterforce X II 360 AIO Cooler".into(),
            location: "HID: /dev/hidraw3".into(),
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Off".into(),
                    colors: Vec::new(),
                },
                OpenRgbMode {
                    name: mode.into(),
                    colors: mode_color.into_iter().collect(),
                },
            ],
            zones: vec![OpenRgbZone {
                name: "LED Ring".into(),
                leds_count: 1,
                leds_min: 1,
                leds_max: 1,
            }],
            colors: vec![Rgb::BLACK],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_static_and_off_only() {
        let nodes = [node("/dev/hidraw3", Some(0), &[(0, 2)])];
        let blue = Rgb::new(0, 0, 255);

        let config = import_with(&profile_controller("Static", Some(blue)), &nodes).unwrap();
        assert_eq!(config.id, "hid:0414:7a5e:ABC123");
        assert_eq!(config.colors, vec![blue]);

        assert!(import_with(&profile_controller("Wave", Some(blue)), &nodes).is_none());

        let mut off = profile_controller("Static", Some(blue));
        off.active_mode = Some(0);
        assert_eq!(import_with(&off, &nodes).unwrap().colors, vec![Rgb::BLACK]);

        // Another hidraw node, or a different controller
        assert!(import_with(&profile_controller("Static", Some(blue)), &[]).is_none());
        let mut foreign = profile_controller("Static", Some(blue));
        foreign.name = "Something else".into();
        assert!(import_with(&foreign, &nodes).is_none());
    }

    #[test]
    fn device_info_has_one_led() {
        let info = build_info(
            &node("/dev/hidraw3", Some(0), &[(0, 2)]),
            "hid:0414:7a5e:ABC123".into(),
        );

        assert_eq!(info.led_count(), 1);
        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.location, "HID: /dev/hidraw3");
        assert_eq!(info.driver, "gigabyte_castor3");
    }
}
