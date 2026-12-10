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
//! this device "automatic save"), so it is never sent here.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x17EF;
const PRODUCT_ID: u16 = 0xC955;
const USAGE_PAGE: u16 = 0xFF89;
const USAGE: u16 = 0xCC;

const VENDOR: &str = "Lenovo";
const REPORT_LEN: usize = 64;
const REPORT_ID: u8 = 0xCC;

const MODE_STATIC: u8 = 0x01;
const BRIGHTNESS_MAX: u8 = 4;
const SPEED_MIN: u8 = 1;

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

fn show(sink: &mut dyn Sink, colors: &[Rgb]) -> io::Result<()> {
    for (&(_, zone_id), &color) in ZONES.iter().zip(colors) {
        sink.send_feature(&led_report(
            zone_id,
            MODE_STATIC,
            SPEED_MIN,
            BRIGHTNESS_MAX,
            color,
        ))?;
    }

    Ok(())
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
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
}
