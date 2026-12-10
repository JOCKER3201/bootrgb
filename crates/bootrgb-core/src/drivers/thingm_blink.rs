//! ThingM blink(1) mk2 USB LED, 27B8:01ED.
//!
//! Ported from OpenRGB 1.1 `Controllers/ThingMController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ThingMControllerDetect.cpp`, `BlinkController` and
//! `RGBController_BlinkController`.
//!
//! Matching, as `REGISTER_HID_DETECTOR_PU("ThingM blink(1) mk2", ...,
//! 0x27B8, 0x01ED, 0xFF00, 0x01)`: vendor 0x27B8, product 0x01ED and a node
//! with usage page 0xFF00, usage 0x01 (no interface check).
//!
//! LEDs: one zone "blink(1) mk2" with two LEDs, "LED A" (device LED 1) and
//! "LED B" (device LED 2).
//!
//! Protocol: one 9-byte feature report per LED, report id 1, the blink(1)
//! "fade to RGB" command `c`:
//! `01 63 R G B <fade time high> <fade time low> <LED> 00`. OpenRGB's
//! "Direct" mode has speed 0, so the fade time is 0 (immediate) and both
//! bytes stay zero.
//!
//! Detection only opens the node.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "thingm_blink";
const VENDOR_ID: u16 = 0x27B8;
const PRODUCT_ID: u16 = 0x01ED;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x01;

const DEVICE_NAME: &str = "Blink";
const PACKET_SIZE: usize = 9;
const REPORT_ID: u8 = 0x01;
const COMMAND_FADE_TO_RGB: u8 = 0x63;
/// Device LED numbers of "LED A" and "LED B" (0 would address both).
const LEDS: [u8; 2] = [1, 2];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ThingmBlink)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID) && node.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB `BlinkController::SendUpdate`; `fade` is the fade time in
/// units of 10 ms, 0 = immediately.
fn packet(led: u8, color: Rgb, fade: u16) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];

    buffer[0x00] = REPORT_ID;
    buffer[0x01] = COMMAND_FADE_TO_RGB;
    buffer[0x02] = color.r;
    buffer[0x03] = color.g;
    buffer[0x04] = color.b;

    if fade > 0 {
        buffer[0x05] = (fade >> 8) as u8;
        buffer[0x06] = fade as u8;
    }

    buffer[0x07] = led;
    buffer
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: "ThingM".to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("blink(1) mk2", LEDS.len())],
    }
}

/// What the device needs from the HID layer.
trait Link: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()>;
}

impl Link for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

struct ThingmBlink;

impl Driver for ThingmBlink {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(link) => devices.push(Box::new(Blink {
                    info: build_info(&node),
                    link,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB ThingM controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != "ThingM" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.len() != LEDS.len() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

struct Blink<L: Link> {
    info: DeviceInfo,
    link: L,
}

impl<L: Link> Device for Blink<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LEDS.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                LEDS.len(),
                colors.len()
            )));
        }

        for (&led, &color) in LEDS.iter().zip(colors) {
            self.link
                .send_feature_report(&packet(led, color, 0))
                .map_err(|err| {
                    Error::io(format!("writing the colours to {}", self.info.name), err)
                })?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::path::PathBuf;

    fn node(page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: "20001234".into(),
            name: String::new(),
            manufacturer: "ThingM".into(),
            product: "blink(1) mk2".into(),
            physical_path: "usb-0000:0d:00.0-5/input0".into(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Link for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn matches_vendor_usage() {
        assert!(is_candidate(&node(0xFF00)));
        assert!(!is_candidate(&node(0xFF01)));
    }

    #[test]
    fn packet_layout() {
        assert_eq!(
            packet(2, Rgb::new(10, 20, 30), 0),
            [0x01, 0x63, 10, 20, 30, 0, 0, 2, 0]
        );
        assert_eq!(
            packet(1, Rgb::BLACK, 0x0123),
            [0x01, 0x63, 0, 0, 0, 0x01, 0x23, 1, 0]
        );
    }

    #[test]
    fn writes_one_report_per_led() {
        let mut device = Blink {
            info: build_info(&node(0xFF00)),
            link: Recorder::default(),
        };

        assert_eq!(device.info().led_count(), 2);
        device
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)])
            .unwrap();
        assert_eq!(
            device.link.reports,
            vec![
                vec![0x01, 0x63, 1, 2, 3, 0, 0, 1, 0],
                vec![0x01, 0x63, 4, 5, 6, 0, 0, 2, 0],
            ]
        );
        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
    }

    #[test]
    fn imports_two_colours() {
        let nodes = [node(0xFF00)];
        let controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: "ThingM".into(),
            location: "HID: /dev/hidraw2".into(),
            colors: vec![Rgb::WHITE, Rgb::BLACK],
            ..OpenRgbController::default()
        };

        assert!(import_with(&controller, &nodes).is_some());
        assert!(import_with(&controller, &[]).is_none());
    }
}
