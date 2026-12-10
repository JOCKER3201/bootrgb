// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Patriot Viper V550 mouse (USB, Sonix based).
//!
//! Ported from OpenRGB 1.1 `Controllers/PatriotViperMouseController`
//! (mi4code, GPL-2.0-or-later).
//!
//! # Detection
//!
//! One detector, as in OpenRGB (`REGISTER_HID_DETECTOR_IPU`): vendor
//! `0x0C45`, product `0x7E18`, USB interface 2, usage page `0xFF18`, usage
//! `0x01`. Detection only opens the hidraw node and writes nothing.
//! OpenRGB sends a 64 byte initialisation feature report as soon as it opens
//! the device; bootrgb delays it until the first call to `set_colors`, so
//! `bootrgb list` never writes to the mouse.
//!
//! # Protocol
//!
//! Everything is a 64 byte feature report with report id `0x01`. The
//! initialisation report is a fixed block captured from the vendor
//! software. Colours are set one LED at a time: `01 13 <led> FF 00 R G B 00
//! ... <checksum>`, where the checksum is the XOR of the first 63 bytes made
//! odd/even-flipped (`x + 1` when `x` is even, `x - 1` when odd). The seven
//! LEDs are the three on the left, the three on the right and the wheel.
//! The mouse only has a direct mode in OpenRGB; nothing is saved to flash.
//!
//! # Modes
//!
//! One mode, "Direct" (value 1, per-LED colours), as in OpenRGB. Its
//! `DeviceUpdateMode()` calls `SetRGB`, which is `set_colors`. There are no
//! hardware effects and no zone modes.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "patriot_viper_mouse";
const DEVICE_NAME: &str = "Patriot Viper V550";
const VENDOR: &str = "Patriot";

const PATRIOT_VID: u16 = 0x0C45;
const VIPER_V550_PID: u16 = 0x7E18;
const INTERFACE: u8 = 2;
const USAGE_PAGE: u16 = 0xFF18;
const USAGE: u16 = 0x01;

/// Value of OpenRGB's "Direct" mode.
const MODE_DIRECT: u32 = 1;

const PACKET_SIZE: usize = 64;
const LED_COUNT: usize = 7;

/// Sent once before the first colour (OpenRGB sends it when opening the
/// device).
const INIT_PACKET: [u8; PACKET_SIZE] = [
    0x01, 0x00, 0x12, 0x12, 0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0x50, 0xDE, 0x8D, 0x77, 0x09, 0xDF, 0x8D, 0x77, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x30, 0x58, 0x7C, 0x77, 0x78, 0x81, 0x43, 0x00, 0x30, 0x58, 0x7C, 0x77,
    0x8C, 0x5D, 0x9B, 0x77, 0x00, 0x00, 0x3D, 0x00, 0x98, 0xF5, 0x19, 0x08, 0x00, 0x00, 0x00, 0xEE,
];

/// The mode list of OpenRGB's `RGBController_PatriotViperMouse`.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(PATRIOT_VID, VIPER_V550_PID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// The checksum byte of a colour packet.
fn checksum(packet: &[u8; PACKET_SIZE]) -> u8 {
    let xor = packet[..PACKET_SIZE - 1]
        .iter()
        .fold(0u8, |acc, byte| acc ^ byte);

    if xor % 2 == 0 {
        xor.wrapping_add(1)
    } else {
        xor.wrapping_sub(1)
    }
}

/// The feature report that sets LED `led` (0-6).
fn color_packet(led: u8, color: Rgb) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];

    packet[0] = 0x01;
    packet[1] = 0x13;
    packet[2] = led;
    packet[3] = 0xFF;
    packet[4] = color.r;
    packet[5] = color.g;
    packet[6] = color.b;
    packet[PACKET_SIZE - 1] = checksum(&packet);
    packet
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![
            ZoneInfo::fixed("Left", 3),
            ZoneInfo::fixed("Right", 3),
            ZoneInfo::fixed("Mousewheel", 1),
        ],
    }
}

struct PatriotViperMouse {
    info: DeviceInfo,
    io: HidDevice,
    initialised: bool,
}

impl Device for PatriotViperMouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < LED_COUNT {
            return Err(Error::protocol(format!(
                "{DEVICE_NAME} needs {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        if !self.initialised {
            self.io
                .send_feature_report(&INIT_PACKET)
                .map_err(|err| Error::io("sending the initialisation report", err))?;
            self.initialised = true;
        }

        for (led, color) in colors.iter().take(LED_COUNT).enumerate() {
            let packet = color_packet(led as u8, *color);

            self.io
                .send_feature_report(&packet)
                .map_err(|err| Error::io(format!("setting LED {}", led + 1), err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match mode_list().get(index).map(|mode| mode.value) {
            // DeviceUpdateMode(): SetRGB
            Some(MODE_DIRECT) => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("no mode {index}"))),
        }
    }
}

struct PatriotViperMouseDriver;

impl Driver for PatriotViperMouseDriver {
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

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(PatriotViperMouse {
                    info: build_info(&node),
                    io,
                    initialised: false,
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

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PatriotViperMouseDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    fn node(interface: Option<u8>, page: u16, usage: u16, pid: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: PATRIOT_VID,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input2".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn detector_matches_exactly_one_interface() {
        assert!(is_candidate(&node(Some(2), 0xFF18, 0x01, VIPER_V550_PID)));
        assert!(!is_candidate(&node(Some(1), 0xFF18, 0x01, VIPER_V550_PID)));
        assert!(!is_candidate(&node(Some(2), 0xFF18, 0x02, VIPER_V550_PID)));
        assert!(!is_candidate(&node(Some(2), 0xFF00, 0x01, VIPER_V550_PID)));
        assert!(!is_candidate(&node(Some(2), 0xFF18, 0x01, 0x7E19)));
        assert!(!is_candidate(&node(None, 0xFF18, 0x01, VIPER_V550_PID)));
    }

    #[test]
    fn black_packet_has_the_template_checksum() {
        // OpenRGB's template packet ends in 0xEC for LED 0, colour 0.
        let packet = color_packet(0, Rgb::BLACK);

        assert_eq!(packet[..4], [0x01, 0x13, 0x00, 0xFF]);
        assert_eq!(packet[63], 0xEC);
    }

    #[test]
    fn colour_packet_layout_and_checksum() {
        let packet = color_packet(6, Rgb::new(0x10, 0x20, 0x30));

        assert_eq!(packet[2], 6);
        assert_eq!(packet[3], 0xFF);
        assert_eq!(packet[4..7], [0x10, 0x20, 0x30]);
        assert!(packet[7..63].iter().all(|&byte| byte == 0));

        // XOR of 01 13 06 FF 10 20 30 = 0xEB (odd), so the checksum is 0xEA.
        assert_eq!(packet[63], 0xEA);

        // An even XOR value is incremented.
        let packet = color_packet(0, Rgb::new(1, 0, 0));
        assert_eq!(packet[63], 0xED);
    }

    #[test]
    fn init_packet_is_one_report() {
        assert_eq!(INIT_PACKET.len(), 64);
        assert_eq!(INIT_PACKET[0], 0x01);
        assert_eq!(INIT_PACKET[63], 0xEE);
    }

    #[test]
    fn info_has_seven_leds() {
        let info = build_info(&node(Some(2), 0xFF18, 0x01, VIPER_V550_PID));

        assert_eq!(info.led_count(), LED_COUNT);
        assert_eq!(info.id, "hid:0c45:7e18:usb-0000:0d:00.0-6");
        assert_eq!(info.kind, DeviceKind::Mouse);
    }

    #[test]
    fn direct_is_the_only_mode() {
        use crate::mode::{check_modes, ColorMode};

        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 1);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = [node(Some(2), 0xFF18, 0x01, VIPER_V550_PID)];
        let mut controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::new(1, 2, 3); LED_COUNT],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:0c45:7e18:usb-0000:0d:00.0-6");
        assert_eq!(config.colors.len(), LED_COUNT);

        controller.location = "HID: /dev/hidraw9".into();
        assert!(import_with(&controller, &nodes).is_none());
    }
}
