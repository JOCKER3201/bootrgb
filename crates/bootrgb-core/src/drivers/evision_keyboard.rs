// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVision "V1" RGB keyboards (Redragon, Glorious, Ajazz, Tecware and many
//! other brands built on the Sonix 0C45 and EVision 320F controllers) over
//! hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/EVisionKeyboardController/
//! EVisionKeyboardController` (Adam Honse, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP` (interface 1, usage page 0xFF1C) for
//! 13 vendor/product pairs: `0C45:5004`, `5104`, `5204`, `652F`, `7672`,
//! `7698`, `8520` and `320F:5000`, `502A`, `505B`, `5078`, `5064`, `5084`.
//! A matching node is only opened; detection sends nothing (OpenRGB's
//! detector does not either), so a dry run is identical to a normal one.
//!
//! # Protocol
//!
//! Every packet is a 64-byte output report with report id 4:
//!
//! | byte | meaning |
//! |---|---|
//! | 0 | report id `0x04` |
//! | 1, 2 | checksum, little endian: the sum of bytes 3..64 |
//! | 3 | command |
//! | 4 | payload size |
//! | 5, 6 | parameter id (command `0x06`) or data offset (command `0x11`) |
//! | 8.. | payload |
//!
//! After each packet one input report (the acknowledgement) is read and
//! dropped, exactly like OpenRGB.
//!
//! The keyboard has no direct mode. [`Device::set_colors`] therefore does
//! what OpenRGB's "Custom" mode does: it selects the Custom hardware mode
//! (command `0x06`, parameter 0, `[0x14, brightness 4, speed 0, direction
//! 0, random 0, r 0, g 0, b 0]`, once per device object) and then writes the
//! 126 per-LED colours as seven `0x11` packets of 54 bytes (`r, g, b` per
//! LED in LED order, data offset 0, 54, 108, ...).
//!
//! # Persistence
//!
//! The keyboard stores its mode and its custom colours itself; OpenRGB marks
//! all of its modes as "automatic save" and offers no volatile path for this
//! family. There is no save/flash command in this driver (OpenRGB's
//! `SendKeyboardBegin`/`SendKeyboardEnd`, which its RGB controller never
//! calls, are not ported), but the Custom mode and its colours survive a
//! power cycle on the device side, which is the only way to colour this
//! family.
//!
//! # Differences from OpenRGB
//!
//! - The checksum is summed over unsigned bytes. OpenRGB sums `char`s, which
//!   are signed on x86 and so differ from the unsigned sum for every byte
//!   at or above 0x80; the V2 protocol of the same vendor, which verifies
//!   its checksums, uses the unsigned sum.
//! - Acknowledgements are read with a 250 ms timeout instead of blocking
//!   forever.
//! - The Custom mode is selected once per device object, not on every
//!   update.
//! - The 6x23 matrix of the UI is not ported; the keyboard is one zone of
//!   126 LEDs named `Keyboard LED <n>` like in OpenRGB.
//! - The hardware effect modes (colour wave, breathing, ...) are not
//!   ported, bootrgb only shows static colours.

use std::collections::HashSet;
use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "evision_keyboard";
const VENDOR: &str = "EVision";

const SONIX_VID: u16 = 0x0C45;
const EVISION_VID: u16 = 0x320F;
/// OpenRGB `EVISION_KEYBOARD_USAGE_PAGE`.
const USAGE_PAGE: u16 = 0xFF1C;
/// The interface of every OpenRGB registration.
const INTERFACE: u8 = 1;

/// Vendor and product ids of OpenRGB's 13 registrations, in its order.
pub const PRODUCTS: [(u16, u16); 13] = [
    (SONIX_VID, 0x5004),
    (SONIX_VID, 0x5104),
    (SONIX_VID, 0x5204),
    (SONIX_VID, 0x652F),
    (SONIX_VID, 0x7672),
    (SONIX_VID, 0x7698),
    (SONIX_VID, 0x8520),
    (EVISION_VID, 0x5000),
    (EVISION_VID, 0x502A),
    (EVISION_VID, 0x505B),
    (EVISION_VID, 0x5078),
    (EVISION_VID, 0x5064),
    (EVISION_VID, 0x5084),
];

const REPORT_ID: u8 = 0x04;
const PACKET_LEN: usize = 64;
/// Offset of the payload in a packet.
const PAYLOAD_OFFSET: usize = 8;
/// OpenRGB `EVISION_KB_MAX_PACKET_SIZE`: colour bytes per packet.
const MAX_COLOR_BYTES: usize = 0x36;

const COMMAND_SET_PARAMETER: u8 = 0x06;
const COMMAND_WRITE_CUSTOM_COLORS: u8 = 0x11;

/// The parameter that selects mode, brightness, speed, direction, random
/// flag and mode colour in one 8-byte block.
const PARAMETER_MODE_BLOCK: u8 = 0x00;
const MODE_CUSTOM: u8 = 0x14;
const BRIGHTNESS_HIGHEST: u8 = 0x04;

/// LEDs of the keyboard zone (OpenRGB `SetupZones`).
pub const LED_COUNT: usize = 126;

/// How long one acknowledgement is waited for.
const ACK_TIMEOUT: Duration = Duration::from_millis(250);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvisionKeyboard)]
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// Stores the checksum of bytes 3.. in bytes 1 and 2.
fn seal(packet: &mut [u8; PACKET_LEN]) {
    let checksum = packet[3..]
        .iter()
        .fold(0u16, |sum, &byte| sum.wrapping_add(u16::from(byte)));

    packet[1] = checksum as u8;
    packet[2] = (checksum >> 8) as u8;
}

/// OpenRGB `SendKeyboardData`: a custom colour data packet carrying up to
/// 54 bytes at `offset`.
pub fn color_packet(data: &[u8], offset: u16) -> [u8; PACKET_LEN] {
    let size = data.len().min(MAX_COLOR_BYTES);
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = REPORT_ID;
    packet[3] = COMMAND_WRITE_CUSTOM_COLORS;
    packet[4] = size as u8;
    packet[5] = offset as u8;
    packet[6] = (offset >> 8) as u8;
    packet[PAYLOAD_OFFSET..PAYLOAD_OFFSET + size].copy_from_slice(&data[..size]);
    seal(&mut packet);
    packet
}

/// OpenRGB `SendKeyboardParameter`: a set-parameter packet.
pub fn parameter_packet(parameter: u8, data: &[u8]) -> [u8; PACKET_LEN] {
    let size = data.len().min(PACKET_LEN - PAYLOAD_OFFSET);
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = REPORT_ID;
    packet[3] = COMMAND_SET_PARAMETER;
    packet[4] = size as u8;
    packet[5] = parameter;
    packet[PAYLOAD_OFFSET..PAYLOAD_OFFSET + size].copy_from_slice(&data[..size]);
    seal(&mut packet);
    packet
}

/// OpenRGB `SendKeyboardModeEx` with the values its Custom mode sends.
pub fn custom_mode_packet() -> [u8; PACKET_LEN] {
    // mode, brightness, speed, direction, random flag, red, green, blue
    parameter_packet(
        PARAMETER_MODE_BLOCK,
        &[MODE_CUSTOM, BRIGHTNESS_HIGHEST, 0, 0, 0, 0, 0, 0],
    )
}

/// The packets that write `colors` (one per LED): the colour bytes in LED
/// order, cut into 54-byte pieces with the running data offset.
pub fn color_packets(colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let bytes: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.r, color.g, color.b])
        .collect();

    bytes
        .chunks(MAX_COLOR_BYTES)
        .enumerate()
        .map(|(index, chunk)| color_packet(chunk, (index * MAX_COLOR_BYTES) as u16))
        .collect()
}

// ---------------------------------------------------------------------------
// Transport and device
// ---------------------------------------------------------------------------

/// The two operations the protocol needs from a hidraw node; a trait so
/// tests can script a device.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

struct Keyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
    custom_mode_selected: bool,
}

impl<T: Transport> Keyboard<T> {
    fn new(info: DeviceInfo, io: T) -> Keyboard<T> {
        Keyboard {
            info,
            io,
            custom_mode_selected: false,
        }
    }

    /// Writes one packet and drops its acknowledgement.
    fn send(&mut self, packet: &[u8; PACKET_LEN]) -> Result<(), Error> {
        self.io
            .write_report(packet)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;

        let mut ack = [0u8; PACKET_LEN];
        // OpenRGB ignores the answer
        let _ = self.io.read_report(&mut ack, ACK_TIMEOUT);
        Ok(())
    }
}

impl<T: Transport> Device for Keyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if !self.custom_mode_selected {
            self.send(&custom_mode_packet())?;
            self.custom_mode_selected = true;
        }

        for packet in color_packets(colors) {
            self.send(&packet)?;
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// OpenRGB's registrations: a listed vendor/product pair on interface 1
/// with usage page 0xFF1C.
fn is_candidate(info: &HidDeviceInfo) -> bool {
    PRODUCTS
        .iter()
        .any(|&(vendor, product)| info.matches(vendor, product))
        && info.interface_number == Some(INTERFACE)
        && info.has_usage_page(USAGE_PAGE)
}

/// OpenRGB's detector name, which becomes the controller name.
fn product_name(vendor_id: u16, product_id: u16) -> String {
    format!("EVision Keyboard {vendor_id:04X}:{product_id:04X}")
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: product_name(node.vendor_id, node.product_id),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

struct EvisionKeyboard;

impl Driver for EvisionKeyboard {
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
                Ok(io) => {
                    let info = build_info(&node);
                    ctx.log(format!("{path}: {}", info.name));
                    found_ids.insert(id);
                    devices.push(Box::new(Keyboard::new(info, io)));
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

// ---------------------------------------------------------------------------
// OpenRGB import
// ---------------------------------------------------------------------------

/// The ids of an OpenRGB name `EVision Keyboard VVVV:PPPP`.
fn parse_product_name(name: &str) -> Option<(u16, u16)> {
    let ids = name.strip_prefix("EVision Keyboard ")?;
    let (vendor, product) = ids.split_once(':')?;
    let pair = (
        u16::from_str_radix(vendor, 16).ok()?,
        u16::from_str_radix(product, 16).ok()?,
    );

    PRODUCTS.contains(&pair).then_some(pair)
}

/// The colours OpenRGB shows: per-LED colours in Custom mode, the mode
/// colour on every LED in Static mode, otherwise the stored per-LED colours
/// as the closest static equivalent.
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    }
}

/// Maps an OpenRGB "EVision Keyboard" controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let (vendor_id, product_id) = parse_product_name(&controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && node.matches(vendor_id, product_id) && is_candidate(node)
    })?;
    let colors = import_colors(controller);

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    /// Records every packet written and answers nothing.
    struct FakeNode {
        written: Written,
    }

    impl Transport for FakeNode {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        fn read_report(&mut self, _buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            Ok(0)
        }
    }

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: "Keyboard".to_string(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![hid::HidUsage { page, usage: 1 }],
        }
    }

    fn keyboard() -> (Keyboard<FakeNode>, Written) {
        let written = Arc::new(Mutex::new(Vec::new()));
        let io = FakeNode {
            written: Arc::clone(&written),
        };
        let info = build_info(&node(0x0C45, 0x652F, Some(1), USAGE_PAGE));
        (Keyboard::new(info, io), written)
    }

    #[test]
    fn registers_thirteen_products() {
        assert_eq!(PRODUCTS.len(), 13);

        for &(vendor, product) in &PRODUCTS {
            assert!(is_candidate(&node(vendor, product, Some(1), USAGE_PAGE)));
        }

        // Wrong interface, usage page or product
        assert!(!is_candidate(&node(0x0C45, 0x5004, Some(0), USAGE_PAGE)));
        assert!(!is_candidate(&node(0x0C45, 0x5004, None, USAGE_PAGE)));
        assert!(!is_candidate(&node(0x0C45, 0x5004, Some(1), 0xFF00)));
        assert!(!is_candidate(&node(0x0C45, 0x5041, Some(1), USAGE_PAGE)));
        assert!(!is_candidate(&node(0x320F, 0x5041, Some(1), USAGE_PAGE)));
    }

    #[test]
    fn names_follow_openrgb() {
        assert_eq!(product_name(0x0C45, 0x652F), "EVision Keyboard 0C45:652F");
        assert_eq!(product_name(0x320F, 0x502A), "EVision Keyboard 320F:502A");
        assert_eq!(
            parse_product_name("EVision Keyboard 320F:502A"),
            Some((0x320F, 0x502A))
        );
        assert_eq!(parse_product_name("EVision Keyboard 320F:5041"), None);
        assert_eq!(parse_product_name("EVision Keyboard"), None);
    }

    #[test]
    fn builds_the_custom_mode_packet() {
        let packet = custom_mode_packet();

        assert_eq!(
            &packet[..8],
            &[0x04, 0x26, 0x00, 0x06, 0x08, 0x00, 0x00, 0x00]
        );
        assert_eq!(
            &packet[8..16],
            &[0x14, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        );
        let sum: u16 = packet[3..].iter().map(|&b| u16::from(b)).sum();
        assert_eq!(u16::from(packet[1]) | u16::from(packet[2]) << 8, sum);
        assert_eq!(sum, 0x06 + 0x08 + 0x14 + 0x04);
    }

    #[test]
    fn checksums_unsigned_bytes() {
        let packet = color_packet(&[0xFF, 0x80, 0x01], 0x0136);

        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[3], 0x11);
        assert_eq!(packet[4], 3);
        assert_eq!((packet[5], packet[6]), (0x36, 0x01));
        assert_eq!(&packet[8..11], &[0xFF, 0x80, 0x01]);

        let sum = 0x11 + 3 + 0x36 + 0x01 + 0xFF + 0x80 + 0x01;
        assert_eq!(packet[1], (sum & 0xFF) as u8);
        assert_eq!(packet[2], (sum >> 8) as u8);
    }

    #[test]
    fn splits_126_colors_into_seven_packets() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8).map(|i| Rgb::new(i, i, i)).collect();
        let packets = color_packets(&colors);

        assert_eq!(packets.len(), 7);

        for (index, packet) in packets.iter().enumerate() {
            assert_eq!(packet[4], 0x36);
            let offset = usize::from(packet[5]) | usize::from(packet[6]) << 8;
            assert_eq!(offset, index * 0x36);
            // 18 LEDs per packet, LED order
            assert_eq!(packet[8], (index * 18) as u8);
            assert_eq!(packet[8 + 3 * 17 + 2], (index * 18 + 17) as u8);
        }
    }

    #[test]
    fn sets_the_mode_once_then_colors() {
        let (mut device, written) = keyboard();
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let written = written.lock().unwrap();
        // One mode packet and seven colour packets per call, mode only first
        assert_eq!(written.len(), 1 + 7 + 7);
        assert_eq!(written[0][3], COMMAND_SET_PARAMETER);
        assert!(written[1..]
            .iter()
            .all(|p| p[3] == COMMAND_WRITE_CUSTOM_COLORS));
        assert!(written.iter().all(|p| p.len() == PACKET_LEN && p[0] == 4));
        assert_eq!(&written[1][8..11], &[1, 2, 3]);
    }

    #[test]
    fn rejects_a_wrong_color_count() {
        let (mut device, written) = keyboard();

        assert!(device.set_colors(&[Rgb::WHITE; 10]).is_err());
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn describes_the_device() {
        let (device, _) = keyboard();
        let info = device.info();

        assert_eq!(info.id, "hid:0c45:652f:usb-0000:0d:00.0-6");
        assert_eq!(info.name, "EVision Keyboard 0C45:652F");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.led_count(), 126);
        assert_eq!(info.zones.len(), 1);
    }

    fn controller(mode: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: "EVision Keyboard 0C45:652F".to_string(),
            vendor: "EVision".to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: vec![Rgb::new(9, 8, 7)],
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_custom_and_static_colors() {
        let nodes = [node(0x0C45, 0x652F, Some(1), USAGE_PAGE)];
        let per_led = vec![Rgb::new(1, 2, 3); LED_COUNT];

        let custom = import_with(&controller("Custom", per_led.clone()), &nodes).unwrap();
        assert_eq!(custom.id, "hid:0c45:652f:usb-0000:0d:00.0-6");
        assert_eq!(custom.colors, per_led);

        let fixed = import_with(&controller("Static", per_led), &nodes).unwrap();
        assert_eq!(fixed.colors, vec![Rgb::new(9, 8, 7); LED_COUNT]);
    }

    #[test]
    fn import_ignores_foreign_controllers() {
        let nodes = [node(0x0C45, 0x652F, Some(1), USAGE_PAGE)];
        let colors = vec![Rgb::WHITE; LED_COUNT];

        let mut other = controller("Custom", colors.clone());
        other.vendor = "Corsair".to_string();
        assert!(import_with(&other, &nodes).is_none());

        let mut moved = controller("Custom", colors.clone());
        moved.location = "HID: /dev/hidraw9".to_string();
        assert!(import_with(&moved, &nodes).is_none());

        let mut unlisted = controller("Custom", colors);
        unlisted.name = "EVision Keyboard 0C45:9999".to_string();
        assert!(import_with(&unlisted, &nodes).is_none());

        assert!(import_with(&controller("Custom", Vec::new()), &nodes).is_none());
    }
}
