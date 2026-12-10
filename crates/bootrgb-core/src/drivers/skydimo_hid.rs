// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Skydimo SK0902 7x7 LED matrix (USB HID), a headset stand; port of
//! OpenRGB's `SkydimoHIDController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x1A86,
//! product 0xE316, interface 0, usage page 0xFF00, usage 0x01. Nothing is
//! read or written while detecting.
//!
//! A frame is 49 LEDs in GRB order (147 bytes) sent as 60-byte chunks in
//! 64-byte reports (report id 1, start LED, CRC-8 with polynomial 0x07 in
//! the last byte), followed by a frame-end report. The device has no
//! save command. The matrix layout (a serpentine path over a 7x7 grid) is
//! not needed: the LEDs form one zone in wiring order.
//!
//! Lighting modes: OpenRGB has "Direct" only, which sends the frame as
//! `set_colors` does.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use std::io;

const VENDOR_ID: u16 = 0x1A86;
const PRODUCT_ID_SK0902: u16 = 0xE316;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x01;

const VENDOR: &str = "Skydimo";
const LED_COUNT: usize = 49;
const BYTES_PER_LED: usize = 3;
const FRAME_SIZE: usize = LED_COUNT * BYTES_PER_LED;

const PACKET_SIZE: usize = 64;
const PACKET_DATA_SIZE: usize = 60;
const PACKET_DATA_OFFSET: usize = 3;
const REPORT_ID: u8 = 0x01;

const CRC_POLYNOMIAL: u8 = 0x07;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SkydimoHid)]
}

/// OpenRGB's mode list: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID_SK0902)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB `CalculateCRC8`: polynomial 0x07, initial value 0, MSB first.
fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;

    for &byte in data {
        crc ^= byte;

        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ CRC_POLYNOMIAL
            } else {
                crc << 1
            };
        }
    }

    crc
}

/// The frame in the device's GRB order, zero padded or truncated to 49 LEDs.
fn frame_data(colors: &[Rgb]) -> [u8; FRAME_SIZE] {
    let mut frame = [0u8; FRAME_SIZE];

    for (index, color) in colors.iter().take(LED_COUNT).enumerate() {
        let offset = index * BYTES_PER_LED;

        frame[offset..offset + BYTES_PER_LED].copy_from_slice(&[color.g, color.r, color.b]);
    }

    frame
}

/// A data report: report id, first LED of the chunk, reserved byte, up to 60
/// bytes of colour data and the CRC-8 of the 63 bytes before it.
fn data_packet(start_led: u8, chunk: &[u8]) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    let length = chunk.len().min(PACKET_DATA_SIZE);

    packet[0] = REPORT_ID;
    packet[1] = start_led;
    packet[2] = 0x00;
    packet[PACKET_DATA_OFFSET..PACKET_DATA_OFFSET + length].copy_from_slice(&chunk[..length]);
    packet[PACKET_SIZE - 1] = crc8(&packet[..PACKET_SIZE - 1]);

    packet
}

/// The report that ends a frame (it carries no CRC).
fn end_packet() -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];

    packet[0] = REPORT_ID;
    packet[1] = 0xFF;
    packet[2] = 0xFF;
    packet[3] = LED_COUNT as u8;
    packet[60] = 0x1E;

    packet
}

/// All reports of one frame, in sending order.
fn frame_packets(colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    let frame = frame_data(colors);
    let mut packets: Vec<[u8; PACKET_SIZE]> = frame
        .chunks(PACKET_DATA_SIZE)
        .enumerate()
        .map(|(index, chunk)| {
            let start_led = (index * PACKET_DATA_SIZE / BYTES_PER_LED) as u8;
            data_packet(start_led, chunk)
        })
        .collect();

    packets.push(end_packet());
    packets
}

trait Sink {
    fn send(&mut self, packet: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send(&mut self, packet: &[u8]) -> io::Result<()> {
        let written = self.write(packet)?;

        if written == packet.len() {
            Ok(())
        } else {
            Err(io::Error::new(
                io::ErrorKind::WriteZero,
                format!("short write: {written} of {} bytes", packet.len()),
            ))
        }
    }
}

fn show(sink: &mut dyn Sink, colors: &[Rgb]) -> io::Result<()> {
    for packet in frame_packets(colors) {
        sink.send(&packet)?;
    }

    Ok(())
}

/// "Skydimo <product>", like OpenRGB (which reads the manufacturer and
/// product strings and falls back to generic words).
fn device_name(node: &HidDeviceInfo) -> String {
    let manufacturer = if node.manufacturer.is_empty() {
        "Skydimo"
    } else {
        &node.manufacturer
    };
    let product = if node.product.is_empty() {
        "HID Device"
    } else {
        &node.product
    };

    format!("{manufacturer} {product}")
}

struct SkydimoHid;

impl Driver for SkydimoHid {
    fn name(&self) -> &'static str {
        "skydimo_hid"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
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
                Ok(io) => devices.push(Box::new(SkydimoDevice {
                    info: build_info(&node),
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

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        device_name(node),
        colors,
    ))
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: device_name(node),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Headset,
        location: node.location(),
        driver: "skydimo_hid".to_string(),
        zones: vec![ZoneInfo::fixed("Matrix", LED_COUNT)],
    }
}

struct SkydimoDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for SkydimoDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        show(&mut self.io, colors)
            .map_err(|err| Error::io(format!("writing the frame to {}", self.info.name), err))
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
        match index {
            // OpenRGB's `DeviceUpdateMode` has nothing else to do for "Direct"
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use crate::openrgb;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        sent: Vec<Vec<u8>>,
    }

    impl Sink for Fake {
        fn send(&mut self, packet: &[u8]) -> io::Result<()> {
            self.sent.push(packet.to_vec());
            Ok(())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID_SK0902,
            interface_number: Some(0),
            serial: "ABC123".to_string(),
            name: String::new(),
            manufacturer: "Skydimo".to_string(),
            product: "SK0902".to_string(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn crc8_matches_known_values() {
        // CRC-8 (poly 0x07, init 0): the standard check value of "123456789"
        assert_eq!(crc8(b"123456789"), 0xF4);
        assert_eq!(crc8(&[]), 0);
        assert_eq!(crc8(&[0x01]), 0x07);
    }

    #[test]
    fn frames_are_grb() {
        let frame = frame_data(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        assert_eq!(&frame[..6], [2, 1, 3, 5, 4, 6]);
        assert!(frame[6..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn splits_a_frame_into_four_reports() {
        let packets = frame_packets(&[Rgb::new(10, 20, 30); LED_COUNT]);

        assert_eq!(packets.len(), 4);
        assert_eq!(packets[0][..5], [REPORT_ID, 0, 0, 20, 10]);
        assert_eq!(packets[1][1], 20);
        assert_eq!(packets[2][1], 40);

        // 147 bytes: 60 + 60 + 27, the rest of the last report is zero
        assert!(packets[2][3 + 27..63].iter().all(|&byte| byte == 0));

        for packet in &packets[..3] {
            assert_eq!(packet[63], crc8(&packet[..63]));
        }
    }

    #[test]
    fn the_end_packet_has_no_crc() {
        let packet = end_packet();

        assert_eq!(packet[..4], [0x01, 0xFF, 0xFF, 49]);
        assert_eq!(packet[60], 0x1E);
        assert_eq!(packet[63], 0);
        assert_eq!(packet.iter().filter(|&&byte| byte != 0).count(), 5);
    }

    #[test]
    fn sends_data_then_the_end_report() {
        let mut fake = Fake::default();

        show(&mut fake, &[Rgb::WHITE; LED_COUNT]).unwrap();
        assert_eq!(fake.sent.len(), 4);
        assert!(fake.sent.iter().all(|packet| packet.len() == PACKET_SIZE));
        assert_eq!(fake.sent[3], end_packet());
    }

    #[test]
    fn matches_interface_and_usage() {
        assert!(is_supported(&node()));

        let mut other = node();
        other.interface_number = Some(1);
        assert!(!is_supported(&other));

        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF00,
            usage: 2,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0xE317;
        assert!(!is_supported(&other));
    }

    #[test]
    fn names_the_device_like_openrgb() {
        assert_eq!(device_name(&node()), "Skydimo SK0902");

        let mut bare = node();
        bare.manufacturer.clear();
        bare.product.clear();
        assert_eq!(device_name(&bare), "Skydimo HID Device");
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Skydimo SK0902", "vendor": "Skydimo", "location": "HID: /dev/hidraw5",
             "active_mode": 0, "modes": [{"name": "Direct"}], "colors": [255, 255]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let config = import_with(&controllers[0], &node()).unwrap();

        assert_eq!(config.id, "hid:1a86:e316:ABC123");
        assert_eq!(config.colors, vec![Rgb::new(255, 0, 0); 2]);
    }

    #[test]
    fn has_only_the_direct_mode() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }
}
