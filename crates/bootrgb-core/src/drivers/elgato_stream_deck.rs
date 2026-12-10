// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Elgato Stream Deck MK.2 (15 LCD keys), used as a 15-LED colour pad.
//!
//! Ported from OpenRGB's `StreamDeckController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector registration
//! and the key image packets. OpenRGB paints every key with a flat colour
//! by sending a 72 x 72 JPEG per key; bootrgb does the same with its own
//! dependency-free encoder ([`jpeg`]).
//!
//! Matching (`REGISTER_HID_DETECTOR` plus the interface check inside
//! OpenRGB's detect function): vendor 0x0FD9, product 0x0080, USB interface
//! 0.
//!
//! Detection only opens the hidraw node; nothing is written. The device
//! shows one flat colour per key ("Button Matrix" zone, 15 LEDs, 3 rows of
//! 5 keys). Each key image is one 1024-byte output report
//! `02 07 <key> 01 <len lo> <len hi> 00 00 <jpeg>`; the image has to fit in
//! the 1016 payload bytes (the encoder's output is about 700 bytes).
//! Images live in the device's RAM; there is no save command. OpenRGB never
//! changes the display brightness and neither does bootrgb.
//!
//! Modes: OpenRGB offers only "Direct" (value 0, per-LED colours); its `DeviceUpdateMode()` does nothing, so
//! [`Device::set_mode`] only sends the key images like [`Device::set_colors`].

mod jpeg;

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0FD9;
const PRODUCT_ID: u16 = 0x0080;
const INTERFACE: u8 = 0;

const NAME: &str = "Elgato Stream Deck MK.2";
const KEYS: usize = 15;
const KEY_SIZE: u16 = 72;

const PACKET_SIZE: usize = 1024;
const HEADER_SIZE: usize = 8;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(StreamDeck)]
}

fn matches(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID) && node.interface_number == Some(INTERFACE)
}

/// `SendButtonImage`: the output report that shows `jpeg` on `key`.
fn key_image_report(key: usize, jpeg: &[u8]) -> Result<[u8; PACKET_SIZE], Error> {
    if jpeg.len() > PACKET_SIZE - HEADER_SIZE {
        return Err(Error::protocol(format!(
            "a key image of {} bytes does not fit one report",
            jpeg.len()
        )));
    }

    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = 0x02;
    packet[1] = 0x07;
    packet[2] = key as u8;
    packet[3] = 0x01;
    packet[4] = jpeg.len() as u8;
    packet[5] = (jpeg.len() >> 8) as u8;
    packet[HEADER_SIZE..HEADER_SIZE + jpeg.len()].copy_from_slice(jpeg);
    Ok(packet)
}

trait Transport: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }
}

struct StreamDeck;

impl Driver for StreamDeck {
    fn name(&self) -> &'static str {
        "elgato_stream_deck"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| matches(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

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

            let info = DeviceInfo {
                id: unique_id(node.stable_id(), &mut ids),
                name: NAME.to_string(),
                vendor: "Elgato".to_string(),
                kind: DeviceKind::Other,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Button Matrix", KEYS)],
            };

            devices.push(Box::new(Deck { info, io }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when a device already took it.
fn unique_id(base: String, taken: &mut Vec<String>) -> String {
    let mut id = base.clone();
    let mut number = 1;

    while taken.contains(&id) {
        number += 1;
        id = format!("{base}#{number}");
    }

    taken.push(id.clone());
    id
}

/// OpenRGB stores this controller's location without the `HID: ` prefix.
fn location_path(controller: &OpenRgbController) -> Option<&str> {
    let location = controller.location.trim();

    location
        .strip_prefix("HID: ")
        .map(str::trim)
        .or_else(|| location.starts_with("/dev/").then_some(location))
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = location_path(controller)?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && matches(node))?;
    let colors = controller.effective_colors();

    if colors.len() != KEYS {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

/// OpenRGB's only mode for this controller, `Direct` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

struct Deck<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Deck<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != KEYS {
            return Err(Error::protocol(format!(
                "{} takes {KEYS} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        // Build every report first so a failure writes nothing
        let mut reports = Vec::with_capacity(KEYS);

        for (key, color) in colors.iter().enumerate() {
            let image = jpeg::solid_color(KEY_SIZE, KEY_SIZE, color.r, color.g, color.b);

            reports.push(key_image_report(key, &image)?);
        }

        for report in &reports {
            self.io.write(report).map_err(|err| {
                Error::io(format!("writing key images to {}", self.info.name), err)
            })?;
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
        match index {
            // OpenRGB's DeviceUpdateMode() sends the LED colours, like set_colors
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
    use crate::mode::{check_modes, ModeFlags};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        writes: Vec<Vec<u8>>,
    }

    impl Transport for Fake {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }
    }

    fn node(interface: u8) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw8"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(interface),
            serial: "A00NA".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        }
    }

    fn deck() -> Deck<Fake> {
        Deck {
            info: DeviceInfo {
                id: "hid:0fd9:0080:A00NA".into(),
                name: NAME.into(),
                vendor: "Elgato".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "elgato_stream_deck".into(),
                zones: vec![ZoneInfo::fixed("Button Matrix", KEYS)],
            },
            io: Fake::default(),
        }
    }

    #[test]
    fn only_interface_zero_matches() {
        assert!(matches(&node(0)));
        assert!(!matches(&node(1)));
    }

    #[test]
    fn report_header_and_payload() {
        let image = [0xFF, 0xD8, 1, 2, 3];
        let packet = key_image_report(7, &image).unwrap();

        assert_eq!(packet.len(), 1024);
        assert_eq!(packet[..8], [0x02, 0x07, 7, 0x01, 5, 0, 0, 0]);
        assert_eq!(packet[8..13], image);
        assert!(packet[13..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn the_length_is_little_endian() {
        let image = vec![0xAB; 700];
        let packet = key_image_report(0, &image).unwrap();

        assert_eq!(packet[4], (700 & 0xFF) as u8);
        assert_eq!(packet[5], (700 >> 8) as u8);
        assert_eq!(packet[8 + 699], 0xAB);
        assert_eq!(packet[8 + 700], 0);
    }

    #[test]
    fn oversized_images_are_refused() {
        assert!(key_image_report(0, &vec![0; 1016]).is_ok());
        assert!(key_image_report(0, &vec![0; 1017]).is_err());
    }

    #[test]
    fn writes_one_report_per_key() {
        let mut deck = deck();
        let colors: Vec<Rgb> = (0..15)
            .map(|key| Rgb::new(key * 16, 255 - key, 7))
            .collect();

        deck.set_colors(&colors).unwrap();

        assert_eq!(deck.io.writes.len(), 15);

        for (key, packet) in deck.io.writes.iter().enumerate() {
            let length = usize::from(packet[4]) | usize::from(packet[5]) << 8;

            assert_eq!(packet.len(), 1024);
            assert_eq!(packet[..4], [0x02, 0x07, key as u8, 0x01]);
            assert_eq!(packet[8..10], [0xFF, 0xD8]);
            assert_eq!(packet[8 + length - 2..8 + length], [0xFF, 0xD9]);
        }

        assert!(deck.set_colors(&colors[..14]).is_err());
    }

    #[test]
    fn imports_with_or_without_the_hid_prefix() {
        let nodes = [node(0)];
        let mut controller = OpenRgbController {
            name: NAME.into(),
            location: "/dev/hidraw8".into(),
            colors: vec![Rgb::new(1, 2, 3); 15],
            ..OpenRgbController::default()
        };

        assert_eq!(
            import_with(&controller, &nodes).unwrap().id,
            "hid:0fd9:0080:A00NA"
        );

        controller.location = "HID: /dev/hidraw8".into();
        assert!(import_with(&controller, &nodes).is_some());
        controller.colors.truncate(3);
        assert!(import_with(&controller, &nodes).is_none());
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
    }

    #[test]
    fn direct_mode_writes_one_report_per_key() {
        let mut deck = deck();
        let modes = deck.modes();
        let colors = vec![Rgb::new(10, 20, 30); 15];

        deck.set_mode(0, &modes[0].defaults, &colors).unwrap();

        assert_eq!(deck.io.writes.len(), 15);
        assert_eq!(deck.io.writes[3][..4], [0x02, 0x07, 3, 0x01]);
        assert!(deck.set_mode(1, &modes[0].defaults, &colors).is_err());
        assert_eq!(deck.io.writes.len(), 15);
    }
}
