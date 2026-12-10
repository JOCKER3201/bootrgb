// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Obins Lab Anne Pro 2 keyboard over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/AnnePro2Controller`
//! (Sergey Gavrilov, GPL-2.0-or-later; protocol reverse engineered by
//! Annemone, https://github.com/manualmanul/Annemone).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_I("Anne Pro 2", ..., vid, pid, 1)` for
//! 04D9:8008, 04D9:8009, 04D9:A292, 04D9:A293 and 3311:A297, on USB
//! interface 1. The node is opened and nothing is written. Detection is
//! identical in a dry run.
//!
//! # Writes
//!
//! `set_colors` sends the whole frame of 5 x 14 positions (210 bytes, `R G B`
//! per position, holes in the matrix stay black) as 64-byte output reports
//! (report id 0), 51 colour bytes each:
//!
//! ```text
//! 00 7B 10 41 <n<<4 | i> <len> 00 00 7D 20 03 FF 02 <51 colour bytes>
//! ```
//!
//! where `n` is the number of packets, `i` the packet index and `len` the
//! command length (55, or the remainder plus 4 in the last packet). The keyboard ignores
//! commands closer than 50 ms apart, so the driver waits 50 ms after every
//! packet, like OpenRGB. The last packet is padded with zeros where OpenRGB
//! reads past its buffer. There is no save command in OpenRGB and none is
//! sent.
//!
//! # Modes
//!
//! One mode, "Direct" (value 0, per-LED colours), as in OpenRGB's
//! `RGBController_AnnePro2`, whose `DeviceUpdateMode()` does nothing; the
//! colours go out as in `set_colors`. No zone modes, no effects.

use std::path::Path;
use std::thread::sleep;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "obins_annepro2";
const VENDOR: &str = "Obinslab";
const MODEL_NAME: &str = "Anne Pro 2";

const ANNE_PRO_2_VID_1: u16 = 0x04D9;
const ANNE_PRO_2_VID_2: u16 = 0x3311;
const INTERFACE: u8 = 1;

/// `(vendor id, product id)` of OpenRGB's five registrations.
const SUPPORTED_IDS: [(u16, u16); 5] = [
    (ANNE_PRO_2_VID_1, 0x8008),
    (ANNE_PRO_2_VID_1, 0x8009),
    (ANNE_PRO_2_VID_1, 0xA292),
    (ANNE_PRO_2_VID_1, 0xA293),
    (ANNE_PRO_2_VID_2, 0xA297),
];

/// The key matrix is 5 rows by 14 columns; 9 positions have no LED.
const LED_REAL_COUNT: usize = 5 * 14;
pub const LED_COUNT: usize = LED_REAL_COUNT - 9;

const HID_LENGTH: usize = 64;
const SERVICE_DATA: [u8; 4] = [0, 123, 16, 65];
const STATIC_MESSAGE: [u8; 3] = [0, 0, 125];
const COMMAND_INFO: [u8; 3] = [32, 3, 255];
const REAL_COMMAND_INFO_LEN: usize = COMMAND_INFO.len() + 1;
const MAX_COMMAND_LEN: usize = HID_LENGTH - SERVICE_DATA.len() - 2 - STATIC_MESSAGE.len();
/// Colour bytes per packet.
const MAX_MESSAGE_LEN: usize = MAX_COMMAND_LEN - REAL_COMMAND_INFO_LEN;
const PACKET_DELAY: Duration = Duration::from_millis(50);

/// LED names in LED order; the index is also the key's position in the
/// OpenRGB matrix numbering (`matrix_map`).
pub const LED_NAMES: [&str; LED_COUNT] = [
    "Key: Escape",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: 7",
    "Key: 8",
    "Key: 9",
    "Key: 0",
    "Key: -",
    "Key: =",
    "Key: Backspace",
    "Key: Tab",
    "Key: Q",
    "Key: W",
    "Key: E",
    "Key: R",
    "Key: T",
    "Key: Y",
    "Key: U",
    "Key: I",
    "Key: O",
    "Key: P",
    "Key: [",
    "Key: ]",
    "Key: \\ (ANSI)",
    "Key: Caps Lock",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: ;",
    "Key: '",
    "Key: Enter",
    "Key: Left Shift",
    "Key: Z",
    "Key: X",
    "Key: C",
    "Key: V",
    "Key: B",
    "Key: N",
    "Key: M",
    "Key: ,",
    "Key: .",
    "Key: /",
    "Key: Right Shift",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AnnePro2)]
}

/// Position of LED `led` in the 5 x 14 frame (the matrix holes shift the
/// following LEDs, as in OpenRGB `DeviceUpdateLEDs`).
fn frame_position(led: usize) -> usize {
    let holes_before = (0..led)
        .map(|previous| match previous {
            40 | 41 | 52 | 53 | 60 => 1,
            55 | 56 => 2,
            _ => 0,
        })
        .sum::<usize>();

    led + holes_before
}

/// The 210-byte colour frame for the LEDs in `colors`.
fn build_frame(colors: &[Rgb]) -> [u8; LED_REAL_COUNT * 3] {
    let mut frame = [0u8; LED_REAL_COUNT * 3];

    for (led, color) in colors.iter().enumerate().take(LED_COUNT) {
        let offset = frame_position(led) * 3;
        frame[offset..offset + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    frame
}

/// The output reports of OpenRGB `AnnePro2Controller::SendDirect` for a
/// frame of up to 255 bytes. The last packet is zero-padded.
fn build_packets(frame: &[u8]) -> Vec<[u8; HID_LENGTH]> {
    let frame_count = frame.len().min(255);
    let packets = frame_count / MAX_MESSAGE_LEN + 1;
    let remainder = frame_count % MAX_MESSAGE_LEN;
    let last_len = if remainder == 0 {
        MAX_MESSAGE_LEN
    } else {
        remainder
    };

    (0..packets)
        .map(|index| {
            let mut report = [0u8; HID_LENGTH];
            let command_len = if index == packets - 1 {
                last_len + REAL_COMMAND_INFO_LEN
            } else {
                MAX_MESSAGE_LEN + REAL_COMMAND_INFO_LEN
            };

            report[..4].copy_from_slice(&SERVICE_DATA);
            report[4] = ((packets << 4) + index) as u8;
            report[5] = command_len as u8;
            report[6..9].copy_from_slice(&STATIC_MESSAGE);
            report[9..12].copy_from_slice(&COMMAND_INFO);
            report[12] = 2;

            let start = index * MAX_MESSAGE_LEN;

            for (slot, byte) in report[13..13 + MAX_MESSAGE_LEN].iter_mut().enumerate() {
                *byte = frame.get(start + slot).copied().unwrap_or(0);
            }

            report
        })
        .collect()
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.interface_number == Some(INTERFACE)
        && SUPPORTED_IDS
            .iter()
            .any(|(vendor, product)| info.matches(*vendor, *product))
}

struct AnnePro2;

impl Driver for AnnePro2 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let handle = match info.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let id = unique_id(&mut ids, info.stable_id());
            devices.push(Box::new(AnnePro2Device::new(handle, info, id)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when the id is already taken.
fn unique_id(taken: &mut Vec<String>, base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();
    let id = if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    };

    taken.push(id.clone());
    id
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != MODEL_NAME || controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_supported(node))?;
    let colors = controller.effective_colors();

    (colors.len() == LED_COUNT).then(|| DeviceConfig::new(node.stable_id(), MODEL_NAME, colors))
}

struct AnnePro2Device {
    info: DeviceInfo,
    handle: HidDevice,
}

impl AnnePro2Device {
    fn new(handle: HidDevice, node: &HidDeviceInfo, id: String) -> AnnePro2Device {
        AnnePro2Device {
            info: DeviceInfo {
                id,
                name: MODEL_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
            },
            handle,
        }
    }
}

impl Device for AnnePro2Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{MODEL_NAME} takes {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        let frame = build_frame(colors);

        for packet in build_packets(&frame) {
            self.handle
                .write(&packet)
                .map_err(|err| Error::io("Anne Pro 2: sending a colour packet", err))?;
            sleep(PACKET_DELAY);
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
            // Direct: the per-LED colours, as set_colors sends them
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported("Anne Pro 2: no such mode")),
        }
    }
}

/// OpenRGB's mode list: "Direct" only (value 0, per-LED colours).
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use std::path::PathBuf;

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw6"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-1/input1".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn mode_list_is_direct_only() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn matches_registrations() {
        for (vendor, product) in SUPPORTED_IDS {
            assert!(is_supported(&node(vendor, product, Some(1))));
            assert!(!is_supported(&node(vendor, product, Some(0))));
        }

        // The product ids belong to their own vendor id
        assert!(!is_supported(&node(0x3311, 0x8008, Some(1))));
        assert!(!is_supported(&node(0x04D9, 0xA297, Some(1))));
    }

    /// OpenRGB's `matrix_map`; `NA` marks positions without a LED.
    #[test]
    fn frame_positions_follow_the_matrix() {
        const NA: usize = usize::MAX;
        let matrix: [[usize; 14]; 5] = [
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
            [14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27],
            [28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, NA],
            [41, NA, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, NA],
            [53, NA, 54, 55, NA, NA, 56, NA, NA, 57, 58, 59, 60, NA],
        ];
        let mut seen = 0;

        for (row, columns) in matrix.iter().enumerate() {
            for (column, led) in columns.iter().enumerate() {
                if *led != NA {
                    assert_eq!(frame_position(*led), row * 14 + column, "LED {led}");
                    seen += 1;
                }
            }
        }

        assert_eq!(seen, LED_COUNT);
        assert_eq!(LED_NAMES.len(), LED_COUNT);
    }

    #[test]
    fn frame_has_black_holes() {
        let frame = build_frame(&[Rgb::WHITE; LED_COUNT]);
        // Row 2, column 13 has no LED
        assert_eq!(&frame[41 * 3..42 * 3], &[0, 0, 0]);
        assert_eq!(&frame[40 * 3..41 * 3], &[255, 255, 255]);
        assert_eq!(frame.iter().filter(|byte| **byte == 255).count(), 61 * 3);
    }

    #[test]
    fn packetises_like_openrgb() {
        let frame: Vec<u8> = (0..210u32).map(|i| (i % 251) as u8 + 1).collect();
        let packets = build_packets(&frame);

        // 210 / 51 + 1 packets of 51 colour bytes; the last carries 6
        assert_eq!(packets.len(), 5);

        for (index, packet) in packets.iter().enumerate() {
            assert_eq!(&packet[..4], &[0, 123, 16, 65]);
            assert_eq!(packet[4], 0x50 + index as u8);
            assert_eq!(&packet[6..13], &[0, 0, 125, 32, 3, 255, 2]);
        }

        assert_eq!(packets[0][5], 55);
        assert_eq!(packets[3][5], 55);
        assert_eq!(packets[4][5], 10);
        assert_eq!(&packets[0][13..], &frame[..51]);
        assert_eq!(&packets[4][13..19], &frame[204..210]);
        assert!(packets[4][19..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn exact_multiple_keeps_openrgb_packet_count() {
        // 102 bytes = 2 x 51: OpenRGB sends a third, full-length packet
        let packets = build_packets(&[7u8; 102]);
        assert_eq!(packets.len(), 3);
        assert_eq!(packets[2][5], 55);
        assert!(packets[2][13..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn imports_by_location() {
        let controller = OpenRgbController {
            name: "Anne Pro 2".into(),
            vendor: "Obinslab".into(),
            location: "HID: /dev/hidraw6".into(),
            colors: vec![Rgb::new(5, 6, 7); 61],
            ..Default::default()
        };
        let nodes = [node(0x04D9, 0x8008, Some(1))];
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:04d9:8008:usb-0000:00:14.0-1");
        assert_eq!(config.colors.len(), 61);
        assert!(import_with(&controller, &[node(0x04D9, 0x8008, Some(0))]).is_none());
    }

    #[test]
    fn ids_are_made_unique() {
        let mut taken = Vec::new();
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#2");
    }
}
