// SPDX-License-Identifier: GPL-2.0-or-later
//
//! SayoDevice E1 knob (underglow LED).
//!
//! Ported from OpenRGB release 1.1 `Controllers/SayoDeviceController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectSayoDeviceController`, `SayoDeviceController::SetMode` and
//! `SendPacket`, and the single "Underglow" LED of `RGBController_SayoDevice`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_PU`: vendor 0x8089,
//! product 0x0007, usage page 0xFF11, usage 2 (any interface). Detection
//! only opens the node; it writes nothing.
//!
//! `set_colors` sends OpenRGB's "Direct" mode: a lighting command (0x11) with
//! the static effect, speed field 3 and a fixed colour, framed as
//! `[0x21, 0x12, checksum lo, checksum hi, 0x1C 0x00 0x11 ...]` in a 64 byte
//! output report, followed by OpenRGB's flush of waiting input reports. The
//! checksum is the 16-bit sum of the header and the command taken as
//! little-endian words. The effect modes (breathing, wave, switch, blink)
//! are not ported.
//!
//! The "Save" command (0x0D) that OpenRGB sends for "Save to device" is
//! deliberately not implemented: bootrgb never writes to the device's flash.
//!
//! Device id: `hid:8089:0007:<serial or port path>`.

use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "sayo_device";
const DEVICE_NAME: &str = "SayoDevice E1";
const VENDOR: &str = "SayoDevice";
const ZONE_NAME: &str = "Underglow";

const VENDOR_ID: u16 = 0x8089;
const PRODUCT_ID: u16 = 0x0007;
const USAGE_PAGE: u16 = 0xFF11;
const USAGE: u16 = 0x0002;

const PACKET_LEN: usize = 64;
const HEADER: [u8; 2] = [0x21, 0x12];
const CMD_LIGHTING_SET: u8 = 0x11;

const MODE_STATIC: u8 = 0x00;
const COLOR_STATIC: u8 = 0;
/// OpenRGB's "Direct" mode has speed 0 and sends `3 - speed`.
const SPEED_FIELD: u8 = 3;

/// Reports read and dropped after a write, at most.
const FLUSH_LIMIT: usize = 64;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SayoDeviceDriver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID) && info.has_usage(USAGE_PAGE, USAGE)
}

/// `SAYO_MODE_PACK`.
fn pack_mode(speed: u8, color_mode: u8, mode: u8) -> u8 {
    ((speed & 0x3) << 6) | ((color_mode & 0x3) << 4) | (mode & 0xF)
}

/// The 27 byte lighting command of `SayoDeviceController::SetMode`.
fn lighting_command(mode_byte: u8, color: Rgb) -> Vec<u8> {
    vec![
        0x1C,
        0x00,
        CMD_LIGHTING_SET,
        0x00,
        0x01,
        0x00,
        0x00,
        0x00,
        0x15,
        0x00,
        0x28,
        0x00,
        0x26,
        0x00,
        0x4C,
        0x00,
        0x26,
        0x00,
        0x00,
        0x00,
        mode_byte,
        0x00,
        0x80,
        0x80,
        color.r,
        color.g,
        color.b,
    ]
}

/// `SayoDeviceController::SendPacket`: header, checksum, command, zero
/// padding to 64 bytes. `None` when the command does not fit.
fn frame(command: &[u8]) -> Option<[u8; PACKET_LEN]> {
    if command.len() + 4 > PACKET_LEN {
        return None;
    }

    let mut checksum = u16::from_le_bytes(HEADER);

    for pair in command.chunks(2) {
        let word = u16::from_le_bytes([pair[0], pair.get(1).copied().unwrap_or(0)]);
        checksum = checksum.wrapping_add(word);
    }

    let mut packet = [0u8; PACKET_LEN];
    packet[..2].copy_from_slice(&HEADER);
    packet[2..4].copy_from_slice(&checksum.to_le_bytes());
    packet[4..4 + command.len()].copy_from_slice(command);
    Some(packet)
}

/// The packet "Direct" mode sends for `color`.
fn direct_packet(color: Rgb) -> [u8; PACKET_LEN] {
    let mode_byte = pack_mode(SPEED_FIELD, COLOR_STATIC, MODE_STATIC);

    // The command is 27 bytes, which always fits
    frame(&lighting_command(mode_byte, color)).unwrap_or([0; PACKET_LEN])
}

struct SayoDevice {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for SayoDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{}: expected 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.device
            .write(&direct_packet(*color))
            .map_err(|err| Error::io(format!("{}: sending the colour", self.info.name), err))?;

        // Drop waiting input reports like OpenRGB does; a failing read is
        // not a failed colour change
        let mut buffer = [0u8; PACKET_LEN];

        for _ in 0..FLUSH_LIMIT {
            match self.device.read_timeout(&mut buffer, Duration::ZERO) {
                Ok(count) if count > 0 => {}
                _ => break,
            }
        }

        Ok(())
    }
}

/// `base` for the first device with that id, then `base#2`, `base#3`, ...
fn unique_id(base: String, used: &mut Vec<String>) -> String {
    let count = used.iter().filter(|id| **id == base).count();
    used.push(base.clone());

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

fn device_info(info: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, 1)],
    }
}

/// The hidraw node a profile's `HID: /dev/hidrawN` location names, as it is
/// now.
fn resolve_node(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

struct SayoDeviceDriver;

impl Driver for SayoDeviceDriver {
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
        let mut used = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            match info.open() {
                Ok(device) => {
                    let id = unique_id(info.stable_id(), &mut used);

                    devices.push(Box::new(SayoDevice {
                        info: device_info(info, id),
                        device,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {}: {err}", info.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let info = resolve_node(controller).filter(is_supported)?;
        let colors = controller.effective_colors();

        (colors.len() == 1)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    fn node(page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(2),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-2/input2".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_the_configuration_collection() {
        assert!(is_supported(&node(0xFF11, 0x0002)));
        assert!(!is_supported(&node(0xFF11, 0x0001)));
        assert!(!is_supported(&node(0xFF12, 0x0002)));
    }

    #[test]
    fn mode_byte_packing() {
        // Static, static colour, speed field 3
        assert_eq!(pack_mode(3, COLOR_STATIC, MODE_STATIC), 0xC0);
        // Breathing, colour loop table, speed field 1
        assert_eq!(pack_mode(1, 1, 0x02), 0x52);
        assert_eq!(pack_mode(0xFF, 0xFF, 0xFF), 0xFF);
    }

    #[test]
    fn frames_carry_a_checksum() {
        let command = [0x06, 0x00, 0x0D, 0x00, 0x96];
        let packet = frame(&command).unwrap();

        // 0x1221 + 0x0006 + 0x000D + 0x0096 (odd length: zero padded)
        assert_eq!(u16::from_le_bytes([packet[2], packet[3]]), 0x12CA);
        assert_eq!(&packet[..2], &[0x21, 0x12]);
        assert_eq!(&packet[4..9], &command);
        assert!(packet[9..].iter().all(|byte| *byte == 0));
        assert_eq!(packet.len(), 64);
        assert!(frame(&[0u8; 61]).is_none());
        assert!(frame(&[0u8; 60]).is_some());
    }

    #[test]
    fn direct_packet_layout() {
        let packet = direct_packet(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(&packet[..2], &[0x21, 0x12]);
        // Payload: length 0x1C, lighting command, mode byte at offset 20
        assert_eq!(&packet[4..7], &[0x1C, 0x00, 0x11]);
        assert_eq!(packet[4 + 20], 0xC0);
        assert_eq!(&packet[4 + 22..4 + 27], &[0x80, 0x80, 0x11, 0x22, 0x33]);
        assert!(packet[4 + 27..].iter().all(|byte| *byte == 0));

        let sum = packet[4..4 + 28].chunks(2).fold(0x1221u16, |sum, pair| {
            sum.wrapping_add(u16::from_le_bytes([pair[0], pair[1]]))
        });
        assert_eq!(u16::from_le_bytes([packet[2], packet[3]]), sum);
    }

    #[test]
    fn describes_the_device() {
        let info = node(0xFF11, 2);
        let described = device_info(&info, info.stable_id());

        assert_eq!(described.id, "hid:8089:0007:usb-0000:0d:00.0-2");
        assert_eq!(described.name, "SayoDevice E1");
        assert_eq!(described.kind, DeviceKind::Keyboard);
        assert_eq!(described.zones, vec![ZoneInfo::fixed("Underglow", 1)]);
    }

    #[test]
    fn numbers_duplicate_ids() {
        let mut used = Vec::new();

        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#2");
    }

    #[test]
    fn ignores_foreign_profiles() {
        let controller = OpenRgbController {
            vendor: "Other".into(),
            location: "HID: /dev/hidraw2".into(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };

        assert!(SayoDeviceDriver.import_openrgb(&controller).is_none());
    }
}
