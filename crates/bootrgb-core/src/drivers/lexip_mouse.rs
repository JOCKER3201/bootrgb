// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lexip Np93 ALPHA gaming mouse.
//!
//! Ported from OpenRGB's `LexipMouseController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector registration
//! and the colour packet.
//!
//! Matching (`REGISTER_HID_DETECTOR_IPU`): vendor 0x04D8, product 0xFD0A,
//! USB interface 0, usage page 0x0001, usage 2.
//!
//! Detection only opens the hidraw node; nothing is written. The mouse has
//! one LED, set with OpenRGB's direct packet: 64 bytes, a leading report id
//! of 0, then `24 01 <r> <g> <b> 00 64 80` and zeros. The protocol has no
//! save command.
//!
//! Modes: OpenRGB offers only "Direct" (value 0, per-LED colours); `DeviceUpdateMode()` sends the colour, so
//! [`Device::set_mode`] does what [`Device::set_colors`] does.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x04D8;
const PRODUCT_ID: u16 = 0xFD0A;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0x0001;
const USAGE: u16 = 2;

const NAME: &str = "Np93 ALPHA - Gaming Mouse";
const PACKET_LENGTH: usize = 64;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LexipMouse)]
}

fn matches(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

/// `SetDirect`: `00 24 01 RR GG BB 00 64 80 00 ... 00`.
fn direct_packet(color: Rgb) -> [u8; PACKET_LENGTH] {
    let mut packet = [0u8; PACKET_LENGTH];
    packet[0x01] = 0x24;
    packet[0x02] = 0x01;
    packet[0x03] = color.r;
    packet[0x04] = color.g;
    packet[0x05] = color.b;
    packet[0x07] = 0x64;
    packet[0x08] = 0x80;
    packet
}

trait Transport: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }
}

struct LexipMouse;

impl Driver for LexipMouse {
    fn name(&self) -> &'static str {
        "lexip_mouse"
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
                vendor: "Lexip".to_string(),
                kind: DeviceKind::Mouse,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Mouse", 1)],
            };

            devices.push(Box::new(Mouse { info, io }));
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

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

/// OpenRGB's only mode for this controller, `Direct` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

struct Mouse<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Mouse<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.io
            .write(&direct_packet(*color))
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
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

    fn node(interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input0".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn packet_layout() {
        let packet = direct_packet(Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(packet.len(), 64);
        assert_eq!(
            packet[..10],
            [0x00, 0x24, 0x01, 0x11, 0x22, 0x33, 0x00, 0x64, 0x80, 0x00]
        );
        assert!(packet[9..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn matching() {
        assert!(matches(&node(0, &[(0x0001, 2)])));
        assert!(!matches(&node(1, &[(0x0001, 2)])));
        assert!(!matches(&node(0, &[(0x0001, 6)])));
        assert!(!matches(&node(0, &[(0xFF00, 2)])));
    }

    #[test]
    fn writes_the_single_colour() {
        let mut mouse = Mouse {
            info: DeviceInfo {
                id: "hid:04d8:fd0a:x".into(),
                name: NAME.into(),
                vendor: "Lexip".into(),
                kind: DeviceKind::Mouse,
                location: String::new(),
                driver: "lexip_mouse".into(),
                zones: vec![ZoneInfo::fixed("Mouse", 1)],
            },
            io: Fake::default(),
        };

        mouse.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(
            mouse.io.writes,
            vec![direct_packet(Rgb::new(1, 2, 3)).to_vec()]
        );
        assert!(mouse.set_colors(&[]).is_err());
        assert!(mouse.set_colors(&[Rgb::BLACK, Rgb::BLACK]).is_err());
        assert_eq!(mouse.io.writes.len(), 1);
    }

    #[test]
    fn imports_by_hidraw_path() {
        let nodes = [node(0, &[(0x0001, 2)])];
        let controller = OpenRgbController {
            name: NAME.into(),
            location: "HID: /dev/hidraw2".into(),
            colors: vec![Rgb::new(5, 6, 7)],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:04d8:fd0a:usb-0000:00:14.0-3");
        assert_eq!(config.colors, vec![Rgb::new(5, 6, 7)]);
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
    fn direct_mode_sends_the_direct_packet() {
        let mut mouse = Mouse {
            info: DeviceInfo {
                id: "hid:04d8:fd0a:x".into(),
                name: NAME.into(),
                vendor: "Lexip".into(),
                kind: DeviceKind::Mouse,
                location: String::new(),
                driver: "lexip_mouse".into(),
                zones: vec![ZoneInfo::fixed("Mouse", 1)],
            },
            io: Fake::default(),
        };
        let modes = mouse.modes();

        mouse
            .set_mode(0, &modes[0].defaults, &[Rgb::new(1, 2, 3)])
            .unwrap();
        assert_eq!(
            mouse.io.writes,
            vec![direct_packet(Rgb::new(1, 2, 3)).to_vec()]
        );
        assert!(mouse
            .set_mode(1, &modes[0].defaults, &[Rgb::BLACK])
            .is_err());
        assert_eq!(mouse.io.writes.len(), 1);
    }
}
