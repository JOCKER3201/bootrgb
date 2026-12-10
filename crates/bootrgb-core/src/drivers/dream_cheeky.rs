// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Dream Cheeky Webmail Notifier (USB HID), one RGB LED; port of OpenRGB's
//! `DreamCheekyController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR`): any hidraw node with
//! vendor 0x1D34 and product 0x0004. Detection only reads the sysfs data
//! the core has already collected and claims the node; the device is
//! opened, but nothing is written, until colours are set.
//!
//! Deviation from OpenRGB: OpenRGB sends the four initialisation packets
//! while detecting. They are state-changing writes, so they are sent here
//! just before the first colour packet instead (and so never in a dry
//! run). Several hidraw nodes of one device are reduced to the first one.
//!
//! The device takes 6-bit colour values: each channel is `c >> 2`, plus
//! one for 255 so that the maximum 64 is reachable. There is no save
//! command.
//!
//! Lighting modes: OpenRGB has "Direct" only, which shows the colour as
//! `set_colors` does (so the initialisation packets precede the first
//! colour here too).

use std::collections::HashSet;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x1D34;
const PRODUCT_ID_WEBMAIL_NOTIFIER: u16 = 0x0004;

/// OpenRGB detector and controller name.
const NAME: &str = "Dream Cheeky Webmail Notifier";
const VENDOR: &str = "Dream Cheeky";

const PACKET_LEN: usize = 9;

/// The four packets the device needs before it accepts colours.
const INIT_PACKETS: [[u8; PACKET_LEN]; 4] = [
    [0x00, 0x1F, 0x02, 0x00, 0x5F, 0x00, 0x00, 0x1F, 0x03],
    [0x00, 0x00, 0x02, 0x00, 0x5F, 0x00, 0x00, 0x1F, 0x04],
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0x05],
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01],
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DreamCheeky)]
}

/// OpenRGB's mode list: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID_WEBMAIL_NOTIFIER)
}

/// The device's 6-bit channel value for an 8-bit one.
fn scale(channel: u8) -> u8 {
    (channel >> 2) + u8::from(channel == 255)
}

/// The report (id 0, 8 data bytes) that shows `color`.
fn color_packet(color: Rgb) -> [u8; PACKET_LEN] {
    [
        0x00,
        scale(color.r),
        scale(color.g),
        scale(color.b),
        0x00,
        0x00,
        0x00,
        0x1F,
        0x05,
    ]
}

/// Where the packets go; the hidraw node in production.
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

/// Initialises the device when that has not happened yet, then shows the
/// colour.
fn show(sink: &mut dyn Sink, initialized: &mut bool, color: Rgb) -> io::Result<()> {
    if !*initialized {
        for packet in &INIT_PACKETS {
            sink.send(packet)?;
        }

        *initialized = true;
    }

    sink.send(&color_packet(color))
}

fn device_id(node: &HidDeviceInfo) -> String {
    node.stable_id()
}

struct DreamCheeky;

impl Driver for DreamCheeky {
    fn name(&self) -> &'static str {
        "dream_cheeky"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut seen = HashSet::new();

        for node in nodes {
            let id = device_id(&node);

            if seen.contains(&id) || !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(io) => {
                    seen.insert(id.clone());
                    devices.push(Box::new(DreamCheekyDevice {
                        info: build_info(&node, id),
                        io,
                        initialized: false,
                    }));
                }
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
    if controller.name != NAME || !is_supported(node) {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(device_id(node), NAME, colors))
}

fn build_info(node: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: "dream_cheeky".to_string(),
        zones: vec![ZoneInfo::fixed("LED", 1)],
    }
}

struct DreamCheekyDevice {
    info: DeviceInfo,
    io: HidDevice,
    initialized: bool,
}

impl Device for DreamCheekyDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{NAME} takes 1 colour, got {}",
                colors.len()
            )));
        };

        show(&mut self.io, &mut self.initialized, *color)
            .map_err(|err| Error::io(format!("writing the colour to {NAME}"), err))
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

    fn node(vendor_id: u16, product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn scales_channels_to_six_bits() {
        assert_eq!(scale(0), 0);
        assert_eq!(scale(3), 0);
        assert_eq!(scale(4), 1);
        assert_eq!(scale(128), 32);
        assert_eq!(scale(254), 63);
        assert_eq!(scale(255), 64);
    }

    #[test]
    fn builds_the_colour_packet() {
        assert_eq!(
            color_packet(Rgb::new(255, 128, 4)),
            [0x00, 64, 32, 1, 0, 0, 0, 0x1F, 0x05]
        );
    }

    #[test]
    fn initialises_once_before_the_first_colour() {
        let mut fake = Fake::default();
        let mut initialized = false;

        show(&mut fake, &mut initialized, Rgb::new(4, 8, 12)).unwrap();
        assert!(initialized);
        assert_eq!(fake.sent.len(), 5);
        assert_eq!(fake.sent[0], INIT_PACKETS[0]);
        assert_eq!(fake.sent[3], INIT_PACKETS[3]);
        assert_eq!(fake.sent[4], color_packet(Rgb::new(4, 8, 12)));

        show(&mut fake, &mut initialized, Rgb::WHITE).unwrap();
        assert_eq!(fake.sent.len(), 6);
        assert_eq!(fake.sent[5], color_packet(Rgb::WHITE));
    }

    #[test]
    fn matches_the_webmail_notifier_only() {
        assert!(is_supported(&node(0x1D34, 0x0004)));
        assert!(!is_supported(&node(0x1D34, 0x0005)));
        assert!(!is_supported(&node(0x046D, 0x0004)));
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Dream Cheeky Webmail Notifier", "location": "HID: /dev/hidraw3",
             "active_mode": 0, "modes": [{"name": "Direct"}], "colors": [65280]},
            {"name": "Other", "location": "HID: /dev/hidraw3", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let node = node(0x1D34, 0x0004);

        let config = import_with(&controllers[0], &node).unwrap();
        assert_eq!(config.id, "hid:1d34:0004:usb-0000:0d:00.0-6");
        assert_eq!(config.colors, vec![Rgb::new(0, 255, 0)]);
        assert!(import_with(&controllers[1], &node).is_none());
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
