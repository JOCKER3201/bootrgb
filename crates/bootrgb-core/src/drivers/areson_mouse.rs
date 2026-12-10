// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Areson-chip mice (USB 25A7:xxxx): ZET GAMING Edge Air Pro and Edge Air
//! Elit, each wired and wireless, and the Redragon M914 NIX, wired and
//! wireless.
//!
//! Ported from OpenRGB's `AresonController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; original
//! driver by Morgan Guimard): the six detector registrations, the 17-byte
//! feature report with its checksum and the brightness table.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x25A7, one of the
//! product ids below, interface 1, usage page 0xFF02, usage 0x02.
//! Detection only opens the node.
//!
//! The mouse has no direct mode, so `set_colors` shows OpenRGB's "Static"
//! mode at the highest brightness with one feature report (report id 0x08,
//! 17 bytes):
//!
//! `08 07 00 00 A0 07 <mode 02> R G B <speed 00> <brightness FF> <crc> 00 00 00 4A`
//!
//! with `crc = 0x55 - mode - R - G - B - speed - brightness` (wrapping,
//! 8 bit). Static has no speed, so that byte is 0; brightness 10 of 10 maps
//! to 0xFF in OpenRGB's table. OpenRGB marks all modes "automatic save",
//! i.e. the mouse may keep the setting itself; no separate save command
//! exists and none is sent.
//!
//! Not ported: the effect modes (Rainbow Wave, Breathing, Spectrum Cycle,
//! Single Color Wave, Colorful Breathing) and "Off", including the speed
//! tables, because bootrgb only sets static colours (black is sent as a
//! black Static colour).

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "areson_mouse";

const ARESON_VID: u16 = 0x25A7;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF02;
const USAGE: u16 = 0x02;

const PACKET_SIZE: usize = 17;
const REPORT_ID: u8 = 0x08;
const PACKET_END: u8 = 0x4A;

const MODE_STATIC: u8 = 0x02;
/// OpenRGB's brightness range is 1 to 10.
const BRIGHTNESS_MAX: u8 = 10;
/// OpenRGB `brightness_values`.
const BRIGHTNESS_VALUES: [u8; 10] = [0x19, 0x32, 0x4B, 0x64, 0x7D, 0x96, 0xAF, 0xC8, 0xE1, 0xFF];
/// `GetSpeedValue` answers 0 for modes that have no speed (Static).
const SPEED_NONE: u8 = 0;

/// One mouse the OpenRGB detector registers.
struct Model {
    name: &'static str,
    product_id: u16,
}

const MODELS: [Model; 6] = [
    Model {
        name: "ZET GAMING Edge Air Pro (Wireless)",
        product_id: 0xFA3F,
    },
    Model {
        name: "ZET GAMING Edge Air Pro",
        product_id: 0xFA40,
    },
    Model {
        name: "ZET GAMING Edge Air Elit (Wireless)",
        product_id: 0xFA48,
    },
    Model {
        name: "ZET GAMING Edge Air Elit",
        product_id: 0xFA49,
    },
    Model {
        name: "Redragon M914 NIX (Wireless)",
        product_id: 0xFA7C,
    },
    Model {
        name: "Redragon M914 NIX",
        product_id: 0xFA7B,
    },
];

impl Model {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(ARESON_VID, self.product_id)
            && info.interface_number == Some(INTERFACE)
            && info.has_usage(USAGE_PAGE, USAGE)
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AresonMouse)]
}

/// Where feature reports go; the hidraw node, or a recorder in tests.
trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

/// OpenRGB `SetMode` for a mode with a given brightness step (1 to 10).
fn mode_report(color: Rgb, brightness_step: u8, speed: u8, mode: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    let brightness = BRIGHTNESS_VALUES[usize::from(brightness_step.clamp(1, BRIGHTNESS_MAX)) - 1];

    packet[0x00] = REPORT_ID;
    packet[0x01] = 0x07;
    packet[0x04] = 0xA0;
    packet[0x05] = 0x07;
    packet[0x06] = mode;
    packet[0x07] = color.r;
    packet[0x08] = color.g;
    packet[0x09] = color.b;
    packet[0x0A] = speed;
    packet[0x0B] = brightness;
    packet[0x0C] = checksum(&packet);
    packet[0x10] = PACKET_END;
    packet
}

/// OpenRGB's "custom CRC": `0x55` minus bytes 6 to 11.
fn checksum(packet: &[u8; PACKET_SIZE]) -> u8 {
    packet[0x06..=0x0B]
        .iter()
        .fold(0x55u8, |crc, &byte| crc.wrapping_sub(byte))
}

fn show(sink: &mut dyn Sink, color: Rgb) -> io::Result<()> {
    sink.send_feature(&mode_report(color, BRIGHTNESS_MAX, SPEED_NONE, MODE_STATIC))
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: "Areson".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
    }
}

struct AresonMouse;

impl Driver for AresonMouse {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let Some(model) = MODELS.iter().find(|model| model.matches(&node)) else {
                continue;
            };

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

            devices.push(Box::new(Mouse {
                info: build_info(&node, model),
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        import_with(controller, &info)
    }
}

fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.matches(node))?;

    if controller.name != model.name {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

struct Mouse {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for Mouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Some(&color) = colors.first() else {
            return Err(Error::protocol(format!(
                "{} takes one colour",
                self.info.name
            )));
        };

        show(&mut self.io, color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::openrgb;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(product_id: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw6".into(),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x25A7,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-5/input1".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let pids: Vec<u16> = MODELS.iter().map(|model| model.product_id).collect();
        assert_eq!(pids, [0xFA3F, 0xFA40, 0xFA48, 0xFA49, 0xFA7C, 0xFA7B]);
        assert_eq!(MODELS[4].name, "Redragon M914 NIX (Wireless)");
        assert_eq!(MODELS[5].name, "Redragon M914 NIX");

        for model in &MODELS {
            assert!(model.matches(&node(model.product_id, Some(1), &[(0xFF02, 0x02)])));
            assert!(!model.matches(&node(model.product_id, Some(0), &[(0xFF02, 0x02)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFF02, 0x01)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFF01, 0x02)])));
        }
    }

    #[test]
    fn brightness_table_ends_at_full() {
        assert_eq!(BRIGHTNESS_VALUES.len(), usize::from(BRIGHTNESS_MAX));
        assert_eq!(BRIGHTNESS_VALUES[0], 0x19);
        assert_eq!(BRIGHTNESS_VALUES[9], 0xFF);
    }

    #[test]
    fn static_packet_layout_and_checksum() {
        let packet = mode_report(Rgb::new(0x10, 0x20, 0x30), 10, 0, MODE_STATIC);

        // crc = 0x55 - 2 - 0x10 - 0x20 - 0x30 - 0 - 0xFF (mod 256)
        let crc = 0x55u8
            .wrapping_sub(2)
            .wrapping_sub(0x10)
            .wrapping_sub(0x20)
            .wrapping_sub(0x30)
            .wrapping_sub(0xFF);

        assert_eq!(packet.len(), 17);
        assert_eq!(
            packet,
            [
                0x08, 0x07, 0x00, 0x00, 0xA0, 0x07, 0x02, 0x10, 0x20, 0x30, 0x00, 0xFF, crc, 0x00,
                0x00, 0x00, 0x4A
            ]
        );
        assert_eq!(crc, 0x55u8.wrapping_sub(0x161u16 as u8));
    }

    #[test]
    fn black_and_brightness_steps() {
        let packet = mode_report(Rgb::BLACK, 1, 0, MODE_STATIC);
        assert_eq!(packet[0x0B], 0x19);
        assert_eq!(packet[0x0C], 0x55 - 2 - 0x19);

        // Steps outside 1..=10 are clamped instead of indexing out of range
        assert_eq!(mode_report(Rgb::BLACK, 0, 0, MODE_STATIC)[0x0B], 0x19);
        assert_eq!(mode_report(Rgb::BLACK, 99, 0, MODE_STATIC)[0x0B], 0xFF);
    }

    #[test]
    fn show_sends_one_static_report() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(recorder.reports.len(), 1);
        assert_eq!(recorder.reports[0][0], 0x08);
        assert_eq!(recorder.reports[0][6], 0x02);
        assert_eq!(&recorder.reports[0][7..10], [1, 2, 3]);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let mouse = node(0xFA7B, Some(1), &[(0xFF02, 0x02)]);
        let profile = r#"{"controllers": [
            {"name": "Redragon M914 NIX", "active_mode": 1,
             "modes": [{"name": "Static"}, {"name": "Off"}],
             "location": "HID: /dev/hidraw6", "colors": [255]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &mouse).unwrap();
        assert_eq!(config.id, "hid:25a7:fa7b:usb-0000:00:14.0-5");
        // The Off mode is imported as black
        assert_eq!(config.colors, vec![Rgb::BLACK]);

        // The wireless variant has another product id
        assert!(import_with(&controllers[0], &node(0xFA7C, Some(1), &[(0xFF02, 0x02)])).is_none());
    }
}
