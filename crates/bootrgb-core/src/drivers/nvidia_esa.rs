// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NVIDIA ESA (Enthusiast System Architecture) USB lighting, as built into
//! the Dell XPS 730x case.
//!
//! Ported from OpenRGB's `NvidiaESAController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector registration,
//! the five zones and the colour packet.
//!
//! Matching (`REGISTER_HID_DETECTOR_PU`): vendor 0x0955, product 0x000A,
//! usage page 0xFFDE, usage 0x02, any interface.
//!
//! Detection only opens the hidraw node; nothing is written. The device has
//! no direct mode in OpenRGB either: the "Static" mode simply writes one
//! 4-byte output report per zone (`0x42 + zone`, then the inverted 4-bit
//! red, green and blue levels; 0x0F is off). There is no save command.
//!
//! Modes: OpenRGB offers only "Static" (value 0, per-LED colours, `MODE_FLAG_AUTOMATIC_SAVE`: the
//! firmware keeps the colours itself); `DeviceUpdateMode()` sends the zone colours, so [`Device::set_mode`]
//! does what [`Device::set_colors`] does.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0955;
const PRODUCT_ID: u16 = 0x000A;
const USAGE_PAGE: u16 = 0xFFDE;
const USAGE: u16 = 0x02;

const NAME: &str = "Nvidia ESA - Dell XPS 730x";

/// Zone names; the report id of a zone is `0x42` plus its index.
const ZONES: [&str; 5] = [
    "Front Drive Bays",
    "Front USB",
    "Rear",
    "Internal",
    "Front Audio",
];
const FIRST_REPORT_ID: u8 = 0x42;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NvidiaEsa)]
}

fn matches(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID) && node.has_usage(USAGE_PAGE, USAGE)
}

/// The inverted 4-bit level of one channel: `0x0F - 0x0F * value / 255.0f`,
/// truncated like OpenRGB's cast to `unsigned char`.
fn level(value: u8) -> u8 {
    (15.0f32 - (15 * u32::from(value)) as f32 / 255.0) as u8
}

/// The output report that sets zone `zone` to `color`.
fn zone_report(zone: usize, color: Rgb) -> [u8; 4] {
    [
        FIRST_REPORT_ID + zone as u8,
        level(color.r),
        level(color.g),
        level(color.b),
    ]
}

trait Transport: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }
}

struct NvidiaEsa;

impl Driver for NvidiaEsa {
    fn name(&self) -> &'static str {
        "nvidia_esa"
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
                vendor: "NVIDIA".to_string(),
                kind: DeviceKind::Other,
                location: node.location(),
                driver: self.name().to_string(),
                zones: ZONES.iter().map(|name| ZoneInfo::fixed(*name, 1)).collect(),
            };

            devices.push(Box::new(Esa { info, io }));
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

/// OpenRGB's only mode for this controller, `Static` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Static", 0)
        .with_per_led_colors()
        .with_flags(ModeFlags::AUTOMATIC_SAVE)]
}

struct Esa<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Esa<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != ZONES.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                ZONES.len(),
                colors.len()
            )));
        }

        for (zone, &color) in colors.iter().enumerate() {
            self.io.write(&zone_report(zone, color)).map_err(|err| {
                Error::io(
                    format!("writing zone {} of {}", ZONES[zone], self.info.name),
                    err,
                )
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
    use crate::mode::check_modes;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        writes: Vec<Vec<u8>>,
        fail_at: Option<usize>,
    }

    impl Transport for Fake {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            if self.fail_at == Some(self.writes.len()) {
                return Err(io::Error::other("gone"));
            }

            self.writes.push(data.to_vec());
            Ok(())
        }
    }

    fn node(vendor: u16, product: u16, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: Some(0),
            serial: "ABC".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    fn device(io: Fake) -> Esa<Fake> {
        Esa {
            info: DeviceInfo {
                id: "hid:0955:000a:ABC".into(),
                name: NAME.into(),
                vendor: "NVIDIA".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "nvidia_esa".into(),
                zones: ZONES.iter().map(|name| ZoneInfo::fixed(*name, 1)).collect(),
            },
            io,
        }
    }

    #[test]
    fn levels_are_inverted_four_bit_values() {
        assert_eq!(level(0), 15);
        assert_eq!(level(255), 0);
        assert_eq!(level(17), 14);
        // 15 - 15 * 128 / 255 = 7.47, truncated
        assert_eq!(level(128), 7);
        // never above 15 or below 0 for any input
        assert!((0..=255u8).all(|value| level(value) <= 15));
        assert!((1..=255u8).all(|value| level(value) <= level(value - 1)));
    }

    #[test]
    fn reports_address_the_zone() {
        assert_eq!(zone_report(0, Rgb::BLACK), [0x42, 15, 15, 15]);
        assert_eq!(zone_report(4, Rgb::WHITE), [0x46, 0, 0, 0]);
        assert_eq!(zone_report(2, Rgb::new(255, 0, 255)), [0x44, 0, 15, 0]);
    }

    #[test]
    fn matching_needs_the_usage() {
        assert!(matches(&node(0x0955, 0x000A, &[(0xFFDE, 0x02)])));
        assert!(!matches(&node(0x0955, 0x000A, &[(0xFFDE, 0x01)])));
        assert!(!matches(&node(0x0955, 0x000B, &[(0xFFDE, 0x02)])));
        assert!(!matches(&node(0x0956, 0x000A, &[(0xFFDE, 0x02)])));
    }

    #[test]
    fn writes_one_report_per_zone() {
        let mut esa = device(Fake::default());
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
            Rgb::WHITE,
            Rgb::BLACK,
        ];

        esa.set_colors(&colors).unwrap();

        assert_eq!(
            esa.io.writes,
            vec![
                vec![0x42, 0, 15, 15],
                vec![0x43, 15, 0, 15],
                vec![0x44, 15, 15, 0],
                vec![0x45, 0, 0, 0],
                vec![0x46, 15, 15, 15],
            ]
        );
        assert!(device(Fake::default()).set_colors(&colors[..2]).is_err());
    }

    #[test]
    fn a_failing_write_is_reported() {
        let mut esa = device(Fake {
            fail_at: Some(1),
            ..Fake::default()
        });
        assert!(esa.set_colors(&[Rgb::BLACK; 5]).is_err());
        assert_eq!(esa.io.writes.len(), 1);
    }

    #[test]
    fn imports_by_hidraw_path() {
        let nodes = [node(0x0955, 0x000A, &[(0xFFDE, 0x02)])];
        let controller = OpenRgbController {
            name: NAME.into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::WHITE; 5],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:0955:000a:ABC");
        assert_eq!(config.colors.len(), 5);
    }

    #[test]
    fn the_only_mode_is_static_and_saves_automatically() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Static");
        assert_eq!(modes[0].value, 0);
        assert_eq!(
            modes[0].flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::AUTOMATIC_SAVE
        );
        assert!(modes[0].saves_automatically());
    }

    #[test]
    fn static_mode_writes_one_report_per_zone() {
        let mut esa = device(Fake::default());
        let modes = esa.modes();
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
            Rgb::WHITE,
            Rgb::BLACK,
        ];

        esa.set_mode(0, &modes[0].defaults, &colors).unwrap();

        assert_eq!(
            esa.io.writes,
            vec![
                vec![0x42, 0, 15, 15],
                vec![0x43, 15, 0, 15],
                vec![0x44, 15, 15, 0],
                vec![0x45, 0, 0, 0],
                vec![0x46, 15, 15, 15],
            ]
        );
        assert!(esa.set_mode(1, &modes[0].defaults, &colors).is_err());
        assert_eq!(esa.io.writes.len(), 5);
    }
}
