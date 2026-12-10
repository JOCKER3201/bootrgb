// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Luxafor Flag USB notification light over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/LuxaforController` (Adam
//! Honse, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR` (vendor and product id only, any
//! interface) for 04d8:f372, named "Luxafor Flag". OpenRGB creates one
//! controller per matching hidraw node; so does this driver (the first node
//! gets the plain id, further ones `#2`, `#3`, ...). Detection only opens
//! the node and writes nothing.
//!
//! # Zones and protocol
//!
//! Two single-colour-per-LED zones, `Flag` (LEDs 1-3) and `Rear` (LEDs 4-6).
//! `set_colors` uses OpenRGB's Direct mode: one 9 byte output report
//! (report id 0) per LED, `00 01 <led> <r> <g> <b> 64 00 00`. The Flag
//! cannot store colours, so nothing is saved.
//!
//! # Modes
//!
//! The nine modes of OpenRGB's `RGBController_Luxafor`: Direct and the
//! eight built-in patterns ("Traffic Lights", "Pattern 2" to "Pattern 8",
//! "Police"). A pattern is one report, `00 06 <pattern> ff 00 00 00 00 00`;
//! OpenRGB's value is `6 + (pattern << 8)`. OpenRGB's Fade, Strobe and Wave
//! modes are commented out in the controller and are not offered. The Flag
//! does not support saving, and no mode is saved.

use std::collections::HashMap;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "luxafor";
const NAME: &str = "Luxafor Flag";
const VENDOR: &str = "Luxafor";
const DESCRIPTION: &str = "Luxafor Device";
const LUXAFOR_VID: u16 = 0x04D8;
const FLAG_PID: u16 = 0xF372;

const MODE_DIRECT: u8 = 1;
const MODE_PATTERN: u8 = 6;
/// OpenRGB's mode values of the patterns: `MODE_PATTERN + (pattern << 8)`.
const PATTERN_MODES: [(&str, u32); 8] = [
    ("Traffic Lights", MODE_PATTERN as u32 + (1 << 8)),
    ("Pattern 2", MODE_PATTERN as u32 + (2 << 8)),
    ("Pattern 3", MODE_PATTERN as u32 + (3 << 8)),
    ("Pattern 4", MODE_PATTERN as u32 + (4 << 8)),
    ("Police", MODE_PATTERN as u32 + (5 << 8)),
    ("Pattern 6", MODE_PATTERN as u32 + (6 << 8)),
    ("Pattern 7", MODE_PATTERN as u32 + (7 << 8)),
    ("Pattern 8", MODE_PATTERN as u32 + (8 << 8)),
];
/// The first LED index; the Flag counts from 1.
const LED_FIRST: u8 = 1;
const ZONES: [(&str, usize); 2] = [("Flag", 3), ("Rear", 3)];
const LED_COUNT: usize = 6;
const CHANGING_TIME: u8 = 100;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Luxafor)]
}

/// The Direct mode report for one LED (index 1 to 6, or 255 for all).
fn direct_report(led: u8, color: Rgb) -> [u8; 9] {
    [
        0x00,
        MODE_DIRECT,
        led,
        color.r,
        color.g,
        color.b,
        CHANGING_TIME,
        0,
        0,
    ]
}

/// The report that starts built-in pattern `pattern` (1 to 8).
fn pattern_report(pattern: u8) -> [u8; 9] {
    [0x00, MODE_PATTERN, pattern, 255, 0, 0, 0, 0, 0]
}

fn mode_list() -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Direct", MODE_DIRECT as u32).with_per_led_colors()];
    modes.extend(
        PATTERN_MODES
            .iter()
            .map(|(name, value)| ModeInfo::new(*name, *value)),
    );
    modes
}

trait Port: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }
}

struct LuxaforDevice<P: Port> {
    info: DeviceInfo,
    port: P,
}

impl<P: Port> Device for LuxaforDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for (index, color) in colors.iter().enumerate() {
            let report = direct_report(LED_FIRST + index as u8, *color);
            self.port
                .write(&report)
                .map_err(|err| Error::io("luxafor: write failed", err))?;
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
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;

        if mode.value == MODE_DIRECT as u32 {
            return self.set_colors(colors);
        }

        let report = pattern_report((mode.value >> 8) as u8);
        self.port
            .write(&report)
            .map_err(|err| Error::io("luxafor: write failed", err))
    }
}

/// The ids of the nodes: the plain stable id for the first node of a device,
/// `#2`, `#3`, ... for the others.
fn candidates(nodes: &[HidDeviceInfo]) -> Vec<(&HidDeviceInfo, String)> {
    let mut seen: HashMap<String, usize> = HashMap::new();

    nodes
        .iter()
        .filter(|node| node.matches(LUXAFOR_VID, FLAG_PID))
        .map(|node| {
            let base = node.stable_id();
            let count = seen.entry(base.clone()).or_insert(0);
            *count += 1;
            let id = if *count == 1 {
                base
            } else {
                format!("{base}#{count}")
            };
            (node, id)
        })
        .collect()
}

fn device_info(node: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: ZONES
            .iter()
            .map(|(name, leds)| ZoneInfo::fixed(*name, *leds))
            .collect(),
    }
}

struct Luxafor;

impl Driver for Luxafor {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in candidates(&nodes) {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => devices.push(Box::new(LuxaforDevice {
                    info: device_info(node, id),
                    port,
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
    if controller.vendor != VENDOR || controller.description != DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let (_, id) = candidates(nodes)
        .into_iter()
        .find(|(node, _)| node.path.as_os_str() == path)?;
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(id, NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Mock {
        writes: Vec<Vec<u8>>,
    }

    impl Port for Mock {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }
    }

    fn node(path: &str, serial: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: LUXAFOR_VID,
            product_id: FLAG_PID,
            interface_number: Some(0),
            serial: serial.to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input0".into(),
            usages: vec![HidUsage { page: 1, usage: 0 }],
        }
    }

    #[test]
    fn report_layout() {
        assert_eq!(
            direct_report(3, Rgb::new(10, 20, 30)),
            [0x00, 1, 3, 10, 20, 30, 100, 0, 0]
        );
    }

    fn device() -> LuxaforDevice<Mock> {
        LuxaforDevice {
            info: device_info(&node("/dev/hidraw9", ""), "id".into()),
            port: Mock::default(),
        }
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let dev = device();
        let modes = dev.modes();
        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Traffic Lights",
                "Pattern 2",
                "Pattern 3",
                "Pattern 4",
                "Police",
                "Pattern 6",
                "Pattern 7",
                "Pattern 8"
            ]
        );
        assert_eq!(modes[0].value, 1);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].value, 0x0106);
        assert_eq!(modes[5].value, 0x0506);
        assert_eq!(modes[8].value, 0x0806);
        assert!(modes[1..].iter().all(|mode| mode.flags == ModeFlags::NONE));
    }

    #[test]
    fn pattern_mode_sends_one_report() {
        let mut dev = device();
        let modes = dev.modes();
        let settings = modes[5].settings(&ModeChoice::new("Police"));
        dev.set_mode(5, &settings, &[Rgb::BLACK; 6]).unwrap();
        assert_eq!(dev.port.writes, [vec![0x00, 6, 5, 255, 0, 0, 0, 0, 0]]);
        assert!(dev.set_mode(9, &settings, &[Rgb::BLACK; 6]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_pattern() {
        let colors: Vec<Rgb> = (1..=6).map(|v| Rgb::new(v, 2 * v, 3)).collect();
        let mut fresh = device();
        fresh.set_colors(&colors).unwrap();

        let mut dev = device();
        let modes = dev.modes();
        let settings = modes[5].settings(&ModeChoice::new("Police"));
        dev.set_mode(5, &settings, &colors).unwrap();
        dev.port.writes.clear();
        dev.set_colors(&colors).unwrap();

        // The Direct reports (solid colour, command 1) replace the pattern
        assert_eq!(dev.port.writes, fresh.port.writes);
        assert!(dev.port.writes.iter().all(|write| write[1] == MODE_DIRECT));
    }

    #[test]
    fn direct_mode_writes_each_led() {
        let mut dev = device();
        let modes = dev.modes();
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        let colors: Vec<Rgb> = (1..=6).map(|v| Rgb::new(v, 0, 0)).collect();
        dev.set_mode(0, &settings, &colors).unwrap();
        assert_eq!(dev.port.writes.len(), 6);
        assert_eq!(dev.port.writes[2], vec![0, 1, 3, 3, 0, 0, 100, 0, 0]);
    }

    #[test]
    fn writes_one_report_per_led() {
        let node = node("/dev/hidraw9", "");
        let mut dev = LuxaforDevice {
            info: device_info(&node, "id".into()),
            port: Mock::default(),
        };
        assert_eq!(dev.info().led_count(), 6);
        assert_eq!(dev.info().zones[1].name, "Rear");

        let colors: Vec<Rgb> = (1..=6).map(|v| Rgb::new(v, v, v)).collect();
        dev.set_colors(&colors).unwrap();

        let leds: Vec<u8> = dev.port.writes.iter().map(|w| w[2]).collect();
        assert_eq!(leds, [1, 2, 3, 4, 5, 6]);
        assert_eq!(dev.port.writes[5][3..6], [6, 6, 6]);
        assert!(dev.set_colors(&colors[..3]).is_err());
    }

    #[test]
    fn imports_openrgb_controller() {
        let nodes = vec![node("/dev/hidraw9", "")];
        let controller = OpenRgbController {
            name: "Luxafor Flag".into(),
            vendor: "Luxafor".into(),
            description: "Luxafor Device".into(),
            location: "HID: /dev/hidraw9".into(),
            colors: vec![Rgb::new(0, 255, 0); 6],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:04d8:f372:usb-0000:0d:00.0-4");
        assert_eq!(config.colors.len(), 6);

        let wrong = OpenRgbController {
            vendor: "Other".into(),
            ..controller
        };
        assert!(import_with(&wrong, &nodes).is_none());
    }
}
