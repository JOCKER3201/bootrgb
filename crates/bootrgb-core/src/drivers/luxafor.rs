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
//! cannot store colours, so nothing is saved. OpenRGB's pattern modes
//! (traffic lights, police, ...) are built-in effects and are not ported;
//! bootrgb only sets colours.

use std::collections::HashMap;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "luxafor";
const NAME: &str = "Luxafor Flag";
const VENDOR: &str = "Luxafor";
const DESCRIPTION: &str = "Luxafor Device";
const LUXAFOR_VID: u16 = 0x04D8;
const FLAG_PID: u16 = 0xF372;

const MODE_DIRECT: u8 = 1;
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
