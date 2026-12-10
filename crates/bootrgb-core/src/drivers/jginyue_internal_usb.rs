// SPDX-License-Identifier: GPL-2.0-or-later
//
//! JGINYUE motherboards with the internal USB ARGB controller (two
//! addressable RGB headers) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/JGINYUEInternalUSBController`
//! (Tong R, Liu ShiMeng, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB). Not to be confused with the
//! newer `jginyue_usb_v2` driver.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR` (vendor and product id only, any
//! interface) for 0416:a125. OpenRGB creates one controller per matching
//! hidraw node; so does this driver (the first node gets the plain id,
//! further ones `#2`, `#3`, ...). Detection only opens the node. OpenRGB's
//! constructor additionally sends a firmware-version request
//! (`01 A0 ...`, 16 bytes) and reads the answer; the version is not used by
//! bootrgb, so this driver does not send it.
//!
//! The device is named `JGINYUE <board name>` after the DMI board name,
//! like OpenRGB.
//!
//! # Zones
//!
//! Two resizable linear zones, `Addressable RGB Header 1` and `... 2`,
//! 0 to 100 LEDs each. Both start at 0 LEDs (OpenRGB's default); set the
//! LED counts with `zone_sizes` in the configuration, or with
//! [`Device::resize_zone`]. Zones with 0 LEDs are not written.
//!
//! # Protocol
//!
//! All writes are 16 byte output reports (the first byte is the report id)
//! except the colour data. A resize sends the area configuration
//! `05 <area> <leds> <rg_swap> <direction> <direct_control>` (area 1 or 2,
//! `rg_swap` 1, direction 0, `direct_control` as currently set). Colours use
//! the Direct mode: the first colour write per area sends the area
//! configuration with `direct_control` 1, then every write is a 302 byte
//! feature report `04 <area> r g b r g b ...`. Nothing is saved; OpenRGB's
//! effect modes (`06 ...` packets) are not ported, bootrgb only sets
//! colours.

use std::collections::HashMap;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "jginyue_internal_usb";
const VENDOR: &str = "JGINYUE";
const DESCRIPTION: &str = "JGINYUE USB ARGB Device";
const JGINYUE_VID: u16 = 0x0416;
const MOTHERBOARD_PID: u16 = 0xA125;

const ZONES: usize = 2;
const MAX_LEDS: usize = 100;

const CMD_PER_LED: u8 = 0x04;
const CMD_AREA_CONFIG: u8 = 0x05;
const RG_DEFAULT: u8 = 0x01;
const DIRECTION_RIGHT: u8 = 0x00;

const CONFIG_REPORT_LEN: usize = 16;
const COLOR_REPORT_LEN: usize = 302;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(JginyueInternalUsb)]
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// The area configuration report; `area` is 1 or 2.
fn area_config_report(area: u8, leds: u8, direct_control: bool) -> [u8; CONFIG_REPORT_LEN] {
    let mut report = [0u8; CONFIG_REPORT_LEN];
    report[0] = CMD_AREA_CONFIG;
    report[1] = area;
    report[2] = leds;
    report[3] = RG_DEFAULT;
    report[4] = DIRECTION_RIGHT;
    report[5] = u8::from(direct_control);
    report
}

/// The Direct mode colour feature report; colours beyond 100 are dropped.
fn color_report(area: u8, colors: &[Rgb]) -> [u8; COLOR_REPORT_LEN] {
    let mut report = [0u8; COLOR_REPORT_LEN];
    report[0] = CMD_PER_LED;
    report[1] = area;

    for (index, color) in colors.iter().take(MAX_LEDS).enumerate() {
        report[2 + index * 3] = color.r;
        report[3 + index * 3] = color.g;
        report[4 + index * 3] = color.b;
    }

    report
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

trait Port: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }

    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct JginyueDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    /// Whether the area was switched to the Direct mode (OpenRGB
    /// `Mode_active == DIRECT`).
    direct: [bool; ZONES],
}

impl<P: Port> JginyueDevice<P> {
    fn new(info: DeviceInfo, port: P) -> JginyueDevice<P> {
        JginyueDevice {
            info,
            port,
            direct: [false; ZONES],
        }
    }

    fn leds(&self, zone: usize) -> usize {
        self.info.zones[zone].led_count
    }

    fn write_config(&mut self, zone: usize) -> Result<(), Error> {
        let report = area_config_report(zone as u8 + 1, self.leds(zone) as u8, self.direct[zone]);
        self.port
            .write(&report)
            .map_err(|err| Error::io("jginyue: area configuration write failed", err))
    }
}

impl<P: Port> Device for JginyueDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let total = self.info.led_count();

        if colors.len() != total {
            return Err(Error::config(format!(
                "{}: expected {total} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for zone in 0..ZONES {
            let leds = self.leds(zone);

            if leds == 0 {
                continue;
            }

            if !self.direct[zone] {
                self.direct[zone] = true;
                self.write_config(zone)?;
            }

            let offset = self.info.zone_offset(zone);
            let report = color_report(zone as u8 + 1, &colors[offset..offset + leds]);
            self.port
                .send_feature_report(&report)
                .map_err(|err| Error::io("jginyue: colour report failed", err))?;
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        if zone >= ZONES {
            return Err(Error::unsupported(format!(
                "{}: no zone {zone}",
                self.info.name
            )));
        }

        if leds > MAX_LEDS {
            return Err(Error::config(format!(
                "{}: a header takes at most {MAX_LEDS} LEDs, got {leds}",
                self.info.name
            )));
        }

        self.info.zones[zone].led_count = leds;
        self.write_config(zone)
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// The ids of the controller nodes: the plain stable id for the first node of
/// a device, `#2`, `#3`, ... for the others.
fn candidates(nodes: &[HidDeviceInfo]) -> Vec<(&HidDeviceInfo, String)> {
    let mut seen: HashMap<String, usize> = HashMap::new();

    nodes
        .iter()
        .filter(|node| node.matches(JGINYUE_VID, MOTHERBOARD_PID))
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

fn device_info(node: &HidDeviceInfo, id: String, board_name: &str) -> DeviceInfo {
    DeviceInfo {
        id,
        name: format!("JGINYUE {board_name}"),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: (1..=ZONES)
            .map(|number| {
                ZoneInfo::resizable(format!("Addressable RGB Header {number}"), 0, 0, MAX_LEDS)
            })
            .collect(),
    }
}

struct JginyueInternalUsb;

impl Driver for JginyueInternalUsb {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes = ctx.hid_devices().to_vec();
        let board_name = ctx.dmi().board_name.clone();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in candidates(&nodes) {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    let info = device_info(node, id, &board_name);
                    devices.push(Box::new(JginyueDevice::new(info, port)));
                }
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

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(id, controller.name.clone(), colors)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Mock {
        writes: Vec<Vec<u8>>,
        features: Vec<Vec<u8>>,
    }

    impl Port for Mock {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }

        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
            self.features.push(data.to_vec());
            Ok(())
        }
    }

    fn node(path: &str, phys: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: JGINYUE_VID,
            product_id: MOTHERBOARD_PID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: phys.to_string(),
            usages: vec![HidUsage { page: 1, usage: 0 }],
        }
    }

    fn device() -> JginyueDevice<Mock> {
        let info = device_info(
            &node("/dev/hidraw2", "usb-0000:0d:00.0-3/input0"),
            "x".into(),
            "B650",
        );
        JginyueDevice::new(info, Mock::default())
    }

    #[test]
    fn config_report_layout() {
        let report = area_config_report(2, 30, true);
        assert_eq!(report[..7], [0x05, 2, 30, 1, 0, 1, 0]);
        assert_eq!(report.len(), 16);
        assert_eq!(area_config_report(1, 5, false)[5], 0);
    }

    #[test]
    fn colour_report_layout() {
        let report = color_report(1, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(report.len(), 302);
        assert_eq!(report[..8], [0x04, 1, 1, 2, 3, 4, 5, 6]);
        assert!(report[8..].iter().all(|&byte| byte == 0));

        let full = color_report(2, &[Rgb::new(9, 9, 9); 100]);
        assert_eq!(full[299..302], [9, 9, 9]);
        assert_eq!(color_report(2, &[Rgb::WHITE; 120])[301], 255);
    }

    #[test]
    fn zones_start_empty_and_resizable() {
        let dev = device();
        assert_eq!(dev.info().name, "JGINYUE B650");
        assert_eq!(dev.info().led_count(), 0);
        assert_eq!(dev.info().zones[1].name, "Addressable RGB Header 2");
        assert_eq!(dev.info().zones[0].resizable, Some((0, 100)));
    }

    #[test]
    fn resize_then_colours() {
        let mut dev = device();
        dev.resize_zone(0, 2).unwrap();
        dev.resize_zone(1, 1).unwrap();
        assert_eq!(dev.port.writes[0][..6], [0x05, 1, 2, 1, 0, 0]);
        assert_eq!(dev.port.writes[1][..6], [0x05, 2, 1, 1, 0, 0]);
        assert_eq!(dev.info().led_count(), 3);

        let colors = [Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)];
        dev.set_colors(&colors).unwrap();

        // Direct mode is switched on once per area, before its colours
        assert_eq!(dev.port.writes.len(), 4);
        assert_eq!(dev.port.writes[2][..6], [0x05, 1, 2, 1, 0, 1]);
        assert_eq!(dev.port.writes[3][..6], [0x05, 2, 1, 1, 0, 1]);
        assert_eq!(dev.port.features.len(), 2);
        assert_eq!(dev.port.features[0][..8], [0x04, 1, 1, 1, 1, 2, 2, 2]);
        assert_eq!(dev.port.features[1][..5], [0x04, 2, 3, 3, 3]);

        dev.set_colors(&colors).unwrap();
        assert_eq!(dev.port.writes.len(), 4);
        assert_eq!(dev.port.features.len(), 4);
    }

    #[test]
    fn empty_zones_are_not_written() {
        let mut dev = device();
        dev.resize_zone(1, 1).unwrap();
        dev.port.writes.clear();
        dev.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(dev.port.features.len(), 1);
        assert_eq!(dev.port.features[0][1], 2);
        assert_eq!(dev.port.writes.len(), 1);
    }

    #[test]
    fn rejects_bad_requests() {
        let mut dev = device();
        assert!(dev.resize_zone(0, 101).is_err());
        assert!(dev.resize_zone(2, 1).is_err());
        assert!(dev.set_colors(&[Rgb::WHITE]).is_err());
        assert!(dev.port.writes.is_empty());
    }

    #[test]
    fn duplicate_nodes_get_numbered_ids() {
        let nodes = vec![
            node("/dev/hidraw2", "usb-0000:0d:00.0-3/input0"),
            node("/dev/hidraw3", "usb-0000:0d:00.0-3/input1"),
        ];
        let found = candidates(&nodes);
        assert_eq!(found[0].1, "hid:0416:a125:usb-0000:0d:00.0-3");
        assert_eq!(found[1].1, "hid:0416:a125:usb-0000:0d:00.0-3#2");
    }

    #[test]
    fn imports_with_zone_sizes() {
        let nodes = vec![node("/dev/hidraw2", "usb-0000:0d:00.0-3/input0")];
        let controller = OpenRgbController {
            name: "JGINYUE B650".into(),
            vendor: "JGINYUE".into(),
            description: "JGINYUE USB ARGB Device".into(),
            location: "HID: /dev/hidraw2".into(),
            zones: vec![
                crate::openrgb::OpenRgbZone {
                    leds_count: 2,
                    ..Default::default()
                },
                crate::openrgb::OpenRgbZone::default(),
            ],
            colors: vec![Rgb::new(1, 2, 3); 2],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.zone_sizes, [2, 0]);
        assert_eq!(config.colors.len(), 2);
        assert!(config.id.starts_with("hid:0416:a125:"));
    }
}
