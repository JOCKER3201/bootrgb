// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG monitors with Aura lighting and the ROG Aura Monitor Light Bar,
//! driven over their USB HID lighting collection.
//!
//! Ported from OpenRGB's `AsusMonitorController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the seven detector
//! registrations, the LED count query and the direct colour packet.
//!
//! Matching (`REGISTER_HID_DETECTOR_IPU`): vendor 0x0B05, the product ids
//! of [`MODELS`], USB interface 1 (interface 2 on the Light Bar) and the
//! usage page 0xFF72 / usage 0x00A1 collection.
//!
//! Detection writes exactly one packet, OpenRGB's LED count query
//! (`EC B0 00 ...`), and reads the answer; byte 32 of the reply is the
//! number of LEDs. The query does not change the device state, so it is also
//! sent in a dry run. A device that does not answer (or reports no LEDs) is
//! skipped, where OpenRGB would list it without LEDs.
//!
//! [`Device::set_colors`] sends OpenRGB's direct packet
//! `EC 40 84 00 <count> <r g b>...`. Before the first colour packet of a
//! device the initialisation packet `EC 35 00 00 00 FF 00 00 01` is sent,
//! like OpenRGB does when it creates the controller; bootrgb defers it from
//! detection to the first write. There is no save command in this protocol.
//!
//! Deviation from OpenRGB: the LED count is limited to 20, the number of
//! colours that fit the 65-byte report (OpenRGB would overflow its buffer).
//!
//! Modes: OpenRGB offers only "Direct" (value 0, per-LED colours); `DeviceUpdateMode()` sends the LED colours, so
//! [`Device::set_mode`] does what [`Device::set_colors`] does.

use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0B05;
const USAGE_PAGE: u16 = 0xFF72;
const USAGE: u16 = 0x00A1;

/// `ASUS_MONITOR_REPORT_SIZE`: report id 0xEC plus 64 bytes.
const REPORT_SIZE: usize = 65;
const REPORT_ID: u8 = 0xEC;
/// Offset of the first colour in the direct packet.
const COLOR_OFFSET: usize = 5;
/// How many colours fit one report.
const MAX_LEDS: usize = (REPORT_SIZE - COLOR_OFFSET) / 3;
/// Offset of the LED count in the answer to the query.
const LED_COUNT_OFFSET: usize = 32;

const ANSWER_TIMEOUT: Duration = Duration::from_millis(1000);

/// One monitor the OpenRGB detector registers.
struct Model {
    name: &'static str,
    product_id: u16,
    interface: u8,
}

impl Model {
    const fn new(name: &'static str, product_id: u16, interface: u8) -> Model {
        Model {
            name,
            product_id,
            interface,
        }
    }

    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(VENDOR_ID, self.product_id)
            && node.interface_number == Some(self.interface)
            && node.has_usage(USAGE_PAGE, USAGE)
    }
}

const MODELS: [Model; 7] = [
    Model::new("Asus ROG STRIX XG27AQDMG", 0x1BA3, 1),
    Model::new("Asus ROG STRIX XG27ACDNG", 0x1BC9, 1),
    Model::new("Asus ROG STRIX XG27UCG", 0x1BB4, 1),
    Model::new("Asus ROG SWIFT PG32UCDM", 0x1B2B, 1),
    Model::new("Asus ROG SWIFT PG32UCDMR", 0x1C9B, 1),
    Model::new("Asus ROG SWIFT PG32UCDP", 0x1BCA, 1),
    // The light bar exposes the Aura collection on interface 2
    Model::new("Asus ROG Aura Monitor Light Bar", 0x1AC8, 2),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsusMonitor)]
}

/// The report I/O the driver needs, so the protocol can be tested without
/// hardware.
trait Transport: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// `GetNumberOfLEDs` request.
fn led_count_query() -> [u8; REPORT_SIZE] {
    let mut packet = [0u8; REPORT_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0xB0;
    packet
}

/// `SendInit` packet.
fn init_packet() -> [u8; REPORT_SIZE] {
    let mut packet = [0u8; REPORT_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0x35;
    packet[5] = 0xFF;
    packet[8] = 0x01;
    packet
}

/// `SetDirect` packet: the colours in R, G, B order, at most 20 of them.
fn direct_packet(colors: &[Rgb]) -> [u8; REPORT_SIZE] {
    let count = colors.len().min(MAX_LEDS);
    let mut packet = [0u8; REPORT_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0x40;
    packet[2] = 0x84;
    packet[4] = count as u8;

    for (index, color) in colors.iter().take(count).enumerate() {
        let at = COLOR_OFFSET + 3 * index;
        packet[at] = color.r;
        packet[at + 1] = color.g;
        packet[at + 2] = color.b;
    }

    packet
}

/// Asks the monitor for its LED count; 0 when it does not answer.
fn query_led_count(transport: &mut dyn Transport) -> io::Result<usize> {
    transport.write(&led_count_query())?;

    let mut answer = [0u8; REPORT_SIZE];
    let length = transport.read(&mut answer, ANSWER_TIMEOUT)?;

    Ok(if length > 0 {
        usize::from(answer[LED_COUNT_OFFSET])
    } else {
        0
    })
}

struct AsusMonitor;

impl Driver for AsusMonitor {
    fn name(&self) -> &'static str {
        "asus_monitor"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for model in &MODELS {
            for node in nodes.iter().filter(|node| model.matches(node)) {
                let path = node.path.display().to_string();

                if !ctx.claim(path.clone()) {
                    continue;
                }

                let mut io = match node.open() {
                    Ok(io) => io,
                    Err(err) => {
                        ctx.log(format!("{}: cannot open {path}: {err}", model.name));
                        continue;
                    }
                };

                let leds = match query_led_count(&mut io) {
                    Ok(0) => {
                        ctx.log(format!("{}: {path} reports no LEDs", model.name));
                        continue;
                    }
                    Ok(leds) => leds,
                    Err(err) => {
                        ctx.log(format!("{}: LED query on {path} failed: {err}", model.name));
                        continue;
                    }
                };

                if leds > MAX_LEDS {
                    ctx.log(format!(
                        "{}: {path} reports {leds} LEDs, using {MAX_LEDS}",
                        model.name
                    ));
                }

                let info = DeviceInfo {
                    id: unique_id(node.stable_id(), &mut ids),
                    name: model.name.to_string(),
                    vendor: "ASUS".to_string(),
                    kind: DeviceKind::Other,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Monitor", leds.min(MAX_LEDS))],
                };

                devices.push(Box::new(Monitor::new(info, io)));
            }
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

/// Maps an OpenRGB "Asus ROG ..." monitor controller to the id of the node
/// its location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.name == controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && model.matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

/// OpenRGB's only mode for this controller, `Direct` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

struct Monitor<T: Transport> {
    info: DeviceInfo,
    io: T,
    initialised: bool,
}

impl<T: Transport> Monitor<T> {
    fn new(info: DeviceInfo, io: T) -> Monitor<T> {
        Monitor {
            info,
            io,
            initialised: false,
        }
    }
}

impl<T: Transport> Device for Monitor<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let name = &self.info.name;

        if !self.initialised {
            self.io
                .write(&init_packet())
                .map_err(|err| Error::io(format!("initialising {name}"), err))?;
            self.initialised = true;
        }

        self.io
            .write(&direct_packet(colors))
            .map_err(|err| Error::io(format!("writing the colours to {name}"), err))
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
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        writes: Vec<Vec<u8>>,
        answer: Vec<u8>,
        fail_writes: bool,
    }

    impl Transport for Fake {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            if self.fail_writes {
                return Err(io::Error::other("gone"));
            }

            self.writes.push(data.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            let length = self.answer.len().min(buffer.len());
            buffer[..length].copy_from_slice(&self.answer[..length]);
            Ok(length)
        }
    }

    fn node(product_id: u16, interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    fn info(leds: usize) -> DeviceInfo {
        DeviceInfo {
            id: "hid:0b05:1ba3:x".into(),
            name: "Asus ROG STRIX XG27AQDMG".into(),
            vendor: "ASUS".into(),
            kind: DeviceKind::Other,
            location: String::new(),
            driver: "asus_monitor".into(),
            zones: vec![ZoneInfo::fixed("Monitor", leds)],
        }
    }

    #[test]
    fn model_table_is_the_openrgb_one() {
        assert_eq!(MODELS.len(), 7);
        assert_eq!(MODELS[0].product_id, 0x1BA3);
        assert_eq!(MODELS[6].product_id, 0x1AC8);
        assert_eq!(MODELS[6].interface, 2);
        assert!(MODELS[..6].iter().all(|model| model.interface == 1));
    }

    #[test]
    fn matching_needs_interface_and_usage() {
        let model = &MODELS[0];
        assert!(model.matches(&node(0x1BA3, 1, &[(0xFF72, 0xA1)])));
        assert!(!model.matches(&node(0x1BA3, 0, &[(0xFF72, 0xA1)])));
        assert!(!model.matches(&node(0x1BA3, 1, &[(0xFF72, 0xA2)])));
        assert!(!model.matches(&node(0x1BC9, 1, &[(0xFF72, 0xA1)])));
        assert!(MODELS[6].matches(&node(0x1AC8, 2, &[(0xFF72, 0xA1)])));
        assert!(!MODELS[6].matches(&node(0x1AC8, 1, &[(0xFF72, 0xA1)])));
    }

    #[test]
    fn packets_match_openrgb() {
        let query = led_count_query();
        assert_eq!(&query[..3], [0xEC, 0xB0, 0x00]);
        assert!(query[2..].iter().all(|&byte| byte == 0));

        let init = init_packet();
        assert_eq!(init[..9], [0xEC, 0x35, 0, 0, 0, 0xFF, 0, 0, 0x01]);

        let direct = direct_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(direct[..11], [0xEC, 0x40, 0x84, 0, 2, 1, 2, 3, 4, 5, 6]);
        assert!(direct[11..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn direct_packet_is_limited_to_the_report() {
        let colors = vec![Rgb::WHITE; 30];
        let packet = direct_packet(&colors);
        assert_eq!(packet[4], 20);
        assert_eq!(packet.len(), 65);
        assert_eq!(packet[64], 0xFF);
    }

    #[test]
    fn led_count_comes_from_byte_32() {
        let mut answer = vec![0; 65];
        answer[32] = 12;
        let mut fake = Fake {
            answer,
            ..Fake::default()
        };
        assert_eq!(query_led_count(&mut fake).unwrap(), 12);
        assert_eq!(fake.writes, vec![led_count_query().to_vec()]);

        let mut silent = Fake::default();
        assert_eq!(query_led_count(&mut silent).unwrap(), 0);

        let mut broken = Fake {
            fail_writes: true,
            ..Fake::default()
        };
        assert!(query_led_count(&mut broken).is_err());
    }

    #[test]
    fn init_is_sent_once_before_the_first_colours() {
        let mut device = Monitor::new(info(2), Fake::default());
        let colors = [Rgb::new(9, 8, 7), Rgb::BLACK];

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let writes = &device.io.writes;
        assert_eq!(writes.len(), 3);
        assert_eq!(writes[0], init_packet().to_vec());
        assert_eq!(writes[1], direct_packet(&colors).to_vec());
        assert_eq!(writes[2], writes[1]);
    }

    #[test]
    fn wrong_colour_count_is_refused() {
        let mut device = Monitor::new(info(3), Fake::default());
        assert!(device.set_colors(&[Rgb::BLACK]).is_err());
        assert!(device.io.writes.is_empty());
    }

    #[test]
    fn ids_get_numbered() {
        let mut taken = Vec::new();
        assert_eq!(unique_id("hid:a".into(), &mut taken), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut taken), "hid:a#2");
        assert_eq!(unique_id("hid:a".into(), &mut taken), "hid:a#3");
    }

    #[test]
    fn imports_by_hidraw_path() {
        let nodes = [node(0x1BA3, 1, &[(0xFF72, 0xA1)])];
        let mut controller = OpenRgbController {
            name: "Asus ROG STRIX XG27AQDMG".into(),
            vendor: "ASUS".into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::new(1, 2, 3); 4],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors.len(), 4);

        controller.location = "HID: /dev/hidraw9".into();
        assert!(import_with(&controller, &nodes).is_none());
        controller.name = "Other".into();
        controller.location = "HID: /dev/hidraw3".into();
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
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn direct_mode_sends_the_direct_packet() {
        let mut device = Monitor::new(info(2), Fake::default());
        let modes = device.modes();
        let colors = [Rgb::new(9, 8, 7), Rgb::BLACK];

        device.set_mode(0, &modes[0].defaults, &colors).unwrap();

        let writes = &device.io.writes;
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0], init_packet().to_vec());
        assert_eq!(writes[1], direct_packet(&colors).to_vec());
        assert!(device.set_mode(1, &modes[0].defaults, &colors).is_err());
        assert_eq!(device.io.writes.len(), 2);
    }
}
