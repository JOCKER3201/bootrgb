// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair Commander Core, Core 2-6 and Core XT (iCUE LINK-less fan and AIO
//! pump controllers, USB HID).
//!
//! Ported from OpenRGB 1.1 `Controllers/CorsairCommanderCoreController`
//! (Jeff P., Nikola Jurkovic, GPL-2.0-or-later).
//!
//! # Detection
//!
//! Seven detectors, as in OpenRGB (`REGISTER_HID_DETECTOR_IPU`, vendor
//! `0x1B1C`, interface 0, usage page `0xFF42`, usage `0x01`):
//!
//! | Product | Device |
//! |---|---|
//! | `0x0C1C` | Commander Core (packet size 97, or 1025 with firmware 1.x) |
//! | `0x0C32` | Commander Core (packet size 65) |
//! | `0x0C1D`, `0x0C3C`, `0x0C3D`, `0x0C3E` | Commander Core (packet size 97) |
//! | `0x0C2A` | Commander Core XT (packet size 385) |
//!
//! Detection mirrors OpenRGB's controller start-up: read the firmware version
//! (command `02 13`), switch the controller to software control with
//! 6-fan QL mode (a configuration write to endpoint `0x1E` followed by the
//! "wake up" command `01 03 00 02`), then read the LED counts of endpoint
//! `0x20`. Those writes are what OpenRGB does when it opens the device and
//! the pump's LED count is only trustworthy afterwards. In a dry run
//! (`ctx.dry_run`) the fan-mode write and the wake-up are skipped and the LED
//! counts are read as they are; a device whose pump LED count is then not
//! plausible is skipped and logged.
//!
//! # Protocol
//!
//! Every command is one HID report of `packet_size` bytes: `00 08 <cmd0>
//! <cmd1> <data...>` (the leading zero is the report id). The answer is the
//! first report whose first byte is zero; the response data starts at byte 3.
//! Endpoints are opened (`0D 00 <endpoint>`), written with a first packet
//! (`06 00`, header: length+2 little endian, `00 00`, data type) and
//! continuation packets (`07 00`), or read (`08 00`), and closed (`05 01`).
//! Colours go to endpoint `22 00`, data type `12 00`, as R, G, B bytes per
//! LED. The pump comes first and is not padded; every fan header after it is
//! padded to 34 LEDs. Zones are the pump (Core: fixed 24 or 29 LEDs, XT: an
//! optional external "Corsair RGB Header" of 0-204 LEDs) followed by six fan
//! headers of 0-34 LEDs.
//!
//! The Core XT's external RGB header is switched on by `resize_zone` of its
//! first zone (fan mode write plus LED amount on endpoint `1D 00`) and off
//! again when it is resized to 0, as in OpenRGB.
//!
//! # Differences from OpenRGB
//!
//! - Reads time out after one second (OpenRGB blocks forever) and give up
//!   after 32 unrelated reports.
//! - OpenRGB keeps a thread that re-sends the last colours every ten seconds
//!   (the controller leaves software mode otherwise) and switches back to
//!   hardware mode when it exits. bootrgb is a one-shot tool, so it has
//!   neither: the colours stay until the controller's own timeout and are not
//!   refreshed. Nothing is ever saved to the device.
//! - The 33 ms rate limit of OpenRGB's updates is not needed.
//!
//! # Modes
//!
//! OpenRGB offers exactly one mode, "Direct" (value 0, per-LED colours); its
//! `DeviceUpdateMode()` sends the colours with `SetDirectColor`, which is what
//! `set_colors` does. There are no hardware effects and no zone modes.

use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "corsair_commander_core";
const VENDOR: &str = "Corsair";
const NAME_CORE: &str = "Corsair Commander Core";
const NAME_XT: &str = "Corsair Commander Core XT";

const CORSAIR_VID: u16 = 0x1B1C;
const PID_CORE: u16 = 0x0C1C;
const PID_CORE2: u16 = 0x0C32;
const PID_CORE3: u16 = 0x0C1D;
const PID_CORE4: u16 = 0x0C3C;
const PID_CORE5: u16 = 0x0C3D;
const PID_CORE6: u16 = 0x0C3E;
const PID_CORE_XT: u16 = 0x0C2A;

/// (product id, device name) of every OpenRGB detector.
const DETECTORS: [(u16, &str); 7] = [
    (PID_CORE, NAME_CORE),
    (PID_CORE2, NAME_CORE),
    (PID_CORE3, NAME_CORE),
    (PID_CORE4, NAME_CORE),
    (PID_CORE5, NAME_CORE),
    (PID_CORE6, NAME_CORE),
    (PID_CORE_XT, NAME_XT),
];

const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF42;
const USAGE: u16 = 0x01;

const PACKET_SIZE_V1: usize = 1025;
const PACKET_SIZE_V2: usize = 97;
const PACKET_SIZE_V3: usize = 65;
const PACKET_SIZE_XT: usize = 385;

/// `CORSAIR_COMMANDER_CORE_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0;

const FAN_HEADERS: usize = 6;
const LEDS_PER_FAN_HEADER: usize = 34;
const XT_HEADER_MAX_LEDS: usize = 204;
const PUMP_MAX_LEDS: usize = 29;

const READ_TIMEOUT: Duration = Duration::from_millis(1000);
const MAX_UNRELATED_REPORTS: usize = 32;

fn find_detector(info: &HidDeviceInfo) -> Option<(u16, &'static str)> {
    if info.vendor_id != CORSAIR_VID
        || info.interface_number != Some(INTERFACE)
        || !info.has_usage(USAGE_PAGE, USAGE)
    {
        return None;
    }

    DETECTORS
        .iter()
        .find(|(pid, _)| info.product_id == *pid)
        .copied()
}

/// The report size before the firmware version is known.
fn initial_packet_size(pid: u16) -> usize {
    match pid {
        PID_CORE2 => PACKET_SIZE_V3,
        PID_CORE_XT => PACKET_SIZE_XT,
        _ => PACKET_SIZE_V2,
    }
}

/// The byte transport; implemented by the hidraw node and by test doubles.
trait Transport: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// The command layer of OpenRGB's `CorsairCommanderCoreController`.
struct Link {
    io: Box<dyn Transport>,
    pid: u16,
    packet_size: usize,
}

impl Link {
    fn new(io: Box<dyn Transport>, pid: u16) -> Link {
        Link {
            io,
            pid,
            packet_size: initial_packet_size(pid),
        }
    }

    fn is_xt(&self) -> bool {
        self.pid == PID_CORE_XT
    }

    /// Bytes of response data per command.
    fn response_size(&self) -> usize {
        self.packet_size - 4
    }

    /// OpenRGB `SendCommand`. Returns the response data when `read` is set.
    fn send_command(
        &mut self,
        command: [u8; 2],
        data: &[u8],
        read: bool,
    ) -> Result<Vec<u8>, Error> {
        if data.len() > self.packet_size - 4 {
            return Err(Error::protocol(format!(
                "{} bytes do not fit a {} byte packet",
                data.len(),
                self.packet_size
            )));
        }

        let mut packet = vec![0u8; self.packet_size];
        packet[1] = 0x08;
        packet[2..4].copy_from_slice(&command);
        packet[4..4 + data.len()].copy_from_slice(data);

        self.io
            .write(&packet)
            .map_err(|err| Error::io("writing a command", err))?;

        if !read {
            return Ok(Vec::new());
        }

        for _ in 0..MAX_UNRELATED_REPORTS {
            let mut response = vec![0u8; self.packet_size];
            let length = self
                .io
                .read(&mut response, READ_TIMEOUT)
                .map_err(|err| Error::io("reading a response", err))?;

            if length == 0 {
                return Err(Error::protocol("the controller did not answer"));
            }

            if response[0] == 0x00 {
                return Ok(response[3..3 + self.response_size()].to_vec());
            }
        }

        Err(Error::protocol(
            "the controller only sent unrelated reports",
        ))
    }

    /// OpenRGB `WriteData`: open an endpoint, write `data`, close it.
    fn write_data(
        &mut self,
        endpoint: [u8; 2],
        data_type: [u8; 2],
        data: &[u8],
    ) -> Result<(), Error> {
        self.send_command([0x0D, 0x00], &endpoint, true)?;

        if !data.is_empty() {
            let first_length = data.len().min(self.packet_size - 10);
            let real_length = (data.len() + 2) as u16;
            let mut first = Vec::with_capacity(first_length + 6);

            first.extend_from_slice(&real_length.to_le_bytes());
            first.extend_from_slice(&[0x00, 0x00]);
            first.extend_from_slice(&data_type);
            first.extend_from_slice(&data[..first_length]);
            self.send_command([0x06, 0x00], &first, true)?;

            let mut start = first_length;

            while start < data.len() {
                let length = (data.len() - start).min(self.packet_size - 4);

                self.send_command([0x07, 0x00], &data[start..start + length], true)?;
                start += length;
            }
        }

        self.send_command([0x05, 0x01], &[], true)?;
        Ok(())
    }

    /// OpenRGB `ReadData`: open an endpoint, read its first packet, close it.
    fn read_data(&mut self, endpoint: [u8; 2]) -> Result<Vec<u8>, Error> {
        self.send_command([0x0D, 0x00], &endpoint, true)?;
        let data = self.send_command([0x08, 0x00], &[], true)?;
        self.send_command([0x05, 0x01], &[], true)?;
        Ok(data)
    }

    /// The firmware version; also switches to the 1025 byte packets of the
    /// original Commander Core's 1.x firmware, like OpenRGB's
    /// `InitController`.
    fn read_version(&mut self) -> Result<[u8; 3], Error> {
        let response = self.send_command([0x02, 0x13], &[], true)?;
        let version = [response[0], response[1], response[2]];

        if self.pid == PID_CORE && version[0] == 1 {
            self.packet_size = PACKET_SIZE_V1;
        }

        Ok(version)
    }

    fn read_led_counts(&mut self) -> Result<Vec<u16>, Error> {
        Ok(parse_led_counts(&self.read_data([0x20, 0x00])?))
    }

    /// OpenRGB `SetFanMode` (without the keep-alive thread bookkeeping).
    fn set_fan_mode(&mut self, external_rgb_port: bool) -> Result<(), Error> {
        self.write_data(
            [0x1E, 0x00],
            [0x0D, 0x00],
            &fan_mode_data(self.is_xt(), external_rgb_port),
        )?;

        // Wake up the controller; needed after a fan mode change
        self.send_command([0x01, 0x03], &[0x00, 0x02], true)?;
        Ok(())
    }

    /// OpenRGB `SetLedAmount` (Core XT external header).
    fn set_led_amount(&mut self, leds: usize) -> Result<(), Error> {
        let mut data = [0u8; 15];

        data[0] = 0x07;
        data[1] = leds as u8;
        self.write_data([0x1D, 0x00], [0x0C, 0x00], &data)
    }

    fn write_colors(&mut self, data: &[u8]) -> Result<(), Error> {
        self.write_data([0x22, 0x00], [0x12, 0x00], data)
    }
}

/// The 15 byte fan mode block: every fan header forced to "6 QL fans" so
/// that each RGB port exposes 34 LEDs.
fn fan_mode_data(xt: bool, external_rgb_port: bool) -> [u8; 15] {
    let mut data = [0u8; 15];
    let mut index = 3;
    let mut max_index = 15;

    data[0] = 0x07;

    if xt {
        if external_rgb_port {
            data[1] = 0x01;
            data[2] = 0x01;
        } else {
            data[1] = 0x00;
            data[2] = 0x00;
            index = 2;
            max_index = 14;
        }
    } else {
        // AIO mode
        data[1] = 0x01;
        data[2] = 0x08;
    }

    for pair in (index..max_index).step_by(2) {
        data[pair] = 0x01;
        data[pair + 1] = 0x06;
    }

    data
}

/// LED counts of the attached devices from endpoint `20 00`: `res[2]`
/// entries of four bytes starting at byte 5 (count in the first two bytes,
/// little endian).
fn parse_led_counts(response: &[u8]) -> Vec<u16> {
    let devices = response.get(2).copied().map_or(0, usize::from);

    (0..devices)
        .map_while(|device| {
            let low = response.get(device * 4 + 5)?;
            let high = response.get(device * 4 + 6)?;
            Some(u16::from(*high) << 8 | u16::from(*low))
        })
        .collect()
}

/// The colour data of endpoint `22 00`: R, G, B per LED, zones in order,
/// every fan header after the first zone padded to 34 LEDs.
fn pack_colors(zones: &[ZoneInfo], colors: &[Rgb]) -> Vec<u8> {
    let mut data = Vec::new();
    let mut led = 0;

    for (index, zone) in zones.iter().enumerate() {
        for color in &colors[led..led + zone.led_count] {
            data.extend_from_slice(&[color.r, color.g, color.b]);
        }

        led += zone.led_count;

        if index != 0 {
            data.resize(data.len() + 3 * (LEDS_PER_FAN_HEADER - zone.led_count), 0);
        }
    }

    data
}

fn build_zones(xt: bool, pump_leds: usize) -> Vec<ZoneInfo> {
    let mut zones = Vec::with_capacity(FAN_HEADERS + 1);

    if xt {
        zones.push(ZoneInfo::resizable(
            "Corsair RGB Header",
            0,
            0,
            XT_HEADER_MAX_LEDS,
        ));
    } else {
        zones.push(ZoneInfo::fixed("Pump", pump_leds));
    }

    for header in 1..=FAN_HEADERS {
        zones.push(ZoneInfo::resizable(
            format!("Corsair Fan Header {header}"),
            0,
            0,
            LEDS_PER_FAN_HEADER,
        ));
    }

    zones
}

fn build_info(node: &HidDeviceInfo, name: &str, zones: Vec<ZoneInfo>) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

struct CommanderCore {
    info: DeviceInfo,
    link: Link,
    awake: bool,
    external_rgb_port: bool,
}

impl CommanderCore {
    fn ensure_awake(&mut self) -> Result<(), Error> {
        if !self.awake {
            self.link.set_fan_mode(self.external_rgb_port)?;
            self.awake = true;
        }

        Ok(())
    }
}

impl Device for CommanderCore {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let needed = self.info.led_count();

        if colors.len() < needed {
            return Err(Error::protocol(format!(
                "{} needs {needed} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.ensure_awake()?;

        let data = pack_colors(&self.info.zones, colors);
        self.link.write_colors(&data)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match self.modes().get(index).map(|mode| mode.value) {
            // DeviceUpdateMode(): SetDirectColor
            Some(MODE_DIRECT) => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("no mode {index}"))),
        }
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get(zone) else {
            return Err(Error::unsupported(format!("no zone {zone}")));
        };
        let Some((min, max)) = info.resizable else {
            return Err(Error::unsupported(format!(
                "{} cannot be resized",
                info.name
            )));
        };

        if !(min..=max).contains(&leds) {
            return Err(Error::unsupported(format!(
                "{} takes {min} to {max} LEDs, not {leds}",
                info.name
            )));
        }

        // The Core XT's external header must be enabled in the controller
        if zone == 0 && self.link.is_xt() {
            if leds > 0 {
                self.link.set_fan_mode(true)?;
                self.link.set_led_amount(leds)?;
            } else {
                self.link.set_fan_mode(false)?;
            }

            self.external_rgb_port = leds > 0;
            self.awake = true;
        }

        self.info.zones[zone].led_count = leds;
        Ok(())
    }
}

struct CommanderCoreDriver;

impl Driver for CommanderCoreDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, u16, &'static str)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| find_detector(node).map(|(pid, name)| (node.clone(), pid, name)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, pid, name) in nodes {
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

            match start(&node, name, Link::new(Box::new(io), pid), ctx.dry_run) {
                Ok((device, version)) => {
                    ctx.log(format!(
                        "{path}: {name} firmware v{}.{}.{}",
                        version[0], version[1], version[2]
                    ));
                    devices.push(Box::new(device));
                }
                Err(err) => ctx.log(format!("{path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB's controller and RGBController constructors: version, fan mode
/// (not in a dry run) and LED counts.
fn start(
    node: &HidDeviceInfo,
    name: &str,
    mut link: Link,
    dry_run: bool,
) -> Result<(CommanderCore, [u8; 3]), Error> {
    let version = link.read_version()?;
    let xt = link.is_xt();
    let mut awake = false;

    if !dry_run {
        link.set_fan_mode(false)?;
        awake = true;
    }

    let pump_leds = if xt {
        0
    } else {
        let counts = link.read_led_counts()?;
        let pump = counts.first().copied().map_or(0, usize::from);

        if pump == 0 || pump > PUMP_MAX_LEDS {
            return Err(Error::protocol(format!(
                "implausible pump LED count {pump} (counts: {counts:?})"
            )));
        }

        pump
    };

    let device = CommanderCore {
        info: build_info(node, name, build_zones(xt, pump_leds)),
        link,
        awake,
        external_rgb_port: false,
    };

    Ok((device, version))
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || !matches!(controller.name.as_str(), NAME_CORE | NAME_XT) {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && find_detector(node).is_some())?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let mut config = DeviceConfig::new(node.stable_id(), controller.name.clone(), colors);

    // Fan header sizes are the user's choice in OpenRGB, so keep them
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CommanderCoreDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    /// A fake controller: records every written packet and answers like the
    /// real one for the commands the driver uses.
    #[derive(Default)]
    struct Fake {
        written: Vec<Vec<u8>>,
        pending: VecDeque<Vec<u8>>,
        endpoint: [u8; 2],
        version: [u8; 3],
        led_counts: Vec<u16>,
        packet_size: usize,
    }

    struct FakeTransport(Arc<Mutex<Fake>>);

    impl Transport for FakeTransport {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            let mut fake = self.0.lock().unwrap();
            let size = fake.packet_size;
            let mut response = vec![0u8; size];

            // An unrelated report first, to exercise the skip loop
            let mut noise = vec![0u8; size];
            noise[0] = 0x01;
            fake.pending.push_back(noise);

            match (data[2], data[3]) {
                (0x0D, 0x00) => fake.endpoint = [data[4], data[5]],
                (0x02, 0x13) => response[3..6].copy_from_slice(&fake.version),
                (0x08, 0x00) if fake.endpoint == [0x20, 0x00] => {
                    response[5] = fake.led_counts.len() as u8;
                    for (index, count) in fake.led_counts.clone().iter().enumerate() {
                        response[index * 4 + 5 + 3] = *count as u8;
                        response[index * 4 + 6 + 3] = (*count >> 8) as u8;
                    }
                }
                _ => {}
            }

            fake.written.push(data.to_vec());
            fake.pending.push_back(response);
            Ok(data.len())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            let mut fake = self.0.lock().unwrap();

            match fake.pending.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }
    }

    fn fake_link(pid: u16, version: [u8; 3], counts: &[u16]) -> (Link, Arc<Mutex<Fake>>) {
        let size = initial_packet_size(pid);
        let fake = Arc::new(Mutex::new(Fake {
            version,
            led_counts: counts.to_vec(),
            packet_size: size,
            ..Fake::default()
        }));

        (Link::new(Box::new(FakeTransport(fake.clone())), pid), fake)
    }

    fn node(pid: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: CORSAIR_VID,
            product_id: pid,
            interface_number: interface,
            serial: "ABCD".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".into(),
            usages: vec![HidUsage { page, usage: 0x01 }],
        }
    }

    fn commands(fake: &Arc<Mutex<Fake>>) -> Vec<[u8; 2]> {
        fake.lock()
            .unwrap()
            .written
            .iter()
            .map(|packet| [packet[2], packet[3]])
            .collect()
    }

    #[test]
    fn detector_table_matches_openrgb() {
        assert_eq!(DETECTORS.len(), 7);

        for (pid, name) in DETECTORS {
            let found = find_detector(&node(pid, Some(0), 0xFF42)).unwrap();
            assert_eq!(found, (pid, name));
        }

        assert!(find_detector(&node(PID_CORE, Some(1), 0xFF42)).is_none());
        assert!(find_detector(&node(PID_CORE, Some(0), 0xFF43)).is_none());
        assert!(find_detector(&node(0x0C1B, Some(0), 0xFF42)).is_none());
        assert_eq!(
            find_detector(&node(PID_CORE_XT, Some(0), 0xFF42))
                .unwrap()
                .1,
            NAME_XT
        );
    }

    #[test]
    fn packet_sizes() {
        assert_eq!(initial_packet_size(PID_CORE), 97);
        assert_eq!(initial_packet_size(PID_CORE2), 65);
        assert_eq!(initial_packet_size(PID_CORE_XT), 385);
    }

    #[test]
    fn commands_are_framed_and_answers_matched() {
        let (mut link, fake) = fake_link(PID_CORE, [2, 5, 7], &[]);
        let version = link.read_version().unwrap();

        assert_eq!(version, [2, 5, 7]);
        assert_eq!(link.packet_size, 97);

        let fake = fake.lock().unwrap();
        assert_eq!(fake.written.len(), 1);
        assert_eq!(fake.written[0].len(), 97);
        assert_eq!(fake.written[0][..4], [0x00, 0x08, 0x02, 0x13]);
    }

    #[test]
    fn firmware_1_of_the_original_core_uses_big_packets() {
        let (mut link, _fake) = fake_link(PID_CORE, [1, 0, 0], &[]);
        link.read_version().unwrap();
        assert_eq!(link.packet_size, PACKET_SIZE_V1);

        let (mut link, _fake) = fake_link(PID_CORE3, [1, 0, 0], &[]);
        link.read_version().unwrap();
        assert_eq!(link.packet_size, PACKET_SIZE_V2);
    }

    #[test]
    fn led_counts_are_parsed() {
        let mut response = vec![0u8; 93];
        response[2] = 2;
        response[5] = 29;
        response[9] = 0x2C;
        response[10] = 0x01;

        assert_eq!(parse_led_counts(&response), [29, 300]);
        assert!(parse_led_counts(&[]).is_empty());

        // Truncated list: stop at the end of the data
        response[2] = 200;
        assert_eq!(parse_led_counts(&response).len(), 22);
    }

    #[test]
    fn led_counts_over_the_wire() {
        let (mut link, fake) = fake_link(PID_CORE, [2, 0, 0], &[24]);

        assert_eq!(link.read_led_counts().unwrap(), [24]);
        assert_eq!(commands(&fake), [[0x0D, 0x00], [0x08, 0x00], [0x05, 0x01]]);
        assert_eq!(fake.lock().unwrap().written[0][4..6], [0x20, 0x00]);
    }

    #[test]
    fn fan_mode_blocks() {
        assert_eq!(
            fan_mode_data(false, false),
            [
                0x07, 0x01, 0x08, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01,
                0x06
            ]
        );
        assert_eq!(
            fan_mode_data(true, false),
            [
                0x07, 0x00, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06,
                0x00
            ]
        );
        assert_eq!(
            fan_mode_data(true, true),
            [
                0x07, 0x01, 0x01, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01, 0x06, 0x01,
                0x06
            ]
        );
    }

    #[test]
    fn small_write_is_open_header_close() {
        let (mut link, fake) = fake_link(PID_CORE, [2, 0, 0], &[]);
        link.write_data([0x1D, 0x00], [0x0C, 0x00], &[1, 2, 3])
            .unwrap();

        assert_eq!(commands(&fake), [[0x0D, 0x00], [0x06, 0x00], [0x05, 0x01]]);

        let fake = fake.lock().unwrap();
        assert_eq!(fake.written[0][4..6], [0x1D, 0x00]);
        // length + 2 little endian, two zero bytes, data type, data
        assert_eq!(
            fake.written[1][4..13],
            [0x05, 0x00, 0x00, 0x00, 0x0C, 0x00, 1, 2, 3]
        );
    }

    #[test]
    fn large_write_is_chunked() {
        let (mut link, fake) = fake_link(PID_CORE, [2, 0, 0], &[]);
        let data: Vec<u8> = (0..699).map(|value| value as u8).collect();

        link.write_data([0x22, 0x00], [0x12, 0x00], &data).unwrap();

        let commands = commands(&fake);
        // 87 bytes in the first packet, then 93 bytes per packet: 6 full + 54
        assert_eq!(commands.iter().filter(|c| **c == [0x06, 0x00]).count(), 1);
        assert_eq!(commands.iter().filter(|c| **c == [0x07, 0x00]).count(), 7);
        assert_eq!(commands.last(), Some(&[0x05, 0x01]));

        let fake = fake.lock().unwrap();
        // 699 + 2 = 701 = 0x02BD
        assert_eq!(fake.written[1][4..10], [0xBD, 0x02, 0x00, 0x00, 0x12, 0x00]);
        assert_eq!(fake.written[1][10..97], data[..87]);
        assert_eq!(fake.written[2][4..97], data[87..180]);
        let tail: Vec<u8> = fake.written[8][4..58].to_vec();
        assert_eq!(tail, data[645..699]);
    }

    #[test]
    fn colour_packing_pads_fan_headers() {
        let mut zones = build_zones(false, 2);
        zones[1].led_count = 1;
        zones[3].led_count = 2;

        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
            Rgb::new(13, 14, 15),
        ];
        let data = pack_colors(&zones, &colors);

        // pump 2 LEDs (not padded), then six headers of 34 LEDs each
        assert_eq!(data.len(), 6 + 6 * 102);
        assert_eq!(data[..6], [1, 2, 3, 4, 5, 6]);
        assert_eq!(data[6..9], [7, 8, 9]);
        assert!(data[9..108].iter().all(|&byte| byte == 0));
        // header 3 starts after header 1 and 2 (2 * 102 bytes)
        assert_eq!(data[6 + 204..6 + 204 + 6], [10, 11, 12, 13, 14, 15]);
    }

    #[test]
    fn full_size_buffers_match_openrgb() {
        let mut zones = build_zones(false, 29);

        for zone in zones.iter_mut().skip(1) {
            zone.led_count = 34;
        }

        let colors = vec![Rgb::WHITE; zones.iter().map(|zone| zone.led_count).sum()];
        assert_eq!(pack_colors(&zones, &colors).len(), 699);

        let mut zones = build_zones(true, 0);
        zones[0].led_count = 204;
        let colors = vec![Rgb::WHITE; 204];
        assert_eq!(pack_colors(&zones, &colors).len(), 204 * 3 + 6 * 102);
    }

    #[test]
    fn zones_of_core_and_xt() {
        let core = build_zones(false, 24);
        assert_eq!(core.len(), 7);
        assert_eq!(core[0], ZoneInfo::fixed("Pump", 24));
        assert_eq!(
            core[1],
            ZoneInfo::resizable("Corsair Fan Header 1", 0, 0, 34)
        );
        assert_eq!(core[6].name, "Corsair Fan Header 6");

        let xt = build_zones(true, 0);
        assert_eq!(xt[0], ZoneInfo::resizable("Corsair RGB Header", 0, 0, 204));
    }

    #[test]
    fn start_wakes_the_controller_except_in_a_dry_run() {
        let n = node(PID_CORE, Some(0), 0xFF42);

        let (link, fake) = fake_link(PID_CORE, [2, 1, 3], &[29]);
        let (device, version) = start(&n, NAME_CORE, link, false).unwrap();
        assert_eq!(version, [2, 1, 3]);
        assert_eq!(device.info.led_count(), 29);
        assert!(device.awake);
        let sent = commands(&fake);
        assert_eq!(sent[0], [0x02, 0x13]);
        assert!(sent.contains(&[0x01, 0x03]));
        assert!(sent.contains(&[0x06, 0x00]));

        let (link, fake) = fake_link(PID_CORE, [2, 1, 3], &[29]);
        let (device, _) = start(&n, NAME_CORE, link, true).unwrap();
        assert!(!device.awake);
        assert!(!commands(&fake).contains(&[0x01, 0x03]));
        assert!(!commands(&fake).contains(&[0x06, 0x00]));
    }

    #[test]
    fn implausible_pump_counts_are_rejected() {
        let n = node(PID_CORE, Some(0), 0xFF42);

        for counts in [&[][..], &[0][..], &[200][..]] {
            let (link, _fake) = fake_link(PID_CORE, [2, 1, 3], counts);
            assert!(start(&n, NAME_CORE, link, true).is_err());
        }
    }

    #[test]
    fn xt_needs_no_led_count_and_resizes_its_header() {
        let n = node(PID_CORE_XT, Some(0), 0xFF42);
        let (link, fake) = fake_link(PID_CORE_XT, [1, 0, 0], &[]);
        let (mut device, _) = start(&n, NAME_XT, link, false).unwrap();

        assert!(!commands(&fake).contains(&[0x08, 0x00]));
        assert_eq!(device.info.zones[0].led_count, 0);

        fake.lock().unwrap().written.clear();
        device.resize_zone(0, 12).unwrap();
        assert_eq!(device.info.zones[0].led_count, 12);

        {
            let fake = fake.lock().unwrap();
            let amount = fake
                .written
                .iter()
                .find(|packet| {
                    packet[2] == 0x06 && packet[3] == 0x00 && packet[8..10] == [0x0C, 0x00]
                })
                .expect("LED amount packet");
            assert_eq!(amount[10..12], [0x07, 12]);
        }

        assert!(device.resize_zone(0, 205).is_err());
        assert!(device.resize_zone(7, 1).is_err());
        device.resize_zone(2, 34).unwrap();
        assert!(device.resize_zone(2, 35).is_err());
    }

    #[test]
    fn pump_is_not_resizable() {
        let n = node(PID_CORE, Some(0), 0xFF42);
        let (link, _fake) = fake_link(PID_CORE, [2, 0, 0], &[29]);
        let (mut device, _) = start(&n, NAME_CORE, link, true).unwrap();

        assert!(device.resize_zone(0, 10).is_err());
    }

    #[test]
    fn set_colors_wakes_a_dry_run_device_first() {
        let n = node(PID_CORE, Some(0), 0xFF42);
        let (link, fake) = fake_link(PID_CORE, [2, 0, 0], &[24]);
        let (mut device, _) = start(&n, NAME_CORE, link, true).unwrap();

        device.resize_zone(1, 2).unwrap();
        fake.lock().unwrap().written.clear();

        let colors = vec![Rgb::new(9, 8, 7); device.info.led_count()];
        device.set_colors(&colors).unwrap();

        let sent = commands(&fake);
        let wake = sent.iter().position(|c| *c == [0x01, 0x03]).unwrap();
        let data = sent.iter().rposition(|c| *c == [0x06, 0x00]).unwrap();
        assert!(wake < data);

        assert!(device.set_colors(&colors[..3]).is_err());
    }

    #[test]
    fn direct_is_the_only_mode_and_sends_the_colours() {
        use crate::mode::{check_modes, ColorMode};

        let n = node(PID_CORE, Some(0), 0xFF42);
        let (link, fake) = fake_link(PID_CORE, [2, 0, 0], &[24]);
        let (mut device, _) = start(&n, NAME_CORE, link, false).unwrap();
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(device.zone_modes(0).is_empty());

        let colors = vec![Rgb::new(9, 8, 7); device.info.led_count()];
        fake.lock().unwrap().written.clear();
        device
            .set_mode(0, &modes[0].defaults.clone(), &colors)
            .unwrap();
        let via_mode = fake.lock().unwrap().written.clone();

        fake.lock().unwrap().written.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(via_mode, fake.lock().unwrap().written);
        assert!(device.set_mode(1, &modes[0].defaults, &colors).is_err());
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = [node(PID_CORE, Some(0), 0xFF42)];
        let controller = OpenRgbController {
            name: NAME_CORE.into(),
            vendor: "Corsair".into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 2, 3); 3],
            zones: vec![crate::openrgb::OpenRgbZone {
                name: "Pump".into(),
                leds_count: 3,
                ..Default::default()
            }],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:1b1c:0c1c:ABCD");
        assert_eq!(config.zone_sizes, [3]);
    }
}
