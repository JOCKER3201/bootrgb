// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair Hydro Platinum, Pro XT and Elite AIO coolers over hidraw: the CPU
//! block ring and, on the models that have one, the RGB fan header.
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/CorsairHydroPlatinumController` (Kasper, Nikola Jurkovic),
//! which is GPL-2.0-or-later like bootrgb.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR` (vendor and product id only, any
//! interface) for Corsair 0x1B1C and the 13 product ids in [`MODELS`]. A
//! node is opened; nothing is written or read during detection, so a dry
//! run is identical to a real one. OpenRGB sends its three configuration
//! "magic" packets from the controller constructor; here they are part of
//! the first [`Device::set_colors`] call (see below). Only one node per
//! stable id is taken.
//!
//! # Layout
//!
//! * `CPU Block`: 16 fixed LEDs (the 5x5 matrix of OpenRGB is dropped).
//! * `Corsair Fan Header`: only on the models that have an RGB fan header
//!   (the Elite models `0x0C35`-`0x0C37`, `0x0C40` and `0x0C41` have none).
//!   Resizable from 0 (the default) to 32 LEDs.
//!
//! # Protocol
//!
//! 65-byte output reports (report id 0): `00 3F <seq|command> <61 bytes>`
//! with a CRC-8 (polynomial 0x07) of bytes 2..=63 in byte 64. The sequence
//! number counts 1..=31 and is shifted left by 3, the command is in the low
//! three bits. A colour packet carries up to 20 LEDs as `B G R`; LEDs 0-19,
//! 20-39 and 40-47 go out with the commands `0b100`, `0b101` and `0b110`.
//! Every packet is followed by 5 ms of silence, which OpenRGB documents as
//! preventing a soft-lock of the Elite models.
//!
//! The first `set_colors` of a device sends OpenRGB's three configuration
//! packets (commands `0b001`, `0b010`, `0b011`) and reads one answer to each
//! (100 ms timeout) before any colour. Later calls only send colours.
//!
//! # Differences from OpenRGB
//!
//! * OpenRGB's destructor sends the "hardware lights" packets (the cooler's
//!   own effect) when the controller is closed. bootrgb never does that:
//!   the colours must stay after the process ends.
//! * OpenRGB serialises all Corsair devices with a `CorsairDeviceGuard`; on
//!   Linux that guard does nothing (it is a Windows mutex), so it is not
//!   ported.
//! * The firmware version OpenRGB parses from the first answer is not kept.
//! * Nothing is saved to the cooler (OpenRGB has no save for it either).
//!
//! # Modes
//!
//! OpenRGB lists exactly one mode, `Direct` (value 0, per-LED colours), and
//! its `DeviceUpdateMode()` is empty: choosing the mode sends nothing and
//! the colours go out through `DeviceUpdateLEDs()`. [`Device::set_mode`]
//! therefore does what [`Device::set_colors`] does. The cooler's own
//! "hardware lights" effect (the packets OpenRGB's destructor sends) is not
//! a mode in OpenRGB and is not ported. There are no zone modes.

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "corsair_hydro_platinum";
const VENDOR: &str = "Corsair";
const CORSAIR_VID: u16 = 0x1B1C;
const OPENRGB_DESCRIPTION: &str = "Corsair Hydro Platinum Series Device";

const PACKET_SIZE: usize = 65;
const PACKET_DELAY: Duration = Duration::from_millis(5);
const READ_TIMEOUT: Duration = Duration::from_millis(100);
const MAGIC_LEN: usize = 61;

const CPU_BLOCK_LEDS: usize = 16;
const FAN_ZONE_MAX: usize = 32;
const LEDS_PER_PACKET: usize = 20;

/// OpenRGB's `Direct` mode value.
const MODE_DIRECT: u32 = 0;

const COMMAND_MAGIC: [u8; 3] = [0b001, 0b010, 0b011];
const COMMAND_LIGHTING: [u8; 3] = [0b100, 0b101, 0b110];

/// One supported cooler (an OpenRGB `REGISTER_HID_DETECTOR` entry).
struct Model {
    product_id: u16,
    name: &'static str,
    /// False for the Elite models, which have no RGB fan header.
    rgb_fan: bool,
}

const fn model(product_id: u16, name: &'static str, rgb_fan: bool) -> Model {
    Model {
        product_id,
        name,
        rgb_fan,
    }
}

const MODELS: [Model; 13] = [
    model(0x0C18, "Corsair Hydro H100i Platinum", true),
    model(0x0C19, "Corsair Hydro H100i Platinum SE", true),
    model(0x0C17, "Corsair Hydro H115i Platinum", true),
    model(0x0C29, "Corsair Hydro H60i Pro XT", true),
    model(0x0C20, "Corsair Hydro H100i Pro XT", true),
    model(0x0C2D, "Corsair Hydro H100i Pro XT v2", true),
    model(0x0C21, "Corsair Hydro H115i Pro XT", true),
    model(0x0C22, "Corsair Hydro H150i Pro XT", true),
    model(0x0C35, "Corsair Hydro H100i Elite", false),
    model(0x0C36, "Corsair Hydro H115i Elite", false),
    model(0x0C37, "Corsair Hydro H150i Elite", false),
    model(0x0C40, "Corsair Hydro H100i Elite White", false),
    model(0x0C41, "Corsair Hydro H150i Elite White", false),
];

fn model_of(info: &HidDeviceInfo) -> Option<&'static Model> {
    if info.vendor_id != CORSAIR_VID {
        return None;
    }

    MODELS
        .iter()
        .find(|model| model.product_id == info.product_id)
}

#[rustfmt::skip]
const MAGIC_1: [u8; MAGIC_LEN] = [
    0x01, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F,
    0x7F, 0x7F, 0x7F, 0xFF, 0x00, 0xFF, 0xFF, 0xFF,
    0xFF, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF,
    0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
    0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
];

#[rustfmt::skip]
const MAGIC_2: [u8; MAGIC_LEN] = [
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
    0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
    0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
    0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
];

#[rustfmt::skip]
const MAGIC_3: [u8; MAGIC_LEN] = [
    0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F,
    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
    0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F,
    0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47,
    0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
];

/// CRC-8 with polynomial 0x07 (OpenRGB `ComputePEC`, which uses the table
/// of the same CRC).
fn pec(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |crc, &byte| {
        (0..8).fold(crc ^ byte, |value, _| {
            if value & 0x80 != 0 {
                (value << 1) ^ 0x07
            } else {
                value << 1
            }
        })
    })
}

/// The packet sequence counter: 1..=31, shifted left by 3.
#[derive(Debug, Default)]
struct Sequence(u8);

impl Sequence {
    fn next(&mut self) -> u8 {
        self.0 = if self.0 < 31 { self.0 + 1 } else { 1 };
        self.0 << 3
    }
}

/// `00 3F <seq|command> <payload, zero padded to 61 bytes> <crc>`.
fn frame(sequence: &mut Sequence, command: u8, payload: &[u8]) -> [u8; PACKET_SIZE] {
    debug_assert!(payload.len() <= MAGIC_LEN);

    let mut packet = [0u8; PACKET_SIZE];
    packet[1] = 0x3F;
    packet[2] = sequence.next() | command;
    packet[3..3 + payload.len()].copy_from_slice(payload);
    packet[PACKET_SIZE - 1] = pec(&packet[2..PACKET_SIZE - 1]);
    packet
}

/// The colour packets for `colors` (CPU block first, then the fan header):
/// up to 20 LEDs each as `B G R`, OpenRGB `SetupColors`.
fn lighting_packets(sequence: &mut Sequence, colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    colors
        .chunks(LEDS_PER_PACKET)
        .take(COMMAND_LIGHTING.len())
        .zip(COMMAND_LIGHTING)
        .map(|(chunk, command)| {
            let payload: Vec<u8> = chunk
                .iter()
                .flat_map(|color| [color.b, color.g, color.r])
                .collect();
            frame(sequence, command, &payload)
        })
        .collect()
}

/// What the cooler is written through.
trait Port: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

struct HydroDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    sequence: Sequence,
    initialised: bool,
    delay: Duration,
}

impl<P: Port> HydroDevice<P> {
    fn new(info: DeviceInfo, port: P) -> HydroDevice<P> {
        HydroDevice {
            info,
            port,
            sequence: Sequence::default(),
            initialised: false,
            delay: PACKET_DELAY,
        }
    }

    fn write_packet(&mut self, packet: &[u8; PACKET_SIZE]) -> Result<(), Error> {
        self.port
            .write(packet)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        Ok(())
    }

    /// OpenRGB's constructor: the three configuration packets, each answered
    /// by one report that is read and dropped.
    fn initialise(&mut self) -> Result<(), Error> {
        let magic: [&[u8; MAGIC_LEN]; 3] = [&MAGIC_1, &MAGIC_2, &MAGIC_3];

        for (command, payload) in COMMAND_MAGIC.into_iter().zip(magic) {
            let packet = frame(&mut self.sequence, command, payload);
            self.write_packet(&packet)?;

            let mut answer = [0u8; PACKET_SIZE];
            // The answer only carries the firmware version; a missing one is
            // not an error
            let _ = self.port.read(&mut answer, READ_TIMEOUT);
            thread::sleep(self.delay);
        }

        self.initialised = true;
        Ok(())
    }
}

impl<P: Port> Device for HydroDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        if !self.initialised {
            self.initialise()?;
        }

        for packet in lighting_packets(&mut self.sequence, colors) {
            self.write_packet(&packet)?;
            thread::sleep(self.delay);
        }

        Ok(())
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
        match index {
            // OpenRGB's DeviceUpdateMode() is empty, DeviceUpdateLEDs() sends the colours
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(item) = self.info.zones.get_mut(zone) else {
            return Err(Error::config(format!(
                "{} has no zone {zone}",
                self.info.name
            )));
        };

        match item.resizable {
            Some((min, max)) if (min..=max).contains(&leds) => {
                item.led_count = leds;
                Ok(())
            }
            Some((min, max)) => Err(Error::config(format!(
                "{}: {} takes {min} to {max} LEDs, not {leds}",
                self.info.name, item.name
            ))),
            None => Err(Error::unsupported(format!(
                "{}: {} cannot be resized",
                self.info.name, item.name
            ))),
        }
    }
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    let mut zones = vec![ZoneInfo::fixed("CPU Block", CPU_BLOCK_LEDS)];

    if model.rgb_fan {
        zones.push(ZoneInfo::resizable(
            "Corsair Fan Header",
            0,
            0,
            FAN_ZONE_MAX,
        ));
    }

    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairHydroPlatinum)]
}

struct CorsairHydroPlatinum;

impl Driver for CorsairHydroPlatinum {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| Some((node.clone(), model_of(node)?)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for (node, model) in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    ctx.log(format!("{path}: {}", model.name));
                    found_ids.insert(id);
                    devices.push(Box::new(HydroDevice::new(build_info(&node, model), port)));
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

/// Maps an OpenRGB Hydro Platinum controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let model = model_of(node)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(node.stable_id(), model.name, colors)
    })
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    #[derive(Default)]
    struct Recorder {
        writes: Vec<Vec<u8>>,
        reads: usize,
    }

    impl Port for Recorder {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.writes.push(data.to_vec());
            Ok(data.len())
        }

        fn read(&mut self, _buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            self.reads += 1;
            Ok(0)
        }
    }

    fn node(product_id: u16, path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: CORSAIR_VID,
            product_id,
            interface_number: Some(0),
            serial: "ABCDEF".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    fn device(product_id: u16) -> HydroDevice<Recorder> {
        let node = node(product_id, "/dev/hidraw3");
        let model = model_of(&node).unwrap();
        let mut device = HydroDevice::new(build_info(&node, model), Recorder::default());
        device.delay = Duration::ZERO;
        device
    }

    #[test]
    fn crc_matches_openrgb_table() {
        // Standard CRC-8 (poly 0x07) check value, and the first entries of
        // OpenRGB's table: table[i] == pec(&[i])
        assert_eq!(pec(b"123456789"), 0xF4);
        assert_eq!(pec(&[0x01]), 0x07);
        assert_eq!(pec(&[0x02]), 0x0E);
        assert_eq!(pec(&[0x80]), 0x89);
        assert_eq!(pec(&[0xFF]), 0xF3);
        assert_eq!(pec(&[]), 0);
    }

    #[test]
    fn sequence_wraps_from_31_to_1() {
        let mut sequence = Sequence::default();
        assert_eq!(sequence.next(), 1 << 3);
        for _ in 0..29 {
            sequence.next();
        }
        assert_eq!(sequence.next(), 31 << 3);
        assert_eq!(sequence.next(), 1 << 3);
    }

    #[test]
    fn colour_packets_split_at_20_and_40_leds() {
        let mut sequence = Sequence::default();
        let colors: Vec<Rgb> = (0..48u8).map(|i| Rgb::new(i, 100 + i, 200)).collect();
        let packets = lighting_packets(&mut sequence, &colors);

        assert_eq!(packets.len(), 3);
        assert_eq!(packets[0][..3], [0x00, 0x3F, (1 << 3) | 0b100]);
        assert_eq!(packets[1][2], (2 << 3) | 0b101);
        assert_eq!(packets[2][2], (3 << 3) | 0b110);

        // B G R order, LED 0 first
        assert_eq!(packets[0][3..6], [200, 100, 0]);
        // LED 19 is the last of the first packet, LED 20 the first of the next
        assert_eq!(packets[0][60..63], [200, 119, 19]);
        assert_eq!(packets[1][3..6], [200, 120, 20]);
        // LED 47 is the 8th of the last packet; the rest is zero
        assert_eq!(packets[2][24..27], [200, 147, 47]);
        assert!(packets[2][27..64].iter().all(|&byte| byte == 0));

        for packet in &packets {
            assert_eq!(packet[64], pec(&packet[2..64]));
        }
    }

    #[test]
    fn only_the_cpu_block_goes_out_in_one_packet() {
        let mut sequence = Sequence::default();
        let packets = lighting_packets(&mut sequence, &[Rgb::new(1, 2, 3); 16]);

        assert_eq!(packets.len(), 1);
        assert_eq!(packets[0][3..6], [3, 2, 1]);
        assert_eq!(packets[0][48..51], [3, 2, 1]);
        assert!(packets[0][51..64].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn first_set_colors_sends_the_configuration_packets() {
        let mut device = device(0x0C18);
        device.set_colors(&[Rgb::new(9, 8, 7); 16]).unwrap();

        let writes = &device.port.writes;
        assert_eq!(writes.len(), 4);
        assert!(writes.iter().all(|packet| packet.len() == PACKET_SIZE));
        assert_eq!(device.port.reads, 3);
        assert_eq!(writes[0][2], (1 << 3) | 0b001);
        assert_eq!(writes[0][3..64], MAGIC_1);
        assert_eq!(writes[1][2], (2 << 3) | 0b010);
        assert_eq!(writes[1][3..64], MAGIC_2);
        assert_eq!(writes[2][2], (3 << 3) | 0b011);
        assert_eq!(writes[2][3..64], MAGIC_3);
        assert_eq!(writes[3][2], (4 << 3) | 0b100);
        assert_eq!(writes[3][3..6], [7, 8, 9]);

        // Only colours from now on, the sequence goes on
        device.set_colors(&[Rgb::BLACK; 16]).unwrap();
        assert_eq!(device.port.writes.len(), 5);
        assert_eq!(device.port.writes[4][2], (5 << 3) | 0b100);
        assert_eq!(device.port.reads, 3);
    }

    #[test]
    fn wrong_colour_count_is_rejected_without_writing() {
        let mut device = device(0x0C18);
        assert!(device.set_colors(&[Rgb::WHITE; 15]).is_err());
        assert!(device.port.writes.is_empty());
    }

    #[test]
    fn fan_header_is_resizable_where_it_exists() {
        let mut device = device(0x0C18);
        assert_eq!(device.info().zones.len(), 2);
        assert_eq!(device.info().led_count(), 16);

        device.resize_zone(1, 32).unwrap();
        assert_eq!(device.info().led_count(), 48);
        assert!(device.resize_zone(1, 33).is_err());
        assert!(device.resize_zone(0, 8).is_err());
        assert!(device.resize_zone(2, 8).is_err());

        device.set_colors(&[Rgb::WHITE; 48]).unwrap();
        // 3 configuration packets and 3 colour packets
        assert_eq!(device.port.writes.len(), 6);

        let mut elite = self::device(0x0C35);
        assert_eq!(elite.info().zones.len(), 1);
        assert!(elite.resize_zone(1, 8).is_err());
    }

    #[test]
    fn direct_is_the_only_mode() {
        use crate::mode::{check_modes, ColorMode, ModeFlags};

        for product_id in [0x0C18, 0x0C35] {
            let device = device(product_id);
            let modes = device.modes();

            assert!(check_modes(&modes).is_empty());
            assert_eq!(modes.len(), 1);
            assert_eq!(modes[0].name, "Direct");
            assert_eq!(modes[0].value, 0);
            assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
            assert!(device.zone_modes(0).is_empty());
        }
    }

    #[test]
    fn direct_mode_sends_what_set_colors_sends() {
        let colors: Vec<Rgb> = (0..16u8).map(|i| Rgb::new(i, 2 * i, 3 * i)).collect();

        let mut by_mode = device(0x0C18);
        let settings = by_mode.modes()[0].settings(&Default::default());
        by_mode.set_mode(0, &settings, &colors).unwrap();

        let mut by_colors = device(0x0C18);
        by_colors.set_colors(&colors).unwrap();

        assert_eq!(by_mode.port.writes, by_colors.port.writes);
        assert_eq!(by_mode.port.writes.len(), 4);
        assert!(by_mode.set_mode(1, &settings, &colors).is_err());
        assert!(by_mode.set_zone_mode(0, 0, &settings, &colors).is_err());
    }

    #[test]
    fn registrations_match_openrgb() {
        assert_eq!(MODELS.len(), 13);

        let mut ids: Vec<u16> = MODELS.iter().map(|model| model.product_id).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 13);

        let without_fan: Vec<u16> = MODELS
            .iter()
            .filter(|model| !model.rgb_fan)
            .map(|model| model.product_id)
            .collect();
        assert_eq!(without_fan, [0x0C35, 0x0C36, 0x0C37, 0x0C40, 0x0C41]);

        assert!(model_of(&node(0x0C2D, "/dev/hidraw1")).is_some());
        assert!(model_of(&node(0x0C1A, "/dev/hidraw1")).is_none());

        let mut other = node(0x0C18, "/dev/hidraw1");
        other.vendor_id = 0x1234;
        assert!(model_of(&other).is_none());
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let controller = OpenRgbController {
            name: "Corsair Hydro H100i Platinum".into(),
            vendor: "Corsair".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::new(1, 2, 3); 20],
            zones: vec![
                crate::openrgb::OpenRgbZone {
                    name: "CPU Block".into(),
                    leds_count: 16,
                    leds_min: 16,
                    leds_max: 16,
                },
                crate::openrgb::OpenRgbZone {
                    name: "Corsair Fan Header".into(),
                    leds_count: 4,
                    leds_min: 0,
                    leds_max: 32,
                },
            ],
            ..OpenRgbController::default()
        };

        let nodes = [node(0x0C18, "/dev/hidraw3")];
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:1b1c:0c18:ABCDEF");
        assert_eq!(config.name, "Corsair Hydro H100i Platinum");
        assert_eq!(config.zone_sizes, [16, 4]);
        assert_eq!(config.colors.len(), 20);

        assert!(import_with(&controller, &[node(0x0C18, "/dev/hidraw4")]).is_none());
        let mut foreign = controller.clone();
        foreign.description = "something else".into();
        assert!(import_with(&foreign, &nodes).is_none());
    }
}
