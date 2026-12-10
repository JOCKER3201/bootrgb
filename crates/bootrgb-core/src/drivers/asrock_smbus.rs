//! ASRock motherboard RGB controllers on the chipset SMBus: "ASR RGB"
//! (firmware 1.x), Polychrome v1 (firmware 2.x) and Polychrome v2
//! (firmware 3.x).
//!
//! Ported from OpenRGB's `ASRockSMBusController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detector, the three register maps and their write sequences.
//!
//! Detection (OpenRGB `REGISTER_I2C_DETECTOR`, address 0x6A):
//!
//! 1. The adapter must be a motherboard SMBus (`IF_MOBO_SMBUS`) whose PCI
//!    subsystem vendor is ASRock (0x1849).
//! 2. A zero-length "quick write" must be acknowledged at 0x6A. This is the
//!    only write detection performs; it carries no data.
//! 3. The firmware register 0x00 is read as an SMBus block that must be
//!    exactly two bytes (major, minor). The major number picks the family:
//!    1 = ASR RGB, 2 = Polychrome v1, 3 = Polychrome v2; anything else (or
//!    an unreadable register) is not ours.
//! 4. For Polychrome the six zone sizes are read from register 0x33 (a
//!    six-byte block, otherwise all zones are treated as absent).
//!
//! Everything after step 2 only reads. OpenRGB additionally walks every
//! Polychrome v1 zone at construction time (writes the zone select register
//! and reads back the zone's mode and colour) to remember the active mode;
//! bootrgb always sets the Static mode itself, so that walk is not needed
//! and is skipped.
//!
//! Colours are written like OpenRGB's "Static" mode, because these
//! controllers have no direct mode:
//!
//! - ASR RGB: register 0x30 = 0x11 (Static), LED select 0x31 = 0, colour
//!   register 0x11 = R, G, B.
//! - Polychrome v1: per zone, 0x32 = 0 ("set all" off), 0x31 = zone,
//!   0x30 = 0x11, then 0x31 = zone and 0x11 = R, G, B. The addressable
//!   header takes one colour for the whole header: the first LED of its
//!   zone is used, the others are ignored.
//! - Polychrome v2: 0x30 = 0x11, then for every LED 0x31 = LED index and
//!   0x34 = R, G, B. OpenRGB uses the running LED index over all zones as
//!   the index, except for the addressable header which is always 0x19.
//!   OpenRGB also writes a zero-length block to register 0x32 here; the
//!   Linux SMBus drivers reject zero-length block writes, so that write
//!   never reaches the wire and is not repeated.
//!
//! These controllers store every update themselves; OpenRGB marks all of
//! their modes "automatic save", and there is no way to avoid it. bootrgb
//! never sends any separate save command, but the firmware may keep the last
//! colour across power cycles and each [`Device::set_colors`] call is a
//! write to its storage. The zone size register (0x33) is written only by
//! [`Device::resize_zone`] (Polychrome v1 addressable header), never by
//! [`Device::set_colors`].
//!
//! The ARGB colour order register (0x35) of Polychrome v1/v2 is not
//! exposed: the Device interface has no setting for it.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x6A;

const SUBSYSTEM_VENDOR_ASROCK: u16 = 0x1849;

const REG_FIRMWARE_VERSION: u8 = 0x00;
const REG_MODE: u8 = 0x30;
/// LED select (ASR RGB, Polychrome v2) or zone select (Polychrome v1).
const REG_SELECT: u8 = 0x31;
/// Polychrome v1 "set all" register; 0 = only the selected zone.
const REG_SET_ALL: u8 = 0x32;
/// Polychrome v1 zone sizes / Polychrome v2 LED configuration.
const REG_ZONE_CONFIG: u8 = 0x33;
/// Polychrome v2 colour register.
const REG_V2_COLOR: u8 = 0x34;

const MODE_STATIC: u8 = 0x11;

/// Zones the Polychrome controllers report.
const ZONE_COUNT: usize = 6;
/// Index of the addressable header among them.
const ZONE_ADDRESSABLE: usize = 5;
const ADDRESSABLE_MAX: usize = 100;
/// LED select value of the addressable header on Polychrome v2.
const V2_ADDRESSABLE_LED: u8 = 0x19;

const V1_ZONE_NAMES: [&str; ZONE_COUNT] = [
    "RGB LED 1 Header",
    "RGB LED 2 Header",
    "PCH",
    "IO Cover",
    "Audio",
    "Addressable Header",
];

const V2_ZONE_NAMES: [&str; ZONE_COUNT] = [
    "RGB LED 1 Header",
    "RGB LED 2 Header",
    "Audio",
    "PCH",
    "IO Cover",
    "Addressable Header",
];

/// Pause OpenRGB leaves between register writes.
const WRITE_DELAY: Duration = Duration::from_millis(1);

const VENDOR: &str = "ASRock";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsrockSmbus)]
}

/// The three firmware families.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Family {
    AsrLed,
    PolychromeV1,
    PolychromeV2,
}

impl Family {
    /// OpenRGB switches on the major firmware number.
    fn from_firmware(version: u16) -> Option<Family> {
        match version >> 8 {
            1 => Some(Family::AsrLed),
            2 => Some(Family::PolychromeV1),
            3 => Some(Family::PolychromeV2),
            _ => None,
        }
    }

    /// OpenRGB's controller description, used to map imported profiles.
    fn description(self) -> &'static str {
        match self {
            Family::AsrLed => "ASRock ASR RGB LED Device",
            Family::PolychromeV1 => "ASRock Polychrome v1 Device",
            Family::PolychromeV2 => "ASRock Polychrome v2 Device",
        }
    }

    fn from_description(description: &str) -> Option<Family> {
        [Family::AsrLed, Family::PolychromeV1, Family::PolychromeV2]
            .into_iter()
            .find(|family| family.description() == description)
    }
}

/// The register accesses the driver needs, so the detection and write
/// logic can be tested without hardware.
trait Port {
    fn quick_write(&mut self) -> io::Result<()>;
    fn read_block(&mut self, register: u8) -> io::Result<Vec<u8>>;
    fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()>;
    fn pause(&mut self);
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn quick_write(&mut self) -> io::Result<()> {
        self.bus.write_quick(self.address, false)
    }

    fn read_block(&mut self, register: u8) -> io::Result<Vec<u8>> {
        self.bus.read_block_data(self.address, register)
    }

    fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()> {
        self.bus.write_block_data(self.address, register, bytes)
    }

    fn pause(&mut self) {
        thread::sleep(WRITE_DELAY);
    }
}

/// OpenRGB `GetFirmwareVersion`: the two-byte block as `major << 8 | minor`;
/// 0 when the block is not exactly two bytes long.
fn firmware_version(port: &mut dyn Port) -> u16 {
    match port.read_block(REG_FIRMWARE_VERSION) {
        Ok(block) if block.len() == 2 => u16::from(block[0]) << 8 | u16::from(block[1]),
        _ => 0,
    }
}

/// What detection found at the address.
fn identify(port: &mut dyn Port) -> Option<(Family, u16)> {
    port.quick_write().ok()?;
    let version = firmware_version(port);
    Some((Family::from_firmware(version)?, version))
}

/// OpenRGB `ReadLEDConfiguration`: the six zone sizes, all zero unless the
/// block has exactly six bytes.
fn zone_counts(port: &mut dyn Port) -> [u8; ZONE_COUNT] {
    match port.read_block(REG_ZONE_CONFIG) {
        Ok(block) if block.len() == ZONE_COUNT => {
            let mut counts = [0; ZONE_COUNT];
            counts.copy_from_slice(&block);
            counts
        }
        _ => [0; ZONE_COUNT],
    }
}

/// How a board's LEDs map to registers.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Layout {
    /// One LED.
    AsrLed,
    /// One LED per zone; `zones` holds the zone index of each, `counts` the
    /// sizes last read from (or written to) the controller.
    V1 {
        zones: Vec<u8>,
        counts: [u8; ZONE_COUNT],
    },
    /// `selects` holds the LED select value of every LED.
    V2 { selects: Vec<u8> },
}

/// The zones and register mapping of a board from its zone sizes.
fn layout_for(family: Family, counts: &[u8; ZONE_COUNT]) -> (Layout, Vec<ZoneInfo>) {
    match family {
        Family::AsrLed => (Layout::AsrLed, vec![ZoneInfo::fixed("Motherboard", 1)]),
        Family::PolychromeV1 => {
            let mut zones = Vec::new();
            let mut infos = Vec::new();

            for (index, &count) in counts.iter().enumerate() {
                if count == 0 {
                    continue;
                }

                zones.push(index as u8);
                infos.push(if index == ZONE_ADDRESSABLE {
                    let size = usize::from(count).clamp(1, ADDRESSABLE_MAX);
                    ZoneInfo::resizable(V1_ZONE_NAMES[index], size, 1, ADDRESSABLE_MAX)
                } else {
                    ZoneInfo::fixed(V1_ZONE_NAMES[index], 1)
                });
            }

            (
                Layout::V1 {
                    zones,
                    counts: *counts,
                },
                infos,
            )
        }
        Family::PolychromeV2 => {
            let mut selects: Vec<u8> = Vec::new();
            let mut infos = Vec::new();

            for (index, &count) in counts.iter().enumerate() {
                if count == 0 {
                    continue;
                }

                if index == ZONE_ADDRESSABLE {
                    selects.push(V2_ADDRESSABLE_LED);
                    infos.push(ZoneInfo::fixed(V2_ZONE_NAMES[index], 1));
                } else {
                    for _ in 0..count {
                        // OpenRGB passes the running LED index (truncated
                        // to a byte) as the select value
                        selects.push(selects.len() as u8);
                    }

                    infos.push(ZoneInfo::fixed(V2_ZONE_NAMES[index], usize::from(count)));
                }
            }

            (Layout::V2 { selects }, infos)
        }
    }
}

fn write_step(port: &mut dyn Port, register: u8, bytes: &[u8]) -> io::Result<()> {
    port.write_block(register, bytes)?;
    port.pause();
    Ok(())
}

fn rgb_bytes(color: Rgb) -> [u8; 3] {
    [color.r, color.g, color.b]
}

/// ASR RGB: Static mode, LED 0, one colour.
fn write_asr_led(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    write_step(port, REG_MODE, &[MODE_STATIC])?;
    write_step(port, REG_SELECT, &[0])?;
    write_step(port, MODE_STATIC, &rgb_bytes(color))
}

/// Polychrome v1: every zone gets Static mode and its colour.
fn write_polychrome_v1(port: &mut dyn Port, zones: &[u8], colors: &[Rgb]) -> io::Result<()> {
    for (&zone, &color) in zones.iter().zip(colors) {
        write_step(port, REG_SET_ALL, &[0])?;
        write_step(port, REG_SELECT, &[zone])?;
        write_step(port, REG_MODE, &[MODE_STATIC])?;

        write_step(port, REG_SELECT, &[zone])?;
        write_step(port, MODE_STATIC, &rgb_bytes(color))?;
    }

    Ok(())
}

/// Polychrome v2: Static mode, then one select and colour write per LED.
fn write_polychrome_v2(port: &mut dyn Port, selects: &[u8], colors: &[Rgb]) -> io::Result<()> {
    write_step(port, REG_MODE, &[MODE_STATIC])?;

    for (&select, &color) in selects.iter().zip(colors) {
        write_step(port, REG_SELECT, &[select])?;
        write_step(port, REG_V2_COLOR, &rgb_bytes(color))?;
    }

    Ok(())
}

/// OpenRGB `SetARGBSize`: writes all six zone sizes with a new addressable
/// header size and reads them back; they must match.
fn write_argb_size(port: &mut dyn Port, counts: &[u8; ZONE_COUNT], size: u8) -> io::Result<()> {
    let mut wanted = *counts;
    wanted[ZONE_ADDRESSABLE] = size;

    port.write_block(REG_ZONE_CONFIG, &wanted)?;

    let readback = port.read_block(REG_ZONE_CONFIG)?;

    if readback != wanted {
        return Err(io::Error::other(
            "the controller did not keep the new zone sizes",
        ));
    }

    Ok(())
}

struct AsrockSmbus;

impl AsrockSmbus {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        board_name: &str,
    ) -> Option<AsrockBoard> {
        let found = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };
            identify(&mut port)
        };

        let (family, version) = found?;

        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        let counts = match family {
            Family::AsrLed => [0; ZONE_COUNT],
            Family::PolychromeV1 | Family::PolychromeV2 => {
                let mut bus = smbus::lock(&adapter.bus);
                let mut port = BusPort {
                    bus: &mut bus,
                    address: ADDRESS,
                };
                zone_counts(&mut port)
            }
        };

        let (layout, zones) = layout_for(family, &counts);

        if zones.is_empty() {
            ctx.log(format!(
                "{} address 0x{ADDRESS:02x}: {} reports no LED zones, skipping",
                adapter.info.name,
                family.description()
            ));
            return None;
        }

        let name = if board_name.is_empty() {
            VENDOR.to_string()
        } else {
            format!("{VENDOR} {board_name}")
        };

        let info = DeviceInfo {
            id: id::smbus(&adapter.info, ADDRESS),
            name,
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Motherboard,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}, firmware {}.{}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                version >> 8,
                version & 0xFF
            ),
            driver: self.name().to_string(),
            zones,
        };

        Some(AsrockBoard {
            info,
            bus: adapter.bus.clone(),
            layout,
        })
    }
}

impl Driver for AsrockSmbus {
    fn name(&self) -> &'static str {
        "asrock_smbus"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let board_name = ctx.dmi().board_name.clone();
        let mut found: Vec<Box<dyn Device>> = Vec::new();

        for adapter in adapters.iter().filter(|adapter| {
            adapter.info.is_mobo_smbus()
                && adapter.info.pci_subsystem_vendor == SUBSYSTEM_VENDOR_ASROCK
        }) {
            if let Some(board) = self.detect_on(ctx, adapter, &board_name) {
                found.push(Box::new(board));
            }
        }

        found
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        Family::from_description(&controller.description)?;

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            controller.name.clone(),
            colors,
        ))
    }
}

/// A detected motherboard controller.
struct AsrockBoard {
    info: DeviceInfo,
    bus: SharedBus,
    layout: Layout,
}

impl Device for AsrockBoard {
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

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        let result = match &self.layout {
            Layout::AsrLed => write_asr_led(&mut port, colors[0]),
            Layout::V1 { zones, .. } => {
                // One colour per zone: the first LED of the zone
                let zone_colors: Vec<Rgb> = (0..zones.len())
                    .map(|zone| colors[self.info.zone_offset(zone)])
                    .collect();
                write_polychrome_v1(&mut port, zones, &zone_colors)
            }
            Layout::V2 { selects } => write_polychrome_v2(&mut port, selects, colors),
        };

        result.map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    /// Polychrome v1 only: sets the number of LEDs the addressable header
    /// drives (1 to 100). This writes the controller's zone size register
    /// and verifies it by reading it back. The header still shows a single
    /// colour: the first LED of the zone.
    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Layout::V1 { zones, counts } = &mut self.layout else {
            return Err(Error::unsupported(format!(
                "{}: zones cannot be resized",
                self.info.name
            )));
        };

        if zones.get(zone) != Some(&(ZONE_ADDRESSABLE as u8)) {
            return Err(Error::unsupported(format!(
                "{}: only the addressable header can be resized",
                self.info.name
            )));
        }

        if !(1..=ADDRESSABLE_MAX).contains(&leds) {
            return Err(Error::config(format!(
                "{}: the addressable header takes 1 to {ADDRESSABLE_MAX} LEDs, not {leds}",
                self.info.name
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_argb_size(&mut port, counts, leds as u8).map_err(|err| {
            Error::io(
                format!("resizing the addressable header of {}", self.info.name),
                err,
            )
        })?;

        counts[ZONE_ADDRESSABLE] = leds as u8;
        self.info.zones[zone].led_count = leds;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashMap;

    #[derive(Debug, PartialEq, Eq)]
    enum Op {
        Quick,
        Read(u8),
        Write(u8, Vec<u8>),
    }

    #[derive(Default)]
    struct Fake {
        quick_ok: bool,
        registers: HashMap<u8, Vec<u8>>,
        /// Writes become readable (a cooperative controller).
        echo: bool,
        ops: Vec<Op>,
        pauses: usize,
    }

    impl Fake {
        fn with(registers: &[(u8, &[u8])]) -> Fake {
            Fake {
                quick_ok: true,
                registers: registers
                    .iter()
                    .map(|&(register, bytes)| (register, bytes.to_vec()))
                    .collect(),
                ..Fake::default()
            }
        }

        fn writes(&self) -> Vec<(u8, Vec<u8>)> {
            self.ops
                .iter()
                .filter_map(|op| match op {
                    Op::Write(register, bytes) => Some((*register, bytes.clone())),
                    _ => None,
                })
                .collect()
        }
    }

    impl Port for Fake {
        fn quick_write(&mut self) -> io::Result<()> {
            self.ops.push(Op::Quick);

            if self.quick_ok {
                Ok(())
            } else {
                Err(io::Error::other("no ack"))
            }
        }

        fn read_block(&mut self, register: u8) -> io::Result<Vec<u8>> {
            self.ops.push(Op::Read(register));
            self.registers
                .get(&register)
                .cloned()
                .ok_or_else(|| io::Error::other("nak"))
        }

        fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()> {
            self.ops.push(Op::Write(register, bytes.to_vec()));

            if self.echo {
                self.registers.insert(register, bytes.to_vec());
            }

            Ok(())
        }

        fn pause(&mut self) {
            self.pauses += 1;
        }
    }

    #[test]
    fn firmware_selects_the_family() {
        assert_eq!(Family::from_firmware(0x0105), Some(Family::AsrLed));
        assert_eq!(Family::from_firmware(0x0200), Some(Family::PolychromeV1));
        assert_eq!(Family::from_firmware(0x0312), Some(Family::PolychromeV2));
        assert_eq!(Family::from_firmware(0x0000), None);
        assert_eq!(Family::from_firmware(0x0401), None);
    }

    #[test]
    fn identification_reads_a_two_byte_version() {
        let mut fake = Fake::with(&[(0x00, &[3, 7])]);
        assert_eq!(identify(&mut fake), Some((Family::PolychromeV2, 0x0307)));
        // Only a quick write and the version read
        assert_eq!(fake.ops, [Op::Quick, Op::Read(0x00)]);

        // A device that sends a longer block is not one of ours
        let mut fake = Fake::with(&[(0x00, &[3, 7, 0])]);
        assert_eq!(identify(&mut fake), None);

        // A single byte neither
        let mut fake = Fake::with(&[(0x00, &[3])]);
        assert_eq!(identify(&mut fake), None);

        // No acknowledge: the version is not even read
        let mut fake = Fake::with(&[(0x00, &[3, 7])]);
        fake.quick_ok = false;
        assert_eq!(identify(&mut fake), None);
        assert_eq!(fake.ops, [Op::Quick]);

        // Unknown major number
        let mut fake = Fake::with(&[(0x00, &[9, 0])]);
        assert_eq!(identify(&mut fake), None);

        // Unreadable register
        let mut fake = Fake::with(&[]);
        assert_eq!(identify(&mut fake), None);
    }

    #[test]
    fn zone_counts_need_a_six_byte_block() {
        let mut fake = Fake::with(&[(0x33, &[1, 1, 2, 0, 1, 30])]);
        assert_eq!(zone_counts(&mut fake), [1, 1, 2, 0, 1, 30]);

        let mut fake = Fake::with(&[(0x33, &[1, 1, 2])]);
        assert_eq!(zone_counts(&mut fake), [0; 6]);

        let mut fake = Fake::with(&[]);
        assert_eq!(zone_counts(&mut fake), [0; 6]);
    }

    #[test]
    fn asr_led_has_one_zone() {
        let (layout, zones) = layout_for(Family::AsrLed, &[0; 6]);
        assert_eq!(layout, Layout::AsrLed);
        assert_eq!(zones, [ZoneInfo::fixed("Motherboard", 1)]);
    }

    #[test]
    fn polychrome_v1_layout_skips_empty_zones() {
        let (layout, zones) = layout_for(Family::PolychromeV1, &[1, 0, 1, 1, 0, 30]);
        assert_eq!(
            layout,
            Layout::V1 {
                zones: vec![0, 2, 3, 5],
                counts: [1, 0, 1, 1, 0, 30],
            }
        );
        assert_eq!(
            zones,
            [
                ZoneInfo::fixed("RGB LED 1 Header", 1),
                ZoneInfo::fixed("PCH", 1),
                ZoneInfo::fixed("IO Cover", 1),
                ZoneInfo::resizable("Addressable Header", 30, 1, 100),
            ]
        );

        // Sizes beyond the header's maximum are clamped
        let (_, zones) = layout_for(Family::PolychromeV1, &[0, 0, 0, 0, 0, 200]);
        assert_eq!(zones[0].led_count, 100);
    }

    #[test]
    fn polychrome_v2_layout_numbers_the_leds() {
        let (layout, zones) = layout_for(Family::PolychromeV2, &[1, 1, 2, 0, 1, 12]);
        assert_eq!(
            layout,
            Layout::V2 {
                selects: vec![0, 1, 2, 3, 4, 0x19],
            }
        );
        assert_eq!(
            zones,
            [
                ZoneInfo::fixed("RGB LED 1 Header", 1),
                ZoneInfo::fixed("RGB LED 2 Header", 1),
                ZoneInfo::fixed("Audio", 2),
                ZoneInfo::fixed("IO Cover", 1),
                ZoneInfo::fixed("Addressable Header", 1),
            ]
        );
        assert_eq!(zones.iter().map(|zone| zone.led_count).sum::<usize>(), 6);
    }

    #[test]
    fn writes_the_asr_led_sequence() {
        let mut fake = Fake::default();
        write_asr_led(&mut fake, Rgb::new(1, 2, 3)).unwrap();
        assert_eq!(
            fake.writes(),
            [(0x30, vec![0x11]), (0x31, vec![0]), (0x11, vec![1, 2, 3]),]
        );
        assert_eq!(fake.pauses, 3);
    }

    #[test]
    fn writes_the_polychrome_v1_sequence() {
        let mut fake = Fake::default();
        write_polychrome_v1(
            &mut fake,
            &[0, 5],
            &[Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)],
        )
        .unwrap();
        assert_eq!(
            fake.writes(),
            [
                (0x32, vec![0]),
                (0x31, vec![0]),
                (0x30, vec![0x11]),
                (0x31, vec![0]),
                (0x11, vec![10, 20, 30]),
                (0x32, vec![0]),
                (0x31, vec![5]),
                (0x30, vec![0x11]),
                (0x31, vec![5]),
                (0x11, vec![40, 50, 60]),
            ]
        );
    }

    #[test]
    fn writes_the_polychrome_v2_sequence() {
        let mut fake = Fake::default();
        write_polychrome_v2(
            &mut fake,
            &[0, 0x19],
            &[Rgb::new(1, 1, 1), Rgb::new(2, 3, 4)],
        )
        .unwrap();
        assert_eq!(
            fake.writes(),
            [
                (0x30, vec![0x11]),
                (0x31, vec![0]),
                (0x34, vec![1, 1, 1]),
                (0x31, vec![0x19]),
                (0x34, vec![2, 3, 4]),
            ]
        );
        // No zero-length block write ever reaches the port
        assert!(fake.writes().iter().all(|(_, bytes)| !bytes.is_empty()));
    }

    #[test]
    fn never_writes_the_save_or_color_order_registers() {
        let mut fake = Fake::default();
        write_asr_led(&mut fake, Rgb::WHITE).unwrap();
        write_polychrome_v1(&mut fake, &[0, 1, 5], &[Rgb::WHITE; 3]).unwrap();
        write_polychrome_v2(&mut fake, &[0, 1, 0x19], &[Rgb::WHITE; 3]).unwrap();
        assert!(fake
            .writes()
            .iter()
            .all(|(register, _)| register != &0x33 && register != &0x35));
    }

    #[test]
    fn resizing_validates_by_reading_back() {
        let counts = [1, 1, 1, 1, 1, 30];

        let mut fake = Fake::with(&[]);
        fake.echo = true;
        write_argb_size(&mut fake, &counts, 60).unwrap();
        assert_eq!(fake.writes(), [(0x33, vec![1, 1, 1, 1, 1, 60])]);

        // A controller that keeps the old sizes is reported
        let mut fake = Fake::with(&[(0x33, &[1, 1, 1, 1, 1, 30])]);
        assert!(write_argb_size(&mut fake, &counts, 60).is_err());
    }

    /// A board over a bus that cannot be used; enough for argument
    /// validation that fails before any bus access.
    fn offline_board(family: Family, counts: [u8; 6]) -> AsrockBoard {
        let (layout, zones) = layout_for(family, &counts);

        AsrockBoard {
            info: DeviceInfo {
                id: "smbus:test:0x6a".into(),
                name: "ASRock Test".into(),
                vendor: VENDOR.into(),
                kind: DeviceKind::Motherboard,
                location: String::new(),
                driver: "asrock_smbus".into(),
                zones,
            },
            bus: std::sync::Arc::new(std::sync::Mutex::new(
                Bus::open(std::path::Path::new("/dev/null"), false)
                    .expect("/dev/null opens for reading and writing"),
            )),
            layout,
        }
    }

    #[test]
    fn resize_arguments_are_checked_before_touching_the_bus() {
        let mut v1 = offline_board(Family::PolychromeV1, [1, 0, 0, 0, 0, 30]);
        assert!(v1.resize_zone(0, 0).is_err());
        assert!(v1.resize_zone(0, 101).is_err());
        // Zone 0 of this board is the RGB header zone
        assert!(v1.resize_zone(1, 10).is_err());
        assert_eq!(v1.info.zones[1].led_count, 30);

        let mut v2 = offline_board(Family::PolychromeV2, [1, 0, 0, 0, 0, 30]);
        assert!(v2.resize_zone(1, 10).is_err());
        assert!(v2.set_colors(&[Rgb::WHITE]).is_err());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [
            {"name": "ASRock X870E Taichi", "vendor": "ASRock",
             "description": "ASRock Polychrome v2 Device", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Static"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-1), address 0x6A",
             "colors": [255, 65280]},
            {"name": "ASRock Radeon RX 7900 XTX Phantom Gaming", "vendor": "ASRock",
             "description": "ASRock GPU RGB Controller",
             "location": "I2C: AMDGPU DM aux hw bus 2 (/dev/i2c-9), address 0x36", "colors": [1]},
            {"name": "Other", "vendor": "Foo", "description": "ASRock Polychrome v2 Device",
             "location": "I2C: x (/dev/i2c-1), address 0x6A", "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(
            devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x6a"
        );
        assert_eq!(devices[0].name, "ASRock X870E Taichi");
        assert_eq!(
            devices[0].colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
        assert_eq!(result.skipped.len(), 2);
    }

    #[test]
    fn descriptions_round_trip() {
        for family in [Family::AsrLed, Family::PolychromeV1, Family::PolychromeV2] {
            assert_eq!(Family::from_description(family.description()), Some(family));
        }

        assert_eq!(Family::from_description("ASRock GPU RGB Controller"), None);
    }
}
