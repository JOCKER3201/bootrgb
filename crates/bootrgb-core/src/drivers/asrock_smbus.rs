// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! The ARGB colour order register (0x35) is not written by
//! [`Device::set_colors`]; only the Polychrome v1 "ARGB Header Config" mode
//! (below) writes it.
//!
//! # Modes
//!
//! The firmware effects are OpenRGB's modes, with its names, order, values,
//! flags and speed ranges (every mode is "automatic save": the controller
//! stores each update itself). The mode register 0x30 selects the mode and
//! the colour/speed data goes to the register of the mode's own value, as
//! in `SetMode()` and `SetColorsAndSpeed()` of the three controllers:
//!
//! - ASR RGB (8 modes: Off, Static, Breathing, Strobe, Spectrum Cycle,
//!   Random, Music, Wave): mode register, LED select 0, then R, G, B and/or
//!   the speed (Breathing/Strobe/Spectrum Cycle: R, G, B, speed;
//!   Random/Wave: speed; Static/Music: R, G, B; Off: nothing).
//! - Polychrome v1 (16 modes): per zone the sequence of the static colour
//!   path with the mode value in place of 0x11 (Spring to Water take R, G,
//!   B, speed; Random, Wave and Rainbow only the speed; Music R, G, B; Off
//!   only the three selecting writes). OpenRGB's constant for "Meteor" is
//!   not offered as a mode, so it is not listed here either. The last mode,
//!   "ARGB Header Config", is a hack of OpenRGB that is not an effect: its
//!   direction sets the ARGB colour order (Left = RGB, Right = GRB, register
//!   0x35) and its speed sets the number of LEDs of the addressable header
//!   (1 to 100, register 0x33 with read-back, like [`Device::resize_zone`]).
//!   OpenRGB reads the colour order while building the controller; bootrgb
//!   does not add that read to detection, so the mode starts with Left and
//!   with the header size detected at start-up. The colour order of the
//!   hardware is therefore only known to the user. Once the controller kept
//!   the new size, the addressable header zone of `info().zones` shows it, as
//!   after `resize_zone`, and [`Device::modes`] lists the mode with that size
//!   as its default speed (the mode list is rebuilt, the same list otherwise).
//!   The mode rewrites configuration the firmware keeps (the zone size table,
//!   register 0x33, and the colour order, register 0x35), so it is
//!   `AUTOMATIC_SAVE` like every mode of these controllers: the boot path
//!   leaves it alone and `bootrgb set-mode` needs `--force` to send it.
//! - Polychrome v2 (14 modes): the mode register, then (everything but
//!   Off and Static) the speed to the mode's own register, then per LED the
//!   select and colour writes, except for Off, Spectrum Cycle and Rainbow.
//!   The zero-length write to register 0x32 of `SetMode()` is omitted for
//!   the reason given above.
//!
//! The per-LED colours are sent for every mode, as `DeviceUpdateLEDs()`
//! does, even where the effect ignores them. These controllers have no
//! zone-specific modes and no "Direct" mode, and nothing is ever saved by a
//! separate command.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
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

const MODE_OFF: u8 = 0x10;
const MODE_STATIC: u8 = 0x11;
/// Polychrome v1: ARGB colour order (0 = RGB, 1 = GRB).
const REG_ARGB_GRB: u8 = 0x35;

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

/// Effects of the ASR RGB and Polychrome v1 controllers that take the
/// colour and the speed (R, G, B, speed).
const ASR_V1_COLOR_SPEED_MODES: [u8; 3] = [0x12, 0x13, 0x14];
/// Polychrome v1 modes of the addressable header (Spring to Water) that
/// also take R, G, B, speed.
const V1_HEADER_MODES: std::ops::RangeInclusive<u8> = 0x19..=0x1F;
/// ASR RGB and Polychrome v1 "Random" and "Wave" (speed only).
const ASR_RANDOM: u8 = 0x15;
const ASR_WAVE: u8 = 0x18;
/// Polychrome v1 "Rainbow" (speed only).
const V1_RAINBOW: u8 = 0x20;
/// Polychrome v2 modes that need no LED select and colour writes.
const V2_SPECTRUM_CYCLE: u8 = 0x14;
const V2_RAINBOW: u8 = 0x1E;

/// OpenRGB's `ARGB Header Config` mode of Polychrome v1.
const V1_ARGB_CONFIG_NAME: &str = "ARGB Header Config";

/// A row of a mode table: name, value, speed as (slowest, fastest,
/// default), and whether the mode takes per-LED colours.
type ModeRow = (&'static str, u8, Option<(u32, u32, u32)>, bool);

/// `RGBController_ASRockASRRGBSMBus` (all speeds 5, 0, 3).
const ASR_MODES: [ModeRow; 8] = [
    ("Off", 0x10, None, false),
    ("Static", 0x11, None, true),
    ("Breathing", 0x12, Some((0x05, 0x00, 0x03)), true),
    ("Strobe", 0x13, Some((0x05, 0x00, 0x03)), true),
    ("Spectrum Cycle", 0x14, Some((0x05, 0x00, 0x03)), false),
    ("Random", 0x15, Some((0x05, 0x00, 0x03)), false),
    ("Music", 0x17, None, true),
    ("Wave", 0x18, Some((0x05, 0x00, 0x03)), false),
];

/// `RGBController_ASRockPolychromeV1SMBus`, without "ARGB Header Config".
const V1_MODES: [ModeRow; 15] = [
    ("Off", 0x10, None, false),
    ("Static", 0x11, None, true),
    ("Breathing", 0x12, Some((0x0A, 0x02, 0x02)), true),
    ("Strobe", 0x13, Some((0xA0, 0x05, 0x14)), true),
    ("Spectrum Cycle", 0x14, Some((0xA0, 0x0A, 0x14)), true),
    ("Random", 0x15, Some((0xA0, 0x05, 0x28)), false),
    ("Music", 0x17, None, false),
    ("Wave", 0x18, Some((0x06, 0x01, 0x02)), false),
    ("Spring", 0x19, Some((0x20, 0x02, 0x04)), true),
    ("Stack", 0x1B, Some((0x20, 0x02, 0x04)), true),
    ("Cram", 0x1C, Some((0x20, 0x02, 0x04)), true),
    ("Scan", 0x1D, Some((0x20, 0x02, 0x0A)), true),
    ("Neon", 0x1E, Some((0x20, 0x02, 0x20)), true),
    ("Water", 0x1F, Some((0x20, 0x02, 0x0A)), true),
    ("Rainbow", 0x20, Some((0x12, 0x01, 0x0A)), false),
];

/// `RGBController_ASRockPolychromeV2SMBus`.
const V2_MODES: [ModeRow; 14] = [
    ("Off", 0x10, None, false),
    ("Static", 0x11, None, true),
    ("Breathing", 0x12, Some((0x0A, 0x02, 0x06)), true),
    ("Strobe", 0x13, Some((0xA0, 0x05, 0x4D)), true),
    ("Spectrum Cycle", 0x14, Some((0xA0, 0x0A, 0x50)), false),
    ("Random", 0x15, Some((0xA0, 0x05, 0x4D)), false),
    ("Wave", 0x17, Some((0x06, 0x01, 0x03)), false),
    ("Spring", 0x18, Some((0x20, 0x02, 0x11)), false),
    ("Stack", 0x19, Some((0x20, 0x02, 0x11)), false),
    ("Cram", 0x1A, Some((0x20, 0x02, 0x11)), false),
    ("Scan", 0x1B, Some((0x20, 0x02, 0x11)), false),
    ("Neon", 0x1C, Some((0x20, 0x02, 0x11)), false),
    ("Water", 0x1D, Some((0x20, 0x02, 0x11)), false),
    ("Rainbow", 0x1E, Some((0x12, 0x02, 0x08)), false),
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

/// The modes of a board: OpenRGB's list for the firmware family, every
/// one marked "automatic save". `counts` are the zone sizes read during
/// detection; the Polychrome v1 "ARGB Header Config" mode starts with the
/// header size among them.
fn mode_list(family: Family, counts: &[u8; ZONE_COUNT]) -> Vec<ModeInfo> {
    let rows: &[ModeRow] = match family {
        Family::AsrLed => &ASR_MODES,
        Family::PolychromeV1 => &V1_MODES,
        Family::PolychromeV2 => &V2_MODES,
    };

    let mut modes: Vec<ModeInfo> = rows
        .iter()
        .map(|&(name, value, speed, per_led)| {
            let mut mode =
                ModeInfo::new(name, u32::from(value)).with_flags(ModeFlags::AUTOMATIC_SAVE);

            if let Some((slowest, fastest, default)) = speed {
                mode = mode.with_speed(slowest, fastest, default);
            }

            if per_led {
                mode = mode.with_per_led_colors();
            }

            mode
        })
        .collect();

    if family == Family::PolychromeV1 {
        // OpenRGB starts with the size the controller reported (which can
        // be 0 or more than the header takes) and the colour order it read
        let size = u32::from(counts[ZONE_ADDRESSABLE]).clamp(1, ADDRESSABLE_MAX as u32);

        modes.push(
            ModeInfo::new(V1_ARGB_CONFIG_NAME, u32::from(REG_ARGB_GRB))
                .with_speed(1, ADDRESSABLE_MAX as u32, size)
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
                .with_flags(ModeFlags::AUTOMATIC_SAVE),
        );
    }

    modes
}

/// The register data that follows the colour select in `SetColorsAndSpeed()`
/// of ASR RGB and Polychrome v1: R, G, B and/or speed, in the mode's own
/// register; empty for Off.
fn effect_data(family: Family, mode: u8, speed: u8, color: Rgb) -> Vec<u8> {
    let [r, g, b] = rgb_bytes(color);

    let color_speed = ASR_V1_COLOR_SPEED_MODES.contains(&mode)
        || (family == Family::PolychromeV1 && V1_HEADER_MODES.contains(&mode));
    let speed_only = match family {
        Family::PolychromeV1 => matches!(mode, ASR_RANDOM | ASR_WAVE | V1_RAINBOW),
        _ => matches!(mode, ASR_RANDOM | ASR_WAVE),
    };

    if mode == MODE_OFF {
        Vec::new()
    } else if color_speed {
        vec![r, g, b, speed]
    } else if speed_only {
        vec![speed]
    } else {
        vec![r, g, b]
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

/// ASR RGB `SetMode()` and `DeviceUpdateLEDs()`: the mode, LED 0 and the
/// mode's data.
fn write_asr_led_mode(port: &mut dyn Port, mode: u8, speed: u8, color: Rgb) -> io::Result<()> {
    write_step(port, REG_MODE, &[mode])?;

    if mode != MODE_OFF {
        write_step(port, REG_SELECT, &[0])?;
    }

    let data = effect_data(Family::AsrLed, mode, speed, color);

    if data.is_empty() {
        Ok(())
    } else {
        write_step(port, mode, &data)
    }
}

/// Polychrome v1 `DeviceUpdateMode()`: every zone gets the mode and its
/// colour.
fn write_polychrome_v1_mode(
    port: &mut dyn Port,
    zones: &[u8],
    mode: u8,
    speed: u8,
    colors: &[Rgb],
) -> io::Result<()> {
    for (&zone, &color) in zones.iter().zip(colors) {
        write_step(port, REG_SET_ALL, &[0])?;
        write_step(port, REG_SELECT, &[zone])?;
        write_step(port, REG_MODE, &[mode])?;

        if mode != MODE_OFF {
            write_step(port, REG_SELECT, &[zone])?;
        }

        let data = effect_data(Family::PolychromeV1, mode, speed, color);

        if !data.is_empty() {
            write_step(port, mode, &data)?;
        }
    }

    Ok(())
}

/// Polychrome v2 `SetMode()` and `DeviceUpdateLEDs()`: the mode, its speed
/// (all but Off and Static), then one select and colour write per LED
/// unless the effect brings its own colours.
fn write_polychrome_v2_mode(
    port: &mut dyn Port,
    selects: &[u8],
    mode: u8,
    speed: u8,
    colors: &[Rgb],
) -> io::Result<()> {
    write_step(port, REG_MODE, &[mode])?;

    if mode != MODE_OFF && mode != MODE_STATIC {
        write_step(port, mode, &[speed])?;
    }

    if matches!(mode, MODE_OFF | V2_SPECTRUM_CYCLE | V2_RAINBOW) {
        return Ok(());
    }

    for (&select, &color) in selects.iter().zip(colors) {
        write_step(port, REG_SELECT, &[select])?;
        write_step(port, REG_V2_COLOR, &rgb_bytes(color))?;
    }

    Ok(())
}

/// Runs a mode of the board's family; `colors` holds one colour per LED.
fn write_effect(
    port: &mut dyn Port,
    layout: &Layout,
    info: &DeviceInfo,
    mode: u8,
    speed: u8,
    colors: &[Rgb],
) -> io::Result<()> {
    match layout {
        Layout::AsrLed => write_asr_led_mode(port, mode, speed, colors[0]),
        Layout::V1 { zones, .. } => {
            // One colour per zone: the first LED of the zone
            let zone_colors: Vec<Rgb> = (0..zones.len())
                .map(|zone| colors[info.zone_offset(zone)])
                .collect();
            write_polychrome_v1_mode(port, zones, mode, speed, &zone_colors)
        }
        Layout::V2 { selects } => write_polychrome_v2_mode(port, selects, mode, speed, colors),
    }
}

/// Polychrome v1 `SetARGBColorOrder()`: 1 = GRB, 0 = RGB. OpenRGB then reads
/// the register back for its log only, which is left out.
fn write_argb_order(port: &mut dyn Port, grb: bool) -> io::Result<()> {
    port.write_block(REG_ARGB_GRB, &[u8::from(grb)])
}

/// Polychrome v1 "ARGB Header Config": the colour order, then the header
/// size. `counts` follows the size written.
fn write_argb_config(
    port: &mut dyn Port,
    counts: &mut [u8; ZONE_COUNT],
    grb: bool,
    size: u8,
) -> io::Result<()> {
    write_argb_order(port, grb)?;
    write_argb_size(port, counts, size)?;
    counts[ZONE_ADDRESSABLE] = size;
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

/// Polychrome v1: shows the addressable header size the controller keeps
/// (`counts` in the layout) in the zone list, as `resize_zone` does, and in
/// the default speed of "ARGB Header Config", which stands for that size.
fn sync_addressable_size(layout: &Layout, info: &mut DeviceInfo, modes: &mut Vec<ModeInfo>) {
    let Layout::V1 { zones, counts } = layout else {
        return;
    };

    if let Some(zone) = zones
        .iter()
        .position(|&zone| usize::from(zone) == ZONE_ADDRESSABLE)
    {
        info.zones[zone].led_count = usize::from(counts[ZONE_ADDRESSABLE]);
    }

    *modes = mode_list(Family::PolychromeV1, counts);
}

/// The Polychrome v1 "ARGB Header Config" mode: writes the colour order and
/// the header size (see [`write_argb_config`]) and, once the controller
/// kept them, brings the zone list and the mode list up to date.
fn apply_argb_config(
    port: &mut dyn Port,
    layout: &mut Layout,
    info: &mut DeviceInfo,
    modes: &mut Vec<ModeInfo>,
    grb: bool,
    size: u8,
) -> io::Result<()> {
    if let Layout::V1 { counts, .. } = layout {
        write_argb_config(port, counts, grb, size)?;
    }

    sync_addressable_size(layout, info, modes);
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
            modes: mode_list(family, &counts),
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
    /// The mode list, fixed at detection.
    modes: Vec<ModeInfo>,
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

        let result = write_effect(&mut port, &self.layout, &self.info, MODE_STATIC, 0, colors);

        result.map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.modes.clone()
    }

    /// OpenRGB's `DeviceUpdateMode()`. Every mode is saved by the
    /// controller itself (automatic save); no separate save is sent.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let name = mode.name.clone();
        let value = mode.value;

        let argb_config =
            value == u32::from(REG_ARGB_GRB) && matches!(self.layout, Layout::V1 { .. });

        if !argb_config && colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        if argb_config {
            let mut bus = smbus::lock(&self.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };

            return apply_argb_config(
                &mut port,
                &mut self.layout,
                &mut self.info,
                &mut self.modes,
                settings.direction == Direction::Right,
                settings.speed as u8,
            )
            .map_err(|err| Error::io(format!("setting `{name}` on {}", self.info.name), err));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_effect(
            &mut port,
            &self.layout,
            &self.info,
            value as u8,
            settings.speed as u8,
            colors,
        )
        .map_err(|err| Error::io(format!("setting mode `{name}` on {}", self.info.name), err))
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
        sync_addressable_size(&self.layout, &mut self.info, &mut self.modes);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};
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
        write_asr_led_mode(&mut fake, MODE_STATIC, 0, Rgb::new(1, 2, 3)).unwrap();
        assert_eq!(
            fake.writes(),
            [(0x30, vec![0x11]), (0x31, vec![0]), (0x11, vec![1, 2, 3]),]
        );
        assert_eq!(fake.pauses, 3);
    }

    #[test]
    fn writes_the_polychrome_v1_sequence() {
        let mut fake = Fake::default();
        write_polychrome_v1_mode(
            &mut fake,
            &[0, 5],
            MODE_STATIC,
            0,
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
        write_polychrome_v2_mode(
            &mut fake,
            &[0, 0x19],
            MODE_STATIC,
            0,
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
        write_asr_led_mode(&mut fake, MODE_STATIC, 0, Rgb::WHITE).unwrap();
        write_polychrome_v1_mode(&mut fake, &[0, 1, 5], MODE_STATIC, 0, &[Rgb::WHITE; 3]).unwrap();
        write_polychrome_v2_mode(&mut fake, &[0, 1, 0x19], MODE_STATIC, 0, &[Rgb::WHITE; 3])
            .unwrap();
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
            modes: mode_list(family, &counts),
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

    fn mode_index(modes: &[ModeInfo], name: &str) -> usize {
        crate::mode::find_mode(modes, name).expect("mode exists")
    }

    fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    #[test]
    fn mode_lists_follow_openrgb() {
        let asr = mode_list(Family::AsrLed, &[0; 6]);
        let v1 = mode_list(Family::PolychromeV1, &[1, 1, 1, 1, 1, 30]);
        let v2 = mode_list(Family::PolychromeV2, &[1, 1, 1, 1, 1, 1]);

        for modes in [&asr, &v1, &v2] {
            assert!(check_modes(modes).is_empty(), "{:?}", check_modes(modes));
            assert!(modes.iter().all(ModeInfo::saves_automatically));
            assert!(modes.iter().all(|mode| mode.value <= 0xFF));
        }

        assert_eq!(asr.len() + v1.len() + v2.len(), 8 + 16 + 14);
        assert_eq!(
            names(&asr),
            [
                "Off",
                "Static",
                "Breathing",
                "Strobe",
                "Spectrum Cycle",
                "Random",
                "Music",
                "Wave"
            ]
        );
        assert_eq!(
            names(&v1),
            [
                "Off",
                "Static",
                "Breathing",
                "Strobe",
                "Spectrum Cycle",
                "Random",
                "Music",
                "Wave",
                "Spring",
                "Stack",
                "Cram",
                "Scan",
                "Neon",
                "Water",
                "Rainbow",
                "ARGB Header Config"
            ]
        );
        assert_eq!(
            names(&v2),
            [
                "Off",
                "Static",
                "Breathing",
                "Strobe",
                "Spectrum Cycle",
                "Random",
                "Wave",
                "Spring",
                "Stack",
                "Cram",
                "Scan",
                "Neon",
                "Water",
                "Rainbow"
            ]
        );

        // Values and ranges
        let wave = &asr[mode_index(&asr, "Wave")];
        assert_eq!(wave.value, 0x18);
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (5, 0, 3)
        );
        assert_eq!(wave.defaults.color_mode, ColorMode::None);

        let strobe = &v1[mode_index(&v1, "Strobe")];
        assert_eq!(strobe.value, 0x13);
        assert_eq!(
            (strobe.speed_min, strobe.speed_max, strobe.defaults.speed),
            (0xA0, 0x05, 0x14)
        );
        assert_eq!(strobe.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(v1[mode_index(&v1, "Stack")].value, 0x1B);
        assert_eq!(v1[mode_index(&v1, "Rainbow")].value, 0x20);
        // Polychrome v1 "Music" has neither speed nor colours
        let music = &v1[mode_index(&v1, "Music")];
        assert_eq!(music.value, 0x17);
        assert_eq!(music.flags, ModeFlags::AUTOMATIC_SAVE);

        let rainbow = &v2[mode_index(&v2, "Rainbow")];
        assert_eq!(rainbow.value, 0x1E);
        assert_eq!(
            (rainbow.speed_min, rainbow.speed_max, rainbow.defaults.speed),
            (0x12, 0x02, 0x08)
        );
        assert_eq!(v2[mode_index(&v2, "Wave")].value, 0x17);
        assert_eq!(v2[mode_index(&v2, "Spectrum Cycle")].defaults.speed, 0x50);
        assert!(v2[mode_index(&v2, "Static")].has(ModeFlags::PER_LED_COLOR));
        assert!(!v2[mode_index(&v2, "Spring")].has(ModeFlags::PER_LED_COLOR));
    }

    #[test]
    fn argb_header_config_mode_describes_the_header() {
        let modes = mode_list(Family::PolychromeV1, &[1, 0, 0, 0, 0, 30]);
        let config = &modes[mode_index(&modes, "ARGB Header Config")];

        assert_eq!(config.value, 0x35);
        assert_eq!(
            config.flags,
            ModeFlags::SPEED | ModeFlags::DIRECTION_LR | ModeFlags::AUTOMATIC_SAVE
        );
        assert_eq!(
            (config.speed_min, config.speed_max, config.defaults.speed),
            (1, 100, 30)
        );
        assert_eq!(config.defaults.direction, Direction::Left);
        assert_eq!(config.defaults.color_mode, ColorMode::None);

        // A header size outside 1..=100 is brought into the range
        for (reported, shown) in [(0, 1), (200, 100)] {
            let modes = mode_list(Family::PolychromeV1, &[1, 0, 0, 0, 0, reported]);
            assert!(check_modes(&modes).is_empty());
            assert_eq!(modes.last().unwrap().defaults.speed, shown);
        }
    }

    #[test]
    fn asr_led_modes_send_the_openrgb_bytes() {
        let color = Rgb::new(1, 2, 3);
        let sent = |mode: u8, speed: u8| {
            let mut fake = Fake::default();
            write_asr_led_mode(&mut fake, mode, speed, color).unwrap();
            fake.writes()
        };

        // Breathing, Strobe, Spectrum Cycle: R, G, B, speed
        assert_eq!(
            sent(0x12, 4),
            [
                (0x30, vec![0x12]),
                (0x31, vec![0]),
                (0x12, vec![1, 2, 3, 4])
            ]
        );
        assert_eq!(sent(0x14, 0)[2], (0x14, vec![1, 2, 3, 0]));
        // Random and Wave: the speed only
        assert_eq!(
            sent(0x15, 5),
            [(0x30, vec![0x15]), (0x31, vec![0]), (0x15, vec![5])]
        );
        assert_eq!(sent(0x18, 2)[2], (0x18, vec![2]));
        // Static and Music: R, G, B
        assert_eq!(sent(0x17, 0)[2], (0x17, vec![1, 2, 3]));
        assert_eq!(sent(0x11, 0)[2], (0x11, vec![1, 2, 3]));
        // Off: the mode register and nothing else
        assert_eq!(sent(0x10, 0), [(0x30, vec![0x10])]);

        // Static is the colour path of `set_colors`
        let mut fake = Fake::default();
        write_asr_led_mode(&mut fake, MODE_STATIC, 0, color).unwrap();
        assert_eq!(fake.writes(), sent(0x11, 0));
    }

    #[test]
    fn polychrome_v1_modes_send_the_openrgb_bytes() {
        let colors = [Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)];
        let sent = |mode: u8, speed: u8| {
            let mut fake = Fake::default();
            write_polychrome_v1_mode(&mut fake, &[0, 5], mode, speed, &colors).unwrap();
            fake.writes()
        };

        // Spectrum Cycle (R, G, B, speed), zone by zone
        assert_eq!(
            sent(0x14, 0x20),
            [
                (0x32, vec![0]),
                (0x31, vec![0]),
                (0x30, vec![0x14]),
                (0x31, vec![0]),
                (0x14, vec![10, 20, 30, 0x20]),
                (0x32, vec![0]),
                (0x31, vec![5]),
                (0x30, vec![0x14]),
                (0x31, vec![5]),
                (0x14, vec![40, 50, 60, 0x20]),
            ]
        );
        // Header effects take R, G, B, speed; Rainbow, Wave and Random only the speed
        assert_eq!(sent(0x1F, 9)[4], (0x1F, vec![10, 20, 30, 9]));
        assert_eq!(sent(0x20, 7)[4], (0x20, vec![7]));
        assert_eq!(sent(0x18, 2)[4], (0x18, vec![2]));
        assert_eq!(sent(0x15, 0x28)[4], (0x15, vec![0x28]));
        // Music: R, G, B
        assert_eq!(sent(0x17, 0)[4], (0x17, vec![10, 20, 30]));
        // Off: the three selecting writes of each zone
        assert_eq!(
            sent(0x10, 0),
            [
                (0x32, vec![0]),
                (0x31, vec![0]),
                (0x30, vec![0x10]),
                (0x32, vec![0]),
                (0x31, vec![5]),
                (0x30, vec![0x10]),
            ]
        );

        // Static is the colour path of `set_colors`
        let mut fake = Fake::default();
        write_polychrome_v1_mode(&mut fake, &[0, 5], MODE_STATIC, 0, &colors).unwrap();
        assert_eq!(fake.writes(), sent(0x11, 0));
    }

    #[test]
    fn polychrome_v2_modes_send_the_openrgb_bytes() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let sent = |mode: u8, speed: u8| {
            let mut fake = Fake::default();
            write_polychrome_v2_mode(&mut fake, &[0, 0x19], mode, speed, &colors).unwrap();
            assert!(fake.writes().iter().all(|(_, bytes)| !bytes.is_empty()));
            fake.writes()
        };

        // Breathing: mode, speed to the mode register, then every LED
        assert_eq!(
            sent(0x12, 0x06),
            [
                (0x30, vec![0x12]),
                (0x12, vec![0x06]),
                (0x31, vec![0]),
                (0x34, vec![1, 2, 3]),
                (0x31, vec![0x19]),
                (0x34, vec![4, 5, 6]),
            ]
        );
        // Effects that bring their own colours write no LEDs
        assert_eq!(sent(0x14, 0x50), [(0x30, vec![0x14]), (0x14, vec![0x50])]);
        assert_eq!(sent(0x1E, 0x08), [(0x30, vec![0x1E]), (0x1E, vec![0x08])]);
        assert_eq!(sent(0x10, 0), [(0x30, vec![0x10])]);
        // Wave and Neon: speed, then the LEDs
        assert_eq!(sent(0x17, 3)[..2], [(0x30, vec![0x17]), (0x17, vec![3])]);
        assert_eq!(sent(0x1C, 0x11).len(), 6);

        // Static is the colour path of `set_colors`
        let mut fake = Fake::default();
        write_polychrome_v2_mode(&mut fake, &[0, 0x19], MODE_STATIC, 0, &colors).unwrap();
        assert_eq!(fake.writes(), sent(0x11, 0));
    }

    #[test]
    fn modes_never_write_the_zone_size_or_order_registers() {
        // Only "ARGB Header Config" does that
        for family in [Family::AsrLed, Family::PolychromeV1, Family::PolychromeV2] {
            for mode in mode_list(family, &[1; 6]) {
                if mode.name == V1_ARGB_CONFIG_NAME {
                    continue;
                }

                let value = mode.value as u8;
                let mut fake = Fake::default();
                write_asr_led_mode(&mut fake, value, 1, Rgb::WHITE).unwrap();
                write_polychrome_v1_mode(&mut fake, &[0, 5], value, 1, &[Rgb::WHITE; 2]).unwrap();
                write_polychrome_v2_mode(&mut fake, &[0, 1], value, 1, &[Rgb::WHITE; 2]).unwrap();

                assert!(fake
                    .writes()
                    .iter()
                    .all(|(register, _)| register != &0x33 && register != &0x35));
            }
        }
    }

    #[test]
    fn argb_header_config_writes_the_order_and_the_size() {
        let mut counts = [1, 0, 0, 0, 0, 30];
        let mut fake = Fake::with(&[]);
        fake.echo = true;

        write_argb_config(&mut fake, &mut counts, true, 60).unwrap();
        assert_eq!(
            fake.writes(),
            [(0x35, vec![1]), (0x33, vec![1, 0, 0, 0, 0, 60])]
        );
        assert_eq!(counts[ZONE_ADDRESSABLE], 60);

        // RGB order, and a controller that keeps the old size is reported
        let mut counts = [1, 0, 0, 0, 0, 30];
        let mut fake = Fake::with(&[(0x33, &[1, 0, 0, 0, 0, 30])]);
        assert!(write_argb_config(&mut fake, &mut counts, false, 60).is_err());
        assert_eq!(fake.writes()[0], (0x35, vec![0]));
        assert_eq!(counts[ZONE_ADDRESSABLE], 30);
    }

    #[test]
    fn argb_header_config_updates_the_zone_and_the_mode_list() {
        let mut board = offline_board(Family::PolychromeV1, [1, 0, 0, 0, 0, 30]);
        let header = board.info.zones.len() - 1;
        let config = mode_index(&board.modes, V1_ARGB_CONFIG_NAME);

        assert_eq!(board.info.zones[header].led_count, 30);
        assert_eq!(board.modes[config].defaults.speed, 30);

        let mut fake = Fake::with(&[]);
        fake.echo = true;
        apply_argb_config(
            &mut fake,
            &mut board.layout,
            &mut board.info,
            &mut board.modes,
            true,
            60,
        )
        .unwrap();

        // The controller got the order and the size table ...
        assert_eq!(
            fake.writes(),
            [(0x35, vec![1]), (0x33, vec![1, 0, 0, 0, 0, 60])]
        );
        // ... and the device reports the new size like after resize_zone
        assert_eq!(board.info.zones[header].led_count, 60);
        assert_eq!(board.info.led_count(), 61);
        assert_eq!(board.modes()[config].defaults.speed, 60);
        assert_eq!(
            board.modes().len(),
            mode_list(Family::PolychromeV1, &[1, 0, 0, 0, 0, 60]).len()
        );

        // The mode keeps what the firmware stores: boot leaves it alone
        assert!(board.modes()[config].saves_automatically());

        // A controller that keeps the old size leaves everything as it was
        let mut board = offline_board(Family::PolychromeV1, [1, 0, 0, 0, 0, 30]);
        let mut fake = Fake::with(&[(0x33, &[1, 0, 0, 0, 0, 30])]);
        assert!(apply_argb_config(
            &mut fake,
            &mut board.layout,
            &mut board.info,
            &mut board.modes,
            false,
            60
        )
        .is_err());
        assert_eq!(board.info.zones[header].led_count, 30);
        assert_eq!(board.modes[config].defaults.speed, 30);
    }

    #[test]
    fn resizing_the_header_updates_the_mode_list_too() {
        let mut board = offline_board(Family::PolychromeV1, [1, 0, 0, 0, 0, 30]);
        let config = mode_index(&board.modes, V1_ARGB_CONFIG_NAME);

        if let Layout::V1 { counts, .. } = &mut board.layout {
            counts[ZONE_ADDRESSABLE] = 12;
        }
        sync_addressable_size(&board.layout, &mut board.info, &mut board.modes);

        assert_eq!(board.info.zones[1].led_count, 12);
        assert_eq!(board.modes[config].defaults.speed, 12);

        // Other families have no such mode or zone and stay as they are
        let mut v2 = offline_board(Family::PolychromeV2, [1, 0, 0, 0, 0, 30]);
        let before = (v2.info.clone(), v2.modes.clone());
        sync_addressable_size(&v2.layout, &mut v2.info, &mut v2.modes);
        assert_eq!((v2.info, v2.modes), before);
    }

    #[test]
    fn argb_header_config_is_automatic_save_like_every_mode() {
        let modes = mode_list(Family::PolychromeV1, &[1, 0, 0, 0, 0, 30]);

        assert!(modes.iter().all(ModeInfo::saves_automatically));
    }

    /// The board is not built with a usable bus in tests, so this runs what
    /// `set_mode` and `set_colors` run, `write_effect` on one port. The
    /// controller keeps no host-side state: the colour path selects the
    /// Static mode (register 0x30 = 0x11) itself.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for (family, counts) in [
            (Family::AsrLed, [0; ZONE_COUNT]),
            (Family::PolychromeV1, [1, 0, 0, 0, 0, 3]),
            (Family::PolychromeV2, [1, 0, 0, 0, 0, 3]),
        ] {
            let board = offline_board(family, counts);
            let colors = vec![Rgb::new(1, 2, 3); board.info.led_count()];

            let mut fresh = Fake::default();
            write_effect(
                &mut fresh,
                &board.layout,
                &board.info,
                MODE_STATIC,
                0,
                &colors,
            )
            .unwrap();
            assert!(fresh.writes().contains(&(REG_MODE, vec![MODE_STATIC])));

            for mode in board
                .modes
                .iter()
                .filter(|mode| mode.value as u8 != MODE_STATIC)
            {
                if mode.name == V1_ARGB_CONFIG_NAME {
                    continue;
                }

                let mut fake = Fake::default();
                write_effect(
                    &mut fake,
                    &board.layout,
                    &board.info,
                    mode.value as u8,
                    mode.defaults.speed as u8,
                    &colors,
                )
                .unwrap();
                let before = fake.ops.len();

                write_effect(
                    &mut fake,
                    &board.layout,
                    &board.info,
                    MODE_STATIC,
                    0,
                    &colors,
                )
                .unwrap();
                assert_eq!(
                    fake.ops[before..],
                    fresh.ops[..],
                    "{family:?} after {}",
                    mode.name
                );
            }
        }
    }

    #[test]
    fn effects_use_the_first_led_of_each_polychrome_v1_zone() {
        let (layout, zones) = layout_for(Family::PolychromeV1, &[1, 0, 0, 0, 0, 3]);
        let info = DeviceInfo {
            id: "smbus:test:0x6a".into(),
            name: "ASRock Test".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Motherboard,
            location: String::new(),
            driver: "asrock_smbus".into(),
            zones,
        };
        let colors = [
            Rgb::new(1, 1, 1),
            Rgb::new(2, 2, 2),
            Rgb::new(3, 3, 3),
            Rgb::new(4, 4, 4),
        ];
        let mut fake = Fake::default();
        write_effect(&mut fake, &layout, &info, 0x12, 2, &colors).unwrap();

        assert_eq!(fake.writes()[4], (0x12, vec![1, 1, 1, 2]));
        assert_eq!(fake.writes()[9], (0x12, vec![2, 2, 2, 2]));
        assert_eq!(fake.writes().len(), 10);
    }

    #[test]
    fn set_mode_checks_its_arguments_before_touching_the_bus() {
        let mut v1 = offline_board(Family::PolychromeV1, [1, 0, 0, 0, 0, 30]);
        let modes = v1.modes();
        assert_eq!(modes.len(), 16);

        let settings = modes[1].defaults.clone();
        assert!(v1.set_mode(16, &settings, &[Rgb::WHITE; 31]).is_err());
        // Colours are one per LED (here 1 + 30)
        assert!(v1.set_mode(1, &settings, &[Rgb::WHITE]).is_err());

        let mut asr = offline_board(Family::AsrLed, [0; 6]);
        assert_eq!(asr.modes().len(), 8);
        assert!(asr.set_mode(1, &settings, &[]).is_err());
    }
}
