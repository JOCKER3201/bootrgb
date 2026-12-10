// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ENE (ASUS Aura) SMBus RGB controllers on motherboards and graphics
//! cards, plus the register layer the storage variants (ROG Arion, XPG
//! Spectrix S40G, see `ene_storage`) share.
//!
//! Ported from OpenRGB's `ENESMBusController`, `ENESMBusControllerDetect.cpp`
//! and `RGBController_ENESMBus` (release 1.1, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB). The DRAM variant lives in
//! the `ene` module.
//!
//! Detection (all of it read-only; register-pointer writes are the only
//! writes and are needed to read identification registers):
//!
//! - Motherboards (OpenRGB `IF_MOBO_SMBUS`): adapters whose PCI subsystem
//!   vendor is ASUS (0x1043), 0 or 0xFFFF, at 0x40, 0x4E and 0x4F.
//! - Graphics cards: 173 ASUS cards matched on the PCI vendor, device and
//!   subsystem ids of an I2C adapter (see [`gpus`]), at 0x67.
//!
//! A device is accepted when it answers on the address, registers
//! 0xA0-0xAF read back 0-15 (the ENE signature) and 0x1030 does not hold
//! "Micron" (OpenRGB `TestForENESMBusController`).
//!
//! Colours are shown in the controller's direct mode: the per-LED colours go
//! to the direct colour registers (red, blue, green per LED), then the
//! direct flag (0x8020) and the apply register (0x80A0 = 0x01) are written.
//! The "save" value 0xAA that OpenRGB sends for "Save to device" is never
//! written. Every colour write sends the direct flag, with no cached state,
//! so colours end a mode set before them by this process or by an earlier
//! one (OpenRGB's "Direct" mode is the same `SetDirect(true)`; the mode
//! register keeps the effect underneath the direct colours).
//!
//! Lighting modes (shared with the DRAM driver `ene` and the storage
//! controllers in `ene_storage`): OpenRGB's ten `RGBController_ENESMBus`
//! modes, plus "Double Fade" (mode 14) on AUDA0-E6K5-0101 DRAM controllers
//! whose configuration table lists the DRAM 3 channel (0x0E). Setting a
//! mode writes the mode (0x8021), speed (0x8022) and direction (0x8023)
//! registers, apply, the direct flag cleared, apply, and for per-LED colours
//! the effect colour registers (0x8010 or 0x8160) followed by apply, the
//! way `DeviceUpdateMode` and `DeviceUpdateLEDs` do. Random colours select
//! the spectrum-cycle variants of Breathing, Chase Fade and Chase (6, 8,
//! 10). The apply register only ever receives 0x01; OpenRGB's "Save to
//! device" (`DeviceSaveMode`, 0xAA) is not ported, and its optional
//! `MODE_FLAG_MANUAL_SAVE` is dropped. Reading the running mode back
//! (`GetDeviceMode`) is not ported either.
//!
//! Differences from OpenRGB, all on the safe side:
//!
//! - A controller whose version string is not in OpenRGB's table, or that
//!   reports no LEDs, is skipped. OpenRGB still registers motherboard and
//!   GPU controllers then (with a zero LED count) and would act on a
//!   garbage config table.
//! - Failed register reads abort the identification. OpenRGB reads 0xFF
//!   instead and carries on.
//! - On DIMM buses the core refuses 0x48-0x57 unless the SPD data of the
//!   bus shows only DDR4 or older memory, so on DDR5 boards (or when the
//!   SPD data cannot be read) a board controller at 0x4E or 0x4F behind a
//!   chipset SMBus is not reachable; only 0x40 is.
//! - Effect colours of a version 1 controller (0x8010) are refused for
//!   more than five LEDs, where OpenRGB would run on into the direct flag
//!   and the control registers behind it (0x8020-0x80A0).
//! - Like OpenRGB's `UpdateLEDs`, only the first `led_count` LEDs of the
//!   controller (config table byte 2, or 3 on the newer GPU controllers)
//!   are written, even if the zone table lists more.

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, AdapterInfo, Bus, SharedBus};

pub mod gpus;

use gpus::{ASUS_SUBSYSTEM_VENDOR, GPUS, GPU_ADDRESS};

const REG_DEVICE_NAME: u16 = 0x1000;
const REG_MICRON_CHECK: u16 = 0x1030;
const REG_CONFIG_TABLE: u16 = 0x1C00;
const REG_COLORS_DIRECT_V1: u16 = 0x8000;
const REG_COLORS_DIRECT_V2: u16 = 0x8100;
const REG_COLORS_EFFECT_V1: u16 = 0x8010;
const REG_COLORS_EFFECT_V2: u16 = 0x8160;
const REG_DIRECT: u16 = 0x8020;
const REG_MODE: u16 = 0x8021;
const REG_SPEED: u16 = 0x8022;
const REG_DIRECTION: u16 = 0x8023;
const REG_APPLY: u16 = 0x80A0;

/// The only value bootrgb writes to the apply register; OpenRGB's save
/// value 0xAA (EEPROM) is never written.
const APPLY_VALUE: u8 = 0x01;

/// `ENE_MODE_*` numbers.
const MODE_OFF: u8 = 0;
const MODE_STATIC: u8 = 1;
const MODE_BREATHING: u8 = 2;
const MODE_FLASHING: u8 = 3;
const MODE_SPECTRUM_CYCLE: u8 = 4;
const MODE_RAINBOW: u8 = 5;
const MODE_SPECTRUM_CYCLE_BREATHING: u8 = 6;
const MODE_CHASE_FADE: u8 = 7;
const MODE_SPECTRUM_CYCLE_CHASE_FADE: u8 = 8;
const MODE_CHASE: u8 = 9;
const MODE_SPECTRUM_CYCLE_CHASE: u8 = 10;
const MODE_RANDOM_FLICKER: u8 = 13;
const MODE_DOUBLE_FADE: u8 = 14;

/// OpenRGB's value of the "Direct" mode, which is not a register value.
const MODE_DIRECT: u32 = 0xFFFF;

/// `ENE_SPEED_*`: the register counts delays, so slowest is the largest.
const SPEED_SLOWEST: u32 = 0x04;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x00;

const DIRECTION_FORWARD: u8 = 0x00;
const DIRECTION_REVERSE: u8 = 0x01;

/// `ENE_LED_CHANNEL_DRAM_3`, the channel that marks Mode 14 support.
const CHANNEL_DRAM_3: u8 = 0x0E;

/// The only controller version OpenRGB checks for Mode 14.
const MODE_14_VERSION: &str = "AUDA0-E6K5-0101";

/// Configuration table: size read, LED count offsets, zone table.
const CONFIG_TABLE_LEN: usize = 64;
const CONFIG_LED_COUNT: usize = 0x02;
const CONFIG_LED_COUNT_0107: usize = 0x03;
/// Per-zone LED counts start here, one byte per zone.
const CONFIG_ZONE_COUNTS: usize = 0x03;
const CONFIG_CHANNEL_V1: usize = 0x13;
const CONFIG_CHANNEL_V2: usize = 0x1B;
/// Number of zones in the configuration table.
const CONFIG_ZONES: usize = 8;

/// Width of the version string; the last byte is forced to NUL.
const VERSION_LEN: usize = 16;

/// SMBus addresses OpenRGB tries for ASUS Aura motherboard controllers.
pub const MOBO_ADDRESSES: [u8; 3] = [0x40, 0x4E, 0x4F];

const SUBSYSTEM_VENDOR_UNKNOWN_A: u16 = 0;
const SUBSYSTEM_VENDOR_UNKNOWN_B: u16 = 0xFFFF;

/// Largest block written over SMBus.
const SMBUS_MAX_BLOCK: usize = 3;

/// Version string OpenRGB fakes for the ROG Arion enclosure.
pub const ROG_ARION_VERSION: &str = "ROG STRIX ARION";

/// Register access to one ENE controller, over whatever transport reaches
/// it.
pub trait Port {
    fn read_register(&mut self, register: u16) -> io::Result<u8>;
    fn write_register(&mut self, register: u16, value: u8) -> io::Result<()>;
    /// Writes consecutive registers starting at `register`; callers never
    /// pass more than [`Port::max_block`] bytes.
    fn write_block(&mut self, register: u16, bytes: &[u8]) -> io::Result<()>;
    fn max_block(&self) -> usize;
}

/// The two plain SMBus reads the identification needs.
pub trait SmbusPort: Port {
    /// OpenRGB: `i2c_smbus_read_byte`, then `i2c_smbus_read_byte_data(0)`
    /// when that fails; true when either succeeds.
    fn answers(&mut self) -> bool;
    fn read_command(&mut self, command: u8) -> io::Result<u8>;
}

/// An ENE controller on an SMBus adapter, with the bus locked.
pub struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl<'a> BusPort<'a> {
    pub fn new(bus: &'a mut Bus, address: u8) -> BusPort<'a> {
        BusPort { bus, address }
    }

    /// The register pointer: high byte first on the wire.
    fn set_register(&mut self, register: u16) -> io::Result<()> {
        self.bus
            .write_word_data(self.address, 0x00, register.swap_bytes())
    }
}

impl Port for BusPort<'_> {
    fn read_register(&mut self, register: u16) -> io::Result<u8> {
        self.set_register(register)?;
        self.bus.read_byte_data(self.address, 0x81)
    }

    fn write_register(&mut self, register: u16, value: u8) -> io::Result<()> {
        self.set_register(register)?;
        self.bus.write_byte_data(self.address, 0x01, value)
    }

    fn write_block(&mut self, register: u16, bytes: &[u8]) -> io::Result<()> {
        self.set_register(register)?;

        if self.bus.write_block_data(self.address, 0x03, bytes).is_ok() {
            return Ok(());
        }

        // Same fallback as OpenRGB: byte by byte through the data register
        for &byte in bytes {
            self.bus.write_byte_data(self.address, 0x01, byte)?;
        }

        Ok(())
    }

    fn max_block(&self) -> usize {
        SMBUS_MAX_BLOCK
    }
}

impl SmbusPort for BusPort<'_> {
    fn answers(&mut self) -> bool {
        self.bus.read_byte(self.address).is_ok()
            || self.bus.read_byte_data(self.address, 0x00).is_ok()
    }

    fn read_command(&mut self, command: u8) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, command)
    }
}

/// True when something answers and registers 0xA0-0xAF read 0-15.
pub fn has_signature(port: &mut dyn SmbusPort) -> bool {
    if !port.answers() {
        return false;
    }

    (0xA0u8..0xB0)
        .all(|command| matches!(port.read_command(command), Ok(value) if value == command - 0xA0))
}

/// Reads a NUL-terminated string of at most `length` bytes.
pub fn read_string(port: &mut dyn Port, register: u16, length: u16) -> io::Result<String> {
    let mut bytes = Vec::with_capacity(usize::from(length));

    for offset in 0..length {
        bytes.push(port.read_register(register + offset)?);
    }

    let end = bytes
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(bytes.len());
    Ok(String::from_utf8_lossy(&bytes[..end]).into_owned())
}

/// Reads the version string; OpenRGB forces the 16th byte to NUL.
pub fn read_version(port: &mut dyn Port) -> io::Result<String> {
    let version = read_string(port, REG_DEVICE_NAME, VERSION_LEN as u16)?;
    Ok(version.chars().take(VERSION_LEN - 1).collect())
}

/// Reads the 64-byte configuration table.
pub fn read_config_table(port: &mut dyn Port) -> io::Result<[u8; CONFIG_TABLE_LEN]> {
    let mut table = [0u8; CONFIG_TABLE_LEN];

    for (offset, byte) in table.iter_mut().enumerate() {
        *byte = port.read_register(REG_CONFIG_TABLE + offset as u16)?;
    }

    Ok(table)
}

/// Direct colour register, zone channel offset and LED-count offset of a
/// version string, from the `ENESMBusController` constructor.
fn version_params(version: &str) -> Option<(u16, usize, usize)> {
    Some(match version {
        "LED-0116" | "DIMM_LED-0102" | "DIMM_LED-0103" | "AUMA0-E8K4-0101" => {
            (REG_COLORS_DIRECT_V1, CONFIG_CHANNEL_V1, CONFIG_LED_COUNT)
        }
        "AUDA0-E6K5-0101" => (REG_COLORS_DIRECT_V2, CONFIG_CHANNEL_V1, CONFIG_LED_COUNT),
        "AUMA0-E6K5-0104" | "AUMA0-E6K5-0105" | "AUMA0-E6K5-0106" | "ROG STRIX ARION" => {
            (REG_COLORS_DIRECT_V2, CONFIG_CHANNEL_V2, CONFIG_LED_COUNT)
        }
        "AUMA0-E6K5-0107" | "AUMA0-E6K5-1110" | "AUMA0-E6K5-1111" | "AUMA0-E6K5-1107"
        | "AUMA0-E6K5-1113" | "AUMA0-E6K5-1114" => (
            REG_COLORS_DIRECT_V2,
            CONFIG_CHANNEL_V2,
            CONFIG_LED_COUNT_0107,
        ),
        "AUMA0-E6K5-0008" => (
            REG_COLORS_DIRECT_V2,
            CONFIG_CHANNEL_V1,
            CONFIG_LED_COUNT_0107,
        ),
        _ => return None,
    })
}

/// Zone name of a channel code (`ENESMBusController::GetChannelName`).
fn channel_name(code: u8) -> &'static str {
    match code {
        0x84 => "Audio",
        0x88 => "Backplate",
        0x85 => "Back I/O",
        0x82 | 0x83 => "Center",
        0x8A | 0x05 | 0x0E => "DRAM",
        0x8B => "PCIe",
        0x86 | 0x91 => "RGB Header",
        0x87 => "RGB Header 2",
        _ => "Unknown",
    }
}

/// Why a controller is not used.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Skip {
    /// The version string is not in OpenRGB's table.
    UnknownVersion(String),
    /// The controller reports no LEDs.
    NoLeds,
}

/// What a controller looks like, derived from its version string and
/// configuration table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layout {
    pub version: String,
    direct_register: u16,
    /// LEDs written to the direct colour registers.
    pub led_count: usize,
    /// Zones as OpenRGB builds them: configuration zones sharing a channel
    /// name are merged, in order of first appearance. LED `n` of the
    /// concatenated zones is hardware LED `n`.
    pub zones: Vec<(String, usize)>,
    /// Whether the controller runs "Double Fade" (mode 14).
    pub supports_mode_14: bool,
}

impl Layout {
    /// Builds the layout from the version string and the 64 configuration
    /// bytes. `single_channel` names every zone "SSD" (ROG Arion).
    pub fn from_table(
        version: &str,
        table: &[u8; CONFIG_TABLE_LEN],
        single_channel: Option<&'static str>,
    ) -> Result<Layout, Skip> {
        let (direct_register, channel_cfg, count_offset) =
            version_params(version).ok_or_else(|| Skip::UnknownVersion(version.to_string()))?;

        let led_count = usize::from(table[count_offset]);
        let mut zones: Vec<(String, usize)> = Vec::new();

        for zone in 0..CONFIG_ZONES {
            let leds = usize::from(table[CONFIG_ZONE_COUNTS + zone]);

            if leds == 0 {
                continue;
            }

            let name = single_channel.unwrap_or_else(|| channel_name(table[channel_cfg + zone]));

            match zones.iter_mut().find(|(existing, _)| existing == name) {
                Some((_, count)) => *count += leds,
                None => zones.push((name.to_string(), leds)),
            }
        }

        if led_count == 0 || zones.is_empty() {
            return Err(Skip::NoLeds);
        }

        let supports_mode_14 =
            mode_14_channels(version).is_some_and(|channels| has_dram_3_channel(&table[channels]));

        Ok(Layout {
            version: version.to_string(),
            direct_register,
            led_count,
            zones,
            supports_mode_14,
        })
    }

    /// The table OpenRGB hard-codes for the ROG Arion enclosure, which
    /// cannot be read: four LEDs in one "SSD" zone.
    pub fn rog_arion() -> Layout {
        let mut table = [0u8; CONFIG_TABLE_LEN];
        table[CONFIG_LED_COUNT] = 4;
        table[CONFIG_ZONE_COUNTS] = 4;

        match Layout::from_table(ROG_ARION_VERSION, &table, Some("SSD")) {
            Ok(layout) => layout,
            Err(_) => unreachable!("the Arion table is valid"),
        }
    }

    /// Zones for the device model.
    pub fn zone_infos(&self) -> Vec<ZoneInfo> {
        self.zones
            .iter()
            .map(|(name, leds)| ZoneInfo::fixed(name.clone(), *leds))
            .collect()
    }

    /// The vendor OpenRGB shows: ENE for DRAM controllers, else ASUS.
    pub fn is_dram_controller(&self) -> bool {
        self.version.contains("DIMM_LED") || self.version.contains("AUDA")
    }

    /// Where the effect colours of this controller go.
    pub fn effect_colors(&self) -> EffectColors {
        EffectColors::new(self.direct_register, self.led_count)
    }
}

/// Result of [`identify`].
#[derive(Debug)]
pub enum Identity {
    /// Nothing ENE-like answers.
    Absent,
    /// An ENE look-alike from Micron.
    Micron,
    Found(Layout),
    Skipped(Skip),
    Failed(io::Error),
}

/// OpenRGB `TestForENESMBusController` plus the controller constructor's
/// reads of the version and configuration table.
pub fn identify(port: &mut dyn SmbusPort) -> Identity {
    if !has_signature(port) {
        return Identity::Absent;
    }

    let result = (|| -> io::Result<Identity> {
        if read_string(port, REG_MICRON_CHECK, 16)? == "Micron" {
            return Ok(Identity::Micron);
        }

        let version = read_version(port)?;
        let table = read_config_table(port)?;

        Ok(match Layout::from_table(&version, &table, None) {
            Ok(layout) => Identity::Found(layout),
            Err(skip) => Identity::Skipped(skip),
        })
    })();

    result.unwrap_or_else(Identity::Failed)
}

/// The colour bytes of `led_count` LEDs, red, blue, green each (the ENE
/// order). Missing colours repeat the last one given.
fn color_bytes(led_count: usize, colors: &[Rgb]) -> Vec<u8> {
    let mut buffer = Vec::with_capacity(led_count * 3);

    for led in 0..led_count {
        let color = colors
            .get(led)
            .or(colors.last())
            .copied()
            .unwrap_or(Rgb::BLACK);

        buffer.extend_from_slice(&[color.r, color.b, color.g]);
    }

    buffer
}

/// Writes `bytes` to consecutive registers from `start`, in blocks of at
/// most [`Port::max_block`] bytes.
fn write_blocks(port: &mut dyn Port, start: u16, bytes: &[u8]) -> io::Result<()> {
    let block = port.max_block().max(1);
    let mut sent = 0usize;

    for chunk in bytes.chunks(block) {
        port.write_block(start + sent as u16, chunk)?;
        sent += chunk.len();
    }

    Ok(())
}

/// Writes the colours to the direct registers and switches the controller
/// to direct mode. Missing colours repeat the last one given.
pub fn write_direct(port: &mut dyn Port, layout: &Layout, colors: &[Rgb]) -> io::Result<()> {
    let buffer = color_bytes(layout.led_count, colors);

    // Colours first, so switching to direct mode shows them at once
    write_blocks(port, layout.direct_register, &buffer)?;

    port.write_register(REG_DIRECT, 1)?;
    port.write_register(REG_APPLY, APPLY_VALUE)
}

/// The configuration table bytes OpenRGB searches for the DRAM 3 channel
/// to decide Mode 14 support: the version 1 channel table of
/// AUDA0-E6K5-0101 controllers, nothing for other versions.
pub fn mode_14_channels(version: &str) -> Option<std::ops::Range<usize>> {
    (version == MODE_14_VERSION).then_some(CONFIG_CHANNEL_V1..CONFIG_CHANNEL_V1 + CONFIG_ZONES)
}

/// Whether the channel bytes of [`mode_14_channels`] list DRAM 3.
pub fn has_dram_3_channel(channels: &[u8]) -> bool {
    channels.contains(&CHANNEL_DRAM_3)
}

/// The lighting modes of an ENE controller, as `RGBController_ENESMBus`
/// lists them (without the optional manual-save flag).
pub fn mode_list(supports_mode_14: bool) -> Vec<ModeInfo> {
    let timed = |name: &str, value: u8| {
        ModeInfo::new(name, value.into()).with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
    };

    let mut modes = vec![
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Off", MODE_OFF.into()),
        ModeInfo::new("Static", MODE_STATIC.into()).with_per_led_colors(),
        timed("Breathing", MODE_BREATHING)
            .with_per_led_colors()
            .with_random_colors(),
        timed("Flashing", MODE_FLASHING).with_per_led_colors(),
        timed("Spectrum Cycle", MODE_SPECTRUM_CYCLE),
        timed("Rainbow", MODE_RAINBOW).with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        timed("Chase Fade", MODE_CHASE_FADE)
            .with_per_led_colors()
            .with_random_colors()
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        timed("Chase", MODE_CHASE)
            .with_per_led_colors()
            .with_random_colors()
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        timed("Random Flicker", MODE_RANDOM_FLICKER),
    ];

    if supports_mode_14 {
        modes.push(timed("Double Fade", MODE_DOUBLE_FADE));
    }

    modes
}

/// Whether `mode` is the "Direct" entry of [`mode_list`], which the
/// devices run through their direct colour path.
pub fn is_direct_mode(mode: &ModeInfo) -> bool {
    mode.value == MODE_DIRECT
}

/// Where a controller keeps its effect colours (OpenRGB `effect_reg`) and
/// how many LEDs it has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EffectColors {
    register: u16,
    led_count: usize,
}

impl EffectColors {
    /// The effect colours that belong to the direct colour register
    /// `direct_register` (0x8000 or 0x8100).
    pub fn new(direct_register: u16, led_count: usize) -> EffectColors {
        let register = if direct_register == REG_COLORS_DIRECT_V1 {
            REG_COLORS_EFFECT_V1
        } else {
            REG_COLORS_EFFECT_V2
        };

        EffectColors {
            register,
            led_count,
        }
    }

    /// Refuses colour blocks that would reach the direct flag and the
    /// control registers (0x8020 and up) behind the version 1 effect
    /// colours.
    fn check(&self) -> io::Result<()> {
        if self.register == REG_COLORS_EFFECT_V1
            && usize::from(self.register) + self.led_count * 3 > usize::from(REG_DIRECT)
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "{} LEDs of effect colours would overwrite the control registers",
                    self.led_count
                ),
            ));
        }

        Ok(())
    }
}

/// Runs a mode of [`mode_list`] other than "Direct": OpenRGB's
/// `DeviceUpdateMode` (`SetMode`, then `SetDirect(false)`), followed for
/// per-LED colours by `DeviceUpdateLEDs` (`SetAllColorsEffect`). Only
/// [`APPLY_VALUE`] is written to the apply register.
pub fn write_mode(
    port: &mut dyn Port,
    mode: &ModeInfo,
    settings: &ModeSettings,
    effect: EffectColors,
    colors: &[Rgb],
) -> io::Result<()> {
    let per_led = settings.color_mode == ColorMode::PerLed;

    if per_led {
        effect.check()?;
    }

    let mut value = u8::try_from(mode.value).map_err(|_| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("`{}` is not a register mode", mode.name),
        )
    })?;

    if settings.color_mode == ColorMode::Random {
        value = match value {
            MODE_CHASE => MODE_SPECTRUM_CYCLE_CHASE,
            MODE_BREATHING => MODE_SPECTRUM_CYCLE_BREATHING,
            MODE_CHASE_FADE => MODE_SPECTRUM_CYCLE_CHASE_FADE,
            other => other,
        };
    }

    // Checked settings are within 0..=4; never anything above the slowest
    let speed = if mode.has_speed() {
        u8::try_from(settings.speed.min(SPEED_SLOWEST)).unwrap_or(0)
    } else {
        0
    };

    let direction = if mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Right {
        DIRECTION_REVERSE
    } else {
        DIRECTION_FORWARD
    };

    // SetMode
    port.write_register(REG_MODE, value)?;
    port.write_register(REG_SPEED, speed)?;
    port.write_register(REG_DIRECTION, direction)?;
    port.write_register(REG_APPLY, APPLY_VALUE)?;

    // SetDirect(false)
    port.write_register(REG_DIRECT, 0)?;
    port.write_register(REG_APPLY, APPLY_VALUE)?;

    if per_led {
        // SetAllColorsEffect
        let bytes = color_bytes(effect.led_count, colors);
        write_blocks(port, effect.register, &bytes)?;
        port.write_register(REG_APPLY, APPLY_VALUE)?;
    }

    Ok(())
}

/// The way to reach a controller; locks or borrows the transport for the
/// duration of one operation.
pub trait Link: Send {
    fn run(&mut self, f: &mut dyn FnMut(&mut dyn Port) -> io::Result<()>) -> io::Result<()>;
}

/// An ENE controller on a shared SMBus adapter.
pub struct SmbusLink {
    pub bus: SharedBus,
    pub address: u8,
}

impl Link for SmbusLink {
    fn run(&mut self, f: &mut dyn FnMut(&mut dyn Port) -> io::Result<()>) -> io::Result<()> {
        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort::new(&mut bus, self.address);
        f(&mut port)
    }
}

/// A detected controller of any transport.
pub struct EneDevice {
    info: DeviceInfo,
    layout: Layout,
    link: Box<dyn Link>,
}

impl EneDevice {
    pub fn new(info: DeviceInfo, layout: Layout, link: Box<dyn Link>) -> EneDevice {
        EneDevice { info, layout, link }
    }
}

impl Device for EneDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let layout = &self.layout;

        self.link
            .run(&mut |port| write_direct(port, layout, colors))
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.layout.supports_mode_14)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.modes().into_iter().nth(index).ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;

        if is_direct_mode(&mode) {
            return self.set_colors(colors);
        }

        let effect = self.layout.effect_colors();

        self.link
            .run(&mut |port| write_mode(port, &mode, settings, effect, colors))
            .map_err(|err| {
                Error::io(
                    format!("setting mode `{}` on {}", mode.name, self.info.name),
                    err,
                )
            })
    }
}

/// The vendor name shown for a controller of `layout`.
fn vendor_of(layout: &Layout) -> &'static str {
    if layout.is_dram_controller() {
        "ENE"
    } else {
        "ASUS"
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EneMotherboard), Box::new(EneGpu)]
}

/// ASUS Aura motherboards (OpenRGB "ASUS Aura SMBus Motherboard").
struct EneMotherboard;

fn mobo_subsystem_ok(adapter: &AdapterInfo) -> bool {
    let vendor = adapter.pci_subsystem_vendor;
    vendor == ASUS_SUBSYSTEM_VENDOR
        || vendor == SUBSYSTEM_VENDOR_UNKNOWN_A
        || vendor == SUBSYSTEM_VENDOR_UNKNOWN_B
}

impl Driver for EneMotherboard {
    fn name(&self) -> &'static str {
        "ene_smbus_motherboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters = ctx.adapters().to_vec();
        let board = ctx.dmi().board_name.trim().to_string();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (index, adapter) in adapters.iter().enumerate() {
            // OpenRGB IF_MOBO_SMBUS and the ASUS subsystem check
            if !adapter.info.is_mobo_smbus() || !mobo_subsystem_ok(&adapter.info) {
                continue;
            }

            // On a DIMM bus 0x4E/0x4F are reachable only once the SPD data
            // shows DDR4 or older memory (no DDR5 PMIC there)
            if adapter.info.is_dram_smbus() {
                ctx.spd(index);
            }

            for address in MOBO_ADDRESSES {
                let identity = {
                    let mut bus = smbus::lock(&adapter.bus);
                    identify(&mut BusPort::new(&mut bus, address))
                };

                thread::sleep(Duration::from_millis(1));

                let layout = match identity {
                    Identity::Absent => continue,
                    Identity::Micron => {
                        ctx.log(format!(
                            "{}: 0x{address:02x} is a Micron device, skipped",
                            adapter.info.name
                        ));
                        continue;
                    }
                    Identity::Skipped(skip) => {
                        ctx.log(format!(
                            "{}: 0x{address:02x} skipped: {}",
                            adapter.info.name,
                            describe_skip(&skip)
                        ));
                        continue;
                    }
                    Identity::Failed(err) => {
                        ctx.log(format!(
                            "{}: reading 0x{address:02x} failed: {err}",
                            adapter.info.name
                        ));
                        continue;
                    }
                    Identity::Found(layout) => layout,
                };

                if !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
                    continue;
                }

                let info = DeviceInfo {
                    id: id::smbus(&adapter.info, address),
                    name: format!("ASUS {board}").trim_end().to_string(),
                    vendor: vendor_of(&layout).to_string(),
                    kind: DeviceKind::Motherboard,
                    location: format!(
                        "{} ({}), address 0x{address:02x}, controller {}",
                        adapter.info.dev_path.display(),
                        adapter.info.name,
                        layout.version
                    ),
                    driver: self.name().to_string(),
                    zones: layout.zone_infos(),
                };

                devices.push(Box::new(EneDevice::new(
                    info,
                    layout,
                    Box::new(SmbusLink {
                        bus: adapter.bus.clone(),
                        address,
                    }),
                )));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let board = crate::dmi::DmiInfo::read().board_name;
        import_motherboard(controller, board.trim())
    }
}

fn describe_skip(skip: &Skip) -> String {
    match skip {
        Skip::UnknownVersion(version) => format!("unknown ENE controller version `{version}`"),
        Skip::NoLeds => "the controller reports no LEDs".to_string(),
    }
}

/// Maps an OpenRGB "ASUS <board>" controller on a board SMBus address.
fn import_motherboard(controller: &OpenRgbController, board: &str) -> Option<DeviceConfig> {
    if board.is_empty() || controller.name != format!("ASUS {board}") {
        return None;
    }

    let (adapter, address) = controller.i2c_location()?;

    if !MOBO_ADDRESSES.contains(&address) {
        return None;
    }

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

/// ASUS graphics cards (OpenRGB "ASUS ... GeForce/Radeon ..." detectors).
struct EneGpu;

impl Driver for EneGpu {
    fn name(&self) -> &'static str {
        "ene_smbus_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: HashSet<String> = HashSet::new();

        // OpenRGB walks the detectors, then the buses
        for gpu in &GPUS {
            for adapter in adapters.iter().filter(|adapter| {
                adapter.info.matches_pci(
                    gpu.vendor,
                    gpu.device,
                    ASUS_SUBSYSTEM_VENDOR,
                    gpu.subsystem_device,
                )
            }) {
                let identity = {
                    let mut bus = smbus::lock(&adapter.bus);
                    identify(&mut BusPort::new(&mut bus, GPU_ADDRESS))
                };

                let layout = match identity {
                    Identity::Absent => continue,
                    Identity::Micron => continue,
                    Identity::Skipped(skip) => {
                        ctx.log(format!(
                            "{}: {} at 0x{GPU_ADDRESS:02x} skipped: {}",
                            adapter.info.name,
                            gpu.name,
                            describe_skip(&skip)
                        ));
                        continue;
                    }
                    Identity::Failed(err) => {
                        ctx.log(format!(
                            "{}: reading {} at 0x{GPU_ADDRESS:02x} failed: {err}",
                            adapter.info.name, gpu.name
                        ));
                        continue;
                    }
                    Identity::Found(layout) => layout,
                };

                if !ctx.claim(format!("i2c-{}:0x{GPU_ADDRESS:02x}", adapter.info.number)) {
                    continue;
                }

                // Two identical cards share their PCI ids
                let base = id::i2c_pci(&adapter.info, GPU_ADDRESS);
                let mut device_id = base.clone();
                let mut copy = 1;

                while !ids.insert(device_id.clone()) {
                    copy += 1;
                    device_id = format!("{base}#{copy}");
                }

                let info = DeviceInfo {
                    id: device_id,
                    name: gpu.name.to_string(),
                    vendor: "ASUS".to_string(),
                    kind: DeviceKind::Gpu,
                    location: format!(
                        "{} ({}), address 0x{GPU_ADDRESS:02x}, controller {}",
                        adapter.info.dev_path.display(),
                        adapter.info.name,
                        layout.version
                    ),
                    driver: self.name().to_string(),
                    zones: layout.zone_infos(),
                };

                devices.push(Box::new(EneDevice::new(
                    info,
                    layout,
                    Box::new(SmbusLink {
                        bus: adapter.bus.clone(),
                        address: GPU_ADDRESS,
                    }),
                )));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_gpu(controller, &smbus::enumerate_adapters())
    }
}

/// Maps an OpenRGB card controller; the adapter's PCI ids tell apart the
/// cards that share a name.
fn import_gpu(controller: &OpenRgbController, adapters: &[AdapterInfo]) -> Option<DeviceConfig> {
    if !GPUS.iter().any(|gpu| gpu.name == controller.name) {
        return None;
    }

    let (adapter_name, address) = controller.i2c_location()?;

    if address != GPU_ADDRESS {
        return None;
    }

    let adapter = adapters.iter().find(|adapter| {
        adapter.name == adapter_name
            && GPUS.iter().any(|gpu| {
                gpu.name == controller.name
                    && adapter.matches_pci(
                        gpu.vendor,
                        gpu.device,
                        ASUS_SUBSYSTEM_VENDOR,
                        gpu.subsystem_device,
                    )
            })
    })?;

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        id::i2c_pci(adapter, GPU_ADDRESS),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use crate::openrgb;
    use std::collections::HashMap;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    /// A scripted controller.
    struct Fake {
        registers: HashMap<u16, u8>,
        /// Raw SMBus command bytes (0xA0..0xAF signature).
        commands: HashMap<u8, u8>,
        answers: bool,
        max_block: usize,
        blocks: Vec<(u16, Vec<u8>)>,
        writes: Vec<(u16, u8)>,
        /// Every write and block in the order sent.
        ops: Vec<(u16, Vec<u8>)>,
    }

    impl Fake {
        fn new() -> Fake {
            Fake {
                registers: HashMap::new(),
                commands: (0xA0u8..0xB0).map(|c| (c, c - 0xA0)).collect(),
                answers: true,
                max_block: 3,
                blocks: Vec::new(),
                writes: Vec::new(),
                ops: Vec::new(),
            }
        }

        fn with_controller(version: &str, table: &[u8]) -> Fake {
            let mut fake = Fake::new();

            for (offset, byte) in version.bytes().enumerate() {
                fake.registers.insert(REG_DEVICE_NAME + offset as u16, byte);
            }

            for (offset, byte) in table.iter().enumerate() {
                fake.registers
                    .insert(REG_CONFIG_TABLE + offset as u16, *byte);
            }

            fake
        }
    }

    impl Port for Fake {
        fn read_register(&mut self, register: u16) -> io::Result<u8> {
            Ok(self.registers.get(&register).copied().unwrap_or(0))
        }

        fn write_register(&mut self, register: u16, value: u8) -> io::Result<()> {
            self.writes.push((register, value));
            self.ops.push((register, vec![value]));
            Ok(())
        }

        fn write_block(&mut self, register: u16, bytes: &[u8]) -> io::Result<()> {
            assert!(bytes.len() <= self.max_block);
            self.blocks.push((register, bytes.to_vec()));
            self.ops.push((register, bytes.to_vec()));
            Ok(())
        }

        fn max_block(&self) -> usize {
            self.max_block
        }
    }

    impl SmbusPort for Fake {
        fn answers(&mut self) -> bool {
            self.answers
        }

        fn read_command(&mut self, command: u8) -> io::Result<u8> {
            self.commands
                .get(&command)
                .copied()
                .ok_or_else(|| io::Error::other("nak"))
        }
    }

    fn table(count: u8, zones: &[(u8, u8)], channel_cfg: usize) -> Vec<u8> {
        let mut table = vec![0u8; CONFIG_TABLE_LEN];
        table[CONFIG_LED_COUNT] = count;
        table[CONFIG_LED_COUNT_0107] = count;

        for (index, (leds, channel)) in zones.iter().enumerate() {
            table[CONFIG_ZONE_COUNTS + index] = *leds;
            table[channel_cfg + index] = *channel;
        }

        table
    }

    #[test]
    fn version_table_matches_openrgb() {
        assert_eq!(
            version_params("LED-0116"),
            Some((REG_COLORS_DIRECT_V1, CONFIG_CHANNEL_V1, CONFIG_LED_COUNT))
        );
        assert_eq!(
            version_params("AUDA0-E6K5-0101"),
            Some((REG_COLORS_DIRECT_V2, CONFIG_CHANNEL_V1, CONFIG_LED_COUNT))
        );
        assert_eq!(
            version_params("AUMA0-E6K5-0106"),
            Some((REG_COLORS_DIRECT_V2, CONFIG_CHANNEL_V2, CONFIG_LED_COUNT))
        );
        assert_eq!(
            version_params("AUMA0-E6K5-1114"),
            Some((
                REG_COLORS_DIRECT_V2,
                CONFIG_CHANNEL_V2,
                CONFIG_LED_COUNT_0107
            ))
        );
        assert_eq!(
            version_params("AUMA0-E6K5-0008"),
            Some((
                REG_COLORS_DIRECT_V2,
                CONFIG_CHANNEL_V1,
                CONFIG_LED_COUNT_0107
            ))
        );
        assert_eq!(version_params("AUMA0-E6K5-9999"), None);
    }

    #[test]
    fn channel_names() {
        assert_eq!(channel_name(0x84), "Audio");
        assert_eq!(channel_name(0x82), "Center");
        assert_eq!(channel_name(0x83), "Center");
        assert_eq!(channel_name(0x0E), "DRAM");
        assert_eq!(channel_name(0x91), "RGB Header");
        assert_eq!(channel_name(0x87), "RGB Header 2");
        assert_eq!(channel_name(0x00), "Unknown");
    }

    #[test]
    fn zones_merge_by_channel_name() {
        let table = table(
            12,
            &[(1, 0x84), (3, 0x83), (2, 0x82), (6, 0x86)],
            CONFIG_CHANNEL_V2,
        )
        .try_into()
        .unwrap();
        let layout = Layout::from_table("AUMA0-E6K5-0106", &table, None).unwrap();

        assert_eq!(
            layout.zones,
            [
                ("Audio".to_string(), 1),
                ("Center".to_string(), 5),
                ("RGB Header".to_string(), 6)
            ]
        );
        assert_eq!(layout.led_count, 12);
    }

    #[test]
    fn newer_gpu_controllers_take_the_count_from_byte_three() {
        let mut bytes = table(0, &[(3, 0x8B), (2, 0x88)], CONFIG_CHANNEL_V2);
        bytes[CONFIG_LED_COUNT] = 9;
        bytes[CONFIG_LED_COUNT_0107] = 3;
        let table = bytes.try_into().unwrap();

        let layout = Layout::from_table("AUMA0-E6K5-1111", &table, None).unwrap();
        assert_eq!(layout.led_count, 3);
        assert_eq!(layout.zones.len(), 2);

        let layout = Layout::from_table("AUMA0-E6K5-0106", &table, None).unwrap();
        assert_eq!(layout.led_count, 9);
    }

    #[test]
    fn unknown_versions_and_empty_controllers_are_skipped() {
        let full: [u8; CONFIG_TABLE_LEN] = table(4, &[(4, 0x8B)], CONFIG_CHANNEL_V2)
            .try_into()
            .unwrap();
        let empty = [0u8; CONFIG_TABLE_LEN];

        assert_eq!(
            Layout::from_table("MYSTERY-1", &full, None),
            Err(Skip::UnknownVersion("MYSTERY-1".to_string()))
        );
        assert_eq!(
            Layout::from_table("AUMA0-E6K5-0106", &empty, None),
            Err(Skip::NoLeds)
        );
    }

    #[test]
    fn rog_arion_layout() {
        let layout = Layout::rog_arion();
        assert_eq!(layout.zones, [("SSD".to_string(), 4)]);
        assert_eq!(layout.led_count, 4);
        assert_eq!(layout.direct_register, REG_COLORS_DIRECT_V2);
        assert!(!layout.is_dram_controller());
    }

    #[test]
    fn identifies_a_controller() {
        let bytes = table(5, &[(5, 0x8B)], CONFIG_CHANNEL_V2);
        let mut fake = Fake::with_controller("AUMA0-E6K5-0106", &bytes);

        match identify(&mut fake) {
            Identity::Found(layout) => {
                assert_eq!(layout.version, "AUMA0-E6K5-0106");
                assert_eq!(layout.zones, [("PCIe".to_string(), 5)]);
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn identification_rejects_look_alikes() {
        let mut silent = Fake::new();
        silent.answers = false;
        assert!(matches!(identify(&mut silent), Identity::Absent));

        let mut wrong_signature = Fake::new();
        wrong_signature.commands.insert(0xA7, 0x55);
        assert!(matches!(identify(&mut wrong_signature), Identity::Absent));

        let mut micron = Fake::new();

        for (offset, byte) in b"Micron".iter().enumerate() {
            micron
                .registers
                .insert(REG_MICRON_CHECK + offset as u16, *byte);
        }

        assert!(matches!(identify(&mut micron), Identity::Micron));

        let mut unknown = Fake::with_controller("SOMETHING-ELSE", &table(4, &[(4, 0x8B)], 0x1B));
        assert!(matches!(
            identify(&mut unknown),
            Identity::Skipped(Skip::UnknownVersion(_))
        ));
    }

    #[test]
    fn version_is_cut_at_fifteen_characters() {
        let mut fake = Fake::new();

        for (offset, byte) in b"ABCDEFGHIJKLMNOP".iter().enumerate() {
            fake.registers
                .insert(REG_DEVICE_NAME + offset as u16, *byte);
        }

        assert_eq!(read_version(&mut fake).unwrap(), "ABCDEFGHIJKLMNO");
    }

    #[test]
    fn writes_red_blue_green_in_blocks_then_direct_and_apply() {
        let bytes = table(4, &[(4, 0x8B)], CONFIG_CHANNEL_V2);
        let table = bytes.try_into().unwrap();
        let layout = Layout::from_table("AUMA0-E6K5-0106", &table, None).unwrap();
        let mut fake = Fake::new();

        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        write_direct(&mut fake, &layout, &colors).unwrap();

        assert_eq!(
            fake.blocks,
            [
                (0x8100, vec![1, 3, 2]),
                (0x8103, vec![4, 6, 5]),
                (0x8106, vec![7, 9, 8]),
                (0x8109, vec![10, 12, 11]),
            ]
        );
        assert_eq!(fake.writes, [(REG_DIRECT, 1), (REG_APPLY, 1)]);
    }

    #[test]
    fn large_blocks_and_missing_colours() {
        let bytes = table(4, &[(4, 0x8B)], CONFIG_CHANNEL_V2);
        let table = bytes.try_into().unwrap();
        let layout = Layout::from_table("AUMA0-E6K5-0106", &table, None).unwrap();
        let mut fake = Fake::new();
        fake.max_block = 24;

        write_direct(&mut fake, &layout, &[Rgb::new(9, 8, 7)]).unwrap();

        assert_eq!(fake.blocks.len(), 1);
        assert_eq!(fake.blocks[0].0, 0x8100);
        assert_eq!(fake.blocks[0].1, [9, 7, 8].repeat(4));
    }

    #[test]
    fn never_writes_the_save_value() {
        let layout = Layout::rog_arion();
        let mut fake = Fake::new();
        write_direct(&mut fake, &layout, &[Rgb::WHITE]).unwrap();

        assert!(fake.writes.iter().all(|&(_, value)| value != 0xAA));
        assert!(fake
            .blocks
            .iter()
            .all(|(_, bytes)| bytes.iter().all(|&byte| byte == 0xFF)));
    }

    /// `mode`'s settings with `edit` applied to the choice, checked the
    /// way the configuration is.
    fn choose(mode: &ModeInfo, edit: impl FnOnce(&mut crate::mode::ModeChoice)) -> ModeSettings {
        let mut choice = crate::mode::ModeChoice::new(mode.name.clone());
        edit(&mut choice);
        mode.settings(&choice)
    }

    fn v2_layout(leds: u8) -> Layout {
        let table = table(leds, &[(leds, 0x8B)], CONFIG_CHANNEL_V2)
            .try_into()
            .unwrap();
        Layout::from_table("AUMA0-E6K5-0106", &table, None).unwrap()
    }

    fn one(register: u16, value: u8) -> (u16, Vec<u8>) {
        (register, vec![value])
    }

    /// `SetMode(mode, speed, direction)` followed by `SetDirect(false)`.
    fn set_mode_ops(mode: u8, speed: u8, direction: u8) -> Vec<(u16, Vec<u8>)> {
        vec![
            one(0x8021, mode),
            one(0x8022, speed),
            one(0x8023, direction),
            one(0x80A0, 0x01),
            one(0x8020, 0x00),
            one(0x80A0, 0x01),
        ]
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let names = [
            "Direct",
            "Off",
            "Static",
            "Breathing",
            "Flashing",
            "Spectrum Cycle",
            "Rainbow",
            "Chase Fade",
            "Chase",
            "Random Flicker",
        ];

        let modes = mode_list(false);
        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            modes
                .iter()
                .map(|mode| mode.name.as_str())
                .collect::<Vec<_>>(),
            names
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0xFFFF, 0, 1, 2, 3, 4, 5, 7, 9, 13]
        );

        let with_14 = mode_list(true);
        assert!(check_modes(&with_14).is_empty());
        assert_eq!(with_14.len(), 11);
        assert_eq!(with_14[10].name, "Double Fade");
        assert_eq!(with_14[10].value, 14);
        assert_eq!(with_14[..10], modes[..]);

        // MODE_FLAG_* bits as OpenRGB sets them (no save flag)
        let flags: Vec<u32> = with_14.iter().map(|mode| mode.flags.bits()).collect();
        assert_eq!(
            flags,
            [0x20, 0x00, 0x20, 0xA1, 0x21, 0x01, 0x03, 0xA3, 0xA3, 0x01, 0x01]
        );

        for mode in &with_14 {
            assert!(!mode.saves_automatically());
            assert!(!mode.requires_entire_device());

            if mode.has_speed() {
                assert_eq!((mode.speed_min, mode.speed_max), (4, 0));
                assert_eq!(mode.defaults.speed, 2);
            }
        }

        let breathing = &modes[3];
        assert_eq!(breathing.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[6].defaults.direction, Direction::Left);
        assert_eq!(modes[8].defaults.direction, Direction::Left);
        assert_eq!(modes[5].defaults.color_mode, ColorMode::None);
    }

    #[test]
    fn mode_14_needs_the_dram_3_channel_on_auda_controllers() {
        let with_dram_3 = table(8, &[(4, 0x05), (4, 0x0E)], CONFIG_CHANNEL_V1)
            .try_into()
            .unwrap();
        let without = table(8, &[(8, 0x05)], CONFIG_CHANNEL_V1)
            .try_into()
            .unwrap();
        let v2_channels = table(8, &[(8, 0x0E)], CONFIG_CHANNEL_V2)
            .try_into()
            .unwrap();

        let layout = Layout::from_table("AUDA0-E6K5-0101", &with_dram_3, None).unwrap();
        assert!(layout.supports_mode_14);
        assert!(
            !Layout::from_table("AUDA0-E6K5-0101", &without, None)
                .unwrap()
                .supports_mode_14
        );
        assert!(
            !Layout::from_table("DIMM_LED-0102", &with_dram_3, None)
                .unwrap()
                .supports_mode_14
        );
        assert!(
            !Layout::from_table("AUMA0-E6K5-0106", &v2_channels, None)
                .unwrap()
                .supports_mode_14
        );
        assert!(!Layout::rog_arion().supports_mode_14);

        assert_eq!(mode_14_channels("AUDA0-E6K5-0101"), Some(0x13..0x1B));
        assert_eq!(mode_14_channels("AUMA0-E6K5-0106"), None);
    }

    #[test]
    fn breathing_with_speed_and_effect_colours() {
        let layout = v2_layout(4);
        let modes = mode_list(false);
        let breathing = &modes[3];
        let settings = choose(breathing, |choice| choice.speed = Some(1));
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let mut fake = Fake::new();

        write_mode(
            &mut fake,
            breathing,
            &settings,
            layout.effect_colors(),
            &colors,
        )
        .unwrap();

        let mut expected = set_mode_ops(2, 1, 0);
        expected.extend([
            (0x8160, vec![1, 3, 2]),
            (0x8163, vec![4, 6, 5]),
            (0x8166, vec![7, 9, 8]),
            (0x8169, vec![10, 12, 11]),
            one(0x80A0, 0x01),
        ]);
        assert_eq!(fake.ops, expected);
    }

    #[test]
    fn random_colours_pick_the_spectrum_cycle_variants() {
        let modes = mode_list(false);
        let cases = [(3, 6), (7, 8), (8, 10)];

        for (index, value) in cases {
            let mode = &modes[index];
            let settings = choose(mode, |choice| {
                choice.color_mode = Some(ColorMode::Random);
                choice.direction = Some(Direction::Right);
            });
            let mut fake = Fake::new();

            write_mode(
                &mut fake,
                mode,
                &settings,
                v2_layout(4).effect_colors(),
                &[Rgb::WHITE],
            )
            .unwrap();

            let direction = u8::from(mode.has(ModeFlags::DIRECTION_LR));
            assert_eq!(fake.ops, set_mode_ops(value, 2, direction), "{}", mode.name);
        }
    }

    #[test]
    fn direction_and_parameterless_modes() {
        let modes = mode_list(true);

        // Rainbow, fastest, reversed
        let rainbow = &modes[6];
        let settings = choose(rainbow, |choice| {
            choice.speed = Some(0);
            choice.direction = Some(Direction::Right);
        });
        let mut fake = Fake::new();
        write_mode(
            &mut fake,
            rainbow,
            &settings,
            v2_layout(4).effect_colors(),
            &[],
        )
        .unwrap();
        assert_eq!(fake.ops, set_mode_ops(5, 0, 1));

        // Chase Fade, left = forward
        let chase_fade = &modes[7];
        let settings = choose(chase_fade, |choice| {
            choice.direction = Some(Direction::Left);
            choice.color_mode = Some(ColorMode::Random);
        });
        let mut fake = Fake::new();
        write_mode(
            &mut fake,
            chase_fade,
            &settings,
            v2_layout(4).effect_colors(),
            &[],
        )
        .unwrap();
        assert_eq!(fake.ops, set_mode_ops(8, 2, 0));

        // Off sends no speed or direction
        let mut fake = Fake::new();
        write_mode(
            &mut fake,
            &modes[1],
            &modes[1].defaults,
            v2_layout(4).effect_colors(),
            &[],
        )
        .unwrap();
        assert_eq!(fake.ops, set_mode_ops(0, 0, 0));

        // Double Fade
        let mut fake = Fake::new();
        let settings = choose(&modes[10], |choice| choice.speed = Some(4));
        write_mode(
            &mut fake,
            &modes[10],
            &settings,
            v2_layout(4).effect_colors(),
            &[],
        )
        .unwrap();
        assert_eq!(fake.ops, set_mode_ops(14, 4, 0));
    }

    #[test]
    fn static_on_a_version_1_controller_uses_the_first_effect_block() {
        let table = table(2, &[(2, 0x05)], CONFIG_CHANNEL_V1)
            .try_into()
            .unwrap();
        let layout = Layout::from_table("DIMM_LED-0102", &table, None).unwrap();
        let modes = mode_list(false);
        let mut fake = Fake::new();

        write_mode(
            &mut fake,
            &modes[2],
            &modes[2].defaults,
            layout.effect_colors(),
            &[Rgb::new(0x10, 0x20, 0x30)],
        )
        .unwrap();

        let mut expected = set_mode_ops(1, 0, 0);
        expected.extend([
            (0x8010, vec![0x10, 0x30, 0x20]),
            (0x8013, vec![0x10, 0x30, 0x20]),
            one(0x80A0, 0x01),
        ]);
        assert_eq!(fake.ops, expected);
    }

    #[test]
    fn version_1_effect_colours_never_reach_the_control_registers() {
        let table = table(6, &[(6, 0x83)], CONFIG_CHANNEL_V1)
            .try_into()
            .unwrap();
        let layout = Layout::from_table("LED-0116", &table, None).unwrap();
        let modes = mode_list(false);
        let mut fake = Fake::new();

        let result = write_mode(
            &mut fake,
            &modes[2],
            &modes[2].defaults,
            layout.effect_colors(),
            &[Rgb::WHITE],
        );
        assert!(result.is_err());
        assert!(fake.ops.is_empty());

        // Without per-LED colours the mode is still set
        write_mode(
            &mut fake,
            &modes[5],
            &modes[5].defaults,
            layout.effect_colors(),
            &[],
        )
        .unwrap();
        assert_eq!(fake.ops, set_mode_ops(4, 2, 0));
    }

    struct FakeLink(Arc<Mutex<Fake>>);

    impl Link for FakeLink {
        fn run(&mut self, f: &mut dyn FnMut(&mut dyn Port) -> io::Result<()>) -> io::Result<()> {
            f(&mut *self.0.lock().unwrap())
        }
    }

    fn device(layout: Layout) -> (EneDevice, Arc<Mutex<Fake>>) {
        let fake = Arc::new(Mutex::new(Fake::new()));
        let info = DeviceInfo {
            id: "test".to_string(),
            name: "ENE test".to_string(),
            vendor: "ASUS".to_string(),
            kind: DeviceKind::Motherboard,
            location: String::new(),
            driver: "ene_smbus_motherboard".to_string(),
            zones: layout.zone_infos(),
        };
        let device = EneDevice::new(info, layout, Box::new(FakeLink(fake.clone())));
        (device, fake)
    }

    #[test]
    fn device_modes_and_direct() {
        let (mut device, fake) = device(v2_layout(2));
        let modes = device.modes();
        assert_eq!(modes.len(), 10);
        assert!(device.zone_modes(0).is_empty());

        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        device.set_mode(0, &modes[0].defaults, &colors).unwrap();
        assert_eq!(
            fake.lock().unwrap().ops,
            [
                (0x8100, vec![1, 3, 2]),
                (0x8103, vec![4, 6, 5]),
                one(0x8020, 0x01),
                one(0x80A0, 0x01),
            ]
        );

        fake.lock().unwrap().ops.clear();
        let settings = choose(&modes[8], |choice| choice.speed = Some(3));
        device.set_mode(8, &settings, &colors).unwrap();
        let mut expected = set_mode_ops(9, 3, 0);
        expected.extend([
            (0x8160, vec![1, 3, 2]),
            (0x8163, vec![4, 6, 5]),
            one(0x80A0, 0x01),
        ]);
        assert_eq!(fake.lock().unwrap().ops, expected);

        assert!(device.set_mode(10, &modes[1].defaults, &colors).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let (mut fresh, fresh_fake) = device(v2_layout(3));
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_fake.lock().unwrap().ops.clone();
        assert_eq!(
            expected[expected.len() - 2..],
            [one(0x8020, 0x01), one(0x80A0, 0x01)]
        );

        let (mut device, fake) = device(v2_layout(3));
        let modes = device.modes();

        for (index, mode) in modes.iter().enumerate().skip(1) {
            for color_mode in mode.color_modes() {
                let settings = choose(mode, |choice| choice.color_mode = Some(color_mode));
                device.set_mode(index, &settings, &colors).unwrap();
                fake.lock().unwrap().ops.clear();

                device.set_colors(&colors).unwrap();
                assert_eq!(
                    fake.lock().unwrap().ops,
                    expected,
                    "mode {index} ({})",
                    mode.name
                );
            }
        }
    }

    #[test]
    fn modes_never_write_the_save_value() {
        let (mut device, fake) = device(v2_layout(3));

        for (index, mode) in device.modes().iter().enumerate() {
            for color_mode in mode.color_modes() {
                let settings = choose(mode, |choice| choice.color_mode = Some(color_mode));
                device.set_mode(index, &settings, &[Rgb::WHITE]).unwrap();
            }
        }

        let fake = fake.lock().unwrap();
        assert!(!fake.ops.is_empty());
        assert!(fake
            .writes
            .iter()
            .all(|&(register, value)| register != REG_APPLY || value == APPLY_VALUE));
        assert!(fake.writes.iter().all(|&(_, value)| value != 0xAA));
    }

    fn adapter(
        number: u32,
        name: &str,
        vendor: u16,
        device: u16,
        sub_vendor: u16,
        sub: u16,
    ) -> AdapterInfo {
        AdapterInfo {
            number,
            name: name.to_string(),
            dev_path: PathBuf::from(format!("/dev/i2c-{number}")),
            pci_vendor: vendor,
            pci_device: device,
            pci_subsystem_vendor: sub_vendor,
            pci_subsystem_device: sub,
            port_id: 0,
        }
    }

    #[test]
    fn motherboard_subsystem_vendors() {
        let asus = adapter(0, "SMBus", 0x1022, 0x790B, 0x1043, 0x8877);
        let other = adapter(0, "SMBus", 0x1022, 0x790B, 0x1458, 0x5001);
        let none = adapter(1, "SMBus", 0, 0, 0, 0);
        let ffff = adapter(1, "SMBus", 0, 0, 0xFFFF, 0xFFFF);

        assert!(mobo_subsystem_ok(&asus));
        assert!(!mobo_subsystem_ok(&other));
        assert!(mobo_subsystem_ok(&none));
        assert!(mobo_subsystem_ok(&ffff));
    }

    const PROFILE: &str = r#"{"controllers": [
        {"name": "ASUS ROG STRIX X670E-E GAMING WIFI", "active_mode": 0, "modes": [{"name": "Direct"}],
         "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x40",
         "colors": [255, 65280]},
        {"name": "ASUS TUF GeForce RTX 3060 V2 Gaming OC", "active_mode": 1, "modes": [{"name": "Direct"}, {"name": "Off"}],
         "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x67",
         "colors": [255, 255]}
    ]}"#;

    #[test]
    fn imports_a_motherboard_by_board_name() {
        let profile = openrgb::parse_profile(PROFILE).unwrap();

        let config = import_motherboard(&profile[0], "ROG STRIX X670E-E GAMING WIFI").unwrap();
        assert_eq!(config.id, "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x40");
        assert_eq!(config.colors, [Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]);

        assert!(import_motherboard(&profile[0], "PRIME B650").is_none());
        assert!(import_motherboard(&profile[1], "ROG STRIX X670E-E GAMING WIFI").is_none());
    }

    #[test]
    fn imports_a_card_through_its_adapter_ids() {
        let profile = openrgb::parse_profile(PROFILE).unwrap();
        // The card name appears twice with different PCI ids
        let adapters = [adapter(
            5,
            "NVIDIA i2c adapter 1 at 1:00.0",
            0x10DE,
            0x2504,
            0x1043,
            0x8816,
        )];

        let config = import_gpu(&profile[1], &adapters).unwrap();
        assert_eq!(config.id, "i2c-pci:10de:2504:1043:8816:0x67");
        assert_eq!(config.colors, [Rgb::BLACK, Rgb::BLACK]);

        let other_variant = [adapter(
            5,
            "NVIDIA i2c adapter 1 at 1:00.0",
            0x10DE,
            0x2487,
            0x1043,
            0x8865,
        )];
        assert_eq!(
            import_gpu(&profile[1], &other_variant).unwrap().id,
            "i2c-pci:10de:2487:1043:8865:0x67"
        );

        let wrong = [adapter(
            5,
            "NVIDIA i2c adapter 1 at 1:00.0",
            0x10DE,
            0x2504,
            0x1043,
            0x0001,
        )];
        assert!(import_gpu(&profile[1], &wrong).is_none());
        assert!(import_gpu(&profile[0], &adapters).is_none());
    }

    #[test]
    fn registers_both_drivers() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["ene_smbus_motherboard", "ene_smbus_gpu"]);
    }
}
