// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair DRAM RGB controllers (Vengeance RGB Pro / Pro SL / RS, Dominator
//! Platinum / Titanium, Vengeance DDR5, Shugo) over SMBus.
//!
//! Protocol, device table and detection follow OpenRGB's
//! `CorsairDRAMController` (GPL-2.0-or-later,
//! <https://gitlab.com/CalcProgrammer1/OpenRGB>).
//!
//! # Detection (OpenRGB `DetectCorsairDRAMControllers`)
//!
//! On every `IF_DRAM_SMBUS` adapter the addresses 0x58-0x5F and then
//! 0x18-0x1F are tested, 10 ms apart. An address passes when register 0x43
//! reads 0x1A, 0x1B or 0x1C and register 0x44 reads 0x01, 0x03 or 0x04. The
//! test only reads. Addresses owned by a kernel driver (for example `jc42`
//! temperature sensors at 0x18-0x1F) fail with `EBUSY` and are skipped by
//! the core.
//!
//! Once an address passes, the 32 byte device information block is read:
//! write 0x00 to register 0x61 (select the device information buffer), write
//! 0x00 to register 0x21 (start the transfer), 32 reads of register 0x40 and
//! a CRC-8 comparison with register 0x42. These two selector writes are the
//! only way to read the identification data; they are done in a dry run as
//! well. The product id picks the device (name, LED count, LED order); the
//! protocol version (byte 28) picks the colour path.
//!
//! # Writing colours
//!
//! Protocol 4 and newer has a direct mode: one packet (LED count, R/G/B per
//! LED, CRC-8) goes to register 0x31 as an SMBus block write of 32 bytes,
//! the rest, if any, to register 0x32. Without SMBus block support the same
//! packet goes out as word writes (OpenRGB's fallback).
//!
//! No mode switch is sent before the direct packets, as in OpenRGB (its
//! "Direct" mode sends nothing): a fresh instance, and one that has just
//! run an effect through `set_mode`, send the same direct packets, so
//! whether they replace an effect still stored in the controller is up to
//! its firmware.
//!
//! Older controllers (protocol below 4) have no direct mode. For them the
//! controller is switched to its static ("Custom") effect once, then the
//! colour data (R, G, B, 0xFF per LED) is uploaded into the device buffer
//! and applied. OpenRGB marks this mode "automatic save": the controller
//! itself keeps these settings. That is inherent to the protocol; bootrgb
//! never calls any other save path. After `set_mode` with another effect the
//! next `set_colors` selects the static effect again.
//!
//! # Lighting modes
//!
//! The modes of OpenRGB's `RGBController_CorsairDRAM`: "Direct" (protocol 4
//! and newer only), "Custom" (the static effect with per-LED colours),
//! "Color Shift", "Color Pulse", "Rainbow Wave", "Color Wave", "Visor",
//! "Rain", "Marquee", "Rainbow" and "Sequential". All but "Direct" carry
//! OpenRGB's automatic-save flag: the controller stores the effect it is
//! given in its own memory, bootrgb has no way around that.
//!
//! `set_mode` ports `DeviceUpdateMode`. "Direct" does what
//! [`Device::set_colors`] does (OpenRGB sends nothing for it, the direct
//! packets follow). Every other mode uploads the 20 byte effect
//! configuration (mode, speed, random byte, direction, the first mode colour
//! and the brightness, the second mode colour and the brightness, zeros)
//! and applies it when the controller's CRC-8 agrees, then waits 15 ms. The
//! speed and the direction byte are always sent, also for modes that have
//! no speed or direction parameter: they then carry the mode's initial
//! values, so "Custom", "Rainbow" and the other modes without a direction
//! send OpenRGB's direction byte for "left" (2), where the `set_colors`
//! path (unchanged) sends 0. Where the mode uses per-LED colours ("Custom")
//! the colour data upload of `DeviceUpdateLEDs` follows.
//!
//! # Differences from OpenRGB
//!
//! - The direct packet is padded with zeros to the 32 bytes of the first
//!   block write when it is shorter (6 LED modules). OpenRGB reads 32 bytes
//!   from a 20 byte buffer there.
//! - The device information is read up to three times when its CRC does not
//!   match; a controller whose CRC never matches is skipped instead of being
//!   driven with a garbled protocol version.
//! - Checksum mismatches when writing are reported as errors; OpenRGB
//!   silently drops the update.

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
use crate::smbus::{self, Adapter, Bus, SharedBus};

const REG_RESET_BUFFER: u8 = 0x0B;
const REG_SET_BINARY_DATA: u8 = 0x20;
const REG_BINARY_START: u8 = 0x21;
const REG_STATUS: u8 = 0x30;
const REG_COLOR_BUFFER_BLOCK_1: u8 = 0x31;
const REG_COLOR_BUFFER_BLOCK_2: u8 = 0x32;
const REG_GET_BINARY_DATA: u8 = 0x40;
const REG_GET_CHECKSUM: u8 = 0x42;
const REG_GET_DEVICE_INFO: u8 = 0x61;
const REG_WRITE_CONFIGURATION: u8 = 0x82;

/// Registers probed during detection.
const REG_DETECT_1: u8 = 0x43;
const REG_DETECT_2: u8 = 0x44;

/// Effect values (`CORSAIR_DRAM_MODE_*`).
const MODE_DIRECT: u8 = 0xDD;
const MODE_COLOR_SHIFT: u8 = 0x00;
const MODE_COLOR_PULSE: u8 = 0x01;
const MODE_RAINBOW_WAVE: u8 = 0x03;
const MODE_COLOR_WAVE: u8 = 0x04;
const MODE_VISOR: u8 = 0x05;
const MODE_RAIN: u8 = 0x06;
const MODE_MARQUEE: u8 = 0x07;
const MODE_RAINBOW: u8 = 0x08;
const MODE_SEQUENTIAL: u8 = 0x09;

/// Speeds (`CORSAIR_DRAM_SPEED_*`) and brightness range of the effects.
const SPEED_SLOW: u32 = 0x00;
const SPEED_FAST: u32 = 0x02;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 255;

/// Effect byte for "random colours".
const EFFECT_RANDOM_COLORS: u8 = 0x00;

/// Pause after applying an effect, like OpenRGB.
const EFFECT_DELAY: Duration = Duration::from_millis(15);

const ID_EFFECT_CONFIGURATION: u8 = 1;
const ID_COLOR_DATA: u8 = 2;

/// Effect value of the static ("Custom") mode.
const MODE_STATIC: u8 = 0x10;
/// The effect uses the colours in the packet (not random ones).
const EFFECT_CUSTOM_COLORS: u8 = 0x01;

/// First protocol version with a direct mode.
const DIRECT_PROTOCOL: u8 = 4;

/// Size of one SMBus block write.
const BLOCK_SIZE: usize = 32;
const DEVICE_INFO_SIZE: usize = 32;
const DEVICE_INFO_ATTEMPTS: usize = 3;

const PROBE_DELAY: Duration = Duration::from_millis(10);
const READY_DELAY: Duration = Duration::from_millis(10);
const READY_RETRIES: usize = 5;
const STATUS_BUSY: u8 = 0x08;

/// Bus addresses tested, in OpenRGB's order.
pub const SCAN_ADDRESSES: [u8; 16] = [
    0x58, 0x59, 0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
];

/// The SMBus operations used after detection, so the protocol code can be
/// exercised against a recording bus in the tests.
trait Port {
    fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8>;
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()>;
    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()>;
    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()>;
}

impl Port for Bus {
    fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8> {
        Bus::read_byte_data(self, address, command)
    }

    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        Bus::write_byte_data(self, address, command, value)
    }

    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
        Bus::write_word_data(self, address, command, value)
    }

    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
        Bus::write_block_data(self, address, command, bytes)
    }
}

/// One entry of OpenRGB's `corsair_dram_device_list`.
struct Model {
    name: &'static str,
    pids: &'static [u16],
    led_count: usize,
    /// LED 0 of the packet is the last LED of the colour list.
    reverse: bool,
}

const MODELS: [Model; 9] = [
    Model {
        name: "Corsair Vengeance RGB Pro DDR4",
        pids: &[0x0100, 0x0101],
        led_count: 10,
        reverse: false,
    },
    Model {
        name: "Corsair Dominator Platinum RGB DDR4",
        pids: &[0x0200, 0x0201],
        led_count: 12,
        reverse: true,
    },
    Model {
        name: "Corsair Vengeance RGB Pro SL DDR4",
        pids: &[0x0300, 0x0301],
        led_count: 10,
        reverse: false,
    },
    Model {
        name: "Corsair Vengeance RGB RS DDR4",
        pids: &[0x0400, 0x0401],
        led_count: 6,
        reverse: false,
    },
    Model {
        name: "Corsair Dominator Platinum RGB DDR5",
        pids: &[0x0600, 0x0601],
        led_count: 12,
        reverse: true,
    },
    Model {
        name: "Corsair Dominator Titanium RGB DDR5",
        pids: &[0x0800, 0x0801, 0x0810, 0x0811],
        led_count: 12,
        reverse: true,
    },
    Model {
        name: "Corsair Vengeance RGB DDR5",
        pids: &[0x0700, 0x0701, 0x0900, 0x0901, 0x0910, 0x0911],
        led_count: 10,
        reverse: false,
    },
    Model {
        name: "Corsair Vengeance Shugo Series DDR5",
        pids: &[0x0A00, 0x0A01, 0x0A10, 0x0A11],
        led_count: 10,
        reverse: false,
    },
    Model {
        name: "Corsair Vengeance RGB RS DDR5",
        pids: &[0x0B00, 0x0B01],
        led_count: 6,
        reverse: false,
    },
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairDram)]
}

/// Index of the model with product id `pid`. OpenRGB keeps index 0 for an
/// unknown id, so this does too (`false` tells the caller it guessed).
fn model_index(pid: u16) -> (usize, bool) {
    MODELS
        .iter()
        .position(|model| model.pids.contains(&pid))
        .map_or((0, false), |index| (index, true))
}

/// CRC-8 with polynomial 0x07, zero start value, no reflection (CRC++
/// `CRC_8()`, the SMBus PEC).
fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;

    for &byte in data {
        crc ^= byte;

        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }

    crc
}

/// Colour of packet position `led`, honouring the LED order of the model;
/// missing colours repeat the last one given.
fn color_at(colors: &[Rgb], led: usize, led_count: usize, reverse: bool) -> Rgb {
    let index = if reverse { led_count - 1 - led } else { led };

    colors
        .get(index)
        .or(colors.last())
        .copied()
        .unwrap_or(Rgb::BLACK)
}

/// Direct mode packet: LED count, R/G/B per LED, CRC-8 of all of it.
fn direct_packet(colors: &[Rgb], led_count: usize, reverse: bool) -> Vec<u8> {
    let mut packet = Vec::with_capacity(led_count * 3 + 2);
    // LED counts are at most 12
    packet.push(u8::try_from(led_count).unwrap_or(u8::MAX));

    for led in 0..led_count {
        let color = color_at(colors, led, led_count, reverse);
        packet.extend_from_slice(&[color.r, color.g, color.b]);
    }

    packet.push(crc8(&packet));
    packet
}

/// The block writes of a direct packet: the first 32 bytes (zero padded)
/// to register 0x31, the remainder to register 0x32.
fn direct_block_writes(packet: &[u8]) -> Vec<(u8, Vec<u8>)> {
    let mut first = packet[..packet.len().min(BLOCK_SIZE)].to_vec();
    first.resize(BLOCK_SIZE, 0);

    let mut writes = vec![(REG_COLOR_BUFFER_BLOCK_1, first)];

    if packet.len() > BLOCK_SIZE {
        writes.push((REG_COLOR_BUFFER_BLOCK_2, packet[BLOCK_SIZE..].to_vec()));
    }

    writes
}

/// OpenRGB's word-write replacement for block writes: (register, value)
/// pairs. Some data bytes travel in the low nibble of the register byte.
fn direct_word_writes(packet: &[u8]) -> Vec<(u8, u16)> {
    let mut writes = Vec::new();
    let mut index = 0;
    let size = packet.len();

    while index < size {
        let mut register_0: u8 = if index == 0 { 0x90 } else { 0xA0 };
        let mut register_1: u8 = 0;
        let mut word_0: u16 = u16::from(packet[index]);
        let mut word_1: u16 = 0;
        index += 1;

        if index < size {
            word_0 |= u16::from(packet[index]) << 8;
            index += 1;
        }

        if index < size {
            register_1 = 0xA0;
            register_0 |= packet[index] & 0x0F;
            register_1 |= (packet[index] & 0xF0) >> 4;
            index += 1;
        }

        if index < size {
            word_1 = u16::from(packet[index]);
            index += 1;
        }

        if index < size {
            word_1 |= u16::from(packet[index]) << 8;
            index += 1;
        }

        writes.push((register_0, word_0));

        if register_1 > 0 {
            writes.push((register_1, word_1));
        }
    }

    writes
}

/// Colour data of the static mode: R, G, B, 0xFF per LED.
fn static_color_data(colors: &[Rgb], led_count: usize, reverse: bool) -> Vec<u8> {
    let mut data = Vec::with_capacity(led_count * 4);

    for led in 0..led_count {
        let color = color_at(colors, led, led_count, reverse);
        data.extend_from_slice(&[color.r, color.g, color.b, 0xFF]);
    }

    data
}

/// Effect configuration that selects the static mode (OpenRGB's "Custom"
/// mode: per-LED colours, speed, direction and brightness all zero).
fn static_effect_data() -> [u8; 20] {
    let mut data = [0u8; 20];
    data[0] = MODE_STATIC;
    data[2] = EFFECT_CUSTOM_COLORS;
    data
}

/// The modes of OpenRGB's `RGBController_CorsairDRAM`, in its order. The
/// "Direct" mode only exists on protocol 4 and newer.
fn mode_list(protocol: u8) -> Vec<ModeInfo> {
    let auto_save = ModeFlags::AUTOMATIC_SAVE;
    let pair = [Rgb::BLACK; 2];
    let single = [Rgb::BLACK];
    let up_down = ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD;

    // The speed, colour and brightness parameters most effects share
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOW, SPEED_FAST, SPEED_SLOW);
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);

    let mut modes = Vec::new();

    if protocol >= DIRECT_PROTOCOL {
        modes.push(ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors());
    }

    modes.push(
        ModeInfo::new("Custom", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_flags(auto_save),
    );
    modes.push(
        brightness(speed(ModeInfo::new(
            "Color Shift",
            u32::from(MODE_COLOR_SHIFT),
        )))
        .with_mode_colors(2, 2, &pair)
        .with_random_colors()
        .with_flags(auto_save),
    );
    modes.push(
        brightness(speed(ModeInfo::new(
            "Color Pulse",
            u32::from(MODE_COLOR_PULSE),
        )))
        .with_mode_colors(2, 2, &pair)
        .with_random_colors()
        .with_flags(auto_save),
    );
    modes.push(
        speed(ModeInfo::new("Rainbow Wave", u32::from(MODE_RAINBOW_WAVE)))
            .with_directions(up_down, Direction::Down)
            .with_flags(auto_save),
    );
    modes.push(
        brightness(speed(ModeInfo::new(
            "Color Wave",
            u32::from(MODE_COLOR_WAVE),
        )))
        .with_directions(up_down, Direction::Down)
        .with_mode_colors(2, 2, &pair)
        .with_random_colors()
        .with_flags(auto_save),
    );
    modes.push(
        brightness(speed(ModeInfo::new("Visor", u32::from(MODE_VISOR))))
            .with_directions(ModeFlags::DIRECTION_HV, Direction::Vertical)
            .with_mode_colors(2, 2, &pair)
            .with_random_colors()
            .with_flags(auto_save),
    );
    modes.push(
        brightness(speed(ModeInfo::new("Rain", u32::from(MODE_RAIN))))
            .with_directions(ModeFlags::DIRECTION_UD, Direction::Down)
            .with_mode_colors(2, 2, &pair)
            .with_random_colors()
            .with_flags(auto_save),
    );
    modes.push(
        brightness(speed(ModeInfo::new("Marquee", u32::from(MODE_MARQUEE))))
            .with_mode_colors(1, 1, &single)
            .with_flags(auto_save),
    );
    modes.push(speed(ModeInfo::new("Rainbow", u32::from(MODE_RAINBOW))).with_flags(auto_save));
    modes.push(
        brightness(speed(ModeInfo::new(
            "Sequential",
            u32::from(MODE_SEQUENTIAL),
        )))
        .with_directions(ModeFlags::DIRECTION_UD, Direction::Down)
        .with_mode_colors(1, 1, &single)
        .with_random_colors()
        .with_flags(auto_save),
    );

    modes
}

/// OpenRGB's mapping of a mode direction to the controller's direction
/// byte; directions OpenRGB does not map stay 0.
fn effect_direction(direction: Direction) -> u8 {
    match direction {
        Direction::Left => 0x02,
        Direction::Right => 0x03,
        Direction::Up => 0x00,
        Direction::Down => 0x01,
        Direction::Horizontal => 0x03,
        Direction::Vertical => 0x01,
        _ => 0x00,
    }
}

/// The 20 byte effect configuration OpenRGB's `SetEffect` uploads.
fn effect_data(mode: u8, settings: &ModeSettings) -> [u8; 20] {
    let random = settings.color_mode == ColorMode::Random;
    let mut colors = [0u8; 6];

    if settings.color_mode == ColorMode::ModeSpecific {
        if let Some(first) = settings.colors.first() {
            colors[..3].copy_from_slice(&[first.r, first.g, first.b]);
        }

        if settings.colors.len() == 2 {
            let second = settings.colors[1];
            colors[3..].copy_from_slice(&[second.r, second.g, second.b]);
        }
    }

    // Speed and brightness are at most 255 (checked by the mode)
    let brightness = u8::try_from(settings.brightness).unwrap_or(u8::MAX);

    let mut data = [0u8; 20];
    data[0] = mode;
    data[1] = u8::try_from(settings.speed).unwrap_or(u8::MAX);
    data[2] = if random {
        EFFECT_RANDOM_COLORS
    } else {
        EFFECT_CUSTOM_COLORS
    };
    data[3] = effect_direction(settings.direction);
    data[4..7].copy_from_slice(&colors[..3]);
    data[7] = brightness;
    data[8..11].copy_from_slice(&colors[3..]);
    data[11] = brightness;
    data
}

/// OpenRGB `DeviceUpdateMode` for every mode but "Direct", plus
/// `DeviceUpdateLEDs` for per-LED colours: the effect configuration, a
/// pause, and the colour data of the static effect.
fn send_mode(
    bus: &mut impl Port,
    address: u8,
    mode: &ModeInfo,
    settings: &ModeSettings,
    color_data: &[u8],
) -> Result<(), Error> {
    // Effect values are bytes
    let value = u8::try_from(mode.value).unwrap_or(MODE_STATIC);

    upload_configuration(
        bus,
        address,
        &effect_data(value, settings),
        ID_EFFECT_CONFIGURATION,
    )?;
    thread::sleep(EFFECT_DELAY);

    if settings.color_mode == ColorMode::PerLed {
        upload_configuration(bus, address, color_data, ID_COLOR_DATA)?;
    }

    Ok(())
}

/// Fields of the 32 byte device information block.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Identity {
    vendor_id: u16,
    product_id: u16,
    firmware: String,
    protocol: u8,
}

fn parse_identity(block: &[u8; DEVICE_INFO_SIZE]) -> Identity {
    Identity {
        vendor_id: u16::from_le_bytes([block[0], block[1]]),
        product_id: u16::from_le_bytes([block[2], block[3]]),
        firmware: format!(
            "{}.{}.{}",
            block[9],
            block[8],
            u16::from_le_bytes([block[10], block[11]])
        ),
        protocol: block[28],
    }
}

/// Detection test: registers 0x43 and 0x44 hold the controller signature.
fn test_for_controller(bus: &mut Bus, address: u8) -> bool {
    match bus.read_byte_data(address, REG_DETECT_1) {
        Ok(0x1A..=0x1C) => {}
        _ => return false,
    }

    matches!(
        bus.read_byte_data(address, REG_DETECT_2),
        Ok(0x01 | 0x03 | 0x04)
    )
}

/// Reads the device information block once.
fn read_info_block(bus: &mut Bus, address: u8) -> io::Result<([u8; DEVICE_INFO_SIZE], u8)> {
    bus.write_byte_data(address, REG_GET_DEVICE_INFO, 0x00)?;
    bus.write_byte_data(address, REG_BINARY_START, 0x00)?;

    let mut block = [0u8; DEVICE_INFO_SIZE];

    for byte in &mut block {
        *byte = bus.read_byte_data(address, REG_GET_BINARY_DATA)?;
    }

    let device_crc = bus.read_byte_data(address, REG_GET_CHECKSUM)?;
    Ok((block, device_crc))
}

/// Device information with a matching CRC, retrying a few times.
fn read_identity(bus: &mut Bus, address: u8) -> io::Result<Option<Identity>> {
    for _ in 0..DEVICE_INFO_ATTEMPTS {
        let (block, device_crc) = read_info_block(bus, address)?;

        if crc8(&block) == device_crc {
            return Ok(Some(parse_identity(&block)));
        }
    }

    Ok(None)
}

/// Polls the status register until the busy bit (0x08) is clear.
fn wait_ready(bus: &mut impl Port, address: u8) -> bool {
    for _ in 0..READY_RETRIES {
        if let Ok(status) = bus.read_byte_data(address, REG_STATUS) {
            if status & STATUS_BUSY == 0 {
                return true;
            }
        }

        thread::sleep(READY_DELAY);
    }

    false
}

/// Uploads `data` through the binary buffer and, when the device's CRC
/// agrees, applies it as configuration `config_id`.
fn upload_configuration(
    bus: &mut impl Port,
    address: u8,
    data: &[u8],
    config_id: u8,
) -> Result<(), Error> {
    let io_error = |err| Error::io(format!("writing to 0x{address:02x}"), err);

    bus.write_byte_data(address, REG_RESET_BUFFER, 0x00)
        .map_err(io_error)?;
    bus.write_byte_data(address, REG_BINARY_START, 0x00)
        .map_err(io_error)?;

    for &byte in data {
        bus.write_byte_data(address, REG_SET_BINARY_DATA, byte)
            .map_err(io_error)?;
    }

    let device_crc = bus
        .read_byte_data(address, REG_GET_CHECKSUM)
        .map_err(io_error)?;

    if device_crc != crc8(data) {
        return Err(Error::protocol(format!(
            "0x{address:02x}: the controller's checksum does not match the data sent"
        )));
    }

    bus.write_byte_data(address, REG_WRITE_CONFIGURATION, config_id)
        .map_err(io_error)?;
    wait_ready(bus, address);
    Ok(())
}

/// Sends a direct mode packet: block writes, or word writes when the
/// adapter cannot do block writes.
fn write_direct(bus: &mut impl Port, address: u8, packet: &[u8]) -> io::Result<()> {
    let writes = direct_block_writes(packet);
    let (register, bytes) = &writes[0];

    if bus.write_block_data(address, *register, bytes).is_ok() {
        for (register, bytes) in &writes[1..] {
            // OpenRGB does not check the second block
            let _ = bus.write_block_data(address, *register, bytes);
        }

        return Ok(());
    }

    for (register, value) in direct_word_writes(packet) {
        bus.write_word_data(address, register, value)?;
    }

    Ok(())
}

struct CorsairDram;

struct CorsairDramDevice {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    protocol: u8,
    led_count: usize,
    reverse: bool,
    /// The static effect has been selected (protocol below 4 only).
    static_selected: bool,
}

impl Device for CorsairDramDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let shared = self.bus.clone();
        let mut bus = smbus::lock(&shared);
        self.write_colors(&mut *bus, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.protocol)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = mode_list(self.protocol);
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        // OpenRGB sends nothing for "Direct"; the colours follow
        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        let shared = self.bus.clone();
        let mut bus = smbus::lock(&shared);
        self.write_mode(&mut *bus, mode, settings, colors)
    }
}

impl CorsairDramDevice {
    /// The colour path of `set_colors`: direct packets on protocol 4 and
    /// newer; on older controllers the static effect (selected once, unless
    /// a mode has replaced it) and the colour data.
    fn write_colors(&mut self, bus: &mut impl Port, colors: &[Rgb]) -> Result<(), Error> {
        if self.protocol >= DIRECT_PROTOCOL {
            let packet = direct_packet(colors, self.led_count, self.reverse);
            return write_direct(bus, self.address, &packet).map_err(|err| {
                Error::io(
                    format!("writing the colours to 0x{:02x}", self.address),
                    err,
                )
            });
        }

        if !self.static_selected {
            upload_configuration(
                bus,
                self.address,
                &static_effect_data(),
                ID_EFFECT_CONFIGURATION,
            )?;
            self.static_selected = true;
        }

        let data = static_color_data(colors, self.led_count, self.reverse);
        upload_configuration(bus, self.address, &data, ID_COLOR_DATA)
    }

    /// `DeviceUpdateMode` for a mode other than "Direct".
    fn write_mode(
        &mut self,
        bus: &mut impl Port,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let color_data = static_color_data(colors, self.led_count, self.reverse);

        // Whatever the effect is, the static one is no longer selected
        // unless that is the mode, so the next `set_colors` selects it again
        self.static_selected = false;
        send_mode(bus, self.address, mode, settings, &color_data)?;
        self.static_selected = mode.value == u32::from(MODE_STATIC);
        Ok(())
    }
}

impl CorsairDram {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        address: u8,
    ) -> Option<CorsairDramDevice> {
        let (identity, matched) = {
            let mut bus = smbus::lock(&adapter.bus);

            if !test_for_controller(&mut bus, address) {
                return None;
            }

            match read_identity(&mut bus, address) {
                Ok(Some(identity)) => {
                    let matched = model_index(identity.product_id);
                    (identity, matched)
                }
                Ok(None) => {
                    ctx.log(format!(
                        "0x{address:02x}: device information failed its checksum, skipped"
                    ));
                    return None;
                }
                Err(err) => {
                    ctx.log(format!(
                        "0x{address:02x}: reading the device information failed: {err}"
                    ));
                    return None;
                }
            }
        };

        if !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
            return None;
        }

        let (index, known) = matched;

        if !known {
            ctx.log(format!(
                "0x{address:02x}: unknown product id 0x{:04x}, treated as {}",
                identity.product_id, MODELS[index].name
            ));
        }

        let model = &MODELS[index];
        let info = DeviceInfo {
            id: id::smbus(&adapter.info, address),
            name: model.name.to_string(),
            vendor: "Corsair".to_string(),
            kind: DeviceKind::Dram,
            location: format!(
                "{} ({}), address 0x{:02x}, firmware {}, protocol {}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                address,
                identity.firmware,
                identity.protocol
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("DRAM", model.led_count)],
        };

        Some(CorsairDramDevice {
            info,
            bus: adapter.bus.clone(),
            address,
            protocol: identity.protocol,
            led_count: model.led_count,
            reverse: model.reverse,
            static_selected: false,
        })
    }
}

impl Driver for CorsairDram {
    fn name(&self) -> &'static str {
        "corsair_dram"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for adapter in &adapters {
            // OpenRGB IF_DRAM_SMBUS
            if !adapter.info.is_dram_smbus() {
                continue;
            }

            for address in SCAN_ADDRESSES {
                if let Some(device) = self.probe(ctx, adapter, address) {
                    devices.push(Box::new(device));
                }

                thread::sleep(PROBE_DELAY);
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if !MODELS.iter().any(|model| model.name == controller.name) {
            return None;
        }

        // Only the colour modes can be reproduced at boot
        if !matches!(
            controller.active_mode_name(),
            None | Some("Direct" | "Custom")
        ) {
            return None;
        }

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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeChoice};
    use crate::openrgb;

    /// A recording bus that behaves like the controller's checksum
    /// register: it reports the CRC-8 of the bytes sent through the binary
    /// buffer since the last start.
    #[derive(Default)]
    struct Recorder {
        buffer: Vec<u8>,
        /// (command, value) of every byte write, in order.
        writes: Vec<(u8, u8)>,
        /// Complete uploads: (configuration id, data).
        uploads: Vec<(u8, Vec<u8>)>,
        /// (command, bytes) of every block write, in order.
        blocks: Vec<(u8, Vec<u8>)>,
    }

    impl Port for Recorder {
        fn read_byte_data(&mut self, _address: u8, command: u8) -> io::Result<u8> {
            match command {
                REG_GET_CHECKSUM => Ok(crc8(&self.buffer)),
                REG_STATUS => Ok(0),
                _ => Err(io::Error::from_raw_os_error(5)),
            }
        }

        fn write_byte_data(&mut self, _address: u8, command: u8, value: u8) -> io::Result<()> {
            self.writes.push((command, value));

            match command {
                REG_BINARY_START => self.buffer.clear(),
                REG_SET_BINARY_DATA => self.buffer.push(value),
                REG_WRITE_CONFIGURATION => self.uploads.push((value, self.buffer.clone())),
                _ => {}
            }

            Ok(())
        }

        fn write_word_data(&mut self, _address: u8, _command: u8, _value: u16) -> io::Result<()> {
            Ok(())
        }

        fn write_block_data(&mut self, _address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
            self.blocks.push((command, bytes.to_vec()));
            Ok(())
        }
    }

    /// A device of the given protocol on a bus that is never used: the
    /// register traffic goes through a [`Recorder`] instead.
    fn test_device(protocol: u8) -> CorsairDramDevice {
        CorsairDramDevice {
            info: DeviceInfo {
                id: "test".into(),
                name: "Corsair Test".into(),
                vendor: "Corsair".into(),
                kind: DeviceKind::Dram,
                location: String::new(),
                driver: "corsair_dram".into(),
                zones: vec![ZoneInfo::fixed("DRAM", 2)],
            },
            bus: std::sync::Arc::new(std::sync::Mutex::new(
                Bus::open(std::path::Path::new("/dev/null"), false)
                    .expect("/dev/null opens for reading and writing"),
            )),
            address: 0x58,
            protocol,
            led_count: 2,
            reverse: false,
            static_selected: false,
        }
    }

    /// Checked settings of `name` as the configuration would build them.
    fn settings_for(modes: &[ModeInfo], choice: ModeChoice) -> (ModeInfo, ModeSettings) {
        let mode = modes
            .iter()
            .find(|mode| mode.name == choice.name)
            .unwrap()
            .clone();
        let settings = mode.settings(&choice);
        (mode, settings)
    }

    fn choice(name: &str) -> ModeChoice {
        ModeChoice {
            name: name.to_string(),
            ..ModeChoice::default()
        }
    }

    #[test]
    fn mode_lists_match_openrgb() {
        for protocol in [0, 3, 4, 5] {
            assert!(check_modes(&mode_list(protocol)).is_empty());
        }

        let old: Vec<String> = mode_list(3).into_iter().map(|mode| mode.name).collect();
        assert_eq!(
            old,
            [
                "Custom",
                "Color Shift",
                "Color Pulse",
                "Rainbow Wave",
                "Color Wave",
                "Visor",
                "Rain",
                "Marquee",
                "Rainbow",
                "Sequential"
            ]
        );

        let new = mode_list(4);
        assert_eq!(new.len(), 11);
        assert_eq!(new[0].name, "Direct");
        assert_eq!(new[0].value, 0xDD);
        assert_eq!(new[0].flags, ModeFlags::PER_LED_COLOR);
        assert!(!new[0].saves_automatically());
        assert!(new[1..].iter().all(ModeInfo::saves_automatically));

        let custom = &new[1];
        assert_eq!((custom.name.as_str(), custom.value), ("Custom", 0x10));
        assert_eq!(
            custom.flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::AUTOMATIC_SAVE
        );

        let shift = &new[2];
        assert_eq!((shift.speed_min, shift.speed_max), (0, 2));
        assert_eq!((shift.brightness_min, shift.brightness_max), (0, 255));
        assert_eq!(shift.defaults.brightness, 255);
        assert_eq!((shift.colors_min, shift.colors_max), (2, 2));
        assert_eq!(shift.defaults.colors, vec![Rgb::BLACK; 2]);
        assert_eq!(shift.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            shift.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );

        let wave = &new[4];
        assert_eq!(wave.name, "Rainbow Wave");
        assert_eq!(wave.defaults.direction, Direction::Down);
        assert_eq!(
            wave.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert!(!wave.has_brightness());
        assert_eq!(wave.defaults.color_mode, ColorMode::None);

        let visor = &new[6];
        assert_eq!(visor.defaults.direction, Direction::Vertical);
        assert_eq!(
            visor.directions(),
            [Direction::Horizontal, Direction::Vertical]
        );

        let marquee = &new[8];
        assert_eq!((marquee.colors_min, marquee.colors_max), (1, 1));
        assert_eq!(marquee.color_modes(), [ColorMode::ModeSpecific]);

        let sequential = &new[10];
        assert_eq!(sequential.name, "Sequential");
        assert_eq!(sequential.value, 9);
        assert_eq!((sequential.colors_min, sequential.colors_max), (1, 1));
        assert!(sequential.has(ModeFlags::RANDOM_COLOR));
    }

    #[test]
    fn effect_with_speed_brightness_and_colours() {
        let modes = mode_list(4);
        let (mode, settings) = settings_for(
            &modes,
            ModeChoice {
                name: "Color Pulse".to_string(),
                speed: Some(2),
                brightness: Some(128),
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::default()
            },
        );

        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x58, &mode, &settings, &[]).unwrap();

        assert_eq!(bus.uploads.len(), 1);
        let (id, data) = &bus.uploads[0];
        assert_eq!(*id, ID_EFFECT_CONFIGURATION);
        assert_eq!(
            data[..],
            [0x01, 2, 1, 2, 1, 2, 3, 128, 4, 5, 6, 128, 0, 0, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            bus.writes[..2],
            [(REG_RESET_BUFFER, 0), (REG_BINARY_START, 0)]
        );
    }

    #[test]
    fn random_colours_send_the_random_byte_and_no_colours() {
        let modes = mode_list(4);
        let (mode, settings) = settings_for(
            &modes,
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                colors: Some(vec![Rgb::new(9, 9, 9), Rgb::new(9, 9, 9)]),
                ..choice("Color Shift")
            },
        );

        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x58, &mode, &settings, &[]).unwrap();

        let data = &bus.uploads[0].1;
        assert_eq!(data[0], 0x00);
        assert_eq!(data[2], 0x00);
        assert_eq!(data[4..7], [0, 0, 0]);
        assert_eq!(data[7], 255);
        assert_eq!(data[8..11], [0, 0, 0]);
    }

    #[test]
    fn directions_map_like_openrgb() {
        let modes = mode_list(4);

        for (name, direction, byte) in [
            ("Rainbow Wave", Direction::Left, 2),
            ("Rainbow Wave", Direction::Right, 3),
            ("Rainbow Wave", Direction::Up, 0),
            ("Rainbow Wave", Direction::Down, 1),
            ("Visor", Direction::Horizontal, 3),
            ("Visor", Direction::Vertical, 1),
        ] {
            let (mode, settings) = settings_for(
                &modes,
                ModeChoice {
                    direction: Some(direction),
                    ..choice(name)
                },
            );
            let mut bus = Recorder::default();
            send_mode(&mut bus, 0x58, &mode, &settings, &[]).unwrap();
            assert_eq!(bus.uploads[0].1[3], byte, "{name} {direction}");
        }

        // A mode without a direction sends the initial one, "left"
        let (mode, settings) = settings_for(&modes, choice("Rainbow"));
        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x58, &mode, &settings, &[]).unwrap();
        assert_eq!(bus.uploads[0].1[..4], [0x08, 0, 1, 2]);
        assert_eq!(bus.uploads[0].1[7], 0);
    }

    #[test]
    fn single_colour_modes_leave_the_second_colour_zero() {
        let modes = mode_list(4);
        let (mode, settings) = settings_for(
            &modes,
            ModeChoice {
                colors: Some(vec![Rgb::new(7, 8, 9)]),
                ..choice("Marquee")
            },
        );

        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x58, &mode, &settings, &[]).unwrap();

        let data = &bus.uploads[0].1;
        assert_eq!(data[0], 0x07);
        assert_eq!(data[4..7], [7, 8, 9]);
        assert_eq!(data[8..11], [0, 0, 0]);
    }

    #[test]
    fn custom_mode_selects_the_static_effect_then_uploads_the_colours() {
        let modes = mode_list(3);
        let (mode, settings) = settings_for(&modes, choice("Custom"));
        let data = static_color_data(&[Rgb::new(1, 2, 3)], 2, false);

        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x58, &mode, &settings, &data).unwrap();

        assert_eq!(bus.uploads.len(), 2);
        assert_eq!(
            bus.uploads[0],
            (
                ID_EFFECT_CONFIGURATION,
                vec![0x10, 0, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
            )
        );
        assert_eq!(
            bus.uploads[1],
            (ID_COLOR_DATA, vec![1, 2, 3, 0xFF, 1, 2, 3, 0xFF])
        );
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        // Controllers without a direct mode: the next colours select the
        // static effect again, exactly as on a fresh instance
        let mut fresh = Recorder::default();
        test_device(3).write_colors(&mut fresh, &colors).unwrap();
        assert_eq!(fresh.uploads.len(), 2);

        let modes = mode_list(3);
        let (mode, settings) = settings_for(&modes, choice("Rainbow Wave"));
        let mut device = test_device(3);
        let mut bus = Recorder::default();
        device
            .write_mode(&mut bus, &mode, &settings, &colors)
            .unwrap();
        assert_eq!(bus.uploads.len(), 1);

        let mut after = Recorder::default();
        device.write_colors(&mut after, &colors).unwrap();
        assert_eq!(after.uploads, fresh.uploads);

        // "Custom" is the static effect itself: only the colours follow
        let (mode, settings) = settings_for(&modes, choice("Custom"));
        let mut device = test_device(3);
        device
            .write_mode(&mut Recorder::default(), &mode, &settings, &colors)
            .unwrap();
        let mut after = Recorder::default();
        device.write_colors(&mut after, &colors).unwrap();
        assert_eq!(after.uploads, fresh.uploads[1..]);

        // Protocol 4 and newer: the direct packets are the same on a fresh
        // instance and after an effect
        let mut fresh = Recorder::default();
        test_device(5).write_colors(&mut fresh, &colors).unwrap();
        assert!(!fresh.blocks.is_empty());

        let modes = mode_list(5);
        let (mode, settings) = settings_for(&modes, choice("Rainbow Wave"));
        let mut device = test_device(5);
        device
            .write_mode(&mut Recorder::default(), &mode, &settings, &colors)
            .unwrap();
        let mut after = Recorder::default();
        device.write_colors(&mut after, &colors).unwrap();
        assert_eq!(after.blocks, fresh.blocks);
        assert!(after.uploads.is_empty());
    }

    #[test]
    fn a_checksum_mismatch_is_an_error_and_applies_nothing() {
        struct BadChecksum(Recorder);

        impl Port for BadChecksum {
            fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8> {
                self.0.read_byte_data(address, command).map(|value| {
                    if command == REG_GET_CHECKSUM {
                        !value
                    } else {
                        value
                    }
                })
            }

            fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
                self.0.write_byte_data(address, command, value)
            }

            fn write_word_data(&mut self, a: u8, c: u8, v: u16) -> io::Result<()> {
                self.0.write_word_data(a, c, v)
            }

            fn write_block_data(&mut self, a: u8, c: u8, b: &[u8]) -> io::Result<()> {
                self.0.write_block_data(a, c, b)
            }
        }

        let modes = mode_list(4);
        let (mode, settings) = settings_for(&modes, choice("Rainbow"));
        let mut bus = BadChecksum(Recorder::default());

        assert!(send_mode(&mut bus, 0x58, &mode, &settings, &[]).is_err());
        assert!(bus.0.uploads.is_empty());
    }

    #[test]
    fn crc8_matches_the_smbus_check_value() {
        assert_eq!(crc8(b"123456789"), 0xF4);
        assert_eq!(crc8(&[]), 0x00);
        assert_eq!(crc8(&[0x01]), 0x07);
    }

    #[test]
    fn model_table() {
        assert_eq!(
            MODELS[model_index(0x0201).0].name,
            "Corsair Dominator Platinum RGB DDR4"
        );
        assert_eq!(model_index(0x0811), (5, true));
        assert_eq!(model_index(0x0B01), (8, true));
        assert_eq!(model_index(0xFFFF), (0, false));
        assert_eq!(MODELS[model_index(0x0400).0].led_count, 6);
        assert!(MODELS[model_index(0x0600).0].reverse);
        assert!(!MODELS[model_index(0x0900).0].reverse);

        // Product ids are unique across the table
        let mut pids: Vec<u16> = MODELS
            .iter()
            .flat_map(|model| model.pids.iter().copied())
            .collect();
        let count = pids.len();
        pids.sort_unstable();
        pids.dedup();
        assert_eq!(pids.len(), count);
    }

    #[test]
    fn direct_packet_layout() {
        let colors: Vec<Rgb> = (0..10).map(|n| Rgb::new(n, n + 1, n + 2)).collect();
        let packet = direct_packet(&colors, 10, false);

        assert_eq!(packet.len(), 32);
        assert_eq!(packet[0], 10);
        assert_eq!(&packet[1..4], &[0, 1, 2]);
        assert_eq!(&packet[28..31], &[9, 10, 11]);
        assert_eq!(packet[31], crc8(&packet[..31]));
    }

    #[test]
    fn reversed_packet_starts_with_the_last_colour() {
        let colors: Vec<Rgb> = (0..12).map(|n| Rgb::new(n, 0, 0)).collect();
        let packet = direct_packet(&colors, 12, true);

        assert_eq!(packet.len(), 38);
        assert_eq!(packet[1], 11);
        assert_eq!(packet[34], 0);

        // Fewer colours repeat the last one
        let short = direct_packet(&[Rgb::new(1, 2, 3)], 6, false);
        assert_eq!(short.len(), 20);
        assert_eq!(&short[16..19], &[1, 2, 3]);
    }

    #[test]
    fn block_writes_split_at_32_bytes() {
        let packet = direct_packet(&[Rgb::WHITE], 12, true);
        let writes = direct_block_writes(&packet);

        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0].0, 0x31);
        assert_eq!(writes[0].1, packet[..32]);
        assert_eq!(writes[1].0, 0x32);
        assert_eq!(writes[1].1, packet[32..]);

        // A 6 LED packet is 20 bytes and goes out zero padded to 32
        let small = direct_packet(&[Rgb::WHITE], 6, false);
        let writes = direct_block_writes(&small);
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].1.len(), 32);
        assert_eq!(writes[0].1[..20], small[..]);
        assert!(writes[0].1[20..].iter().all(|&byte| byte == 0));

        // 10 LEDs fill the first block exactly
        let exact = direct_packet(&[Rgb::WHITE], 10, false);
        assert_eq!(direct_block_writes(&exact).len(), 1);
    }

    #[test]
    fn word_writes_pack_bytes_like_openrgb() {
        let packet: Vec<u8> = (1..=8).collect();
        let writes = direct_word_writes(&packet);

        // Bytes 1,2 -> word, byte 3 -> nibbles of both registers, bytes 4,5 -> word
        assert_eq!(writes[0], (0x93, 0x0201));
        assert_eq!(writes[1], (0xA0, 0x0504));
        // Second group starts at byte 6: no 0x90 marker
        assert_eq!(writes[2], (0xA0 | 0x08, 0x0706));
        assert_eq!(writes[3], (0xA0, 0x0000));
        assert_eq!(writes.len(), 4);

        // A single trailing byte needs only the first register
        let writes = direct_word_writes(&[0x11]);
        assert_eq!(writes, vec![(0x90, 0x0011)]);

        // Every byte of a real packet is carried exactly once
        let packet = direct_packet(&[Rgb::new(0xAB, 0xCD, 0xEF)], 12, true);
        let writes = direct_word_writes(&packet);
        assert_eq!(writes[0].0 & 0xF0, 0x90);
        assert!(writes
            .iter()
            .skip(1)
            .all(|&(register, _)| register & 0xF0 == 0xA0));
    }

    #[test]
    fn static_mode_packets() {
        let data = static_color_data(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)], 2, true);
        assert_eq!(data, [4, 5, 6, 0xFF, 1, 2, 3, 0xFF]);

        let effect = static_effect_data();
        assert_eq!(effect.len(), 20);
        assert_eq!(effect[0], 0x10);
        assert_eq!(effect[2], 0x01);
        assert!(effect[3..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn parses_device_information() {
        let mut block = [0u8; 32];
        block[0] = 0x1C;
        block[1] = 0x1B;
        block[2] = 0x01;
        block[3] = 0x07;
        block[8] = 2;
        block[9] = 1;
        block[10] = 0x34;
        block[11] = 0x12;
        block[28] = 4;

        let identity = parse_identity(&block);
        assert_eq!(identity.vendor_id, 0x1B1C);
        assert_eq!(identity.product_id, 0x0701);
        assert_eq!(identity.firmware, "1.2.4660");
        assert_eq!(identity.protocol, 4);
        assert_eq!(
            MODELS[model_index(identity.product_id).0].name,
            "Corsair Vengeance RGB DDR5"
        );
    }

    #[test]
    fn imports_corsair_modules() {
        let profile = r#"{"controllers": [
            {"name": "Corsair Dominator Platinum RGB DDR5", "active_mode": 0,
             "modes": [{"name": "Direct"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x19",
             "colors": [255, 65280]},
            {"name": "Corsair Vengeance RGB Pro DDR4", "active_mode": 3,
             "modes": [{"name": "Direct"}, {"name": "Custom"}, {"name": "Color Shift"}, {"name": "Rainbow"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x58",
             "colors": [255]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        assert_eq!(result.config.devices.len(), 1);

        let device = &result.config.devices[0];
        assert_eq!(device.id, "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x19");
        assert_eq!(device.name, "Corsair Dominator Platinum RGB DDR5");
        assert_eq!(
            device.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
        assert_eq!(result.skipped.len(), 1);
    }
}
