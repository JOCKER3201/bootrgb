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
//! Older controllers (protocol below 4) have no direct mode. For them the
//! controller is switched to its static ("Custom") effect once, then the
//! colour data (R, G, B, 0xFF per LED) is uploaded into the device buffer
//! and applied. OpenRGB marks this mode "automatic save": the controller
//! itself keeps these settings. That is inherent to the protocol; bootrgb
//! never calls any other save path.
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
fn wait_ready(bus: &mut Bus, address: u8) -> bool {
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
    bus: &mut Bus,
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
fn write_direct(bus: &mut Bus, address: u8, packet: &[u8]) -> io::Result<()> {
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
        let mut bus = smbus::lock(&self.bus);

        if self.protocol >= DIRECT_PROTOCOL {
            let packet = direct_packet(colors, self.led_count, self.reverse);
            return write_direct(&mut bus, self.address, &packet).map_err(|err| {
                Error::io(
                    format!("writing the colours to 0x{:02x}", self.address),
                    err,
                )
            });
        }

        if !self.static_selected {
            upload_configuration(
                &mut bus,
                self.address,
                &static_effect_data(),
                ID_EFFECT_CONFIGURATION,
            )?;
            self.static_selected = true;
        }

        let data = static_color_data(colors, self.led_count, self.reverse);
        upload_configuration(&mut bus, self.address, &data, ID_COLOR_DATA)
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
    use crate::openrgb;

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
