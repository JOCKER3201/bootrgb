// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ENE SMBus RGB controllers on DRAM modules (G.Skill Trident Z5 RGB,
//! T-Force Delta, Geil, ...).
//!
//! Register access, the remapping of modules from the shared power-up
//! address and the per-version register layout follow OpenRGB's
//! `ENESMBusController` and `ENESMBusControllerDetect.cpp`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Differences from OpenRGB, all on the safe side:
//! - Remapping writes through 0x77 only when the device there carries the
//!   ENE register signature (OpenRGB only checks that 0x77 answers).
//! - Modules are only moved to 0x70-0x76 and only 0x70-0x77 is scanned;
//!   OpenRGB continues with 0x4F (DDR5 PMIC range), 0x66, 0x67, 0x39-0x3D
//!   for more than seven modules.
//! - No remapping at all in a dry run.
//! - Controllers with an unknown version string are skipped instead of
//!   being driven with guessed registers.
//!
//! Lighting modes are the shared ENE table of `ene_smbus` (OpenRGB
//! `RGBController_ENESMBus`): ten modes, plus "Double Fade" on
//! AUDA0-E6K5-0101 modules whose configuration table lists the DRAM 3
//! channel. Modes end with the apply value 0x01, never with the EEPROM save
//! value 0xAA.
//!
//! Detection traffic per scanned address after the remap: the signature
//! reads (0xA0-0xAF), then ENE register reads, each a register-pointer word
//! write (command 0x00) followed by a byte read (command 0x81): the Micron
//! check (0x1030, 16 bytes), the version string (0x1000, 16 bytes) and the
//! LED count (configuration table byte 2, or 3 on AUMA0-E6K5-0107 and
//! newer). AUDA0-E6K5-0101 modules (the G.Skill DDR5 modules on 0x71 and
//! 0x73) also get the eight channel bytes of the configuration table
//! (0x1C13-0x1C1A) that OpenRGB's Mode 14 check searches for the DRAM 3
//! channel: eight more pointer writes and byte reads than commit 68c85f2
//! (0.3.6) made. OpenRGB 1.1 reads the whole 64-byte table (0x1C00-0x1C3F)
//! of every controller; bootrgb reads only these bytes. A failed read
//! counts as no Mode 14.
//!
//! Colours end effects without any cached state: every
//! [`Device::set_colors`] writes the direct colours, the direct flag
//! (0x8020 = 1) and apply, which is what OpenRGB's "Direct" mode
//! (`SetDirect(true)`) sends after an effect. A mode set by this process or
//! left running by an earlier one (another `bootrgb` command, the boot
//! service) is covered the same way; the mode register keeps the effect
//! underneath the direct colours, as in OpenRGB.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};
use crate::spd;

use super::ene_smbus::{self, BusPort, EffectColors, Port};

const REG_DEVICE_NAME: u16 = 0x1000;
const REG_MICRON_CHECK: u16 = 0x1030;
const REG_CONFIG_TABLE: u16 = 0x1C00;
const REG_COLORS_DIRECT_V1: u16 = 0x8000;
const REG_COLORS_DIRECT_V2: u16 = 0x8100;
/// Start of the effect colours that follow the version 1 direct colours.
const REG_COLORS_EFFECT_V1: u16 = 0x8010;
/// Start of the effect colours that follow the version 2 direct colours.
const REG_COLORS_EFFECT_V2: u16 = 0x8160;
const REG_DIRECT: u16 = 0x8020;
const REG_APPLY: u16 = 0x80A0;
const REG_SLOT_INDEX: u16 = 0x80F8;
const REG_I2C_ADDRESS: u16 = 0x80F9;

const APPLY_VALUE: u8 = 0x01;
const CONFIG_LED_COUNT: u16 = 0x02;
const CONFIG_LED_COUNT_0107: u16 = 0x03;

/// Largest block OpenRGB writes to an ENE controller over SMBus.
const MAX_BLOCK: usize = 3;

/// Address every ENE DRAM controller answers on after power-up.
pub const DEFAULT_ADDRESS: u8 = 0x77;

/// Addresses modules are moved to, in the order OpenRGB assigns them, so
/// slot n normally ends up at 0x70 + n.
pub const REMAP_ADDRESSES: [u8; 7] = [0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76];

/// Addresses scanned for modules, remapped or not.
pub const SCAN_ADDRESSES: [u8; 8] = [0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77];

/// OpenRGB's ENE OpenRGB controller name for DRAM.
const OPENRGB_NAME: &str = "ENE DRAM";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EneDram)]
}

/// Direct colour register and LED-count offset for a version string,
/// from OpenRGB's `ENESMBusController` constructor.
fn version_layout(version: &str) -> Option<(u16, u16)> {
    Some(match version {
        "LED-0116" | "DIMM_LED-0102" | "DIMM_LED-0103" | "AUMA0-E8K4-0101" => {
            (REG_COLORS_DIRECT_V1, CONFIG_LED_COUNT)
        }
        "AUDA0-E6K5-0101" | "AUMA0-E6K5-0104" | "AUMA0-E6K5-0105" | "AUMA0-E6K5-0106" => {
            (REG_COLORS_DIRECT_V2, CONFIG_LED_COUNT)
        }
        "AUMA0-E6K5-0107" | "AUMA0-E6K5-1110" | "AUMA0-E6K5-1111" | "AUMA0-E6K5-1107"
        | "AUMA0-E6K5-0008" | "AUMA0-E6K5-1113" | "AUMA0-E6K5-1114" => {
            (REG_COLORS_DIRECT_V2, CONFIG_LED_COUNT_0107)
        }
        _ => return None,
    })
}

fn set_register(bus: &mut Bus, address: u8, register: u16) -> io::Result<()> {
    bus.write_word_data(address, 0x00, register.swap_bytes())
}

fn read_register(bus: &mut Bus, address: u8, register: u16) -> io::Result<u8> {
    set_register(bus, address, register)?;
    bus.read_byte_data(address, 0x81)
}

fn write_register(bus: &mut Bus, address: u8, register: u16, value: u8) -> io::Result<()> {
    set_register(bus, address, register)?;
    bus.write_byte_data(address, 0x01, value)
}

fn read_string(bus: &mut Bus, address: u8, register: u16, length: u16) -> io::Result<String> {
    let mut bytes = Vec::with_capacity(usize::from(length));

    for offset in 0..length {
        bytes.push(read_register(bus, address, register + offset)?);
    }

    let end = bytes
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(bytes.len());
    Ok(String::from_utf8_lossy(&bytes[..end]).into_owned())
}

/// True when a device answers at `address` and registers 0xA0-0xAF read back
/// 0-15, the ENE signature. Plain SMBus reads only.
pub fn has_ene_signature(bus: &mut Bus, address: u8) -> bool {
    if bus.read_byte(address).is_err() && bus.read_byte_data(address, 0x00).is_err() {
        return false;
    }

    (0xA0u8..0xB0).all(|register| matches!(bus.read_byte_data(address, register), Ok(value) if value == register - 0xA0))
}

/// An ENE controller found on the bus.
pub struct Module {
    pub address: u8,
    pub version: String,
    pub led_count: usize,
    direct_register: Option<u16>,
    /// Whether the module runs "Double Fade" (mode 14).
    pub supports_mode_14: bool,
}

/// Identifies the ENE controller at `address`, if there is one (OpenRGB
/// `TestForENESMBusController` plus the version and LED count read).
pub fn probe(bus: &mut Bus, address: u8) -> Option<Module> {
    if !has_ene_signature(bus, address) {
        return None;
    }

    // OpenRGB skips Micron modules, which answer like ENE but are not
    if read_string(bus, address, REG_MICRON_CHECK, 16).ok()? == "Micron" {
        return None;
    }

    let version = read_string(bus, address, REG_DEVICE_NAME, 16).ok()?;
    let layout = version_layout(&version);
    let count_offset = layout.map_or(CONFIG_LED_COUNT, |(_, offset)| offset);
    let led_count = usize::from(read_register(bus, address, REG_CONFIG_TABLE + count_offset).ok()?);
    let supports_mode_14 = supports_mode_14(bus, address, &version);

    Some(Module {
        address,
        version,
        led_count,
        direct_register: layout.map(|(register, _)| register),
        supports_mode_14,
    })
}

/// OpenRGB's Mode 14 check: only AUDA0-E6K5-0101 controllers, and only when
/// a zone of the configuration table is on the DRAM 3 channel. Reads the
/// eight channel bytes for those controllers alone; a failed read counts as
/// no support.
fn supports_mode_14(bus: &mut Bus, address: u8, version: &str) -> bool {
    let Some(offsets) = ene_smbus::mode_14_channels(version) else {
        return false;
    };

    let channels: io::Result<Vec<u8>> = offsets
        .map(|offset| {
            let offset = u16::try_from(offset).unwrap_or(u16::MAX);
            read_register(bus, address, REG_CONFIG_TABLE + offset)
        })
        .collect();

    channels.is_ok_and(|channels| ene_smbus::has_dram_3_channel(&channels))
}

/// Result of [`remap`].
pub enum Remap {
    /// Nothing answers on the power-up address.
    NotNeeded,
    /// Something answers on 0x77 without the ENE signature; left alone.
    Foreign,
    /// Dry run: modules are waiting on 0x77, nothing was written.
    Skipped,
    /// (slot, new address) for every slot that was assigned an address.
    Done(Vec<(u8, u8)>),
}

/// Moves modules still answering on 0x77 to their own addresses, the way
/// OpenRGB does: for slot n the next free address is written through 0x77,
/// and only the module sitting in slot n takes it. Nothing is written unless
/// 0x77 carries the ENE signature.
pub fn remap(bus: &mut Bus, dry_run: bool) -> io::Result<Remap> {
    if bus.read_byte(DEFAULT_ADDRESS).is_err() {
        return Ok(Remap::NotNeeded);
    }

    if !has_ene_signature(bus, DEFAULT_ADDRESS) {
        return Ok(Remap::Foreign);
    }

    if dry_run {
        return Ok(Remap::Skipped);
    }

    let mut assigned = Vec::new();
    let mut index = 0;

    for slot in 0u8..8 {
        if bus.read_byte(DEFAULT_ADDRESS).is_err() {
            break;
        }

        while index < REMAP_ADDRESSES.len() && bus.read_byte(REMAP_ADDRESSES[index]).is_ok() {
            index += 1;
        }

        if index >= REMAP_ADDRESSES.len() {
            break;
        }

        let target = REMAP_ADDRESSES[index];
        write_register(bus, DEFAULT_ADDRESS, REG_SLOT_INDEX, slot)?;
        write_register(bus, DEFAULT_ADDRESS, REG_I2C_ADDRESS, target << 1)?;

        assigned.push((slot, target));
        index += 1;
    }

    Ok(Remap::Done(assigned))
}

/// Switches the module to direct mode with one colour per LED. Missing
/// colours repeat the last one given.
pub fn set_direct_colors(bus: &mut Bus, module: &Module, colors: &[Rgb]) -> io::Result<()> {
    write_direct_colors(&mut BusPort::new(bus, module.address), module, colors)
}

/// [`set_direct_colors`] through `port`: the colour blocks, then the
/// direct flag and apply (OpenRGB `SetAllColorsDirect` and
/// `SetDirect(true)`).
fn write_direct_colors(port: &mut dyn Port, module: &Module, colors: &[Rgb]) -> io::Result<()> {
    let register = module.direct_register.ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::Unsupported,
            "unsupported ENE controller version",
        )
    })?;

    // Second guard; probe results with more LEDs are never reported.
    let led_count = module.led_count.min(max_direct_leds(register));
    let mut buffer = Vec::with_capacity(led_count * 3);

    for led in 0..led_count {
        let color = colors
            .get(led)
            .or(colors.last())
            .copied()
            .unwrap_or(Rgb::BLACK);

        // ENE stores each LED as red, blue, green
        buffer.extend_from_slice(&[color.r, color.b, color.g]);
    }

    // Colours first, so switching to direct mode shows them at once; the
    // port writes a block or, like OpenRGB, falls back to single bytes
    for (chunk_index, chunk) in buffer.chunks(MAX_BLOCK).enumerate() {
        let offset = u16::try_from(chunk_index * MAX_BLOCK).unwrap_or(u16::MAX);
        port.write_block(register + offset, chunk)?;
    }

    port.write_register(REG_DIRECT, 1)?;
    port.write_register(REG_APPLY, APPLY_VALUE)
}

/// The most LEDs whose direct colours fit below the next register block.
/// OpenRGB documents 15 bytes (5 LEDs) for version 1 and 30 bytes (10 LEDs)
/// for version 2; bootrgb allows the documented size and refuses larger
/// counts, so a garbled config-table read can never spread colour bytes over
/// the effect colours or the control registers (0x8020 direct, 0x80A0
/// apply/save, 0x80F9 I2C address) that follow them.
fn max_direct_leds(register: u16) -> usize {
    let room = match register {
        REG_COLORS_DIRECT_V1 => REG_COLORS_EFFECT_V1 - REG_COLORS_DIRECT_V1,
        REG_COLORS_DIRECT_V2 => REG_COLORS_EFFECT_V2 - REG_COLORS_DIRECT_V2,
        _ => 0,
    };
    let documented = match register {
        REG_COLORS_DIRECT_V1 => 5,
        REG_COLORS_DIRECT_V2 => 10,
        _ => 0,
    };
    documented.min(usize::from(room) / 3)
}

/// Where the effect colours of `module` go; `None` for an unknown
/// version, which detection never reports.
fn effect_colors(module: &Module) -> Option<EffectColors> {
    module.direct_register.map(|register| {
        EffectColors::new(register, module.led_count.min(max_direct_leds(register)))
    })
}

/// Runs a mode other than "Direct" on `module` through `port`.
fn write_mode(
    port: &mut dyn Port,
    module: &Module,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> io::Result<()> {
    let effect = effect_colors(module).ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::Unsupported,
            "unsupported ENE controller version",
        )
    })?;

    ene_smbus::write_mode(port, mode, settings, effect, colors)
}

struct EneDram;

struct EneDramDevice {
    info: DeviceInfo,
    bus: SharedBus,
    module: Module,
}

impl Device for EneDramDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);
        set_direct_colors(&mut bus, &self.module, colors).map_err(|err| {
            Error::io(
                format!("writing the colours to 0x{:02x}", self.module.address),
                err,
            )
        })
    }

    fn modes(&self) -> Vec<ModeInfo> {
        ene_smbus::mode_list(self.module.supports_mode_14)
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

        if ene_smbus::is_direct_mode(&mode) {
            return self.set_colors(colors);
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort::new(&mut bus, self.module.address);

        write_mode(&mut port, &self.module, &mode, settings, colors).map_err(|err| {
            Error::io(
                format!(
                    "setting mode `{}` on 0x{:02x}",
                    mode.name, self.module.address
                ),
                err,
            )
        })
    }
}

/// "G.Skill DDR5" when every occupied slot on the bus agrees, else "".
fn memory_description(slots: &[spd::SpdSlot]) -> (String, String) {
    let Some(first) = slots.first() else {
        return (String::new(), String::new());
    };

    let vendor = if slots.iter().all(|slot| slot.jedec_id == first.jedec_id) {
        spd::jedec_vendor_name(first.jedec_id)
            .unwrap_or("")
            .to_string()
    } else {
        String::new()
    };

    let memory_type = if slots
        .iter()
        .all(|slot| slot.memory_type == first.memory_type)
    {
        spd::memory_type_name(first.memory_type).to_string()
    } else {
        String::new()
    };

    (vendor, memory_type)
}

impl EneDram {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        index: usize,
        adapter: &Adapter,
    ) -> Vec<Box<dyn Device>> {
        let mut modules = Vec::new();

        {
            let mut bus = smbus::lock(&adapter.bus);

            match remap(&mut bus, ctx.dry_run) {
                Ok(Remap::NotNeeded) => {}
                Ok(Remap::Foreign) => ctx.log(format!(
                    "{}: a device answers on 0x77 without the ENE signature, not remapping",
                    adapter.info.name
                )),
                Ok(Remap::Skipped) => ctx.log(format!(
                    "{}: dry run, modules are still on 0x77 and were not remapped",
                    adapter.info.name
                )),
                Ok(Remap::Done(assigned)) => {
                    for (slot, address) in assigned {
                        ctx.log(format!(
                            "{}: slot {slot} -> 0x{address:02x}",
                            adapter.info.name
                        ));
                    }
                }
                Err(err) => ctx.log(format!("{}: remapping failed: {err}", adapter.info.name)),
            }

            for address in SCAN_ADDRESSES {
                if let Some(module) = probe(&mut bus, address) {
                    modules.push(module);
                }
            }
        }

        let (vendor, memory_type) = memory_description(ctx.spd(index));
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for module in modules {
            if module.led_count == 0 {
                continue;
            }

            let Some(register) = module.direct_register else {
                ctx.log(format!(
                    "0x{:02x}: unknown ENE controller version `{}`, skipped",
                    module.address, module.version
                ));
                continue;
            };

            if module.led_count > max_direct_leds(register) {
                ctx.log(format!(
                    "0x{:02x}: ENE controller `{}` reports {} LEDs, more than its \
                     direct colour block holds; skipped",
                    module.address, module.version, module.led_count
                ));
                continue;
            }

            if !ctx.claim(format!(
                "i2c-{}:0x{:02x}",
                adapter.info.number, module.address
            )) {
                continue;
            }

            let name = match (vendor.is_empty(), memory_type.is_empty()) {
                (false, false) => format!("{vendor} {memory_type} DRAM"),
                (false, true) => format!("{vendor} DRAM"),
                (true, false) => format!("{memory_type} DRAM"),
                (true, true) => OPENRGB_NAME.to_string(),
            };

            let info = DeviceInfo {
                id: id::smbus(&adapter.info, module.address),
                name,
                vendor: if vendor.is_empty() {
                    "ENE".to_string()
                } else {
                    vendor.clone()
                },
                kind: DeviceKind::Dram,
                location: format!(
                    "{} ({}), address 0x{:02x}, controller {}",
                    adapter.info.dev_path.display(),
                    adapter.info.name,
                    module.address,
                    module.version
                ),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("DRAM", module.led_count)],
            };

            devices.push(Box::new(EneDramDevice {
                info,
                bus: adapter.bus.clone(),
                module,
            }));
        }

        devices
    }
}

impl Driver for EneDram {
    fn name(&self) -> &'static str {
        "ene"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices = Vec::new();

        for (index, adapter) in adapters.iter().enumerate() {
            // OpenRGB IF_DRAM_SMBUS
            if adapter.info.is_dram_smbus() {
                devices.extend(self.detect_on(ctx, index, adapter));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != OPENRGB_NAME {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            OPENRGB_NAME,
            colors,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use crate::openrgb;

    #[test]
    fn led_count_is_bounded() {
        assert_eq!(max_direct_leds(REG_COLORS_DIRECT_V1), 5);
        assert_eq!(max_direct_leds(REG_COLORS_DIRECT_V2), 10);
        assert!(0xFF > max_direct_leds(REG_COLORS_DIRECT_V2));
        // The user's AUDA0-E6K5-0101 modules report 8 LEDs.
        assert!(8 <= max_direct_leds(REG_COLORS_DIRECT_V2));
    }

    #[test]
    fn version_table() {
        assert_eq!(
            version_layout("AUDA0-E6K5-0101"),
            Some((REG_COLORS_DIRECT_V2, CONFIG_LED_COUNT))
        );
        assert_eq!(
            version_layout("DIMM_LED-0102"),
            Some((REG_COLORS_DIRECT_V1, CONFIG_LED_COUNT))
        );
        assert_eq!(
            version_layout("AUMA0-E6K5-1111"),
            Some((REG_COLORS_DIRECT_V2, CONFIG_LED_COUNT_0107))
        );
        assert_eq!(version_layout("SOMETHING"), None);
    }

    #[test]
    fn imports_dram_modules() {
        let profile = r#"{"controllers": [
            {"name": "X870 AORUS ELITE WIFI7", "location": "HID: /dev/hidraw10", "colors": [1, 2]},
            {"name": "ENE DRAM", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x73",
             "colors": [255, 65280, 16711680]},
            {"name": "ENE DRAM", "active_mode": 1, "modes": [{"name": "Direct"}, {"name": "Off"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x71",
             "colors": [65280]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 2);
        assert_eq!(
            devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x73"
        );
        assert_eq!(
            devices[0].colors,
            vec![
                Rgb::new(255, 0, 0),
                Rgb::new(0, 255, 0),
                Rgb::new(0, 0, 255)
            ]
        );
        assert_eq!(
            devices[1].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x71"
        );
        assert_eq!(devices[1].colors, vec![Rgb::BLACK]);
        assert_eq!(
            result.skipped,
            ["X870 AORUS ELITE WIFI7 (HID: /dev/hidraw10)"]
        );
    }

    /// Records what a mode sends to the module.
    #[derive(Default)]
    struct Recorder {
        ops: Vec<(u16, Vec<u8>)>,
    }

    impl Port for Recorder {
        fn read_register(&mut self, _register: u16) -> io::Result<u8> {
            Ok(0)
        }

        fn write_register(&mut self, register: u16, value: u8) -> io::Result<()> {
            self.ops.push((register, vec![value]));
            Ok(())
        }

        fn write_block(&mut self, register: u16, bytes: &[u8]) -> io::Result<()> {
            assert!(bytes.len() <= MAX_BLOCK);
            self.ops.push((register, bytes.to_vec()));
            Ok(())
        }

        fn max_block(&self) -> usize {
            MAX_BLOCK
        }
    }

    fn module(version: &str, led_count: usize, supports_mode_14: bool) -> Module {
        Module {
            address: 0x71,
            version: version.to_string(),
            led_count,
            direct_register: version_layout(version).map(|(register, _)| register),
            supports_mode_14,
        }
    }

    fn one(register: u16, value: u8) -> (u16, Vec<u8>) {
        (register, vec![value])
    }

    #[test]
    fn dram_mode_lists() {
        let plain = ene_smbus::mode_list(module("AUDA0-E6K5-0101", 8, false).supports_mode_14);
        let with_14 = ene_smbus::mode_list(module("AUDA0-E6K5-0101", 8, true).supports_mode_14);

        assert!(check_modes(&plain).is_empty());
        assert!(check_modes(&with_14).is_empty());
        assert_eq!(plain.len(), 10);
        assert_eq!(with_14.len(), 11);
        assert_eq!(with_14[10].name, "Double Fade");
    }

    #[test]
    fn breathing_on_the_owners_ddr5_modules() {
        // AUDA0-E6K5-0101 with eight LEDs: version 2 effect colours
        let module = module("AUDA0-E6K5-0101", 8, true);
        let modes = ene_smbus::mode_list(module.supports_mode_14);
        let breathing = &modes[3];
        let mut choice = ModeChoice::new("Breathing");
        choice.speed = Some(4);
        let settings = breathing.settings(&choice);
        let colors: Vec<Rgb> = (0..8u8).map(|n| Rgb::new(n, n + 10, n + 20)).collect();
        let mut port = Recorder::default();

        write_mode(&mut port, &module, breathing, &settings, &colors).unwrap();

        let mut expected = vec![
            one(0x8021, 0x02),
            one(0x8022, 0x04),
            one(0x8023, 0x00),
            one(0x80A0, 0x01),
            one(0x8020, 0x00),
            one(0x80A0, 0x01),
        ];
        let bytes: Vec<u8> = colors
            .iter()
            .flat_map(|color| [color.r, color.b, color.g])
            .collect();
        for (index, chunk) in bytes.chunks(MAX_BLOCK).enumerate() {
            expected.push((0x8160 + (index * MAX_BLOCK) as u16, chunk.to_vec()));
        }
        expected.push(one(0x80A0, 0x01));

        assert_eq!(port.ops, expected);
        assert!(port
            .ops
            .iter()
            .all(|(register, bytes)| *register != REG_APPLY || bytes == &[APPLY_VALUE]));
    }

    #[test]
    fn random_double_fade_and_version_1_modules() {
        let module_v2 = module("AUDA0-E6K5-0101", 8, true);
        let modes = ene_smbus::mode_list(true);

        let mut choice = ModeChoice::new("Chase");
        choice.color_mode = Some(ColorMode::Random);
        let mut port = Recorder::default();
        write_mode(
            &mut port,
            &module_v2,
            &modes[8],
            &modes[8].settings(&choice),
            &[],
        )
        .unwrap();
        assert_eq!(port.ops[0], one(0x8021, 10));
        assert_eq!(port.ops.len(), 6);

        let mut port = Recorder::default();
        write_mode(&mut port, &module_v2, &modes[10], &modes[10].defaults, &[]).unwrap();
        assert_eq!(
            port.ops[..3],
            [one(0x8021, 14), one(0x8022, 2), one(0x8023, 0)]
        );

        // Trident Z RGB: version 1, effect colours at 0x8010
        let module_v1 = module("DIMM_LED-0102", 5, false);
        let mut port = Recorder::default();
        write_mode(
            &mut port,
            &module_v1,
            &modes[4],
            &modes[4].defaults,
            &[Rgb::new(9, 8, 7)],
        )
        .unwrap();
        assert_eq!(
            port.ops[..6],
            [
                one(0x8021, 3),
                one(0x8022, 2),
                one(0x8023, 0),
                one(0x80A0, 1),
                one(0x8020, 0),
                one(0x80A0, 1),
            ]
        );
        assert_eq!(port.ops[6], (0x8010, vec![9, 7, 8]));
        assert_eq!(port.ops[10], (0x801C, vec![9, 7, 8]));
        assert_eq!(port.ops[11], one(0x80A0, 1));
        assert_eq!(port.ops.len(), 12);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // AUDA0-E6K5-0101 modules (G.Skill DDR5): eight LEDs, version 2
        let ddr5 = module("AUDA0-E6K5-0101", 8, true);
        let modes = ene_smbus::mode_list(ddr5.supports_mode_14);
        let colors: Vec<Rgb> = (0..8u8).map(|n| Rgb::new(n, 0x80 + n, 0xF0 - n)).collect();

        let mut fresh = Recorder::default();
        write_direct_colors(&mut fresh, &ddr5, &colors).unwrap();

        for (index, mode) in modes.iter().enumerate().skip(1) {
            for color_mode in mode.color_modes() {
                let mut choice = ModeChoice::new(mode.name.clone());
                choice.color_mode = Some(color_mode);
                let settings = mode.settings(&choice);
                let mut port = Recorder::default();

                write_mode(&mut port, &ddr5, mode, &settings, &colors).unwrap();
                port.ops.clear();
                write_direct_colors(&mut port, &ddr5, &colors).unwrap();

                assert_eq!(port.ops, fresh.ops, "mode {index} ({})", mode.name);
            }
        }

        // The direct colours, then the direct flag and apply
        let bytes: Vec<u8> = colors
            .iter()
            .flat_map(|color| [color.r, color.b, color.g])
            .collect();
        let mut expected: Vec<(u16, Vec<u8>)> = bytes
            .chunks(MAX_BLOCK)
            .enumerate()
            .map(|(index, chunk)| (0x8100 + (index * MAX_BLOCK) as u16, chunk.to_vec()))
            .collect();
        expected.extend([one(0x8020, 0x01), one(0x80A0, 0x01)]);
        assert_eq!(fresh.ops, expected);

        // Version 1 modules: direct colours at 0x8000
        let module_v1 = module("DIMM_LED-0102", 5, false);
        let mut port = Recorder::default();
        write_mode(&mut port, &module_v1, &modes[5], &modes[5].defaults, &[]).unwrap();
        port.ops.clear();
        write_direct_colors(&mut port, &module_v1, &[Rgb::new(1, 2, 3)]).unwrap();
        let mut expected: Vec<(u16, Vec<u8>)> = (0..5u16)
            .map(|led| (0x8000 + led * 3, vec![1, 3, 2]))
            .collect();
        expected.extend([one(0x8020, 0x01), one(0x80A0, 0x01)]);
        assert_eq!(port.ops, expected);
    }

    #[test]
    fn unknown_versions_refuse_modes() {
        let module = module("SOMETHING", 4, false);
        let modes = ene_smbus::mode_list(false);
        let mut port = Recorder::default();

        assert!(write_mode(&mut port, &module, &modes[2], &modes[2].defaults, &[]).is_err());
        assert!(port.ops.is_empty());
    }
}
