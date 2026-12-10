// SPDX-License-Identifier: GPL-2.0-or-later
//
//! TeamGroup T-Force Xtreem ARGB DDR4 modules over SMBus (an ENE-derived
//! controller with 15 LEDs per module).
//!
//! Ported from OpenRGB 1.1 `TForceXtreemController` and
//! `TForceXtreemControllerDetect.cpp` (GPL-2.0-or-later,
//! <https://gitlab.com/CalcProgrammer1/OpenRGB>).
//!
//! Detection (OpenRGB `REGISTER_I2C_DRAM_DETECTOR(..., JEDEC_TEAMGROUP,
//! SPD_DDR4_SDRAM)`):
//! - the adapter is a DIMM SMBus (`IF_DRAM_SMBUS`), its SPD slots are DDR4
//!   and at least one carries the TeamGroup JEDEC id (0x046E);
//! - a module is identified by its register signature: a byte read (or, if
//!   that fails, a read of register 0x00) is answered and registers
//!   0x90..=0xA0 read back 0x10..=0x20. The ENE DRAM driver uses a different
//!   signature, so the two never claim the same module.
//!
//! Modules power up on 0x77. As OpenRGB, for every TeamGroup slot the
//! signature is checked on 0x77, the first free address of
//! `0x70..=0x76, 0x78, 0x39..=0x3D` is searched (starting at the entry with
//! the slot's number, free = an SMBus quick write is not acknowledged), and
//! the slot number and the new address (shifted left by one) are written to
//! the module's slot-index and address registers through 0x77. These writes
//! are skipped in a dry run, which then only scans the 13 addresses for
//! modules that were remapped earlier.
//!
//! Colours use the module's direct buffer: LEDs are in one strip folded in
//! half, stored as red, blue, green. Nothing is written to flash.
//!
//! Lighting modes, as OpenRGB's `RGBController_TForceXtreem`: 22 modes from
//! Direct (value 0xFFFF) and Off to "T-Force Xtreem". `set_mode` follows
//! `DeviceUpdateMode`: the mode, speed and direction registers and apply
//! (`SetMode`), then the direct flag cleared and apply (`SetDirect(false)`);
//! modes with per-LED colours then write the 45-byte effect colour buffer
//! (register 0xE300, three bytes per block transfer) and apply, as
//! `DeviceUpdateLEDs` does. With random colours Breathing, Chase Fade and
//! Chase write the rainbow variants of their mode (6, 8 and 10). The
//! direction is a flag in the direction register (left = 1, right = 0).
//! OpenRGB also reads the running mode from the module when it starts; that
//! read is not done here, so modes start with their initial settings.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};
use crate::spd::{self, SpdSlot};

const REG_DIRECT: u16 = 0xE020;
const REG_MODE: u16 = 0xE021;
const REG_SPEED: u16 = 0xE022;
const REG_DIRECTION: u16 = 0xE023;
const REG_APPLY: u16 = 0xE02F;
const REG_SLOT_INDEX: u16 = 0xE0F8;
const REG_I2C_ADDRESS: u16 = 0xE0F9;
const REG_COLORS_DIRECT: u16 = 0xE100;
const REG_COLORS_EFFECT: u16 = 0xE300;

const APPLY_VALUE: u8 = 0x01;
const LED_COUNT: usize = 15;

/// Bytes OpenRGB writes per block transfer.
const BLOCK_SIZE: usize = 3;

/// Address every module answers on after power-up.
const DEFAULT_ADDRESS: u8 = 0x77;

/// Addresses modules are moved to (OpenRGB `xtreem_ram_addresses`), also the
/// addresses scanned for modules.
const ADDRESSES: [u8; 13] = [
    0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x78, 0x39, 0x3A, 0x3B, 0x3C, 0x3D,
];

const PRODUCT: &str = "T-Force Xtreem RGB";

/// OpenRGB's mode values (`XTREEM_MODE_*`, and 0xFFFF for Direct).
const VALUE_DIRECT: u32 = 0xFFFF;
const MODE_OFF: u32 = 0;
const MODE_STATIC: u32 = 1;
const MODE_BREATHING: u32 = 2;
const MODE_FLASHING: u32 = 3;
const MODE_SPECTRUM_CYCLE: u32 = 4;
const MODE_RAINBOW: u32 = 5;
const MODE_SPECTRUM_CYCLE_BREATHING: u32 = 6;
const MODE_CHASE_FADE: u32 = 7;
const MODE_SPECTRUM_CYCLE_CHASE_FADE: u32 = 8;
const MODE_CHASE: u32 = 9;
const MODE_SPECTRUM_CYCLE_CHASE: u32 = 10;
const MODE_RANDOM_FLICKER: u32 = 13;
const MODE_STACK: u32 = 14;
const MODE_PONG: u32 = 15;
const MODE_FILLUP: u32 = 16;
const MODE_NEON: u32 = 17;
const MODE_COLOR_WAVE: u32 = 18;
const MODE_COLOR_DOUBLE_WAVE: u32 = 19;
const MODE_MIXER: u32 = 20;
const MODE_SPECTRUM_CYCLE_2: u32 = 21;
const MODE_FIRE_BREATHING: u32 = 22;
const MODE_SPECTRUM_CYCLE_3: u32 = 23;
const MODE_SLITHER: u32 = 24;
const MODE_TFORCE_XTREEM: u32 = 25;

/// Speeds (`XTREEM_SPEED_*`): the slowest is the biggest number.
const SPEED_SLOWEST: u32 = 0x04;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x00;

/// Values of the direction register.
const DIRECTION_FORWARD: u8 = 0;
const DIRECTION_REVERSE: u8 = 1;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(TForceXtreem)]
}

/// The SMBus writes the module protocol needs, so that the packets can be
/// tested without hardware.
trait Transport {
    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()>;
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()>;
    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()>;
}

impl Transport for Bus {
    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
        Bus::write_word_data(self, address, command, value)
    }

    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        Bus::write_byte_data(self, address, command, value)
    }

    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
        Bus::write_block_data(self, address, command, bytes)
    }
}

fn set_register<T: Transport + ?Sized>(bus: &mut T, address: u8, register: u16) -> io::Result<()> {
    bus.write_word_data(address, 0x00, register.swap_bytes())
}

fn write_register<T: Transport + ?Sized>(
    bus: &mut T,
    address: u8,
    register: u16,
    value: u8,
) -> io::Result<()> {
    set_register(bus, address, register)?;
    bus.write_byte_data(address, 0x01, value)
}

fn write_register_block<T: Transport + ?Sized>(
    bus: &mut T,
    address: u8,
    register: u16,
    bytes: &[u8],
) -> io::Result<()> {
    set_register(bus, address, register)?;
    bus.write_block_data(address, 0x03, bytes)
}

/// OpenRGB `TestForTForceXtreemController`: read-only.
fn is_xtreem(bus: &mut Bus, address: u8) -> bool {
    if bus.read_byte(address).is_err() && bus.read_byte_data(address, 0x00).is_err() {
        return false;
    }

    (0x90u8..0xA1)
        .all(|register| matches!(bus.read_byte_data(address, register), Ok(value) if value == register - 0x80))
}

/// Index of the LED's colour triple in the direct buffer. The strip is folded
/// in half, so the order is 0, 14, 1, 13, 2, ..., 7, 9, 8 (OpenRGB
/// `XTREEM_LED_OFFSET`).
fn led_offset(led: usize) -> usize {
    if led & 1 == 1 {
        LED_COUNT - 1 - (led >> 1)
    } else {
        led >> 1
    }
}

/// The 45-byte direct colour buffer for `colors` (missing colours repeat the
/// last one given).
fn direct_buffer(colors: &[Rgb]) -> [u8; LED_COUNT * 3] {
    let mut buffer = [0; LED_COUNT * 3];

    for led in 0..LED_COUNT {
        let color = colors
            .get(led)
            .or(colors.last())
            .copied()
            .unwrap_or(Rgb::BLACK);
        let offset = 3 * led_offset(led);

        buffer[offset..offset + 3].copy_from_slice(&[color.r, color.b, color.g]);
    }

    buffer
}

/// The address a module in `slot` is moved to: the first entry of
/// [`ADDRESSES`], starting at index `slot`, for which `occupied` is false.
/// `None` when the table is exhausted.
fn free_address(slot: u8, mut occupied: impl FnMut(u8) -> bool) -> Option<u8> {
    ADDRESSES
        .iter()
        .skip(usize::from(slot))
        .copied()
        .find(|&address| !occupied(address))
}

/// Moves every TeamGroup module still on 0x77 to its own address.
fn remap(bus: &mut Bus, slots: &[u8], log: &mut Vec<String>) {
    for &slot in slots {
        if !is_xtreem(bus, DEFAULT_ADDRESS) {
            // No (more) module waiting on the power-up address
            break;
        }

        let Some(target) = free_address(slot, |address| bus.write_quick(address, false).is_ok())
        else {
            log.push(format!("slot {slot}: no free address left, not remapping"));
            continue;
        };

        let result = write_register(bus, DEFAULT_ADDRESS, REG_SLOT_INDEX, slot)
            .and_then(|()| write_register(bus, DEFAULT_ADDRESS, REG_I2C_ADDRESS, target << 1));

        match result {
            Ok(()) => log.push(format!("slot {slot} -> 0x{target:02x}")),
            Err(err) => log.push(format!("slot {slot}: remapping failed: {err}")),
        }
    }
}

struct TForceXtreem;

struct XtreemDevice {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
}

/// Writes the 45-byte colour buffer at `base`, three bytes per transfer.
fn write_colors<T: Transport + ?Sized>(
    bus: &mut T,
    address: u8,
    base: u16,
    colors: &[Rgb],
) -> io::Result<()> {
    let buffer = direct_buffer(colors);

    for (index, chunk) in buffer.chunks(BLOCK_SIZE).enumerate() {
        let register = base + (index * BLOCK_SIZE) as u16;
        write_register_block(bus, address, register, chunk)?;
    }

    Ok(())
}

/// The direct update: the colours first, so that switching to the direct
/// mode shows them at once.
fn write_direct<T: Transport + ?Sized>(bus: &mut T, address: u8, colors: &[Rgb]) -> io::Result<()> {
    write_colors(bus, address, REG_COLORS_DIRECT, colors)?;
    write_register(bus, address, REG_DIRECT, 1)?;
    write_register(bus, address, REG_APPLY, APPLY_VALUE)
}

/// The modes of OpenRGB's `RGBController_TForceXtreem`, in its order.
fn mode_list() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let left_right =
        |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    // Effects whose colours are per-LED or rainbow
    let per_led_or_random = |mode: ModeInfo| mode.with_per_led_colors().with_random_colors();
    let plain = |name: &str, value: u32| speed(ModeInfo::new(name, value));

    vec![
        ModeInfo::new("Direct", VALUE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Static", MODE_STATIC).with_per_led_colors(),
        speed(per_led_or_random(ModeInfo::new(
            "Breathing",
            MODE_BREATHING,
        ))),
        speed(ModeInfo::new("Flashing", MODE_FLASHING).with_per_led_colors()),
        plain("Spectrum Cycle", MODE_SPECTRUM_CYCLE),
        left_right(plain("Rainbow", MODE_RAINBOW)),
        left_right(speed(per_led_or_random(ModeInfo::new(
            "Chase Fade",
            MODE_CHASE_FADE,
        )))),
        left_right(speed(per_led_or_random(ModeInfo::new("Chase", MODE_CHASE)))),
        plain("Random Flicker", MODE_RANDOM_FLICKER),
        left_right(plain("Stack", MODE_STACK)),
        left_right(plain("Pong", MODE_PONG)),
        left_right(plain("Fill up", MODE_FILLUP)),
        plain("Neon Sign", MODE_NEON),
        plain("Wave", MODE_COLOR_WAVE),
        plain("Double Wave", MODE_COLOR_DOUBLE_WAVE),
        plain("Mixer", MODE_MIXER),
        plain("Spectrum Cycle 2", MODE_SPECTRUM_CYCLE_2),
        plain("Fire Breathing", MODE_FIRE_BREATHING),
        plain("Spectrum Cycle 3", MODE_SPECTRUM_CYCLE_3),
        plain("Slither", MODE_SLITHER),
        plain("T-Force Xtreem", MODE_TFORCE_XTREEM),
    ]
}

/// The value written to the mode register: with random colours three modes
/// use their rainbow variant.
fn mode_register_value(mode: &ModeInfo, color_mode: ColorMode) -> u8 {
    let value = match (color_mode, mode.value) {
        (ColorMode::Random, MODE_CHASE) => MODE_SPECTRUM_CYCLE_CHASE,
        (ColorMode::Random, MODE_BREATHING) => MODE_SPECTRUM_CYCLE_BREATHING,
        (ColorMode::Random, MODE_CHASE_FADE) => MODE_SPECTRUM_CYCLE_CHASE_FADE,
        (_, value) => value,
    };

    value as u8
}

/// OpenRGB's `DeviceUpdateMode` for a mode other than Direct, followed by
/// `DeviceUpdateLEDs` for per-LED colours.
fn write_mode<T: Transport + ?Sized>(
    bus: &mut T,
    address: u8,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> io::Result<()> {
    let value = mode_register_value(mode, settings.color_mode);
    let speed = if mode.has_speed() {
        settings.speed as u8
    } else {
        0
    };
    let direction =
        if mode.flags.contains(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Left {
            DIRECTION_REVERSE
        } else {
            DIRECTION_FORWARD
        };

    // SetMode
    write_register(bus, address, REG_MODE, value)?;
    write_register(bus, address, REG_SPEED, speed)?;
    write_register(bus, address, REG_DIRECTION, direction)?;
    write_register(bus, address, REG_APPLY, APPLY_VALUE)?;
    // SetDirect(false)
    write_register(bus, address, REG_DIRECT, 0)?;
    write_register(bus, address, REG_APPLY, APPLY_VALUE)?;

    if settings.color_mode == ColorMode::PerLed {
        // SetAllColorsEffect
        write_colors(bus, address, REG_COLORS_EFFECT, colors)?;
        write_register(bus, address, REG_APPLY, APPLY_VALUE)?;
    }

    Ok(())
}

impl XtreemDevice {
    fn write(&self, colors: &[Rgb]) -> io::Result<()> {
        write_direct(&mut *smbus::lock(&self.bus), self.address, colors)
    }
}

impl Device for XtreemDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.write(colors).map_err(|err| {
            Error::io(
                format!("writing the colours to 0x{:02x}", self.address),
                err,
            )
        })
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;

        if mode.value == VALUE_DIRECT {
            return self.set_colors(colors);
        }

        write_mode(
            &mut *smbus::lock(&self.bus),
            self.address,
            &mode,
            settings,
            colors,
        )
        .map_err(|err| {
            Error::io(
                format!("writing mode {} to 0x{:02x}", mode.name, self.address),
                err,
            )
        })
    }
}

/// OpenRGB's gate for a DRAM detector: DDR4 on the bus (OpenRGB takes the
/// memory type of the last occupied slot) and one slot with the
/// TeamGroup JEDEC id.
fn bus_matches(slots: &[SpdSlot]) -> bool {
    slots
        .last()
        .is_some_and(|slot| slot.memory_type == spd::SPD_DDR4_SDRAM)
        && slots
            .iter()
            .any(|slot| slot.jedec_id == spd::JEDEC_TEAMGROUP)
}

impl TForceXtreem {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        index: usize,
        adapter: &Adapter,
    ) -> Vec<Box<dyn Device>> {
        let slots = ctx.spd(index).to_vec();

        if !bus_matches(&slots) {
            return Vec::new();
        }

        let teamgroup: Vec<u8> = slots
            .iter()
            .filter(|slot| slot.jedec_id == spd::JEDEC_TEAMGROUP)
            .map(|slot| slot.address.saturating_sub(0x50))
            .collect();

        let mut found = Vec::new();
        let mut messages = Vec::new();

        {
            let mut bus = smbus::lock(&adapter.bus);

            if ctx.dry_run {
                if is_xtreem(&mut bus, DEFAULT_ADDRESS) {
                    messages.push(
                        "dry run, modules are still on 0x77 and were not remapped".to_string(),
                    );
                }
            } else {
                remap(&mut bus, &teamgroup, &mut messages);
            }

            for address in ADDRESSES {
                if is_xtreem(&mut bus, address) {
                    found.push(address);
                }
            }
        }

        for message in messages {
            ctx.log(format!("{}: {message}", adapter.info.name));
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for address in found {
            if !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
                continue;
            }

            let info = DeviceInfo {
                id: id::smbus(&adapter.info, address),
                name: PRODUCT.to_string(),
                vendor: "TeamGroup".to_string(),
                kind: DeviceKind::Dram,
                location: format!(
                    "{} ({}), address 0x{address:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("DRAM", LED_COUNT)],
            };

            devices.push(Box::new(XtreemDevice {
                info,
                bus: adapter.bus.clone(),
                address,
            }));
        }

        devices
    }
}

impl Driver for TForceXtreem {
    fn name(&self) -> &'static str {
        "tforce_xtreem"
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
        if controller.name != PRODUCT {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            PRODUCT,
            colors,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb;
    use crate::spd::SpdSource;

    #[test]
    fn led_order_is_a_folded_strip() {
        let order: Vec<usize> = (0..LED_COUNT).map(led_offset).collect();

        assert_eq!(order, [0, 14, 1, 13, 2, 12, 3, 11, 4, 10, 5, 9, 6, 8, 7]);

        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..LED_COUNT).collect::<Vec<usize>>());
    }

    #[test]
    fn buffer_holds_red_blue_green_in_strip_order() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|led| Rgb::new(led, 100 + led, 200 + led))
            .collect();
        let buffer = direct_buffer(&colors);

        // LED 1 sits at offset 14
        assert_eq!(&buffer[42..45], &[1, 201, 101]);
        // LED 2 sits at offset 1
        assert_eq!(&buffer[3..6], &[2, 202, 102]);
        assert_eq!(&buffer[0..3], &[0, 200, 100]);

        // A single colour fills every LED
        let single = direct_buffer(&[Rgb::new(1, 2, 3)]);
        assert!(single.chunks(3).all(|triple| triple == [1, 3, 2]));
    }

    #[test]
    fn address_search_starts_at_the_slot_number() {
        assert_eq!(free_address(0, |_| false), Some(0x70));
        assert_eq!(free_address(2, |_| false), Some(0x72));
        assert_eq!(free_address(0, |address| address < 0x73), Some(0x73));
        assert_eq!(free_address(6, |address| address == 0x76), Some(0x78));
        assert_eq!(free_address(7, |address| address == 0x78), Some(0x39));
        assert_eq!(free_address(12, |address| address == 0x3D), None);
        assert_eq!(free_address(0, |_| true), None);
        assert_eq!(free_address(13, |_| false), None);
    }

    #[test]
    fn only_ddr4_teamgroup_buses_match() {
        let make = |memory_type, jedec_id| SpdSlot {
            address: 0x50,
            memory_type,
            jedec_id,
            part_number: String::new(),
            manufacturer_data: Vec::new(),
            source: SpdSource::Ee1004,
        };

        assert!(bus_matches(&[make(
            spd::SPD_DDR4_SDRAM,
            spd::JEDEC_TEAMGROUP
        )]));
        assert!(!bus_matches(&[make(
            spd::SPD_DDR5_SDRAM,
            spd::JEDEC_TEAMGROUP
        )]));
        assert!(!bus_matches(&[make(
            spd::SPD_DDR4_SDRAM,
            spd::JEDEC_GSKILL
        )]));
        assert!(!bus_matches(&[]));
    }

    #[test]
    fn registers_follow_the_openrgb_map() {
        assert_eq!(REG_COLORS_DIRECT + 42, 0xE12A);
        assert_eq!(0xE020u16.swap_bytes(), 0x20E0);
        assert_eq!(ADDRESSES.len(), 13);
    }

    #[test]
    fn imports_xtreem_profiles() {
        let profile = r#"{"controllers": [
            {"name": "T-Force Xtreem RGB", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: SMBus I801 adapter at f000 (/dev/i2c-3), address 0x71",
             "colors": [255, 65280]}
        ]}"#;

        let drivers = drivers();
        let result = openrgb::import(profile, &drivers).unwrap();

        assert_eq!(result.config.devices.len(), 1);
        assert_eq!(
            result.config.devices[0].id,
            "smbus:SMBus I801 adapter at f000:0x71"
        );
        assert_eq!(result.config.devices[0].colors[1], Rgb::new(0, 255, 0));
    }

    /// A recorded SMBus write.
    #[derive(Clone, Debug, PartialEq, Eq)]
    enum Write {
        Word(u8, u16),
        Byte(u8, u8),
        Block(u8, Vec<u8>),
    }

    #[derive(Default)]
    struct Mock {
        writes: Vec<Write>,
    }

    impl Transport for Mock {
        fn write_word_data(&mut self, _address: u8, command: u8, value: u16) -> io::Result<()> {
            self.writes.push(Write::Word(command, value));
            Ok(())
        }

        fn write_byte_data(&mut self, _address: u8, command: u8, value: u8) -> io::Result<()> {
            self.writes.push(Write::Byte(command, value));
            Ok(())
        }

        fn write_block_data(&mut self, _address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
            self.writes.push(Write::Block(command, bytes.to_vec()));
            Ok(())
        }
    }

    /// The register writes as (register, value) of single-byte registers;
    /// block transfers are listed as (register, first byte).
    fn registers(writes: &[Write]) -> Vec<(u16, u8)> {
        let mut result = Vec::new();
        let mut register = 0;

        for write in writes {
            match write {
                Write::Word(0x00, value) => register = value.swap_bytes(),
                Write::Word(..) => panic!("unexpected word write"),
                Write::Byte(0x01, value) => result.push((register, *value)),
                Write::Block(0x03, bytes) => result.push((register, bytes[0])),
                other => panic!("unexpected write {other:?}"),
            }
        }

        result
    }

    fn run(name: &str, choice: ModeChoice, colors: &[Rgb]) -> Vec<Write> {
        let modes = mode_list();
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let settings = mode.settings(&choice);
        let mut mock = Mock::default();

        write_mode(&mut mock, 0x71, mode, &settings, colors).unwrap();
        mock.writes
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The device keeps no state: set_colors writes the direct buffer and
        // sets the direct flag (0xE020 = 1) with apply, so after any effect
        // (which clears the flag) it sends what a fresh instance sends
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|led| Rgb::new(led, 100, 200))
            .collect();
        let mut fresh = Mock::default();

        write_direct(&mut fresh, 0x71, &colors).unwrap();

        let tail = registers(&fresh.writes);

        assert_eq!(
            &tail[tail.len() - 2..],
            &[(REG_DIRECT, 1), (REG_APPLY, APPLY_VALUE)]
        );

        for mode in mode_list().iter().skip(1) {
            let settings = mode.settings(&ModeChoice::new(&mode.name));
            let mut mock = Mock::default();

            write_mode(&mut mock, 0x71, mode, &settings, &colors).unwrap();

            // The effect clears the direct flag
            let effect = registers(&mock.writes);

            assert!(effect.contains(&(REG_DIRECT, 0)), "{}", mode.name);

            let before = mock.writes.len();

            write_direct(&mut mock, 0x71, &colors).unwrap();
            assert_eq!(mock.writes[before..], fresh.writes[..], "{}", mode.name);
        }
    }

    #[test]
    fn the_mode_list_follows_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 22);

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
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
                "Stack",
                "Pong",
                "Fill up",
                "Neon Sign",
                "Wave",
                "Double Wave",
                "Mixer",
                "Spectrum Cycle 2",
                "Fire Breathing",
                "Spectrum Cycle 3",
                "Slither",
                "T-Force Xtreem"
            ]
        );

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0xFFFF, 0, 1, 2, 3, 4, 5, 7, 9, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25]
        );

        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[1].flags, ModeFlags::NONE);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::None);
        // Static: per-LED colours, no speed
        assert_eq!(modes[2].flags, ModeFlags::PER_LED_COLOR);
        // Breathing: speed, per-LED or random colours, per-LED first
        assert_eq!(
            modes[3].flags,
            ModeFlags::SPEED | ModeFlags::PER_LED_COLOR | ModeFlags::RANDOM_COLOR
        );
        assert_eq!(modes[3].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(
            (
                modes[3].speed_min,
                modes[3].speed_max,
                modes[3].defaults.speed
            ),
            (4, 0, 2)
        );
        // Rainbow: speed and left/right, starting to the left
        assert_eq!(modes[6].flags, ModeFlags::SPEED | ModeFlags::DIRECTION_LR);
        assert_eq!(modes[6].defaults.direction, Direction::Left);
        // Chase has the colours of Chase Fade and a direction
        assert_eq!(modes[8].flags, modes[7].flags);
        assert_eq!(
            modes[8].flags,
            ModeFlags::SPEED
                | ModeFlags::PER_LED_COLOR
                | ModeFlags::RANDOM_COLOR
                | ModeFlags::DIRECTION_LR
        );
        // Spectrum Cycle: speed only
        assert_eq!(modes[5].flags, ModeFlags::SPEED);
        // the module stores nothing by itself in OpenRGB's mode table
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn off_selects_the_mode_and_clears_the_direct_flag() {
        let writes = run("Off", ModeChoice::new("Off"), &[Rgb::WHITE; 15]);

        assert_eq!(
            registers(&writes),
            vec![
                (0xE021, 0),
                (0xE022, 0),
                (0xE023, 0),
                (0xE02F, 1),
                (0xE020, 0),
                (0xE02F, 1),
            ]
        );
        // byte-exact for the first register write: the register address
        // goes out byte-swapped through command 0, then the value
        assert_eq!(writes[0], Write::Word(0x00, 0x21E0));
        assert_eq!(writes[1], Write::Byte(0x01, 0));
    }

    #[test]
    fn speed_and_direction_registers() {
        let writes = run(
            "Rainbow",
            ModeChoice {
                speed: Some(3),
                direction: Some(Direction::Left),
                ..ModeChoice::new("Rainbow")
            },
            &[],
        );

        // left is the reverse direction (1)
        assert_eq!(
            &registers(&writes)[..4],
            &[(0xE021, 5), (0xE022, 3), (0xE023, 1), (0xE02F, 1)]
        );

        let writes = run(
            "Rainbow",
            ModeChoice {
                direction: Some(Direction::Right),
                ..ModeChoice::new("Rainbow")
            },
            &[],
        );
        assert_eq!(registers(&writes)[1..3], [(0xE022, 2), (0xE023, 0)]);

        // no direction flag: the register stays 0 and the speed is still sent
        let writes = run("Wave", ModeChoice::new("Wave"), &[]);
        assert_eq!(
            &registers(&writes)[..3],
            &[(0xE021, 18), (0xE022, 2), (0xE023, 0)]
        );

        // no speed flag: speed 0
        let writes = run(
            "Static",
            ModeChoice {
                color_mode: Some(ColorMode::PerLed),
                ..ModeChoice::new("Static")
            },
            &[Rgb::WHITE; 15],
        );
        assert_eq!(&registers(&writes)[..2], &[(0xE021, 1), (0xE022, 0)]);
    }

    #[test]
    fn random_colours_use_the_rainbow_variants() {
        for (name, plain, rainbow) in [("Breathing", 2, 6), ("Chase Fade", 7, 8), ("Chase", 9, 10)]
        {
            let random = run(
                name,
                ModeChoice {
                    color_mode: Some(ColorMode::Random),
                    ..ModeChoice::new(name)
                },
                &[Rgb::WHITE; 15],
            );
            let per_led = run(name, ModeChoice::new(name), &[Rgb::WHITE; 15]);

            assert_eq!(registers(&random)[0], (0xE021, rainbow), "{name}");
            assert_eq!(registers(&per_led)[0], (0xE021, plain), "{name}");
            // random colours send no colour buffer
            assert_eq!(random.len(), 12, "{name}");
        }
    }

    #[test]
    fn per_led_colours_fill_the_effect_buffer() {
        let colors: Vec<Rgb> = (0..15u8)
            .map(|led| Rgb::new(led, 100 + led, 200 + led))
            .collect();
        let writes = run("Static", ModeChoice::new("Static"), &colors);

        // 4 + 2 register writes (2 transfers each), 15 colour blocks of two
        // transfers, then apply
        assert_eq!(writes.len(), 12 + 30 + 2);

        // the mode and direct writes come first
        assert_eq!(registers(&writes[..12])[4], (0xE020, 0));

        let buffer: Vec<&Write> = writes[12..].iter().collect();

        // first block: register 0xE300, LED 0 as red, blue, green
        assert_eq!(buffer[0], &Write::Word(0x00, 0x00E3));
        assert_eq!(buffer[1], &Write::Block(0x03, vec![0, 200, 100]));
        // second block: LED 2 sits at offset 1 of the folded strip
        assert_eq!(buffer[2], &Write::Word(0x00, 0x03E3));
        assert_eq!(buffer[3], &Write::Block(0x03, vec![2, 202, 102]));
        // the second LED sits at the end of the buffer (block 14, 0xE32A)
        assert_eq!(buffer[28], &Write::Word(0x00, 0x2AE3));
        assert_eq!(buffer[29], &Write::Block(0x03, vec![1, 201, 101]));
        // finally apply
        assert_eq!(&registers(&writes[12 + 30..]), &[(0xE02F, 1)]);
    }

    #[test]
    fn mode_writes_stay_in_the_mode_and_colour_registers() {
        for mode in mode_list().iter().skip(1) {
            let settings = mode.defaults.clone();
            let mut mock = Mock::default();

            write_mode(&mut mock, 0x71, mode, &settings, &[Rgb::WHITE; 15]).unwrap();

            for (register, _) in registers(&mock.writes) {
                assert!(
                    matches!(register, 0xE020..=0xE023 | 0xE02F | 0xE300..=0xE32C),
                    "{}: {register:#06x}",
                    mode.name
                );
            }
        }
    }
}
