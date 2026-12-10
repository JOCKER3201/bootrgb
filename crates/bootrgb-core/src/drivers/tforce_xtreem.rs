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

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};
use crate::spd::{self, SpdSlot};

const REG_DIRECT: u16 = 0xE020;
const REG_APPLY: u16 = 0xE02F;
const REG_SLOT_INDEX: u16 = 0xE0F8;
const REG_I2C_ADDRESS: u16 = 0xE0F9;
const REG_COLORS_DIRECT: u16 = 0xE100;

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

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(TForceXtreem)]
}

fn set_register(bus: &mut Bus, address: u8, register: u16) -> io::Result<()> {
    bus.write_word_data(address, 0x00, register.swap_bytes())
}

fn write_register(bus: &mut Bus, address: u8, register: u16, value: u8) -> io::Result<()> {
    set_register(bus, address, register)?;
    bus.write_byte_data(address, 0x01, value)
}

fn write_register_block(bus: &mut Bus, address: u8, register: u16, bytes: &[u8]) -> io::Result<()> {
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

impl XtreemDevice {
    fn write(&self, colors: &[Rgb]) -> io::Result<()> {
        let mut bus = smbus::lock(&self.bus);
        let buffer = direct_buffer(colors);

        // Colours first, so switching to direct mode shows them at once
        for (index, chunk) in buffer.chunks(BLOCK_SIZE).enumerate() {
            let register = REG_COLORS_DIRECT + (index * BLOCK_SIZE) as u16;
            write_register_block(&mut bus, self.address, register, chunk)?;
        }

        write_register(&mut bus, self.address, REG_DIRECT, 1)?;
        write_register(&mut bus, self.address, REG_APPLY, APPLY_VALUE)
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
}
