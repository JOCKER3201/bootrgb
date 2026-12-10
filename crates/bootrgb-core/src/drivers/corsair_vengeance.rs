//! Corsair Vengeance RGB, the original single-zone DDR4 modules, over SMBus.
//!
//! Detection and protocol follow OpenRGB's `CorsairVengeanceController`
//! (GPL-2.0-or-later, <https://gitlab.com/CalcProgrammer1/OpenRGB>).
//!
//! # Detection (OpenRGB `REGISTER_I2C_DRAM_DETECTOR`, JEDEC Corsair, DDR4)
//!
//! On every `IF_DRAM_SMBUS` adapter the SPD data is read through the core
//! (sysfs first). The detector runs when the memory type of the occupied
//! slots is DDR4 and at least one slot carries the Corsair JEDEC id. For
//! each such slot two addresses are tested: `slot address + 8` (0x58-0x5F)
//! and `slot address - 0x40 + 8` (0x18-0x1F). An address passes when an SMBus
//! quick write is acknowledged and registers 0xA0-0xAF all read 0xBA. In a
//! dry run the quick write is left out; the sixteen register reads alone
//! identify the controller.
//!
//! # Writing colours
//!
//! One LED. Five byte writes: register 0xA4 (fade time) = 0, 0xB0 / 0xB1 /
//! 0xB2 = red / green / blue, 0xA6 (mode) = 0 (single colour). OpenRGB lists
//! this controller as "automatic save": the module keeps the colour itself,
//! and there is no other way to set it. bootrgb never calls anything else.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};
use crate::spd;

const REG_FADE_TIME: u8 = 0xA4;
const REG_MODE: u8 = 0xA6;
const REG_RED: u8 = 0xB0;
const REG_GREEN: u8 = 0xB1;
const REG_BLUE: u8 = 0xB2;

const MODE_SINGLE: u8 = 0x00;

/// Registers that read back [`SIGNATURE`] on a Vengeance controller.
const SIGNATURE_REGISTERS: std::ops::Range<u8> = 0xA0..0xB0;
const SIGNATURE: u8 = 0xBA;

const DEVICE_NAME: &str = "Corsair Vengeance RGB";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairVengeance)]
}

/// The two controller addresses belonging to the SPD slot at `spd_address`.
fn controller_addresses(spd_address: u8) -> [u8; 2] {
    [spd_address + 8, spd_address - 0x40 + 8]
}

/// OpenRGB `TestForCorsairVengeanceController`.
fn test_for_controller(bus: &mut Bus, address: u8, dry_run: bool) -> bool {
    if !dry_run && bus.write_quick(address, false).is_err() {
        return false;
    }

    SIGNATURE_REGISTERS
        .into_iter()
        .all(|register| matches!(bus.read_byte_data(address, register), Ok(SIGNATURE)))
}

/// The register writes that show a single colour, in order.
fn color_writes(color: Rgb) -> [(u8, u8); 5] {
    [
        (REG_FADE_TIME, 0x00),
        (REG_RED, color.r),
        (REG_GREEN, color.g),
        (REG_BLUE, color.b),
        (REG_MODE, MODE_SINGLE),
    ]
}

struct CorsairVengeance;

struct CorsairVengeanceDevice {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
}

impl Device for CorsairVengeanceDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        let mut bus = smbus::lock(&self.bus);

        for (register, value) in color_writes(color) {
            bus.write_byte_data(self.address, register, value)
                .map_err(|err| {
                    Error::io(format!("writing the colour to 0x{:02x}", self.address), err)
                })?;
        }

        Ok(())
    }
}

impl CorsairVengeance {
    fn device(&self, adapter: &Adapter, address: u8) -> CorsairVengeanceDevice {
        let info = DeviceInfo {
            id: id::smbus(&adapter.info, address),
            name: DEVICE_NAME.to_string(),
            vendor: "Corsair".to_string(),
            kind: DeviceKind::Dram,
            location: format!(
                "{} ({}), address 0x{:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                address
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("DRAM", 1)],
        };

        CorsairVengeanceDevice {
            info,
            bus: adapter.bus.clone(),
            address,
        }
    }
}

impl Driver for CorsairVengeance {
    fn name(&self) -> &'static str {
        "corsair_vengeance"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (index, adapter) in adapters.iter().enumerate() {
            // OpenRGB IF_DRAM_SMBUS
            if !adapter.info.is_dram_smbus() {
                continue;
            }

            let slots = ctx.spd(index).to_vec();

            // OpenRGB takes the memory type of the last occupied slot
            let Some(last) = slots.last() else {
                continue;
            };

            if last.memory_type != spd::SPD_DDR4_SDRAM {
                continue;
            }

            for slot in slots
                .iter()
                .filter(|slot| slot.jedec_id == spd::JEDEC_CORSAIR)
            {
                for address in controller_addresses(slot.address) {
                    let found = {
                        let mut bus = smbus::lock(&adapter.bus);
                        test_for_controller(&mut bus, address, ctx.dry_run)
                    };

                    if !found {
                        continue;
                    }

                    if !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
                        continue;
                    }

                    devices.push(Box::new(self.device(adapter, address)));
                }
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != DEVICE_NAME {
            return None;
        }

        // Fade and Pulse cannot be reproduced at boot
        if !matches!(controller.active_mode_name(), None | Some("Static")) {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let color = controller.effective_colors().first().copied()?;

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            DEVICE_NAME,
            vec![color],
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;

    #[test]
    fn addresses_follow_the_spd_slot() {
        assert_eq!(controller_addresses(0x50), [0x58, 0x18]);
        assert_eq!(controller_addresses(0x57), [0x5F, 0x1F]);
        assert_eq!(controller_addresses(0x52), [0x5A, 0x1A]);

        // None of them touches the protected DIMM range 0x48-0x57
        for spd_address in 0x50..=0x57 {
            for address in controller_addresses(spd_address) {
                assert!(!(0x48..=0x57).contains(&address));
            }
        }
    }

    #[test]
    fn color_sequence() {
        assert_eq!(
            color_writes(Rgb::new(1, 2, 3)),
            [(0xA4, 0), (0xB0, 1), (0xB1, 2), (0xB2, 3), (0xA6, 0)]
        );
    }

    #[test]
    fn imports_static_colour() {
        let profile = r#"{"controllers": [
            {"name": "Corsair Vengeance RGB", "active_mode": 0, "modes": [{"name": "Static"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x1A",
             "colors": [16711680]},
            {"name": "Corsair Vengeance RGB", "active_mode": 1,
             "modes": [{"name": "Static"}, {"name": "Fade"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x1B",
             "colors": [255]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();

        assert_eq!(result.config.devices.len(), 1);
        assert_eq!(
            result.config.devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x1a"
        );
        assert_eq!(result.config.devices[0].colors, vec![Rgb::new(0, 0, 255)]);
        assert_eq!(result.skipped.len(), 1);
    }
}
