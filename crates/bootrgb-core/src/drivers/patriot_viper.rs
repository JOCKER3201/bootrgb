//! Patriot Viper RGB DDR4 modules over SMBus, plus the code shared with the
//! Viper Steel driver (`patriot_viper_steel`).
//!
//! Ported from OpenRGB 1.1 `PatriotViperController` and
//! `PatriotViperControllerDetect.cpp` (GPL-2.0-or-later,
//! <https://gitlab.com/CalcProgrammer1/OpenRGB>).
//!
//! Detection (OpenRGB `REGISTER_I2C_DRAM_DETECTOR(..., JEDEC_PATRIOT,
//! SPD_DDR4_SDRAM)`):
//! - the adapter is a DIMM SMBus (`IF_DRAM_SMBUS`) and its SPD slots are DDR4;
//! - at least one slot carries the Patriot JEDEC id (0x8501);
//! - at least one of those slots has "MICSYS_D" in the first eight
//!   manufacturer-specific SPD bytes;
//! - an SMBus quick write to 0x77 is acknowledged. One controller at 0x77
//!   drives every module on the bus, so there is one device per adapter.
//!
//! Deviation from OpenRGB, on the safe side: the SPD checks run first, so the
//! quick write to 0x77 is only sent when a module matched (OpenRGB sends it
//! before looking at the SPD data; the result is the same). A dry run sends
//! no quick write and reports the device from the SPD signature alone.
//!
//! The Viper has no read-back and no flash writes in this driver. Colours go
//! to the direct mode as OpenRGB does it: the first update selects the direct
//! mode, every update writes the five LED colour registers.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};
use crate::spd::{self, SpdSlot};

/// The only address the controller answers on.
const CONTROLLER_ADDRESS: u8 = 0x77;

/// LEDs per controller (the whole bus is one strip of five).
const LED_COUNT: usize = 5;

const REG_STATIC: u8 = 0x01;
const REG_MODE: u8 = 0x03;
/// LED 0..4 colour registers used by the Viper's direct mode (the effect
/// colour block, which is what OpenRGB's direct path writes).
const REG_LED0_EFFECT_COLOR: u8 = 0x3B;
const REG_START: u8 = 0xFF;

const MODE_DIRECT: u8 = 0x07;

/// Viper "MICSYS_D" SPD signature, manufacturer-specific bytes 0..8.
const VIPER_SIGNATURE: [u8; 8] = *b"MICSYS_D";

/// One OpenRGB controller family built on the Viper register protocol.
pub(super) struct ViperFamily {
    /// `Driver::name()`.
    pub driver: &'static str,
    /// Product name; also the OpenRGB controller name.
    pub product: &'static str,
    /// Zone name.
    pub zone: &'static str,
    /// JEDEC id of the modules (OpenRGB encoding).
    pub jedec: u16,
    /// Manufacturer-specific SPD bytes 0..8 of a module.
    pub signature: [u8; 8],
    /// First LED colour register.
    pub led_register: u8,
    /// Whether the controller needs the START/STATIC/MODE sequence that
    /// selects the direct mode before colours show.
    pub select_direct: bool,
}

pub(super) const VIPER: ViperFamily = ViperFamily {
    driver: "patriot_viper",
    product: "Patriot Viper RGB",
    zone: "Patriot Viper RGB",
    jedec: spd::JEDEC_PATRIOT,
    signature: VIPER_SIGNATURE,
    led_register: REG_LED0_EFFECT_COLOR,
    select_direct: true,
};

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ViperDriver { family: &VIPER })]
}

/// `ViperRegisterWrite`: two SMBus byte writes, `reg <- val0` then
/// `val2 <- val1`. Colours are sent as `(red, blue, green)`, so the second
/// write uses the green value as its command byte.
pub(super) fn register_write(
    bus: &mut Bus,
    address: u8,
    register: u8,
    val0: u8,
    val1: u8,
    val2: u8,
) -> io::Result<()> {
    bus.write_byte_data(address, register, val0)?;
    bus.write_byte_data(address, val2, val1)
}

/// Selects the direct mode (OpenRGB `SetDirect`).
fn select_direct_mode(bus: &mut Bus, address: u8) -> io::Result<()> {
    register_write(bus, address, REG_START, 0xFF, 0xFF, 0xFF)?;
    register_write(bus, address, REG_STATIC, 0x04, 0x00, 0x00)?;
    register_write(bus, address, REG_MODE, MODE_DIRECT, 0x00, 0x00)
}

/// Indices (0-7) of the SPD slots that hold modules of `family`.
pub(super) fn matching_slots(family: &ViperFamily, slots: &[SpdSlot]) -> Vec<u8> {
    slots
        .iter()
        .filter(|slot| slot.jedec_id == family.jedec)
        .filter(|slot| {
            family
                .signature
                .iter()
                .enumerate()
                .all(|(index, &byte)| slot.manufacturer_byte(index) == byte)
        })
        .map(|slot| slot.address.saturating_sub(0x50))
        .collect()
}

/// OpenRGB's gate for a DRAM detector: DDR4 on the bus (OpenRGB takes the
/// memory type of the last occupied slot) and one slot with the
/// detector's JEDEC id.
fn bus_matches(family: &ViperFamily, slots: &[SpdSlot]) -> bool {
    slots
        .last()
        .is_some_and(|slot| slot.memory_type == spd::SPD_DDR4_SDRAM)
        && slots.iter().any(|slot| slot.jedec_id == family.jedec)
}

pub(super) struct ViperDriver {
    pub family: &'static ViperFamily,
}

struct ViperDevice {
    info: DeviceInfo,
    family: &'static ViperFamily,
    bus: SharedBus,
    /// The direct mode was selected by this process.
    direct: bool,
}

impl Device for ViperDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);
        let family = self.family;

        let write = |bus: &mut Bus, direct: bool| -> io::Result<()> {
            if family.select_direct && !direct {
                select_direct_mode(bus, CONTROLLER_ADDRESS)?;
            }

            for led in 0..LED_COUNT {
                let color = colors
                    .get(led)
                    .or(colors.last())
                    .copied()
                    .unwrap_or(Rgb::BLACK);
                // `led < 5`, so the register stays in the 8-bit range
                let register = family.led_register + led as u8;

                register_write(bus, CONTROLLER_ADDRESS, register, color.r, color.b, color.g)?;
            }

            Ok(())
        };

        write(&mut bus, self.direct).map_err(|err| {
            Error::io(
                format!("writing the colours to {} at 0x77", self.family.product),
                err,
            )
        })?;
        self.direct = true;

        Ok(())
    }
}

impl ViperDriver {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        index: usize,
        adapter: &Adapter,
    ) -> Option<Box<dyn Device>> {
        let family = self.family;
        let slots = ctx.spd(index).to_vec();

        if !bus_matches(family, &slots) {
            return None;
        }

        let modules = matching_slots(family, &slots);

        if modules.is_empty() {
            return None;
        }

        // OpenRGB `TestForPatriotViperController`: a quick write must be
        // ACKed. A dry run sends nothing and relies on the SPD signature.
        let probe = if ctx.dry_run {
            Ok(())
        } else {
            smbus::lock(&adapter.bus).write_quick(CONTROLLER_ADDRESS, false)
        };
        if let Err(err) = probe {
            ctx.log(format!(
                "{}: {} module(s) found but nothing answers on 0x77: {err}",
                adapter.info.name,
                modules.len()
            ));
            return None;
        }

        if !ctx.claim(format!(
            "i2c-{}:0x{CONTROLLER_ADDRESS:02x}",
            adapter.info.number
        )) {
            return None;
        }

        let info = DeviceInfo {
            id: id::smbus(&adapter.info, CONTROLLER_ADDRESS),
            name: family.product.to_string(),
            vendor: "Patriot".to_string(),
            kind: DeviceKind::Dram,
            location: format!(
                "{} ({}), address 0x{CONTROLLER_ADDRESS:02x}, {} module(s)",
                adapter.info.dev_path.display(),
                adapter.info.name,
                modules.len()
            ),
            driver: family.driver.to_string(),
            zones: vec![ZoneInfo::fixed(family.zone, LED_COUNT)],
        };

        Some(Box::new(ViperDevice {
            info,
            family,
            bus: adapter.bus.clone(),
            direct: false,
        }))
    }
}

impl Driver for ViperDriver {
    fn name(&self) -> &'static str {
        self.family.driver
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
        if controller.name != self.family.product {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let mut colors = controller.effective_colors();

        // The Viper's "Dark" mode is its off switch
        if controller.active_mode_name() == Some("Dark") {
            colors = vec![Rgb::BLACK; colors.len()];
        }

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            self.family.product,
            colors,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use crate::spd::SpdSource;

    fn slot(address: u8, memory_type: u8, jedec_id: u16, data: &[u8]) -> SpdSlot {
        SpdSlot {
            address,
            memory_type,
            jedec_id,
            part_number: String::new(),
            manufacturer_data: data.to_vec(),
            source: SpdSource::Ee1004,
        }
    }

    #[test]
    fn signature_selects_modules() {
        let slots = [
            slot(
                0x50,
                spd::SPD_DDR4_SDRAM,
                spd::JEDEC_PATRIOT,
                b"MICSYS_D\x00\x01",
            ),
            slot(0x51, spd::SPD_DDR4_SDRAM, spd::JEDEC_PATRIOT, b"MICSYS_X"),
            slot(0x52, spd::SPD_DDR4_SDRAM, spd::JEDEC_GSKILL, b"MICSYS_D"),
            slot(0x53, spd::SPD_DDR4_SDRAM, spd::JEDEC_PATRIOT, b"MICSYS_D"),
            slot(0x54, spd::SPD_DDR4_SDRAM, spd::JEDEC_PATRIOT, b"MICSYS"),
        ];

        assert_eq!(matching_slots(&VIPER, &slots), vec![0, 3]);
        assert!(bus_matches(&VIPER, &slots));
    }

    #[test]
    fn bus_gate_needs_ddr4_and_the_jedec_id() {
        let ddr5 = [slot(
            0x50,
            spd::SPD_DDR5_SDRAM,
            spd::JEDEC_PATRIOT,
            b"MICSYS_D",
        )];
        let other = [slot(
            0x50,
            spd::SPD_DDR4_SDRAM,
            spd::JEDEC_GSKILL,
            b"MICSYS_D",
        )];

        assert!(!bus_matches(&VIPER, &ddr5));
        assert!(!bus_matches(&VIPER, &other));
        assert!(!bus_matches(&VIPER, &[]));
    }

    #[test]
    fn registers_follow_the_openrgb_map() {
        assert_eq!(VIPER.led_register, 0x3B);
        assert_eq!(VIPER.led_register + 4, 0x3F);
        assert_eq!(
            VIPER.signature,
            [0x4D, 0x49, 0x43, 0x53, 0x59, 0x53, 0x5F, 0x44]
        );
    }

    #[test]
    fn imports_viper_profiles() {
        let profile = r#"{"controllers": [
            {"name": "Patriot Viper RGB", "active_mode": 0, "modes": [{"name": "Direct"}, {"name": "Dark"}],
             "location": "I2C: SMBus I801 adapter at f000 (/dev/i2c-3), address 0x77",
             "colors": [255, 65280, 16711680, 0, 1]},
            {"name": "Patriot Viper RGB", "active_mode": 1, "modes": [{"name": "Direct"}, {"name": "Dark"}],
             "location": "I2C: SMBus I801 adapter at f001 (/dev/i2c-4), address 0x77",
             "colors": [255, 65280]}
        ]}"#;

        let drivers = drivers();
        let result = openrgb::import(profile, &drivers).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 2);
        assert_eq!(devices[0].id, "smbus:SMBus I801 adapter at f000:0x77");
        assert_eq!(devices[0].colors[0], Rgb::new(255, 0, 0));
        assert_eq!(devices[0].colors.len(), 5);
        assert_eq!(devices[1].colors, vec![Rgb::BLACK; 2]);
    }
}
