// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//!
//! # Lighting modes
//!
//! The three modes of OpenRGB's `RGBController_CorsairVengeance`: "Static",
//! "Fade" and "Pulse", each with per-LED colours. OpenRGB 1.1's
//! `CorsairVengeanceController::SetMode` ignores the mode it is given and
//! always writes the single-colour value to register 0xA6, so, exactly like
//! OpenRGB, every mode ends up as the static colour. `set_mode` sends that
//! one write, then the five colour writes of `set_colors` (OpenRGB's
//! `DeviceUpdateLEDs`) because every mode uses per-LED colours. Nothing is
//! ever saved by bootrgb; the module itself stores what it is sent (all
//! three modes carry no explicit save flag in OpenRGB, the controller is
//! listed there as "automatic save").

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};
use crate::spd;

const REG_FADE_TIME: u8 = 0xA4;
const REG_MODE: u8 = 0xA6;
const REG_RED: u8 = 0xB0;
const REG_GREEN: u8 = 0xB1;
const REG_BLUE: u8 = 0xB2;

const MODE_SINGLE: u8 = 0x00;
const MODE_FADE: u8 = 0x01;
const MODE_PULSE: u8 = 0x02;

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

/// The SMBus operation this driver needs, so the protocol code can be
/// exercised against a recording bus in the tests.
trait Port {
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()>;
}

impl Port for Bus {
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        Bus::write_byte_data(self, address, command, value)
    }
}

/// The modes of OpenRGB's `RGBController_CorsairVengeance`, in its order.
fn mode_list() -> Vec<ModeInfo> {
    [
        ("Static", MODE_SINGLE),
        ("Fade", MODE_FADE),
        ("Pulse", MODE_PULSE),
    ]
    .into_iter()
    .map(|(name, value)| ModeInfo::new(name, u32::from(value)).with_per_led_colors())
    .collect()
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
        let mut bus = smbus::lock(&self.bus);
        send_color(&mut *bus, self.address, colors)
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
        if index >= mode_list().len() {
            return Err(Error::unsupported(format!(
                "{DEVICE_NAME} has no mode {index}"
            )));
        }

        let mut bus = smbus::lock(&self.bus);

        send_mode(
            &mut *bus,
            self.address,
            settings.color_mode == ColorMode::PerLed,
            colors,
        )
    }
}

/// The single colour of `colors` (the first one) through the five colour
/// writes.
fn send_color(bus: &mut impl Port, address: u8, colors: &[Rgb]) -> Result<(), Error> {
    let color = colors.first().copied().unwrap_or(Rgb::BLACK);

    for (register, value) in color_writes(color) {
        bus.write_byte_data(address, register, value)
            .map_err(|err| Error::io(format!("writing the colour to 0x{address:02x}"), err))?;
    }

    Ok(())
}

/// OpenRGB `DeviceUpdateMode` (`SetMode`, which always writes the
/// single-colour value whatever the mode) and, for per-LED colours,
/// `DeviceUpdateLEDs`.
fn send_mode(bus: &mut impl Port, address: u8, per_led: bool, colors: &[Rgb]) -> Result<(), Error> {
    bus.write_byte_data(address, REG_MODE, MODE_SINGLE)
        .map_err(|err| Error::io(format!("selecting the mode on 0x{address:02x}"), err))?;

    if per_led {
        send_color(bus, address, colors)?;
    }

    Ok(())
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
    use crate::mode::{check_modes, ModeFlags};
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

    /// Records every register write.
    #[derive(Default)]
    struct Recorder {
        writes: Vec<(u8, u8, u8)>,
    }

    impl Port for Recorder {
        fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
            self.writes.push((address, command, value));
            Ok(())
        }
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Static", "Fade", "Pulse"]);

        for (mode, value) in modes.iter().zip([0, 1, 2]) {
            assert_eq!(mode.value, value);
            assert_eq!(mode.flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(mode.defaults.color_mode, ColorMode::PerLed);
            assert!(!mode.saves_automatically());
        }
    }

    #[test]
    fn modes_write_the_mode_register_then_the_colour() {
        let color = [Rgb::new(1, 2, 3)];

        for _ in 0..3 {
            let mut bus = Recorder::default();
            send_mode(&mut bus, 0x5A, true, &color).unwrap();

            // OpenRGB 1.1 writes the single-colour mode for every mode
            assert_eq!(
                bus.writes,
                [
                    (0x5A, 0xA6, 0),
                    (0x5A, 0xA4, 0),
                    (0x5A, 0xB0, 1),
                    (0x5A, 0xB1, 2),
                    (0x5A, 0xB2, 3),
                    (0x5A, 0xA6, 0),
                ]
            );
        }

        // Without per-LED colours only the mode register is written
        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x5A, false, &color).unwrap();
        assert_eq!(bus.writes, [(0x5A, 0xA6, 0)]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = [Rgb::new(1, 2, 3)];

        let mut fresh = Recorder::default();
        send_color(&mut fresh, 0x5A, &color).unwrap();

        // There is no cached state: the colour path always ends with the
        // single-colour mode write, whatever mode was set before
        let mut bus = Recorder::default();
        send_mode(&mut bus, 0x5A, true, &color).unwrap();
        bus.writes.clear();
        send_color(&mut bus, 0x5A, &color).unwrap();
        assert_eq!(bus.writes, fresh.writes);
        assert_eq!(bus.writes.last(), Some(&(0x5A, REG_MODE, MODE_SINGLE)));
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
