// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! mode, every update writes the five LED colour registers. A device object
//! remembers that it selected the direct mode; starting an effect forgets
//! it, and a new process never knows it, so the colours that follow always
//! select the direct mode again and replace the effect.
//!
//! Lighting modes, as OpenRGB's `RGBController_PatriotViper`: Direct (value
//! 0xFFFF), Dark and Raindrop. The other six OpenRGB modes (Breathing,
//! Viper, Heartbeat, Marquee, Aurora and Neon) are not left running by the
//! module: OpenRGB drives every frame of them from a keepalive thread
//! (`KeepaliveThread` writes the step registers over and over) and the
//! effect stops when that thread does. A process that exits after applying a
//! mode cannot run them, so they are left out. Dark and Raindrop are plain
//! register writes, as in `PatriotViperController::SetMode`: with random
//! colours the previously set colours are reset first (the Dark mode is
//! written), then the start frame, the static select, the mode with its
//! speed and the two apply bytes; per-LED colours then follow as
//! `SetLEDEffectColor` writes them. The Viper Steel has only Direct (see
//! `patriot_viper_steel`).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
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
const MODE_DARK: u8 = 0x00;
const MODE_RAINDROP: u8 = 0x05;

/// OpenRGB's mode value of "Direct".
const VALUE_DIRECT: u32 = 0xFFFF;

/// Raindrop speeds (`VIPER_SPEED_*`): slowest, fastest, initial.
const SPEED_MIN: u32 = 0xC8;
const SPEED_MAX: u32 = 0x14;
const SPEED_DEFAULT: u32 = 0x64;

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
    /// Whether the controller has the effect modes (Dark, Raindrop) next to
    /// the direct mode.
    pub effects: bool,
}

pub(super) const VIPER: ViperFamily = ViperFamily {
    driver: "patriot_viper",
    product: "Patriot Viper RGB",
    zone: "Patriot Viper RGB",
    jedec: spd::JEDEC_PATRIOT,
    signature: VIPER_SIGNATURE,
    led_register: REG_LED0_EFFECT_COLOR,
    select_direct: true,
    effects: true,
};

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ViperDriver { family: &VIPER })]
}

/// The one SMBus operation the controller protocol needs, so that the
/// packets can be tested without hardware.
pub(super) trait Transport {
    /// SMBus "write byte data".
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()>;
}

impl Transport for Bus {
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        Bus::write_byte_data(self, address, command, value)
    }
}

/// `ViperRegisterWrite`: two SMBus byte writes, `reg <- val0` then
/// `val2 <- val1`. Colours are sent as `(red, blue, green)`, so the second
/// write uses the green value as its command byte.
pub(super) fn register_write<T: Transport + ?Sized>(
    bus: &mut T,
    address: u8,
    register: u8,
    val0: u8,
    val1: u8,
    val2: u8,
) -> io::Result<()> {
    bus.write_byte_data(address, register, val0)?;
    bus.write_byte_data(address, val2, val1)
}

/// The start frame and the static select that open every update.
fn begin_frame<T: Transport + ?Sized>(bus: &mut T, address: u8) -> io::Result<()> {
    register_write(bus, address, REG_START, 0xFF, 0xFF, 0xFF)?;
    register_write(bus, address, REG_STATIC, 0x04, 0x00, 0x00)
}

/// Selects the direct mode (OpenRGB `SetDirect`).
fn select_direct_mode<T: Transport + ?Sized>(bus: &mut T, address: u8) -> io::Result<()> {
    begin_frame(bus, address)?;
    register_write(bus, address, REG_MODE, MODE_DIRECT, 0x00, 0x00)
}

/// The mode register write with its two apply bytes.
fn apply_mode<T: Transport + ?Sized>(
    bus: &mut T,
    address: u8,
    mode: u8,
    speed: u8,
) -> io::Result<()> {
    register_write(bus, address, REG_MODE, mode, 0x00, speed)?;
    register_write(bus, address, REG_MODE, 0xAA, 0x00, 0x00)?;
    register_write(bus, address, REG_MODE, 0xFA, 0x00, 0x00)
}

/// The modes of a controller family, in OpenRGB's order (see the module
/// documentation for the ones that are left out).
fn mode_list(family: &ViperFamily) -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Direct", VALUE_DIRECT).with_per_led_colors()];

    if family.effects {
        modes.push(ModeInfo::new("Dark", u32::from(MODE_DARK)));
        modes.push(
            ModeInfo::new("Raindrop", u32::from(MODE_RAINDROP))
                .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
                .with_random_colors()
                .with_per_led_colors(),
        );
    }

    modes
}

/// `PatriotViperController::SetMode` for a mode that needs no keepalive
/// thread, followed by `DeviceUpdateLEDs` for per-LED colours.
fn write_mode<T: Transport + ?Sized>(
    bus: &mut T,
    mode: u8,
    settings: &ModeSettings,
    colors: &[Rgb],
    led_register: u8,
) -> io::Result<()> {
    let address = CONTROLLER_ADDRESS;
    // Dark has no speed of its own and OpenRGB's mode starts at zero
    let speed = settings.speed as u8;

    if settings.color_mode == ColorMode::Random {
        // Reset the colours set before, the sticks fall back to their own
        begin_frame(bus, address)?;
        apply_mode(bus, address, MODE_DARK, 0x00)?;
    }

    begin_frame(bus, address)?;
    apply_mode(bus, address, mode, speed)?;

    if settings.color_mode == ColorMode::PerLed {
        for led in 0..LED_COUNT {
            let color = colors
                .get(led)
                .or(colors.last())
                .copied()
                .unwrap_or(Rgb::BLACK);

            // `SetLEDEffectColor`; `led < 5`, so the register stays 8-bit
            begin_frame(bus, address)?;
            register_write(
                bus,
                address,
                led_register + led as u8,
                color.r,
                color.b,
                color.g,
            )?;
            apply_mode(bus, address, mode, speed)?;
        }
    }

    Ok(())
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

/// The protocol state of one controller: what has to be sent before the
/// next colours.
struct Controller {
    family: &'static ViperFamily,
    /// The direct mode was selected by this process and nothing else has
    /// been selected since. A new process starts with `false`, so its first
    /// colours select the direct mode, which also ends an effect left
    /// running by an earlier process.
    direct: bool,
}

impl Controller {
    fn new(family: &'static ViperFamily) -> Controller {
        Controller {
            family,
            direct: false,
        }
    }

    /// Shows `colors` in the direct mode: selects the mode unless this
    /// process did already, then writes the five LED colour registers.
    fn show<T: Transport + ?Sized>(&mut self, bus: &mut T, colors: &[Rgb]) -> io::Result<()> {
        if self.family.select_direct && !self.direct {
            select_direct_mode(bus, CONTROLLER_ADDRESS)?;
        }

        for led in 0..LED_COUNT {
            let color = colors
                .get(led)
                .or(colors.last())
                .copied()
                .unwrap_or(Rgb::BLACK);
            // `led < 5`, so the register stays in the 8-bit range
            let register = self.family.led_register + led as u8;

            register_write(bus, CONTROLLER_ADDRESS, register, color.r, color.b, color.g)?;
        }

        self.direct = true;
        Ok(())
    }

    /// Runs an effect. Whatever happens next, the module is no longer in the
    /// direct mode, so the next [`Controller::show`] selects it again.
    fn run_mode<T: Transport + ?Sized>(
        &mut self,
        bus: &mut T,
        mode: u8,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> io::Result<()> {
        self.direct = false;

        write_mode(bus, mode, settings, colors, self.family.led_register)
    }
}

struct ViperDevice {
    info: DeviceInfo,
    bus: SharedBus,
    controller: Controller,
}

impl Device for ViperDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);

        self.controller.show(&mut *bus, colors).map_err(|err| {
            Error::io(
                format!(
                    "writing the colours to {} at 0x77",
                    self.controller.family.product
                ),
                err,
            )
        })
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.controller.family)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list(self.controller.family)
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;

        if mode.value == VALUE_DIRECT {
            return self.set_colors(colors);
        }

        let value = u8::try_from(mode.value)
            .map_err(|_| Error::unsupported(format!("mode {} has no register value", mode.name)))?;
        let mut bus = smbus::lock(&self.bus);

        self.controller
            .run_mode(&mut *bus, value, settings, colors)
            .map_err(|err| {
                Error::io(
                    format!(
                        "writing mode {} to {} at 0x77",
                        mode.name, self.controller.family.product
                    ),
                    err,
                )
            })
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
            bus: adapter.bus.clone(),
            controller: Controller::new(family),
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
    use crate::mode::{check_modes, find_mode, ModeChoice, ModeFlags};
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

    /// Records (address, command, value) of every byte write.
    #[derive(Default)]
    struct Mock {
        writes: Vec<(u8, u8, u8)>,
    }

    impl Transport for Mock {
        fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
            self.writes.push((address, command, value));
            Ok(())
        }
    }

    /// The (command, value) pairs of one `ViperRegisterWrite(reg, v0, v1, v2)`.
    fn pair(register: u8, val0: u8, val1: u8, val2: u8) -> [(u8, u8, u8); 2] {
        [(0x77, register, val0), (0x77, val2, val1)]
    }

    fn mode_writes(name: &str, choice: ModeChoice, colors: &[Rgb]) -> Vec<(u8, u8, u8)> {
        let modes = mode_list(&VIPER);
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let settings = mode.settings(&choice);
        let mut mock = Mock::default();

        write_mode(
            &mut mock,
            mode.value as u8,
            &settings,
            colors,
            VIPER.led_register,
        )
        .unwrap();
        mock.writes
    }

    #[test]
    fn viper_modes_follow_openrgb_where_the_module_runs_them() {
        let modes = mode_list(&VIPER);

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Direct", "Dark", "Raindrop"]);

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0xFFFF, 0x00, 0x05]);

        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].flags, ModeFlags::NONE);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::None);

        let raindrop = &modes[2];
        assert_eq!(
            raindrop.flags,
            ModeFlags::SPEED | ModeFlags::PER_LED_COLOR | ModeFlags::RANDOM_COLOR
        );
        assert_eq!(raindrop.defaults.color_mode, ColorMode::Random);
        assert_eq!(
            (
                raindrop.speed_min,
                raindrop.speed_max,
                raindrop.defaults.speed
            ),
            (0xC8, 0x14, 0x64)
        );
    }

    #[test]
    fn dark_writes_the_start_frame_mode_and_apply_bytes() {
        let writes = mode_writes("Dark", ModeChoice::new("Dark"), &[Rgb::WHITE; 5]);
        let expected: Vec<(u8, u8, u8)> = [
            pair(0xFF, 0xFF, 0xFF, 0xFF),
            pair(0x01, 0x04, 0x00, 0x00),
            pair(0x03, 0x00, 0x00, 0x00),
            pair(0x03, 0xAA, 0x00, 0x00),
            pair(0x03, 0xFA, 0x00, 0x00),
        ]
        .concat();

        assert_eq!(writes, expected);
    }

    #[test]
    fn raindrop_with_random_colours_resets_first() {
        let writes = mode_writes(
            "Raindrop",
            ModeChoice {
                speed: Some(0x30),
                ..ModeChoice::new("Raindrop")
            },
            &[Rgb::WHITE; 5],
        );
        let expected: Vec<(u8, u8, u8)> = [
            // reset: the Dark mode
            pair(0xFF, 0xFF, 0xFF, 0xFF),
            pair(0x01, 0x04, 0x00, 0x00),
            pair(0x03, 0x00, 0x00, 0x00),
            pair(0x03, 0xAA, 0x00, 0x00),
            pair(0x03, 0xFA, 0x00, 0x00),
            // Raindrop with its speed as the command of the second write
            pair(0xFF, 0xFF, 0xFF, 0xFF),
            pair(0x01, 0x04, 0x00, 0x00),
            pair(0x03, 0x05, 0x00, 0x30),
            pair(0x03, 0xAA, 0x00, 0x00),
            pair(0x03, 0xFA, 0x00, 0x00),
        ]
        .concat();

        assert_eq!(writes, expected);
    }

    #[test]
    fn raindrop_with_per_led_colours_writes_every_led_after_the_mode() {
        let colors: Vec<Rgb> = (0..5u8)
            .map(|led| Rgb::new(led, 10 + led, 20 + led))
            .collect();
        let writes = mode_writes(
            "Raindrop",
            ModeChoice {
                color_mode: Some(ColorMode::PerLed),
                ..ModeChoice::new("Raindrop")
            },
            &colors,
        );

        // no reset; the mode (five register writes of two bytes), then per LED
        // the start frame, the colour and the mode again
        assert_eq!(writes.len(), 2 * (5 + 5 * 6));

        let mode = [
            pair(0xFF, 0xFF, 0xFF, 0xFF),
            pair(0x01, 0x04, 0x00, 0x00),
            pair(0x03, 0x05, 0x00, 0x64),
            pair(0x03, 0xAA, 0x00, 0x00),
            pair(0x03, 0xFA, 0x00, 0x00),
        ]
        .concat();

        assert_eq!(&writes[..10], &mode[..]);

        // LED 2: register 0x3B + 2, red, then blue as the value of the
        // "green" command byte
        let led = &writes[10 + 2 * 12..10 + 3 * 12];

        assert_eq!(
            &led[..4],
            &[pair(0xFF, 0xFF, 0xFF, 0xFF), pair(0x01, 0x04, 0, 0)].concat()[..]
        );
        assert_eq!(&led[4..6], &[(0x77, 0x3B + 2, 2), (0x77, 12, 22)]);
        assert_eq!(
            &led[6..],
            &[
                pair(0x03, 0x05, 0x00, 0x64),
                pair(0x03, 0xAA, 0, 0),
                pair(0x03, 0xFA, 0, 0)
            ]
            .concat()[..]
        );
    }

    #[test]
    fn mode_paths_never_touch_the_direct_colour_or_apply_registers() {
        // 0x30..=0x35 (direct colours and the apply register) are not used
        for name in ["Dark", "Raindrop"] {
            let writes = mode_writes(
                name,
                ModeChoice {
                    color_mode: Some(ColorMode::PerLed),
                    ..ModeChoice::new(name)
                },
                &[Rgb::new(1, 2, 3); 5],
            );

            assert!(
                writes
                    .iter()
                    .step_by(2)
                    .all(|write| matches!(write.1, 0x01 | 0x03 | 0x3B..=0x3F | 0xFF)),
                "{name}"
            );
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..5u8).map(|led| Rgb::new(led, 20 + led, 40)).collect();

        // A fresh process: the direct mode is selected, then the colours
        let mut fresh = Controller::new(&VIPER);
        let mut fresh_bus = Mock::default();

        fresh.show(&mut fresh_bus, &colors).unwrap();

        let select: Vec<(u8, u8, u8)> = [
            pair(0xFF, 0xFF, 0xFF, 0xFF),
            pair(0x01, 0x04, 0x00, 0x00),
            pair(0x03, MODE_DIRECT, 0x00, 0x00),
        ]
        .concat();

        assert_eq!(fresh_bus.writes[..select.len()], select[..]);
        assert_eq!(fresh_bus.writes.len(), select.len() + 2 * LED_COUNT);

        // The same process after each effect: the second update must select
        // the direct mode again, exactly like the first one, or the effect
        // would keep running
        for name in ["Dark", "Raindrop"] {
            let modes = mode_list(&VIPER);
            let mode = &modes[find_mode(&modes, name).unwrap()];

            for color_mode in [ColorMode::Random, ColorMode::PerLed, ColorMode::None] {
                let mut settings = mode.defaults.clone();

                settings.color_mode = color_mode;

                let mut controller = Controller::new(&VIPER);
                let mut bus = Mock::default();

                controller.show(&mut bus, &colors).unwrap();
                assert!(controller.direct);

                // A second update in direct mode needs no selection
                bus.writes.clear();
                controller.show(&mut bus, &colors).unwrap();
                assert_eq!(bus.writes.len(), 2 * LED_COUNT);

                controller
                    .run_mode(&mut bus, mode.value as u8, &settings, &colors)
                    .unwrap();
                assert!(!controller.direct, "{name}");

                bus.writes.clear();
                controller.show(&mut bus, &colors).unwrap();
                assert_eq!(bus.writes, fresh_bus.writes, "{name} {color_mode:?}");
                assert!(controller.direct);
            }
        }

        // A failed effect leaves the module in an unknown mode as well
        struct Failing;

        impl Transport for Failing {
            fn write_byte_data(&mut self, _: u8, _: u8, _: u8) -> io::Result<()> {
                Err(io::Error::other("nack"))
            }
        }

        let mut controller = Controller::new(&VIPER);

        controller.show(&mut Mock::default(), &colors).unwrap();
        assert!(controller
            .run_mode(
                &mut Failing,
                MODE_RAINDROP,
                &ModeSettings::default(),
                &colors
            )
            .is_err());
        assert!(!controller.direct);

        // The Viper Steel has no mode selection and no effects
        let mut steel = Controller::new(&super::super::patriot_viper_steel::STEEL);
        let mut bus = Mock::default();

        steel.show(&mut bus, &colors).unwrap();
        assert_eq!(bus.writes.len(), 2 * LED_COUNT);
    }

    #[test]
    fn the_steel_has_only_direct() {
        let modes = mode_list(&super::super::patriot_viper_steel::STEEL);

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
    }
}
