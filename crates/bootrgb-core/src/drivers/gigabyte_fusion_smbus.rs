// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte motherboards with the first-generation RGB Fusion controller on
//! the chipset SMBus ("Gigabyte RGB Fusion SMBus" in OpenRGB).
//!
//! Ported from OpenRGB's `GigabyteRGBFusionController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detector, the register map and the colour/mode writes.
//!
//! Detection (OpenRGB `REGISTER_I2C_DETECTOR`): on every adapter that
//! satisfies `IF_MOBO_SMBUS` and whose PCI subsystem vendor is Gigabyte
//! (0x1458), address 0x28 must acknowledge a quick write and register 0xF2
//! must read 0xC4. Detection writes nothing but that quick write (a
//! zero-length transfer, OpenRGB sends it too, also in a dry run).
//!
//! The controller has two channels, "Motherboard" and "RGB Header", one LED
//! each. Colours go to bank 1 (R, G, B and a trigger register per channel);
//! the channel mode registers in bank 0 are then rewritten, which makes the
//! controller latch the new colour. OpenRGB rewrites the mode it read back;
//! bootrgb writes the static mode (0) so the colours are always shown
//! steadily, never in a stored breathing or flashing effect.
//!
//! OpenRGB writes "enable control" (bank 0, register 0x02 = 0x09) when it
//! creates the controller. bootrgb does the same, but only before the first
//! colour write, so detection stays read-only. Nothing is saved: this
//! controller has no save command.
//!
//! # Lighting modes
//!
//! OpenRGB's three modes are ported: Direct (the static mode, same as
//! `set_colors`), Breathing and Flashing with the three speeds 0 (slow), 1
//! (normal) and 2 (fast). `DeviceUpdateMode` writes the mode and the two
//! timers of both channels (bank 0); `DeviceUpdateLEDs` then writes every
//! channel's colour (bank 1) and rewrites that channel's mode to latch it.
//! OpenRGB reads the mode back for that rewrite; bootrgb rewrites the mode it
//! has just written, which is what the read returns. This controller has no
//! save command.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};

/// I2C address of the controller.
const ADDRESS: u8 = 0x28;
/// PCI subsystem vendor of Gigabyte boards.
const SUBSYSTEM_VENDOR_GIGABYTE: u16 = 0x1458;
/// OpenRGB controller name, also used by the profile import.
const OPENRGB_NAME: &str = "Gigabyte Motherboard";

const REG_BANK_SWITCH: u8 = 0xF0;
/// Identification register and its expected value.
const REG_ID: u8 = 0xF2;
const ID_VALUE: u8 = 0xC4;

/// Bank 0: "enable control" register and value.
const REG_ENABLE: u8 = 0x02;
const ENABLE_VALUE: u8 = 0x09;
/// Bank 0: channel mode registers.
const REG_CH0_MODE: u8 = 0x03;
const REG_CH1_MODE: u8 = 0x13;
/// Added to the mode when writing it.
const WRITE_MODE_OFFSET: u8 = 0x10;
const MODE_STATIC: u8 = 0x00;
const MODE_BREATHING: u8 = 0x01;
const MODE_FLASHING: u8 = 0x02;

/// Bank 0: the two timers of each channel (MSB, LSB of timer 0, then of
/// timer 1), starting at these registers.
const REG_CH0_TIMERS: u8 = 0x06;
const REG_CH1_TIMERS: u8 = 0x16;

const SPEED_SLOW: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x01;
const SPEED_FAST: u32 = 0x02;
/// OpenRGB's `speed_table`: timer 0 and timer 1 per speed.
const SPEED_TABLE: [[u16; 3]; 2] = [[0x01E0, 0x00F0, 0x0078], [0x4000, 0x2000, 0x1000]];

/// Bank 1: red, green, blue and trigger registers of each channel.
const REG_CH0_COLOR: u8 = 0x00;
const REG_CH0_TRIGGER: u8 = 0x03;
const REG_CH1_COLOR: u8 = 0x08;
const REG_CH1_TRIGGER: u8 = 0x0B;

const ZONE_NAMES: [&str; 2] = ["Motherboard", "RGB Header"];

/// The register accesses the driver needs, so the protocol can be tested
/// without hardware.
trait Port {
    fn quick_write(&mut self) -> io::Result<()>;
    fn read_register(&mut self, register: u8) -> io::Result<u8>;
    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
}

impl Port for BusPort<'_> {
    fn quick_write(&mut self) -> io::Result<()> {
        self.bus.write_quick(ADDRESS, false)
    }

    fn read_register(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(ADDRESS, register)
    }

    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(ADDRESS, register, value)
    }
}

/// OpenRGB `TestForGigabyteRGBFusionController`.
fn is_controller(port: &mut dyn Port) -> bool {
    port.quick_write().is_ok() && port.read_register(REG_ID).ok() == Some(ID_VALUE)
}

fn switch_bank(port: &mut dyn Port, bank: u8) -> io::Result<()> {
    port.write_register(REG_BANK_SWITCH, bank)
}

/// OpenRGB's constructor: switch to bank 0 and enable control.
fn enable_control(port: &mut dyn Port) -> io::Result<()> {
    switch_bank(port, 0)?;
    port.write_register(REG_ENABLE, ENABLE_VALUE)
}

/// Writes both channels' colours (bank 1) and latches them by rewriting the
/// static mode of each channel (bank 0).
fn write_colors(port: &mut dyn Port, colors: [Rgb; 2]) -> io::Result<()> {
    switch_bank(port, 1)?;

    for (color, (base, trigger)) in colors.iter().zip([
        (REG_CH0_COLOR, REG_CH0_TRIGGER),
        (REG_CH1_COLOR, REG_CH1_TRIGGER),
    ]) {
        port.write_register(base, color.r)?;
        port.write_register(base + 1, color.g)?;
        port.write_register(base + 2, color.b)?;
        port.write_register(trigger, 0x01)?;
    }

    switch_bank(port, 0)?;
    port.write_register(REG_CH0_MODE, MODE_STATIC + WRITE_MODE_OFFSET)?;
    port.write_register(REG_CH1_MODE, MODE_STATIC + WRITE_MODE_OFFSET)
}

/// The modes OpenRGB's `RGBController_RGBFusion` constructor pushes.
fn fusion_modes() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOW, SPEED_FAST, SPEED_NORMAL);

    vec![
        ModeInfo::new("Direct", u32::from(MODE_STATIC)).with_per_led_colors(),
        speed(ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors()),
        speed(ModeInfo::new("Flashing", u32::from(MODE_FLASHING)).with_per_led_colors()),
    ]
}

/// OpenRGB `set_timers_ch_*`: both timers of the channel whose timer
/// registers start at `base`.
fn write_timers(port: &mut dyn Port, base: u8, speed: usize) -> io::Result<()> {
    let timer_0 = SPEED_TABLE[0][speed];
    let timer_1 = SPEED_TABLE[1][speed];

    for (offset, value) in [
        (0, timer_0 >> 8),
        (1, timer_0 & 0xFF),
        (2, timer_1 >> 8),
        (3, timer_1 & 0xFF),
    ] {
        port.write_register(base + offset, value as u8)?;
    }

    Ok(())
}

/// OpenRGB `DeviceUpdateMode` (`SetMode`): the mode and the speed timers of
/// both channels, in bank 0. With `colors`, then `DeviceUpdateLEDs`: per
/// channel the colour in bank 1 and the mode again in bank 0 to latch it.
fn write_mode(
    port: &mut dyn Port,
    mode: u8,
    speed: usize,
    colors: Option<[Rgb; 2]>,
) -> io::Result<()> {
    let speed = speed.min(SPEED_TABLE[0].len() - 1);
    let channels = [
        (REG_CH0_MODE, REG_CH0_TIMERS, REG_CH0_COLOR, REG_CH0_TRIGGER),
        (REG_CH1_MODE, REG_CH1_TIMERS, REG_CH1_COLOR, REG_CH1_TRIGGER),
    ];

    switch_bank(port, 0)?;

    for (mode_register, timers, _, _) in channels {
        port.write_register(mode_register, mode + WRITE_MODE_OFFSET)?;
        write_timers(port, timers, speed)?;
    }

    let Some(colors) = colors else {
        return Ok(());
    };

    for (color, (mode_register, _, base, trigger)) in colors.iter().zip(channels) {
        switch_bank(port, 1)?;
        port.write_register(base, color.r)?;
        port.write_register(base + 1, color.g)?;
        port.write_register(base + 2, color.b)?;
        port.write_register(trigger, 0x01)?;

        switch_bank(port, 0)?;
        port.write_register(mode_register, mode + WRITE_MODE_OFFSET)?;
    }

    Ok(())
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteFusionSmbus)]
}

struct GigabyteFusionSmbus;

fn device_id(adapter_name: &str) -> String {
    format!("smbus:{adapter_name}:0x{ADDRESS:02x}")
}

impl Driver for GigabyteFusionSmbus {
    fn name(&self) -> &'static str {
        "gigabyte_fusion_smbus"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let board = ctx.dmi().board_name.trim().to_string();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for adapter in &adapters {
            if !adapter.info.is_mobo_smbus()
                || adapter.info.pci_subsystem_vendor != SUBSYSTEM_VENDOR_GIGABYTE
            {
                continue;
            }

            let present = {
                let mut bus = smbus::lock(&adapter.bus);
                is_controller(&mut BusPort { bus: &mut bus })
            };

            if !present {
                continue;
            }

            if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                continue;
            }

            let info = DeviceInfo {
                id: device_id(&adapter.info.name),
                name: if board.is_empty() {
                    OPENRGB_NAME.to_string()
                } else {
                    board.clone()
                },
                vendor: "Gigabyte".to_string(),
                kind: DeviceKind::Motherboard,
                location: format!(
                    "{} ({}), address 0x{ADDRESS:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: self.name().to_string(),
                zones: ZONE_NAMES
                    .iter()
                    .map(|name| ZoneInfo::fixed(*name, 1))
                    .collect(),
            };

            devices.push(Box::new(FusionBoard {
                info,
                bus: adapter.bus.clone(),
                enabled: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != OPENRGB_NAME {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if address != ADDRESS || colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(device_id(&adapter), OPENRGB_NAME, colors))
    }
}

struct FusionBoard {
    info: DeviceInfo,
    bus: SharedBus,
    /// Whether "enable control" has been written yet.
    enabled: bool,
}

impl Device for FusionBoard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let colors: [Rgb; 2] = colors.try_into().map_err(|_| {
            Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                ZONE_NAMES.len(),
                colors.len()
            ))
        })?;

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort { bus: &mut bus };
        let context = format!("writing the colours to {}", self.info.name);

        if !self.enabled {
            enable_control(&mut port).map_err(|err| Error::io(context.clone(), err))?;
            self.enabled = true;
        }

        write_colors(&mut port, colors).map_err(|err| Error::io(context, err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        fusion_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = fusion_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if mode.name == "Direct" {
            return self.set_colors(colors);
        }

        let colors = match settings.color_mode {
            ColorMode::PerLed => Some(<[Rgb; 2]>::try_from(colors).map_err(|_| {
                Error::protocol(format!(
                    "{} takes {} colours, got {}",
                    self.info.name,
                    ZONE_NAMES.len(),
                    colors.len()
                ))
            })?),
            _ => None,
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort { bus: &mut bus };
        let context = format!("setting the {} mode of {}", mode.name, self.info.name);

        if !self.enabled {
            enable_control(&mut port).map_err(|err| Error::io(context.clone(), err))?;
            self.enabled = true;
        }

        let value = u8::try_from(mode.value).unwrap_or(MODE_STATIC);

        write_mode(&mut port, value, settings.speed as usize, colors)
            .map_err(|err| Error::io(context, err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use crate::openrgb;

    #[derive(Default)]
    struct Fake {
        quick_ok: bool,
        id: Option<u8>,
        writes: Vec<(u8, u8)>,
    }

    impl Port for Fake {
        fn quick_write(&mut self) -> io::Result<()> {
            if self.quick_ok {
                Ok(())
            } else {
                Err(io::Error::other("no ack"))
            }
        }

        fn read_register(&mut self, register: u8) -> io::Result<u8> {
            assert_eq!(register, REG_ID);
            self.id.ok_or_else(|| io::Error::other("nak"))
        }

        fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
            self.writes.push((register, value));
            Ok(())
        }
    }

    #[test]
    fn identification_needs_ack_and_signature() {
        let mut fake = Fake {
            quick_ok: true,
            id: Some(0xC4),
            ..Fake::default()
        };
        assert!(is_controller(&mut fake));
        assert!(fake.writes.is_empty(), "detection must not write registers");

        fake.id = Some(0xC3);
        assert!(!is_controller(&mut fake));

        fake.id = None;
        assert!(!is_controller(&mut fake));

        fake.id = Some(0xC4);
        fake.quick_ok = false;
        assert!(!is_controller(&mut fake));
    }

    #[test]
    fn enable_control_sequence() {
        let mut fake = Fake::default();
        enable_control(&mut fake).unwrap();
        assert_eq!(fake.writes, vec![(0xF0, 0x00), (0x02, 0x09)]);
    }

    #[test]
    fn colour_sequence_latches_both_channels() {
        let mut fake = Fake::default();
        write_colors(&mut fake, [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]).unwrap();

        assert_eq!(
            fake.writes,
            vec![
                (0xF0, 0x01),
                (0x00, 1),
                (0x01, 2),
                (0x02, 3),
                (0x03, 0x01),
                (0x08, 4),
                (0x09, 5),
                (0x0A, 6),
                (0x0B, 0x01),
                (0xF0, 0x00),
                (0x03, 0x10),
                (0x13, 0x10),
            ]
        );
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = fusion_modes();
        assert!(check_modes(&modes).is_empty());

        let summary: Vec<(&str, u32, u32, u32, u32)> = modes
            .iter()
            .map(|mode| {
                (
                    mode.name.as_str(),
                    mode.value,
                    mode.speed_min,
                    mode.speed_max,
                    mode.defaults.speed,
                )
            })
            .collect();
        assert_eq!(
            summary,
            vec![
                ("Direct", 0, 0, 0, 0),
                ("Breathing", 1, 0, 2, 1),
                ("Flashing", 2, 0, 2, 1),
            ]
        );
        assert!(modes
            .iter()
            .all(|mode| mode.defaults.color_mode == ColorMode::PerLed
                && !mode.has_brightness()
                && !mode.saves_automatically()));
    }

    #[test]
    fn breathing_writes_mode_and_timers_then_latches_each_colour() {
        let mut fake = Fake::default();
        write_mode(
            &mut fake,
            MODE_BREATHING,
            1,
            Some([Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
        )
        .unwrap();

        assert_eq!(
            fake.writes,
            vec![
                (0xF0, 0x00),
                (0x03, 0x11),
                (0x06, 0x00),
                (0x07, 0xF0),
                (0x08, 0x20),
                (0x09, 0x00),
                (0x13, 0x11),
                (0x16, 0x00),
                (0x17, 0xF0),
                (0x18, 0x20),
                (0x19, 0x00),
                (0xF0, 0x01),
                (0x00, 1),
                (0x01, 2),
                (0x02, 3),
                (0x03, 0x01),
                (0xF0, 0x00),
                (0x03, 0x11),
                (0xF0, 0x01),
                (0x08, 4),
                (0x09, 5),
                (0x0A, 6),
                (0x0B, 0x01),
                (0xF0, 0x00),
                (0x13, 0x11),
            ]
        );
    }

    #[test]
    fn flashing_timers_follow_the_speed_table() {
        let mut slow = Fake::default();
        write_mode(&mut slow, MODE_FLASHING, 0, None).unwrap();
        assert_eq!(
            slow.writes,
            vec![
                (0xF0, 0x00),
                (0x03, 0x12),
                (0x06, 0x01),
                (0x07, 0xE0),
                (0x08, 0x40),
                (0x09, 0x00),
                (0x13, 0x12),
                (0x16, 0x01),
                (0x17, 0xE0),
                (0x18, 0x40),
                (0x19, 0x00),
            ]
        );

        let mut fast = Fake::default();
        write_mode(&mut fast, MODE_FLASHING, 2, None).unwrap();
        assert_eq!(
            fast.writes[2..6],
            [(0x06, 0x00), (0x07, 0x78), (0x08, 0x10), (0x09, 0x00)]
        );
    }

    #[test]
    fn imports_openrgb_profile() {
        let profile = r#"{"profile_name":"main","controllers":[{
            "name":"Gigabyte Motherboard","vendor":"Gigabyte","description":"RGB Fusion 1.0",
            "version":"","serial":"",
            "location":"I2C: SMBus I801 adapter at f000 (/dev/i2c-0), address 0x28",
            "type":0,"active_mode":0,
            "modes":[{"name":"Direct","value":0,"flags":32,"color_mode":1}],
            "zones":[{"name":"Motherboard","type":0,"leds_min":1,"leds_max":1,"leds_count":1},
                     {"name":"RGB Header","type":0,"leds_min":1,"leds_max":1,"leds_count":1}],
            "leds":[{"name":"Motherboard","value":0},{"name":"RGB Header","value":1}],
            "colors":[16711680,255]}]}"#;
        let controllers = openrgb::parse_profile(profile).expect("profile parses");
        let config = GigabyteFusionSmbus
            .import_openrgb(&controllers[0])
            .expect("controller is recognised");

        assert_eq!(config.id, "smbus:SMBus I801 adapter at f000:0x28");
        assert_eq!(config.colors.len(), 2);
    }

    #[test]
    fn other_controllers_are_not_imported() {
        let controller = OpenRgbController {
            name: "Something else".to_string(),
            location: "I2C: x (/dev/i2c-0), address 0x28".to_string(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };

        assert!(GigabyteFusionSmbus.import_openrgb(&controller).is_none());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // `FusionBoard` holds a real SMBus handle; set_mode runs
        // `write_mode` and set_colors runs `write_colors`, which is stateless
        // (apart from the one-time enable) and rewrites both channels to the
        // static mode, ending the effect.
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut fresh = Fake::default();
        write_colors(&mut fresh, colors).unwrap();

        for (mode, speed) in [(MODE_BREATHING, 2), (MODE_FLASHING, 0)] {
            let mut fake = Fake::default();
            write_mode(&mut fake, mode, speed, Some(colors)).unwrap();
            let before = fake.writes.len();
            write_colors(&mut fake, colors).unwrap();

            assert_eq!(fake.writes[before..], fresh.writes[..], "mode {mode}");
        }
        assert_eq!(
            fresh.writes[fresh.writes.len() - 2..],
            [
                (REG_CH0_MODE, MODE_STATIC + WRITE_MODE_OFFSET),
                (REG_CH1_MODE, MODE_STATIC + WRITE_MODE_OFFSET)
            ]
        );
    }
}
