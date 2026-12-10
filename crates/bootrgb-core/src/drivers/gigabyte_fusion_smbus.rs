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

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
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
}

#[cfg(test)]
mod tests {
    use super::*;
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
}
