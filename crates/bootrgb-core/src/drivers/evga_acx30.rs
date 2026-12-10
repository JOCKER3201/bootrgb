//! EVGA ACX 30 motherboard LED controller (SMBus, address 0x28); port of
//! OpenRGB's `EVGASMBusController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_I2C_DETECTOR`): on every SMBus adapter
//! that is a motherboard bus (`IF_MOBO_SMBUS`) and whose PCI subsystem
//! vendor is EVGA (0x3842), the byte at register 0x01 of address 0x28 must
//! be non-zero with bit 0 set. The firmware version (registers 0x05 and
//! 0x04) and the product type (register 0x03) are read for the location
//! text. The device is named "EVGA <DMI board name>".
//!
//! Deviation from OpenRGB: its probe starts with a "write quick" to 0x28;
//! that write is skipped here, the register read alone proves presence.
//!
//! Writing mirrors OpenRGB: the registers are unlocked (0x0E = 0xE5, 0xE9),
//! the Static mode is selected (0x21 = 0xE5, 0x22 = 0xE7, 0x0C = 1, speed
//! 0x19 = 0), the registers are locked again (0x0E = 0xE0), then a second
//! unlock/lock pair writes red, green and blue to 0x09-0x0B. There is no
//! per-LED support and no separate save command; the controller keeps every
//! update (OpenRGB marks all its modes "automatic save").

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};

const ADDRESS: u8 = 0x28;
const SUBSYSTEM_VENDOR_EVGA: u16 = 0x3842;

const REG_PROBE: u8 = 0x01;
const REG_PTYPE: u8 = 0x03;
const REG_VERSION_LOW: u8 = 0x04;
const REG_VERSION_HIGH: u8 = 0x05;
const REG_RED: u8 = 0x09;
const REG_GREEN: u8 = 0x0A;
const REG_BLUE: u8 = 0x0B;
const REG_MODE: u8 = 0x0C;
const REG_CONTROL: u8 = 0x0E;
const REG_SPEED: u8 = 0x19;
const REG_21: u8 = 0x21;
const REG_22: u8 = 0x22;

const MODE_STATIC: u8 = 0x01;
const SPEED_STATIC: u8 = 0;

const VENDOR: &str = "EVGA";
/// OpenRGB's controller description, used to recognise imports.
const OPENRGB_DESCRIPTION: &str = "EVGA ACX 30 LED Device";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvgaAcx30)]
}

/// The register accesses the driver needs.
trait Port {
    fn read(&mut self, register: u8) -> io::Result<u8>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
}

struct BusPort<'a> {
    bus: &'a mut Bus,
}

impl Port for BusPort<'_> {
    fn read(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(ADDRESS, register)
    }

    fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(ADDRESS, register, value)
    }
}

/// OpenRGB `TestForAcx30SMBusController` without the write-quick: register
/// 0x01 reads non-zero with bit 0 set.
fn is_controller(port: &mut dyn Port) -> bool {
    matches!(port.read(REG_PROBE), Ok(value) if value > 0 && value & 1 != 0)
}

/// OpenRGB `GetFirmwareVersion`: `0x<version>, ptype 0x<type>`.
fn firmware_text(port: &mut dyn Port) -> String {
    let high = port.read(REG_VERSION_HIGH).unwrap_or(0);
    let low = port.read(REG_VERSION_LOW).unwrap_or(0);
    let ptype = port.read(REG_PTYPE).unwrap_or(0);
    let version = u16::from(high) << 8 | u16::from(low);

    format!("0x{version:X}, ptype 0x{ptype:X}")
}

fn unlock(port: &mut dyn Port) -> io::Result<()> {
    port.write(REG_CONTROL, 0xE5)?;
    port.write(REG_CONTROL, 0xE9)?;
    port.read(REG_CONTROL).map(|_| ())
}

fn lock(port: &mut dyn Port) -> io::Result<()> {
    port.write(REG_CONTROL, 0xE0)?;
    port.read(REG_CONTROL).map(|_| ())
}

/// OpenRGB `DeviceUpdateMode` for the Static mode followed by
/// `DeviceUpdateLEDs`.
fn show(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    unlock(port)?;
    port.write(REG_21, 0xE5)?;
    port.write(REG_22, 0xE7)?;
    port.write(REG_MODE, MODE_STATIC)?;
    port.write(REG_SPEED, SPEED_STATIC)?;
    lock(port)?;

    unlock(port)?;
    port.write(REG_RED, color.r)?;
    port.write(REG_GREEN, color.g)?;
    port.write(REG_BLUE, color.b)?;
    lock(port)
}

fn device_name(board_name: &str) -> String {
    format!("{VENDOR} {board_name}").trim_end().to_string()
}

struct EvgaAcx30;

impl Driver for EvgaAcx30 {
    fn name(&self) -> &'static str {
        "evga_acx30"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let board_name = ctx.dmi().board_name.clone();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for adapter in adapters.iter().filter(|adapter| {
            adapter.info.is_mobo_smbus()
                && adapter.info.pci_subsystem_vendor == SUBSYSTEM_VENDOR_EVGA
        }) {
            let firmware = {
                let mut bus = smbus::lock(&adapter.bus);
                let mut port = BusPort { bus: &mut bus };

                if !is_controller(&mut port) {
                    continue;
                }

                firmware_text(&mut port)
            };

            if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                continue;
            }

            devices.push(Box::new(EvgaDevice {
                info: DeviceInfo {
                    id: id::smbus(&adapter.info, ADDRESS),
                    name: device_name(&board_name),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Motherboard,
                    location: format!(
                        "{} ({}), address 0x{ADDRESS:02x}, firmware {firmware}",
                        adapter.info.dev_path.display(),
                        adapter.info.name
                    ),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Motherboard", 1)],
                },
                bus: adapter.bus.clone(),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != OPENRGB_DESCRIPTION {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if address != ADDRESS || colors.len() != 1 {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            controller.name.clone(),
            colors,
        ))
    }
}

struct EvgaDevice {
    info: DeviceInfo,
    bus: SharedBus,
}

impl Device for EvgaDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        // One lock for the whole sequence: the unlock state is shared
        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort { bus: &mut bus };

        show(&mut port, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashMap;

    #[derive(Default)]
    struct Fake {
        registers: HashMap<u8, u8>,
        /// Every access in order: (is_write, register, value).
        log: Vec<(bool, u8, u8)>,
        fail_reads: bool,
    }

    impl Port for Fake {
        fn read(&mut self, register: u8) -> io::Result<u8> {
            if self.fail_reads {
                return Err(io::Error::other("nak"));
            }

            let value = self.registers.get(&register).copied().unwrap_or(0);
            self.log.push((false, register, value));
            Ok(value)
        }

        fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
            self.registers.insert(register, value);
            self.log.push((true, register, value));
            Ok(())
        }
    }

    fn fake_with(register: u8, value: u8) -> Fake {
        let mut fake = Fake::default();
        fake.registers.insert(register, value);
        fake
    }

    #[test]
    fn probe_needs_bit_zero() {
        assert!(is_controller(&mut fake_with(REG_PROBE, 0x01)));
        assert!(is_controller(&mut fake_with(REG_PROBE, 0x07)));
        assert!(!is_controller(&mut fake_with(REG_PROBE, 0x00)));
        assert!(!is_controller(&mut fake_with(REG_PROBE, 0x02)));
        assert!(!is_controller(&mut Fake {
            fail_reads: true,
            ..Fake::default()
        }));
    }

    #[test]
    fn probing_never_writes() {
        let mut fake = fake_with(REG_PROBE, 0x01);

        assert!(is_controller(&mut fake));
        firmware_text(&mut fake);
        assert!(fake.log.iter().all(|&(write, _, _)| !write));
    }

    #[test]
    fn formats_the_firmware() {
        let mut fake = Fake::default();
        fake.registers.insert(REG_VERSION_HIGH, 0x01);
        fake.registers.insert(REG_VERSION_LOW, 0x2A);
        fake.registers.insert(REG_PTYPE, 0x0B);

        assert_eq!(firmware_text(&mut fake), "0x12A, ptype 0xB");
    }

    #[test]
    fn writes_static_mode_then_colour() {
        let mut fake = Fake::default();

        show(&mut fake, Rgb::new(1, 2, 3)).unwrap();

        let writes: Vec<(u8, u8)> = fake
            .log
            .iter()
            .filter(|entry| entry.0)
            .map(|&(_, register, value)| (register, value))
            .collect();

        assert_eq!(
            writes,
            [
                (REG_CONTROL, 0xE5),
                (REG_CONTROL, 0xE9),
                (REG_21, 0xE5),
                (REG_22, 0xE7),
                (REG_MODE, 1),
                (REG_SPEED, 0),
                (REG_CONTROL, 0xE0),
                (REG_CONTROL, 0xE5),
                (REG_CONTROL, 0xE9),
                (REG_RED, 1),
                (REG_GREEN, 2),
                (REG_BLUE, 3),
                (REG_CONTROL, 0xE0),
            ]
        );
        // Each unlock and lock reads the control register back
        assert_eq!(fake.log.iter().filter(|entry| !entry.0).count(), 4);
        assert_eq!(*fake.registers.get(&REG_CONTROL).unwrap(), 0xE0);
    }

    #[test]
    fn names_the_board() {
        assert_eq!(device_name("X299 DARK"), "EVGA X299 DARK");
        assert_eq!(device_name(""), "EVGA");
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "EVGA X299 DARK", "vendor": "EVGA", "description": "EVGA ACX 30 LED Device",
             "location": "I2C: SMBus I801 adapter at f000 (/dev/i2c-0), address 0x28",
             "active_mode": 1, "modes": [{"name": "Off"}, {"name": "Static"}], "colors": [16711680]}
        ]}"#;
        let result = openrgb::import(profile, &drivers()).unwrap();

        assert_eq!(result.config.devices.len(), 1);
        assert_eq!(
            result.config.devices[0].id,
            "smbus:SMBus I801 adapter at f000:0x28"
        );
        assert_eq!(result.config.devices[0].colors, vec![Rgb::new(0, 0, 255)]);
    }
}
