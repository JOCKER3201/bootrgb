// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//!
//! Lighting modes (OpenRGB order): Off, Static, Spectrum Cycle (speed) and
//! Breathing (speed, per-LED colour), all flagged `AUTOMATIC_SAVE` as in
//! OpenRGB. A mode is written like the Static mode above: unlock, registers
//! 0x21/0x22 (0xE7/0xCE for Off, 0xE5/0xE7 otherwise), mode register 0x0C,
//! speed register 0x19, lock; then the colour in its own unlock/lock pair
//! (OpenRGB writes the colour in every mode).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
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

/// OpenRGB `ACX30_MODE_*`.
const MODE_OFF: u8 = 0x00;
const MODE_STATIC: u8 = 0x01;
const MODE_SPECTRUM_CYCLE: u8 = 0x02;
const MODE_BREATHING: u8 = 0x05;

/// OpenRGB `ACX30_SPEED_*`: the slowest, the default and the fastest.
const SPEED_MIN: u32 = 0x00;
const SPEED_DEFAULT: u32 = 0x04;
const SPEED_MAX: u32 = 0xFF;
/// The speed of the modes without one (their initial `speed` is 0).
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

/// OpenRGB `DeviceUpdateMode` followed by `DeviceUpdateLEDs`: the mode and
/// its speed, then the colour.
fn show_mode(port: &mut dyn Port, mode: u8, speed: u8, color: Rgb) -> io::Result<()> {
    unlock(port)?;

    // OpenRGB `SetMode`
    if mode == MODE_OFF {
        port.write(REG_21, 0xE7)?;
        port.write(REG_22, 0xCE)?;
    } else {
        port.write(REG_21, 0xE5)?;
        port.write(REG_22, 0xE7)?;
    }

    port.write(REG_MODE, mode)?;
    port.write(REG_SPEED, speed)?;
    lock(port)?;

    unlock(port)?;
    port.write(REG_RED, color.r)?;
    port.write(REG_GREEN, color.g)?;
    port.write(REG_BLUE, color.b)?;
    lock(port)
}

/// The Static mode.
fn show(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    show_mode(port, MODE_STATIC, SPEED_STATIC, color)
}

/// OpenRGB's mode list, in its order. All modes save automatically.
fn mode_list() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;

    vec![
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(save),
        ModeInfo::new("Static", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_flags(save),
        ModeInfo::new("Spectrum Cycle", u32::from(MODE_SPECTRUM_CYCLE))
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_flags(save),
        ModeInfo::new("Breathing", u32::from(MODE_BREATHING))
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_per_led_colors()
            .with_flags(save),
    ]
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
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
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

        show_mode(&mut port, mode.value as u8, settings.speed as u8, *color).map_err(|err| {
            Error::io(
                format!("setting mode {} on {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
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

    /// The register writes of `show_mode`, in order.
    fn mode_writes(index: usize, speed: Option<u32>, color: Rgb) -> Vec<(u8, u8)> {
        let mode = &mode_list()[index];
        let settings = mode.settings(&ModeChoice {
            speed,
            ..ModeChoice::new(mode.name.as_str())
        });
        let mut fake = Fake::default();

        show_mode(&mut fake, mode.value as u8, settings.speed as u8, color).unwrap();

        fake.log
            .iter()
            .filter(|entry| entry.0)
            .map(|&(_, register, value)| (register, value))
            .collect()
    }

    #[test]
    fn the_mode_list_is_consistent_and_in_openrgb_order() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Off", "Static", "Spectrum Cycle", "Breathing"]);

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 5]);

        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert!(!modes[0].has_speed() && !modes[1].has_speed());
        assert_eq!(modes[1].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[3].defaults.color_mode, ColorMode::PerLed);

        for mode in &modes[2..] {
            assert_eq!(
                (mode.speed_min, mode.speed_max, mode.defaults.speed),
                (0, 0xFF, 4)
            );
        }
    }

    #[test]
    fn static_through_the_mode_path_matches_set_colors() {
        let through_mode = mode_writes(1, None, Rgb::new(1, 2, 3));
        let mut fake = Fake::default();

        show(&mut fake, Rgb::new(1, 2, 3)).unwrap();

        let direct: Vec<(u8, u8)> = fake
            .log
            .iter()
            .filter(|entry| entry.0)
            .map(|&(_, register, value)| (register, value))
            .collect();

        assert_eq!(through_mode, direct);
    }

    #[test]
    fn off_writes_the_off_registers_and_the_colour() {
        assert_eq!(
            mode_writes(0, None, Rgb::new(9, 8, 7)),
            [
                (REG_CONTROL, 0xE5),
                (REG_CONTROL, 0xE9),
                (REG_21, 0xE7),
                (REG_22, 0xCE),
                (REG_MODE, 0),
                (REG_SPEED, 0),
                (REG_CONTROL, 0xE0),
                (REG_CONTROL, 0xE5),
                (REG_CONTROL, 0xE9),
                (REG_RED, 9),
                (REG_GREEN, 8),
                (REG_BLUE, 7),
                (REG_CONTROL, 0xE0),
            ]
        );
    }

    #[test]
    fn effects_write_mode_and_speed() {
        let writes = mode_writes(2, Some(0x80), Rgb::new(1, 2, 3));

        assert_eq!(
            writes[2..6],
            [
                (REG_21, 0xE5),
                (REG_22, 0xE7),
                (REG_MODE, 2),
                (REG_SPEED, 0x80)
            ]
        );

        // The default speed is 4 when none is chosen
        let writes = mode_writes(3, None, Rgb::new(1, 2, 3));

        assert_eq!(writes[4..6], [(REG_MODE, 5), (REG_SPEED, 4)]);
        assert_eq!(writes[9..12], [(REG_RED, 1), (REG_GREEN, 2), (REG_BLUE, 3)]);
    }

    #[test]
    fn modes_never_write_outside_the_known_registers() {
        for index in 0..mode_list().len() {
            for (register, _) in mode_writes(index, Some(0xFF), Rgb::WHITE) {
                assert!([
                    REG_CONTROL,
                    REG_21,
                    REG_22,
                    REG_MODE,
                    REG_SPEED,
                    REG_RED,
                    REG_GREEN,
                    REG_BLUE
                ]
                .contains(&register));
            }
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // `EvgaDevice` holds a real SMBus handle; set_mode runs `show_mode`
        // and set_colors runs `show`, which is stateless and re-selects the
        // Static mode, so the effect ends exactly as on a fresh instance.
        let color = Rgb::new(3, 2, 1);
        for index in [0, 2, 3] {
            let mut port = Fake::default();
            show_mode(&mut port, mode_list()[index].value as u8, 0x80, color).unwrap();
            port.log.clear();
            show(&mut port, color).unwrap();

            let mut fresh = Fake::default();
            show(&mut fresh, color).unwrap();
            assert_eq!(port.log, fresh.log, "mode index {index}");
            assert!(port.log.contains(&(true, REG_MODE, MODE_STATIC)));
        }
    }
}
