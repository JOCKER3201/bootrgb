// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA GeForce GTX 10 series (Pascal) cards with the "RGB v1" controller,
//! lit through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB 1.1 `Controllers/EVGAPascalGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `EVGAPascalGPUControllerDetect.cpp`, `EVGAGPUv1Controller` and
//! `RGBController_EVGAGPUv1`.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x49): an
//! adapter whose PCI ids match one of the five cards below exactly
//! (vendor 0x10DE, the device id, subsystem vendor 0x3842 EVGA, the
//! subsystem device id) and whose `port_id` is 1.
//!
//! | Card | Device | Subsystem |
//! |---|---|---|
//! | GTX 1070 FTW DT Gaming | 0x1B81 | 0x6274 |
//! | GTX 1070 FTW | 0x1B81 | 0x6276 |
//! | GTX 1070 FTW HYBRID | 0x1B81 | 0x6278 |
//! | GTX 1070 Ti FTW2 | 0x1B82 | 0x6775 |
//! | GTX 1080 FTW | 0x1B80 | 0x6286 |
//!
//! OpenRGB creates the controller without probing; it only reads the mode
//! and colour registers afterwards. bootrgb reads the mode register
//! (0x0C) first and skips the adapter when the read fails, which is
//! stricter.
//!
//! Registers: 0x0C mode (0 = off, 1 = custom colour, 2 = rainbow, 5 =
//! breathing), 0x09/0x0A/0x0B red/green/blue. The card has one LED zone
//! ("GPU Zone"). Writing colours selects the custom mode (1) and writes
//! the three colour registers; the save command of OpenRGB (register 0x23 =
//! 0xE5) is never sent, so the card forgets the colour at power-off.
//!
//! Modes (OpenRGB `RGBController_EVGAGPUv1`, in its order): "Off" (0),
//! "Direct" (1, custom colour), "Rainbow" (2) and "Breathing" (5, with the
//! colour registers). `set_mode` writes the mode register
//! (`DeviceUpdateMode`) and, for the per-LED colour modes, the colour
//! registers (`DeviceUpdateLEDs`). OpenRGB marks all four modes
//! `MODE_FLAG_MANUAL_SAVE` and saves with `DeviceSaveMode`; neither the flag
//! nor the save command is ported.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

const DRIVER_NAME: &str = "evga_pascal";
const ADDRESS: u8 = 0x49;
/// The NVIDIA adapter (OpenRGB `bus->info.port_id == 1`).
const PORT_ID: u16 = 1;

const SUBSYSTEM_VENDOR_EVGA: u16 = 0x3842;
const DEVICE_GTX1070: u16 = 0x1B81;
const DEVICE_GTX1070TI: u16 = 0x1B82;
const DEVICE_GTX1080: u16 = 0x1B80;

const REG_MODE: u8 = 0x0C;
const REG_RED: u8 = 0x09;
const REG_GREEN: u8 = 0x0A;
const REG_BLUE: u8 = 0x0B;
const MODE_OFF: u8 = 0x00;
const MODE_CUSTOM: u8 = 0x01;
const MODE_RAINBOW: u8 = 0x02;
const MODE_BREATHING: u8 = 0x05;

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

const MODELS: [Model; 5] = [
    Model {
        name: "EVGA GeForce GTX 1070 FTW DT Gaming",
        device: DEVICE_GTX1070,
        subsystem_device: 0x6274,
    },
    Model {
        name: "EVGA GeForce GTX 1070 FTW",
        device: DEVICE_GTX1070,
        subsystem_device: 0x6276,
    },
    Model {
        name: "EVGA GeForce GTX 1070 FTW HYBRID",
        device: DEVICE_GTX1070,
        subsystem_device: 0x6278,
    },
    Model {
        name: "EVGA GeForce GTX 1070 Ti FTW2",
        device: DEVICE_GTX1070TI,
        subsystem_device: 0x6775,
    },
    Model {
        name: "EVGA GeForce GTX 1080 FTW",
        device: DEVICE_GTX1080,
        subsystem_device: 0x6286,
    },
];

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.port_id == PORT_ID
            && adapter.matches_pci(
                NVIDIA_VEN,
                self.device,
                SUBSYSTEM_VENDOR_EVGA,
                self.subsystem_device,
            )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR_EVGA, self.subsystem_device
        )
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvgaPascal)]
}

/// The register accesses the driver needs.
trait Registers {
    fn read(&mut self, register: u8) -> io::Result<u8>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusRegisters<'a> {
    bus: &'a mut Bus,
}

impl Registers for BusRegisters<'_> {
    fn read(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(ADDRESS, register)
    }

    fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(ADDRESS, register, value)
    }
}

/// OpenRGB `SetMode(custom)` followed by `SetColor`.
fn write_color(registers: &mut dyn Registers, color: Rgb) -> io::Result<()> {
    registers.write(REG_MODE, MODE_CUSTOM)?;
    write_rgb(registers, color)
}

/// OpenRGB `SetColor`: the three colour registers.
fn write_rgb(registers: &mut dyn Registers, color: Rgb) -> io::Result<()> {
    registers.write(REG_RED, color.r)?;
    registers.write(REG_GREEN, color.g)?;
    registers.write(REG_BLUE, color.b)
}

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", u32::from(MODE_OFF)),
        ModeInfo::new("Direct", u32::from(MODE_CUSTOM)).with_per_led_colors(),
        ModeInfo::new("Rainbow", u32::from(MODE_RAINBOW)),
        ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors(),
    ]
}

/// What `set_mode` does for mode `index`: OpenRGB's `SetMode`, then
/// `SetColor` for the modes with per-LED colours.
fn write_mode(registers: &mut dyn Registers, index: usize, colors: &[Rgb]) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode {index}")))?;
    let io_error = |err| Error::io("writing the mode to the EVGA card", err);

    if mode.value == u32::from(MODE_CUSTOM) {
        let color = colors
            .first()
            .ok_or_else(|| Error::protocol("the EVGA card takes one colour"))?;

        return write_color(registers, *color).map_err(io_error);
    }

    registers
        .write(REG_MODE, mode.value as u8)
        .map_err(io_error)?;

    if mode.has(crate::mode::ModeFlags::PER_LED_COLOR) {
        let color = colors
            .first()
            .ok_or_else(|| Error::protocol("the EVGA card takes one colour"))?;

        write_rgb(registers, *color).map_err(io_error)?;
    }

    Ok(())
}

struct EvgaPascal;

impl Driver for EvgaPascal {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<EvgaGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                let probe = {
                    let mut bus = smbus::lock(&adapter.bus);
                    BusRegisters { bus: &mut bus }.read(REG_MODE)
                };

                if let Err(err) = probe {
                    ctx.log(format!(
                        "{}: no answer from {} address 0x{ADDRESS:02x}: {err}",
                        model.name, adapter.info.name
                    ));
                    continue;
                }

                if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                    continue;
                }

                let mut gpu = EvgaGpu {
                    info: DeviceInfo {
                        id: model.device_id(ADDRESS),
                        name: model.name.to_string(),
                        vendor: "EVGA".to_string(),
                        kind: DeviceKind::Gpu,
                        location: format!(
                            "{} ({}), address 0x{ADDRESS:02x}",
                            adapter.info.dev_path.display(),
                            adapter.info.name
                        ),
                        driver: DRIVER_NAME.to_string(),
                        zones: vec![ZoneInfo::fixed("GPU Zone", 1)],
                    },
                    bus: adapter.bus.clone(),
                };

                // Two identical cards share their PCI ids
                let same = found
                    .iter()
                    .filter(|other| other.info.name == gpu.info.name)
                    .count();

                if same > 0 {
                    gpu.info.id = format!("{}#{}", gpu.info.id, same + 1);
                }

                found.push(gpu);
            }
        }

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let model = MODELS.iter().find(|model| model.name == controller.name)?;
        let (_, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            model.device_id(address),
            model.name,
            colors,
        ))
    }
}

struct EvgaGpu {
    info: DeviceInfo,
    bus: SharedBus,
}

impl Device for EvgaGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol(format!("{} takes one colour", self.info.name)))?;
        let mut bus = smbus::lock(&self.bus);

        write_color(&mut BusRegisters { bus: &mut bus }, color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);

        write_mode(&mut BusRegisters { bus: &mut bus }, index, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn adapter(device: u16, subsystem: u16, port_id: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: "NVIDIA i2c adapter 1 at 1:00.0".into(),
            dev_path: PathBuf::from("/dev/i2c-3"),
            pci_vendor: 0x10DE,
            pci_device: device,
            pci_subsystem_vendor: 0x3842,
            pci_subsystem_device: subsystem,
            port_id,
        }
    }

    #[derive(Default)]
    struct Fake {
        writes: Vec<(u8, u8)>,
        fail_at: Option<usize>,
    }

    impl Registers for Fake {
        fn read(&mut self, _register: u8) -> io::Result<u8> {
            Ok(0)
        }

        fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_at == Some(self.writes.len()) {
                return Err(io::Error::other("nak"));
            }

            self.writes.push((register, value));
            Ok(())
        }
    }

    #[test]
    fn five_cards_on_port_one() {
        let matching: Vec<&str> = [
            (0x1B81, 0x6274),
            (0x1B81, 0x6276),
            (0x1B81, 0x6278),
            (0x1B82, 0x6775),
            (0x1B80, 0x6286),
        ]
        .iter()
        .map(|&(device, subsystem)| {
            MODELS
                .iter()
                .find(|model| model.matches(&adapter(device, subsystem, 1)))
                .map(|model| model.name)
                .unwrap()
        })
        .collect();

        assert_eq!(matching.len(), 5);
        assert!(matching[4].ends_with("GTX 1080 FTW"));
    }

    #[test]
    fn other_cards_and_ports_do_not_match() {
        // GTX 1070 FTW2 (not registered), GTX 1080 FTW with the wrong port
        assert!(!MODELS
            .iter()
            .any(|model| model.matches(&adapter(0x1B81, 0x6676, 1))));
        assert!(!MODELS
            .iter()
            .any(|model| model.matches(&adapter(0x1B80, 0x6286, 0))));

        let mut other_vendor = adapter(0x1B80, 0x6286, 1);
        other_vendor.pci_subsystem_vendor = 0x19DA;
        assert!(!MODELS.iter().any(|model| model.matches(&other_vendor)));
    }

    #[test]
    fn colour_write_selects_custom_mode_and_never_saves() {
        let mut fake = Fake::default();
        write_color(&mut fake, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(fake.writes, [(0x0C, 1), (0x09, 1), (0x0A, 2), (0x0B, 3)]);
        assert!(fake.writes.iter().all(|&(register, _)| register != 0x23));
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = mode_list();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(names, ["Off", "Direct", "Rainbow", "Breathing"]);
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 1, 2, 5]
        );
    }

    #[test]
    fn modes_write_the_mode_register_and_the_colour_where_openrgb_does() {
        let colors = [Rgb::new(1, 2, 3)];
        let mut off = Fake::default();
        let mut direct = Fake::default();
        let mut rainbow = Fake::default();
        let mut breathing = Fake::default();

        write_mode(&mut off, 0, &colors).unwrap();
        write_mode(&mut direct, 1, &colors).unwrap();
        write_mode(&mut rainbow, 2, &colors).unwrap();
        write_mode(&mut breathing, 3, &colors).unwrap();

        assert_eq!(off.writes, [(0x0C, 0)]);
        assert_eq!(direct.writes, [(0x0C, 1), (0x09, 1), (0x0A, 2), (0x0B, 3)]);
        assert_eq!(rainbow.writes, [(0x0C, 2)]);
        assert_eq!(
            breathing.writes,
            [(0x0C, 5), (0x09, 1), (0x0A, 2), (0x0B, 3)]
        );
        assert!(write_mode(&mut Fake::default(), 4, &colors).is_err());
        assert!(write_mode(&mut Fake::default(), 3, &[]).is_err());
    }

    /// `EvgaGpu` keeps no state and has no bus seam, so this drives the two
    /// functions its `set_mode` and `set_colors` call.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);
        let mut fresh = Fake::default();

        write_color(&mut fresh, color).unwrap();
        // Every colour write selects the custom mode first
        assert_eq!(fresh.writes[0], (REG_MODE, MODE_CUSTOM));

        for (index, mode) in mode_list().iter().enumerate() {
            let mut fake = Fake::default();

            write_mode(&mut fake, index, &[color]).unwrap();
            fake.writes.clear();
            write_color(&mut fake, color).unwrap();

            assert_eq!(fake.writes, fresh.writes, "after {}", mode.name);
        }
    }

    #[test]
    fn write_error_stops_the_sequence() {
        let mut fake = Fake {
            fail_at: Some(2),
            ..Fake::default()
        };

        assert!(write_color(&mut fake, Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 2);
    }

    #[test]
    fn id_and_import() {
        let model = &MODELS[1];
        assert_eq!(model.device_id(0x49), "i2c-pci:10de:1b81:3842:6276:0x49");

        let controller = OpenRgbController {
            name: model.name.into(),
            location: "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-3), address 0x49".into(),
            colors: vec![Rgb::new(9, 9, 9)],
            ..OpenRgbController::default()
        };
        let config = EvgaPascal.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "i2c-pci:10de:1b81:3842:6276:0x49");
        assert_eq!(config.colors, vec![Rgb::new(9, 9, 9)]);
    }
}
