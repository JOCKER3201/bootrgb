//! GALAX and KFA2 GeForce RTX graphics cards, lit through the NVIDIA I2C
//! adapters.
//!
//! Ported from OpenRGB's `GalaxGPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB, release 1.1): the 10
//! registered cards and both protocol versions (V1 for the RTX 20 and 30
//! series, V2 for the RTX 40 and 50 series).
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`; the adapter's PCI
//! vendor, device, subsystem vendor and subsystem device must match a card
//! exactly), read-only. The address of the registration selects the test:
//!
//! | Address | Protocol | Accepted when |
//! |---|---|---|
//! | 0x32 | V1 | register 0x00 is 0x27 or 0x26 and register 0x01 is 0x10 or 0x20 |
//! | 0x23 | V1 (RTX 3080) | register 0x00 is 0x27 or 0x30 |
//! | 0x51 | V2 | register 0x00 is 0x80 |
//! | 0x50 | V2 (RTX 4080 SG) | register 0x00 is 0x01 and register 0x01 is 0x08 |
//!
//! OpenRGB registers no card at 0x32 in release 1.1, but its test exists
//! and is kept.
//!
//! Detection never writes. Writes happen in [`Device::set_colors`] only:
//!
//! - V1: the static mode (register 0x05 = 0x00, register 0x06 = 0x01), then
//!   red, green and blue to registers 0x02-0x04.
//! - V2: external sync off (register 0x27 = 0), static mode (register 0x30
//!   = 1), brightness 3 (register 0x2D, the maximum of OpenRGB's 1-3 range)
//!   and red, green, blue to registers 0x02-0x04. OpenRGB also copies the
//!   current mode's speed to registers 0x21/0x22; the static mode has none,
//!   so the speed registers are left alone.
//!
//! The V2 save register (0x40 = 0x5A, OpenRGB `SaveMode`) is never written.
//! Every card has one zone with one LED.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// Subsystem vendor of every registered card (OpenRGB `NVIDIA_SUB_VEN`).
const SUBSYSTEM_VENDOR: u16 = 0x10DE;

// Registers shared by both versions
const REG_RED: u8 = 0x02;
const REG_GREEN: u8 = 0x03;
const REG_BLUE: u8 = 0x04;

// V1
const V1_REG_MODE_1: u8 = 0x05;
const V1_REG_MODE_2: u8 = 0x06;
const V1_STATIC_1: u8 = 0x00;
const V1_STATIC_2: u8 = 0x01;

// V2
const V2_REG_SYNC: u8 = 0x27;
const V2_REG_BRIGHTNESS: u8 = 0x2D;
const V2_REG_MODE: u8 = 0x30;
const V2_SYNC_OFF: u8 = 0x00;
const V2_MODE_STATIC: u8 = 0x01;
const V2_BRIGHTNESS_MAX: u8 = 0x03;

/// The protocol a controller address belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Version {
    V1,
    V2,
}

impl Version {
    /// OpenRGB's `DetectGalaxGPUControllers`: the address selects the
    /// controller class; other addresses are never accepted.
    fn of_address(address: u8) -> Option<Version> {
        match address {
            0x32 | 0x23 => Some(Version::V1),
            0x50 | 0x51 => Some(Version::V2),
            _ => None,
        }
    }
}

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
    address: u8,
}

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            NVIDIA_VEN,
            self.device,
            SUBSYSTEM_VENDOR,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR, self.subsystem_device
        )
    }
}

/// The cards of OpenRGB's detector, in registration order.
const MODELS: [Model; 10] = [
    Model {
        name: "KFA2 GeForce RTX 2070 EX",
        device: 0x1F02,
        subsystem_device: 0x12FE,
        address: 0x23,
    },
    Model {
        name: "KFA2 GeForce RTX 2070 OC",
        device: 0x1F07,
        subsystem_device: 0x12FF,
        address: 0x23,
    },
    Model {
        name: "GALAX GeForce RTX 2070 SUPER EX Gamer Black",
        device: 0x1E84,
        subsystem_device: 0x139F,
        address: 0x23,
    },
    Model {
        name: "KFA2 GeForce RTX 2080 EX OC",
        device: 0x1E82,
        subsystem_device: 0x12B0,
        address: 0x23,
    },
    Model {
        name: "KFA2 GeForce RTX 2080 SUPER EX OC",
        device: 0x1E81,
        subsystem_device: 0x13A1,
        address: 0x23,
    },
    Model {
        name: "KFA2 GeForce RTX 2080 Ti EX OC",
        device: 0x1E04,
        subsystem_device: 0x1323,
        address: 0x23,
    },
    Model {
        name: "GALAX GeForce RTX 3070 1-Click OC",
        device: 0x2484,
        subsystem_device: 0x146B,
        address: 0x23,
    },
    Model {
        name: "GALAX GeForce RTX 3080 SG",
        device: 0x2206,
        subsystem_device: 0x1455,
        address: 0x23,
    },
    Model {
        name: "KFA2 GeForce RTX 4080 SG 1-Click OC",
        device: 0x2704,
        subsystem_device: 0x1795,
        address: 0x50,
    },
    Model {
        name: "GALAX GeForce RTX 5070 Ti EX Gamer 1-Click OC",
        device: 0x2C05,
        subsystem_device: 0x205C,
        address: 0x51,
    },
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GalaxGpu)]
}

/// The register accesses the driver needs, so the detection and write
/// logic can be tested without hardware.
trait Port {
    fn read(&mut self, register: u8) -> io::Result<u8>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn read(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, register)
    }

    fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(self.address, register, value)
    }
}

/// OpenRGB `TestForGalaxGPUController`. A failed read counts as a mismatch.
fn probe(port: &mut dyn Port, address: u8) -> bool {
    let mut read = |register: u8| port.read(register).ok();

    match address {
        0x32 => matches!(read(0x00), Some(0x27 | 0x26)) && matches!(read(0x01), Some(0x10 | 0x20)),
        0x23 => matches!(read(0x00), Some(0x27 | 0x30)),
        0x51 => read(0x00) == Some(0x80),
        0x50 => read(0x00) == Some(0x01) && read(0x01) == Some(0x08),
        _ => false,
    }
}

fn write_rgb(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write(REG_RED, color.r)?;
    port.write(REG_GREEN, color.g)?;
    port.write(REG_BLUE, color.b)
}

/// OpenRGB `SetMode(1)` and `SetLEDColorsDirect` of the V1 controller.
fn write_v1(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write(V1_REG_MODE_1, V1_STATIC_1)?;
    port.write(V1_REG_MODE_2, V1_STATIC_2)?;
    write_rgb(port, color)
}

/// OpenRGB `DeviceUpdateMode` for the V2 Direct mode and `SetLEDColors`.
fn write_v2(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write(V2_REG_SYNC, V2_SYNC_OFF)?;
    port.write(V2_REG_MODE, V2_MODE_STATIC)?;
    port.write(V2_REG_BRIGHTNESS, V2_BRIGHTNESS_MAX)?;
    write_rgb(port, color)
}

struct GalaxGpu;

impl GalaxGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<GalaxCard> {
        let address = model.address;
        let version = Version::of_address(address)?;

        let present = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address,
            };
            probe(&mut port, address)
        };

        if !present || !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(address),
            name: model.name.to_string(),
            vendor: "GALAX".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{address:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("GPU", 1)],
        };

        Some(GalaxCard {
            info,
            bus: adapter.bus.clone(),
            address,
            version,
        })
    }
}

impl Driver for GalaxGpu {
    fn name(&self) -> &'static str {
        "galax_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<GalaxCard> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut card) = self.detect_on(ctx, adapter, model) {
                    // Identical cards share their PCI ids
                    let same = found
                        .iter()
                        .filter(|other| other.info.name == card.info.name)
                        .count();

                    if same > 0 {
                        card.info.id = format!("{}#{}", card.info.id, same + 1);
                    }

                    found.push(card);
                }
            }
        }

        found
            .into_iter()
            .map(|card| Box::new(card) as Box<dyn Device>)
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

/// A detected card.
struct GalaxCard {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    version: Version,
}

impl Device for GalaxCard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes one colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        let result = match self.version {
            Version::V1 => write_v1(&mut port, *color),
            Version::V2 => write_v2(&mut port, *color),
        };

        result.map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashMap;

    /// A scripted controller with a register file.
    #[derive(Default)]
    struct Fake {
        registers: HashMap<u8, u8>,
        writes: Vec<(u8, u8)>,
        fail_write_at: Option<usize>,
    }

    impl Fake {
        fn with(registers: &[(u8, u8)]) -> Fake {
            Fake {
                registers: registers.iter().copied().collect(),
                ..Fake::default()
            }
        }
    }

    impl Port for Fake {
        fn read(&mut self, register: u8) -> io::Result<u8> {
            self.registers
                .get(&register)
                .copied()
                .ok_or_else(|| io::Error::other("nak"))
        }

        fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, value));
            Ok(())
        }
    }

    fn model(name: &str) -> &'static Model {
        MODELS.iter().find(|model| model.name == name).unwrap()
    }

    #[test]
    fn model_table_is_complete() {
        assert_eq!(MODELS.len(), 10);

        let mut names: Vec<&str> = MODELS.iter().map(|model| model.name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 10);

        let kfa2 = model("KFA2 GeForce RTX 2070 EX");
        assert_eq!(
            (kfa2.device, kfa2.subsystem_device, kfa2.address),
            (0x1F02, 0x12FE, 0x23)
        );
        assert_eq!(kfa2.device_id(0x23), "i2c-pci:10de:1f02:10de:12fe:0x23");

        let sg = model("KFA2 GeForce RTX 4080 SG 1-Click OC");
        assert_eq!(
            (sg.device, sg.subsystem_device, sg.address),
            (0x2704, 0x1795, 0x50)
        );

        let ti = model("GALAX GeForce RTX 5070 Ti EX Gamer 1-Click OC");
        assert_eq!(
            (ti.device, ti.subsystem_device, ti.address),
            (0x2C05, 0x205C, 0x51)
        );

        let counts = |address: u8| {
            MODELS
                .iter()
                .filter(|model| model.address == address)
                .count()
        };
        assert_eq!(
            (counts(0x23), counts(0x32), counts(0x50), counts(0x51)),
            (8, 0, 1, 1)
        );

        for model in &MODELS {
            assert!(
                Version::of_address(model.address).is_some(),
                "{}",
                model.name
            );
        }
    }

    #[test]
    fn address_selects_the_protocol() {
        assert_eq!(Version::of_address(0x32), Some(Version::V1));
        assert_eq!(Version::of_address(0x23), Some(Version::V1));
        assert_eq!(Version::of_address(0x50), Some(Version::V2));
        assert_eq!(Version::of_address(0x51), Some(Version::V2));
        assert_eq!(Version::of_address(0x33), None);
    }

    #[test]
    fn probe_0x32() {
        assert!(probe(&mut Fake::with(&[(0, 0x27), (1, 0x10)]), 0x32));
        assert!(probe(&mut Fake::with(&[(0, 0x26), (1, 0x20)]), 0x32));
        assert!(!probe(&mut Fake::with(&[(0, 0x27), (1, 0x11)]), 0x32));
        assert!(!probe(&mut Fake::with(&[(0, 0x30), (1, 0x10)]), 0x32));
        assert!(!probe(&mut Fake::with(&[(0, 0x27)]), 0x32));
    }

    #[test]
    fn probe_0x23() {
        assert!(probe(&mut Fake::with(&[(0, 0x27)]), 0x23));
        assert!(probe(&mut Fake::with(&[(0, 0x30)]), 0x23));
        assert!(!probe(&mut Fake::with(&[(0, 0x26)]), 0x23));
        assert!(!probe(&mut Fake::default(), 0x23));
    }

    #[test]
    fn probe_v2_addresses() {
        assert!(probe(&mut Fake::with(&[(0, 0x80)]), 0x51));
        assert!(!probe(&mut Fake::with(&[(0, 0x01)]), 0x51));

        assert!(probe(&mut Fake::with(&[(0, 0x01), (1, 0x08)]), 0x50));
        assert!(!probe(&mut Fake::with(&[(0, 0x01), (1, 0x09)]), 0x50));
        assert!(!probe(&mut Fake::with(&[(0, 0x80), (1, 0x08)]), 0x50));
        assert!(!probe(&mut Fake::with(&[(0, 0x01)]), 0x50));

        assert!(!probe(&mut Fake::with(&[(0, 0x80)]), 0x52));
    }

    #[test]
    fn probing_never_writes() {
        let mut fake = Fake::with(&[(0, 0x27), (1, 0x10)]);
        probe(&mut fake, 0x32);
        probe(&mut fake, 0x23);
        probe(&mut fake, 0x50);
        probe(&mut fake, 0x51);

        assert!(fake.writes.is_empty());
    }

    #[test]
    fn v1_write_sequence() {
        let mut fake = Fake::default();
        write_v1(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            [
                (0x05, 0x00),
                (0x06, 0x01),
                (0x02, 0x11),
                (0x03, 0x22),
                (0x04, 0x33)
            ]
        );
    }

    #[test]
    fn v2_write_sequence_never_saves() {
        let mut fake = Fake::default();
        write_v2(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            [
                (0x27, 0x00),
                (0x30, 0x01),
                (0x2D, 0x03),
                (0x02, 0x11),
                (0x03, 0x22),
                (0x04, 0x33),
            ]
        );
        assert!(fake.writes.iter().all(|&(register, _)| register != 0x40));
    }

    #[test]
    fn a_failed_write_stops_the_sequence() {
        let mut fake = Fake {
            fail_write_at: Some(3),
            ..Fake::default()
        };

        assert!(write_v2(&mut fake, Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 3);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "GALAX GeForce RTX 5070 Ti EX Gamer 1-Click OC", "active_mode": 4,
             "modes": [{"name": "Direct"}, {"name": "Breathing"}, {"name": "Rainbow"},
                       {"name": "External Sync"}, {"name": "Off"}],
             "location": "I2C: NVIDIA i2c adapter 3 at 1:00.0\n (/dev/i2c-7), address 0x51",
             "colors": [65280]},
            {"name": "GALAX GeForce RTX 4090", "location": "I2C: x (/dev/i2c-1), address 0x51",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:2c05:10de:205c:0x51");
        // The Off mode imports as black
        assert_eq!(devices[0].colors, vec![Rgb::BLACK]);
        assert_eq!(result.skipped.len(), 1);
    }

    #[test]
    fn driver_name_is_stable() {
        let drivers = drivers();
        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "galax_gpu");
    }
}
