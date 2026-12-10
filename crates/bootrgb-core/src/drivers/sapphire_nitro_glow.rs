//! Sapphire Radeon Nitro+, Pure and Toxic graphics cards with the "Nitro
//! Glow" lighting controller (versions 1 and 3), lit through the AMD GPU I2C
//! buses.
//!
//! Ported from OpenRGB's `SapphireGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the 33
//! cards it registers (5 with the V1 controller at address 0x55, 28 with the
//! V3 controller at address 0x28), both register maps and the write
//! sequences. Two drivers share this module: `sapphire_nitro_glow_v1` and
//! `sapphire_nitro_glow_v3`.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR` plus
//! `TestForSapphireGPUController`): an adapter whose PCI vendor, device,
//! subsystem vendor and subsystem device match a card exactly, and whose
//! name starts with one of the AMD GPU lighting buses (`AMD ADL`,
//! `AMDGPU DM i2c OEM bus`, `AMDGPU i2c bit bus OEM 0x97`; the latter two
//! exist since Linux 6.15), and on which a plain SMBus "read byte" at the
//! controller address succeeds. Detection only reads.
//!
//! Writing colours (`set_colors`) shows the card in its static ("custom")
//! mode, as OpenRGB's Static mode does:
//! - V1: register 0x00 = 0x04 (custom), register 0x01 = 0 (brightest; the
//!   controller counts brightness down, OpenRGB's maximum is 0), then the
//!   colour in registers 0x03-0x05 (red, green, blue);
//! - V3: register 0x0F = 0 (external control off), register 0x10 = 0x06
//!   (custom), then the colour in registers 0x1A-0x1C (red, green, blue).
//!
//! The cards have a single LED each, so every card is one zone with one
//! LED. No save or flash command exists in either protocol and none is sent.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::pci::ATI_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

const VENDOR: &str = "Sapphire";

const V1_ADDRESS: u8 = 0x55;
const V3_ADDRESS: u8 = 0x28;

/// OpenRGB `RECOGNIZED_I2C_BUS_NAMES`: adapter names (prefixes) of the AMD
/// GPU buses that carry the lighting controller.
const AMD_I2C_BUS_NAMES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
];

const V1_REG_MODE: u8 = 0x00;
const V1_REG_BRIGHTNESS: u8 = 0x01;
const V1_REG_RED: u8 = 0x03;
const V1_REG_GREEN: u8 = 0x04;
const V1_REG_BLUE: u8 = 0x05;
const V1_MODE_CUSTOM: u8 = 0x04;
/// `SAPPHITE_NITRO_GLOW_V1_BRIGHTNESS_MAX`: 0 is the brightest setting.
const V1_BRIGHTNESS_FULL: u8 = 0x00;

const V3_REG_EXTERNAL_CONTROL: u8 = 0x0F;
const V3_REG_MODE: u8 = 0x10;
const V3_REG_RED: u8 = 0x1A;
const V3_REG_GREEN: u8 = 0x1B;
const V3_REG_BLUE: u8 = 0x1C;
const V3_MODE_CUSTOM: u8 = 0x06;

const SUBSYSTEM_VENDOR_SAPPHIRE: u16 = 0x1DA2;
/// Subsystem vendor of the oldest card (RX 470/480 Nitro+).
const SUBSYSTEM_VENDOR_SAPPHIRE_LEGACY: u16 = 0x174B;

/// The two controller generations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Version {
    V1,
    V3,
}

impl Version {
    const fn address(self) -> u8 {
        match self {
            Version::V1 => V1_ADDRESS,
            Version::V3 => V3_ADDRESS,
        }
    }

    const fn driver_name(self) -> &'static str {
        match self {
            Version::V1 => "sapphire_nitro_glow_v1",
            Version::V3 => "sapphire_nitro_glow_v3",
        }
    }
}

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    version: Version,
    device: u16,
    subsystem_vendor: u16,
    subsystem_device: u16,
}

const fn model(
    name: &'static str,
    version: Version,
    device: u16,
    subsystem_vendor: u16,
    subsystem_device: u16,
) -> Model {
    Model {
        name,
        version,
        device,
        subsystem_vendor,
        subsystem_device,
    }
}

const MODELS: [Model; 33] = [
    model(
        "Sapphire Radeon RX 470/480 Nitro+",
        Version::V1,
        0x67DF,
        SUBSYSTEM_VENDOR_SAPPHIRE_LEGACY,
        0xE347,
    ),
    model(
        "Sapphire Radeon RX 570/580/590 Nitro+",
        Version::V1,
        0x67DF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE366,
    ),
    model(
        "Sapphire Radeon RX 570/580/590 Nitro+",
        Version::V1,
        0x67DF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE399,
    ),
    model(
        "Sapphire Radeon RX 580 Nitro+ (2048SP)",
        Version::V1,
        0x6FDF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE366,
    ),
    model(
        "Sapphire Radeon RX Vega 56/64 Nitro+",
        Version::V1,
        0x687F,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE37F,
    ),
    model(
        "Sapphire Radeon RX 5500 XT Nitro+",
        Version::V3,
        0x7340,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE423,
    ),
    model(
        "Sapphire Radeon RX 5700 XT Nitro+",
        Version::V3,
        0x731F,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE409,
    ),
    model(
        "Sapphire Radeon RX 5700 XT Nitro+",
        Version::V3,
        0x731F,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE410,
    ),
    model(
        "Sapphire Radeon RX 5700 XT Nitro+",
        Version::V3,
        0x731F,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x426E,
    ),
    model(
        "Sapphire Radeon RX 6600 XT Nitro+",
        Version::V3,
        0x73FF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE448,
    ),
    model(
        "Sapphire Radeon RX 6650 XT Nitro+",
        Version::V3,
        0x73EF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE448,
    ),
    model(
        "Sapphire Radeon RX 6700 XT Nitro+",
        Version::V3,
        0x73DF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE445,
    ),
    model(
        "Sapphire Radeon RX 6750 XT Nitro+",
        Version::V3,
        0x73DF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE465,
    ),
    model(
        "Sapphire Radeon RX 6800 Nitro+",
        Version::V3,
        0x73BF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE439,
    ),
    model(
        "Sapphire Radeon RX 6800 XT Nitro+ SE",
        Version::V3,
        0x73BF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x438E,
    ),
    model(
        "Sapphire Radeon RX 6800 XT/6900 XT Nitro+",
        Version::V3,
        0x73BF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE438,
    ),
    model(
        "Sapphire Radeon RX 6900 XT Nitro+ SE",
        Version::V3,
        0x73BF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x440E,
    ),
    model(
        "Sapphire Radeon RX 6900 XT Toxic",
        Version::V3,
        0x73AF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xF440,
    ),
    model(
        "Sapphire Radeon RX 6900 XT Toxic",
        Version::V3,
        0x73BF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x440F,
    ),
    model(
        "Sapphire Radeon RX 6900 XT Toxic Limited Edition",
        Version::V3,
        0x73BF,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xF441,
    ),
    model(
        "Sapphire Radeon RX 6950 XT Toxic",
        Version::V3,
        0x73A5,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xD440,
    ),
    model(
        "Sapphire Radeon RX 6950 XT Nitro+",
        Version::V3,
        0x73A5,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x441D,
    ),
    model(
        "Sapphire Radeon RX 6950 XT Nitro+ Pure",
        Version::V3,
        0x73A5,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x440D,
    ),
    model(
        "Sapphire Radeon RX 7700 XT Nitro+",
        Version::V3,
        0x747E,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xF475,
    ),
    model(
        "Sapphire Radeon RX 7800 XT Nitro+",
        Version::V3,
        0x747E,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xD475,
    ),
    model(
        "Sapphire Radeon RX 7900 GRE Nitro+",
        Version::V3,
        0x744C,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE475,
    ),
    model(
        "Sapphire Radeon RX 7900 XTX Nitro+",
        Version::V3,
        0x744C,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE471,
    ),
    model(
        "Sapphire Radeon RX 9060 XT Pure",
        Version::V3,
        0x7590,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x493E,
    ),
    model(
        "Sapphire Radeon RX 9060 XT Nitro+",
        Version::V3,
        0x7590,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE493,
    ),
    model(
        "Sapphire Radeon RX 9070 Pure",
        Version::V3,
        0x7550,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x4499,
    ),
    model(
        "Sapphire Radeon RX 9070 XT Nitro+",
        Version::V3,
        0x7550,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0xE489,
    ),
    model(
        "Sapphire Radeon RX 9070 XT Nitro+",
        Version::V3,
        0x7550,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x4892,
    ),
    model(
        "Sapphire Radeon RX 9070 XT Pure",
        Version::V3,
        0x7550,
        SUBSYSTEM_VENDOR_SAPPHIRE,
        0x3490,
    ),
];

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            ATI_VEN,
            self.device,
            self.subsystem_vendor,
            self.subsystem_device,
        ) && is_amd_gpu_i2c_bus(&adapter.name)
    }

    fn device_id(&self, adapter: &AdapterInfo) -> String {
        id::i2c_pci(adapter, self.version.address())
    }
}

/// OpenRGB `is_amd_gpu_i2c_bus`: the adapter name starts with one of the
/// recognised names.
fn is_amd_gpu_i2c_bus(name: &str) -> bool {
    AMD_I2C_BUS_NAMES
        .iter()
        .any(|prefix| name.starts_with(prefix))
}

/// The register accesses the driver needs, so detection and writes can be
/// tested without hardware.
trait Port {
    /// SMBus "read byte" (no command), the presence test.
    fn read_probe(&mut self) -> io::Result<u8>;
    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn read_probe(&mut self) -> io::Result<u8> {
        self.bus.read_byte(self.address)
    }

    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(self.address, register, value)
    }
}

/// The register writes that show `color` in the static mode, in order.
fn static_writes(version: Version, color: Rgb) -> [(u8, u8); 5] {
    match version {
        Version::V1 => [
            (V1_REG_MODE, V1_MODE_CUSTOM),
            (V1_REG_BRIGHTNESS, V1_BRIGHTNESS_FULL),
            (V1_REG_RED, color.r),
            (V1_REG_GREEN, color.g),
            (V1_REG_BLUE, color.b),
        ],
        Version::V3 => [
            (V3_REG_EXTERNAL_CONTROL, 0),
            (V3_REG_MODE, V3_MODE_CUSTOM),
            (V3_REG_RED, color.r),
            (V3_REG_GREEN, color.g),
            (V3_REG_BLUE, color.b),
        ],
    }
}

fn write_static(port: &mut dyn Port, version: Version, color: Rgb) -> io::Result<()> {
    for (register, value) in static_writes(version, color) {
        port.write_register(register, value)?;
    }

    Ok(())
}

struct SapphireDriver {
    version: Version,
}

impl SapphireDriver {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<SapphireGpu> {
        let address = self.version.address();

        let present = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address,
            };
            port.read_probe().is_ok()
        };

        if !present || !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
            return None;
        }

        Some(SapphireGpu {
            info: DeviceInfo {
                id: model.device_id(&adapter.info),
                name: model.name.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Gpu,
                location: format!(
                    "{} ({}), address 0x{address:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("GPU Zone", 1)],
            },
            version: self.version,
            bus: adapter.bus.clone(),
        })
    }
}

impl Driver for SapphireDriver {
    fn name(&self) -> &'static str {
        self.version.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<SapphireGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in MODELS.iter().filter(|model| model.version == self.version) {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, model) {
                    // Identical cards (or several buses of one card) share
                    // their PCI ids
                    let base = gpu.info.id.clone();
                    let same = found
                        .iter()
                        .filter(|other| {
                            other.info.id == base || other.info.id.starts_with(&format!("{base}#"))
                        })
                        .count();

                    if same > 0 {
                        gpu.info.id = format!("{base}#{}", same + 1);
                    }

                    found.push(gpu);
                }
            }
        }

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let (adapter_name, address) = controller.i2c_location()?;

        if address != self.version.address() {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        let adapters = smbus::enumerate_adapters();
        let (model, adapter) =
            resolve_import(self.version, &controller.name, &adapter_name, &adapters)?;

        Some(DeviceConfig::new(
            model.device_id(adapter),
            model.name,
            colors,
        ))
    }
}

/// Finds the card an OpenRGB controller refers to: the adapter of that name
/// whose PCI ids belong to a model of that name. (A few names are shared by
/// several PCI id sets, so the name alone does not give the id.)
fn resolve_import<'a>(
    version: Version,
    model_name: &str,
    adapter_name: &str,
    adapters: &'a [AdapterInfo],
) -> Option<(&'static Model, &'a AdapterInfo)> {
    adapters
        .iter()
        .filter(|adapter| {
            adapter
                .name
                .split_whitespace()
                .eq(adapter_name.split_whitespace())
        })
        .find_map(|adapter| {
            MODELS
                .iter()
                .find(|model| {
                    model.version == version && model.name == model_name && model.matches(adapter)
                })
                .map(|model| (model, adapter))
        })
}

/// A detected card.
struct SapphireGpu {
    info: DeviceInfo,
    version: Version,
    bus: SharedBus,
}

impl Device for SapphireGpu {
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

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.version.address(),
        };

        write_static(&mut port, self.version, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(SapphireDriver {
            version: Version::V1,
        }),
        Box::new(SapphireDriver {
            version: Version::V3,
        }),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        probe_ok: bool,
        writes: Vec<(u8, u8)>,
        fail_at: Option<usize>,
    }

    impl Port for Fake {
        fn read_probe(&mut self) -> io::Result<u8> {
            if self.probe_ok {
                Ok(0)
            } else {
                Err(io::Error::other("no ack"))
            }
        }

        fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, value));
            Ok(())
        }
    }

    fn adapter(name: &str, device: u16, subsystem_device: u16) -> AdapterInfo {
        AdapterInfo {
            number: 7,
            name: name.to_string(),
            dev_path: PathBuf::from("/dev/i2c-7"),
            pci_vendor: ATI_VEN,
            pci_device: device,
            pci_subsystem_vendor: SUBSYSTEM_VENDOR_SAPPHIRE,
            pci_subsystem_device: subsystem_device,
            port_id: 0,
        }
    }

    #[test]
    fn table_matches_openrgb() {
        assert_eq!(MODELS.len(), 33);
        assert_eq!(
            MODELS.iter().filter(|m| m.version == Version::V1).count(),
            5
        );
        assert_eq!(
            MODELS.iter().filter(|m| m.version == Version::V3).count(),
            28
        );

        // No PCI id set is registered twice
        let keys: HashSet<_> = MODELS
            .iter()
            .map(|m| (m.device, m.subsystem_vendor, m.subsystem_device))
            .collect();
        assert_eq!(keys.len(), 33);

        assert_eq!(MODELS[0].subsystem_vendor, SUBSYSTEM_VENDOR_SAPPHIRE_LEGACY);
        assert!(MODELS[1..]
            .iter()
            .all(|m| m.subsystem_vendor == SUBSYSTEM_VENDOR_SAPPHIRE));
        assert!(MODELS
            .iter()
            .all(|m| m.name.starts_with("Sapphire Radeon RX ")));
    }

    #[test]
    fn only_amd_lighting_buses_match() {
        let model = MODELS
            .iter()
            .find(|model| model.name.ends_with("9060 XT Pure"))
            .unwrap();
        assert_eq!((model.device, model.subsystem_device), (0x7590, 0x493E));

        assert!(model.matches(&adapter("AMDGPU DM i2c OEM bus 3", 0x7590, 0x493E)));
        assert!(model.matches(&adapter("AMDGPU i2c bit bus OEM 0x97", 0x7590, 0x493E)));
        assert!(model.matches(&adapter("AMD ADL", 0x7590, 0x493E)));
        assert!(!model.matches(&adapter("AMDGPU DM aux hw bus 0", 0x7590, 0x493E)));
        assert!(!model.matches(&adapter("AMDGPU DM i2c OEM bus 3", 0x7590, 0x493F)));
        assert!(!model.matches(&adapter("AMDGPU DM i2c OEM bus 3", 0x7550, 0x493E)));

        let mut nvidia = adapter("AMDGPU DM i2c OEM bus 3", 0x7590, 0x493E);
        nvidia.pci_vendor = 0x10DE;
        assert!(!model.matches(&nvidia));
    }

    #[test]
    fn device_ids_use_pci_ids_and_address() {
        let info = adapter("AMDGPU DM i2c OEM bus 3", 0x7590, 0x493E);
        assert_eq!(
            MODELS[27].device_id(&info),
            "i2c-pci:1002:7590:1da2:493e:0x28"
        );

        let info = adapter("AMDGPU DM i2c OEM bus 3", 0x67DF, 0xE366);
        assert_eq!(
            MODELS[1].device_id(&info),
            "i2c-pci:1002:67df:1da2:e366:0x55"
        );
    }

    #[test]
    fn v1_write_sequence() {
        let mut port = Fake::default();
        write_static(&mut port, Version::V1, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(
            port.writes,
            [(0x00, 0x04), (0x01, 0x00), (0x03, 1), (0x04, 2), (0x05, 3)]
        );
    }

    #[test]
    fn v3_write_sequence() {
        let mut port = Fake::default();
        write_static(&mut port, Version::V3, Rgb::new(10, 20, 30)).unwrap();

        assert_eq!(
            port.writes,
            [(0x0F, 0), (0x10, 0x06), (0x1A, 10), (0x1B, 20), (0x1C, 30)]
        );
    }

    #[test]
    fn write_errors_stop_the_sequence() {
        let mut port = Fake {
            fail_at: Some(2),
            ..Fake::default()
        };

        assert!(write_static(&mut port, Version::V3, Rgb::WHITE).is_err());
        assert_eq!(port.writes.len(), 2);
    }

    #[test]
    fn presence_probe_is_a_plain_read() {
        let mut absent = Fake::default();
        assert!(absent.read_probe().is_err());
        assert!(absent.writes.is_empty());
    }

    #[test]
    fn registers_two_drivers() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["sapphire_nitro_glow_v1", "sapphire_nitro_glow_v3"]);
    }

    #[test]
    fn import_resolves_shared_names_through_the_adapter() {
        // "RX 9070 XT Nitro+" is registered with two subsystem devices
        let adapters = [
            adapter("AMDGPU DM i2c OEM bus 3", 0x7550, 0x4892),
            adapter("AMDGPU DM i2c OEM bus 4", 0x7550, 0xE489),
        ];

        let (model, info) = resolve_import(
            Version::V3,
            "Sapphire Radeon RX 9070 XT Nitro+",
            "AMDGPU DM i2c OEM bus 4",
            &adapters,
        )
        .unwrap();
        assert_eq!(model.subsystem_device, 0xE489);
        assert_eq!(model.device_id(info), "i2c-pci:1002:7550:1da2:e489:0x28");

        // Wrong name for the card on that bus
        assert!(resolve_import(
            Version::V3,
            "Sapphire Radeon RX 9070 Pure",
            "AMDGPU DM i2c OEM bus 4",
            &adapters
        )
        .is_none());
        // Wrong controller version
        assert!(resolve_import(
            Version::V1,
            "Sapphire Radeon RX 9070 XT Nitro+",
            "AMDGPU DM i2c OEM bus 4",
            &adapters
        )
        .is_none());
    }
}
