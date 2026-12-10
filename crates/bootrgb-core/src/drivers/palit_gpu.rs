//! Palit, Gainward, PNY XLR8 and NVIDIA reference graphics cards with
//! Palit's RGB controllers, lit through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `PalitGPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB, release 1.1): both protocol
//! versions and all 59 registered cards (7 for V1, 52 for V2). The module
//! exports two drivers, `palit_gpu_v1` and `palit_gpu_v2`.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`; the adapter's PCI
//! vendor, device, subsystem vendor and subsystem device must match a card
//! exactly, and OpenRGB only looks at the adapter with `port_id` 1, the
//! one named `NVIDIA i2c adapter 1 at ...`):
//!
//! - **V1**, address 0x08: the five bytes at registers 0x07-0x0B must read
//!   `PALIT`. When they do not, the controller is still accepted when a
//!   zero-length SMBus write ("quick write") to 0x08 is acknowledged; that
//!   is the OpenRGB fallback for Gainward cards. OpenRGB writes
//!   `pass = write_quick(...)`, whose return value is 0 on success, so
//!   upstream actually accepts the card when the quick write FAILS. This
//!   port implements the evident intent (accept when it is acknowledged),
//!   which is the safe direction: nothing is written to an address that
//!   does not answer.
//! - **V2**, address 0x49: register 0x00 must read 0x00 and register 0xE0
//!   (the mode) must read less than 5. OpenRGB lets a failed read of 0xE0
//!   pass (the error value -1 is below 5); a failed read rejects here.
//!
//! Detection reads and, in the V1 fallback case only, sends the empty quick
//! write; nothing else is written before a device is accepted.
//!
//! Writes happen in [`Device::set_colors`] only, in the controllers' Direct
//! (software controlled) mode:
//!
//! - V1: registers 0x03, 0x04, 0x05 = red, green, blue and 0x06 = 0xFF
//!   (OpenRGB `SetLEDColors`).
//! - V2: OpenRGB `SetDirect`: 0xE0 = 0 (static), 0x60 = 1 (software
//!   control), then 0x6C/0x6E/0x6D = red, blue, green and 0x6F = 255
//!   (brightness; OpenRGB's default for the Direct mode).
//!
//! Neither controller has a save command and none is sent. Both cards have
//! one zone with one LED.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// OpenRGB only probes the adapter with this `port_id`.
const PORT_ID: u16 = 1;

const V1_ADDRESS: u8 = 0x08;
const V2_ADDRESS: u8 = 0x49;

// V1 registers
const V1_REG_SIGNATURE: u8 = 0x07;
const V1_SIGNATURE: &[u8; 5] = b"PALIT";
const V1_REG_RED: u8 = 0x03;
const V1_CONTROL_VALUE: u8 = 0xFF;

// V2 registers
const V2_REG_PROBE: u8 = 0x00;
const V2_REG_MODE: u8 = 0xE0;
const V2_REG_CONTROL: u8 = 0x60;
const V2_REG_RED: u8 = 0x6C;
const V2_REG_GREEN: u8 = 0x6D;
const V2_REG_BLUE: u8 = 0x6E;
const V2_REG_BRIGHTNESS: u8 = 0x6F;
/// Mode values at or above this are not a known V2 mode.
const V2_MODE_LIMIT: u8 = 0x05;
const V2_MODE_STATIC: u8 = 0x00;
/// Software controlled direct mode.
const V2_CONTROL_SOFTWARE: u8 = 0x01;
const V2_BRIGHTNESS_FULL: u8 = 255;

/// Which protocol a card speaks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Version {
    V1,
    V2,
}

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_vendor: u16,
    subsystem_device: u16,
}

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.port_id == PORT_ID
            && adapter.matches_pci(
                NVIDIA_VEN,
                self.device,
                self.subsystem_vendor,
                self.subsystem_device,
            )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, self.subsystem_vendor, self.subsystem_device
        )
    }
}

impl Version {
    fn address(self) -> u8 {
        match self {
            Version::V1 => V1_ADDRESS,
            Version::V2 => V2_ADDRESS,
        }
    }

    fn models(self) -> &'static [Model] {
        match self {
            Version::V1 => &V1_MODELS,
            Version::V2 => &V2_MODELS,
        }
    }

    fn driver_name(self) -> &'static str {
        match self {
            Version::V1 => "palit_gpu_v1",
            Version::V2 => "palit_gpu_v2",
        }
    }
}

/// The V1 cards of OpenRGB's detector (Palit and Gainward GTX 10 series),
/// in registration order.
const V1_MODELS: [Model; 7] = [
    Model {
        name: "Palit GeForce GTX 1060",
        device: 0x1C03,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1C03,
    },
    Model {
        name: "Palit GeForce GTX 1070",
        device: 0x1B81,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1B81,
    },
    Model {
        name: "Palit GeForce GTX 1070 Ti",
        device: 0x1B82,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1B82,
    },
    Model {
        name: "Palit GeForce GTX 1080",
        device: 0x1B80,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1B80,
    },
    Model {
        name: "Palit GeForce GTX 1080 Ti",
        device: 0x1B06,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1B06,
    },
    Model {
        name: "Gainward GeForce GTX 1080 Phoenix",
        device: 0x1B80,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x1B80,
    },
    Model {
        name: "Gainward GeForce GTX 1080 Ti Phoenix",
        device: 0x1B06,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x1B06,
    },
];

/// The V2 cards of OpenRGB's detector (Gainward, PNY, Palit and NVIDIA
/// reference RTX cards), in registration order.
const V2_MODELS: [Model; 52] = [
    Model {
        name: "Gainward GeForce GTX 1660 SUPER Ghost",
        device: 0x21C4,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x21C4,
    },
    Model {
        name: "Gainward GeForce RTX 2070 SUPER Phantom",
        device: 0x1E84,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x1E84,
    },
    Model {
        name: "Gainward GeForce RTX 2080 Phoenix GS",
        device: 0x1E82,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x1E87,
    },
    Model {
        name: "Gainward GeForce RTX 3060 Pegasus 12G",
        device: 0x2503,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2503,
    },
    Model {
        name: "Gainward GeForce RTX 3070 Phantom",
        device: 0x2484,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0xF279,
    },
    Model {
        name: "Gainward GeForce RTX 3070 Phoenix",
        device: 0x2484,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x2484,
    },
    Model {
        name: "Gainward GeForce RTX 3070 Ti Phoenix",
        device: 0x2482,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x2482,
    },
    Model {
        name: "Gainward GeForce RTX 3080 Phoenix",
        device: 0x2206,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x2206,
    },
    Model {
        name: "Gainward GeForce RTX 3080 Ti Phoenix",
        device: 0x2208,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x2208,
    },
    Model {
        name: "Gainward GeForce RTX 3090 Phoenix",
        device: 0x2204,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0x2204,
    },
    Model {
        name: "Gainward GeForce RTX 3090 Ti Phantom",
        device: 0x2203,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0xF295,
    },
    Model {
        name: "Gainward GeForce RTX 4080 Phantom GS",
        device: 0x2704,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0xF297,
    },
    Model {
        name: "Gainward GeForce RTX 4090 Phantom",
        device: 0x2684,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0xF297,
    },
    Model {
        name: "Gainward GeForce RTX 5080 Phoenix",
        device: 0x2C02,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0xF323,
    },
    Model {
        name: "PNY GeForce RTX 2060 XLR8 OC EDITION",
        device: 0x1E89,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x1363,
    },
    Model {
        name: "PNY GeForce RTX 3060 XLR8 Revel EPIC-X",
        device: 0x2503,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138E,
    },
    Model {
        name: "PNY GeForce RTX 3070 XLR8 Revel EPIC-X",
        device: 0x2484,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x136E,
    },
    Model {
        name: "PNY GeForce RTX 3070 Ti XLR8 Gaming REVEL EPIC-X",
        device: 0x2482,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138C,
    },
    Model {
        name: "PNY GeForce RTX 3070 XLR8 Revel EPIC-X LHR",
        device: 0x2488,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138A,
    },
    Model {
        name: "PNY GeForce RTX 3080 XLR8 Revel EPIC-X",
        device: 0x2206,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x136B,
    },
    Model {
        name: "PNY GeForce RTX 3080 Ti XLR8 Revel EPIC-X",
        device: 0x2208,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x1385,
    },
    Model {
        name: "PNY GeForce RTX 3090 XLR8 Revel EPIC-X",
        device: 0x2204,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x136A,
    },
    Model {
        name: "Palit GeForce RTX 2070 SUPER Jetstream",
        device: 0x1E84,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1E84,
    },
    Model {
        name: "Palit GeForce RTX 3060",
        device: 0x2503,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2503,
    },
    Model {
        name: "Palit GeForce RTX 3060 LHR",
        device: 0x2504,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2504,
    },
    Model {
        name: "Palit GeForce RTX 3060 Ti",
        device: 0x2486,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2486,
    },
    Model {
        name: "Palit GeForce RTX 3060 Ti LHR",
        device: 0x2489,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2489,
    },
    Model {
        name: "Palit GeForce RTX 3070",
        device: 0x2484,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2484,
    },
    Model {
        name: "Palit GeForce RTX 3070 LHR",
        device: 0x2488,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2488,
    },
    Model {
        name: "Palit GeForce RTX 3070 Ti",
        device: 0x2482,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF278,
    },
    Model {
        name: "Palit GeForce RTX 3080",
        device: 0x2206,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2206,
    },
    Model {
        name: "Palit GeForce RTX 3080 LHR",
        device: 0x2216,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2216,
    },
    Model {
        name: "Palit GeForce RTX 3080 Ti",
        device: 0x2208,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2208,
    },
    Model {
        name: "Palit GeForce RTX 3090",
        device: 0x2204,
        subsystem_vendor: 0x1569,
        subsystem_device: 0x2204,
    },
    Model {
        name: "Palit GeForce RTX 3090 Gamerock",
        device: 0x2204,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF278,
    },
    Model {
        name: "Palit GeForce RTX 3090 Ti Gamerock",
        device: 0x2203,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF294,
    },
    Model {
        name: "Palit GeForce RTX 4070 Ti",
        device: 0x2782,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF296,
    },
    Model {
        name: "Palit GeForce RTX 4070 Ti Gamerock",
        device: 0x2782,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF294,
    },
    Model {
        name: "Palit GeForce RTX 4070 Ti SUPER GamingPro",
        device: 0x2705,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF298,
    },
    Model {
        name: "Palit GeForce RTX 4080 GamingPro",
        device: 0x2704,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF298,
    },
    Model {
        name: "Palit GeForce RTX 4080 SUPER GamingPro",
        device: 0x2702,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF298,
    },
    Model {
        name: "Palit GeForce RTX 4090 Gamerock",
        device: 0x2684,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF296,
    },
    Model {
        name: "Palit GeForce RTX 5060 Ti White OC 16GB",
        device: 0x2D04,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF330,
    },
    Model {
        name: "Palit GeForce RTX 5070 GamingPro",
        device: 0x2F04,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF324,
    },
    Model {
        name: "Palit GeForce RTX 5070 Ti GameRock",
        device: 0x2C05,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF320,
    },
    Model {
        name: "Palit GeForce RTX 5070 Ti GamingPro",
        device: 0x2C05,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF322,
    },
    Model {
        name: "Palit GeForce RTX 5070 Ti GamingPro-S",
        device: 0x2C05,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF332,
    },
    Model {
        name: "Palit GeForce RTX 5080 GameRock",
        device: 0x2C02,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF320,
    },
    Model {
        name: "Palit GeForce RTX 5080 GamingPro",
        device: 0x2C02,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF322,
    },
    Model {
        name: "Palit GeForce RTX 5090 Gamerock",
        device: 0x2B85,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF318,
    },
    Model {
        name: "NVIDIA GeForce RTX 2060 SUPER",
        device: 0x1F08,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1F08,
    },
    Model {
        name: "NVIDIA GeForce RTX 2080 SUPER",
        device: 0x1E81,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1E81,
    },
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(PalitGpu(Version::V1)),
        Box::new(PalitGpu(Version::V2)),
    ]
}

/// The register accesses the drivers need, so the detection and write
/// logic can be tested without hardware.
trait Port {
    fn read(&mut self, register: u8) -> io::Result<u8>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
    fn quick_write(&mut self) -> io::Result<()>;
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

    fn quick_write(&mut self) -> io::Result<()> {
        self.bus.write_quick(self.address, false)
    }
}

/// OpenRGB `TestForPalitGPUv1Controller` (after the `port_id` check).
fn probe_v1(port: &mut dyn Port, address: u8) -> bool {
    let signature = V1_SIGNATURE
        .iter()
        .zip(V1_REG_SIGNATURE..)
        .all(|(&letter, register)| port.read(register).ok() == Some(letter));

    if signature {
        return true;
    }

    // Gainward cards have no signature; only 0x08 is ever tried
    address == V1_ADDRESS && port.quick_write().is_ok()
}

/// OpenRGB `TestForPalitGPUv2Controller` (after the `port_id` check).
fn probe_v2(port: &mut dyn Port, address: u8) -> bool {
    if address != V2_ADDRESS {
        return false;
    }

    port.read(V2_REG_PROBE).ok() == Some(0x00)
        && matches!(port.read(V2_REG_MODE), Ok(mode) if mode < V2_MODE_LIMIT)
}

/// OpenRGB `PalitGPUv1Controller::SetLEDColors`.
fn write_v1(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write(V1_REG_RED, color.r)?;
    port.write(V1_REG_RED + 1, color.g)?;
    port.write(V1_REG_RED + 2, color.b)?;
    port.write(V1_REG_RED + 3, V1_CONTROL_VALUE)
}

/// OpenRGB `PalitGPUv2Controller::SetDirect`.
fn write_v2(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write(V2_REG_MODE, V2_MODE_STATIC)?;
    port.write(V2_REG_CONTROL, V2_CONTROL_SOFTWARE)?;
    port.write(V2_REG_RED, color.r)?;
    port.write(V2_REG_BLUE, color.b)?;
    port.write(V2_REG_GREEN, color.g)?;
    port.write(V2_REG_BRIGHTNESS, V2_BRIGHTNESS_FULL)
}

struct PalitGpu(Version);

impl PalitGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<PalitCard> {
        let version = self.0;
        let address = version.address();

        let present = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address,
            };

            match version {
                Version::V1 => probe_v1(&mut port, address),
                Version::V2 => probe_v2(&mut port, address),
            }
        };

        if !present || !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(address),
            name: model.name.to_string(),
            vendor: "Palit".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{address:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("GPU", 1)],
        };

        Some(PalitCard {
            info,
            bus: adapter.bus.clone(),
            version,
        })
    }
}

impl Driver for PalitGpu {
    fn name(&self) -> &'static str {
        self.0.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<PalitCard> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in self.0.models() {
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
        let model = self
            .0
            .models()
            .iter()
            .find(|model| model.name == controller.name)?;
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
struct PalitCard {
    info: DeviceInfo,
    bus: SharedBus,
    version: Version,
}

impl Device for PalitCard {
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
            address: self.version.address(),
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
        quick_ok: bool,
        quick_writes: usize,
        writes: Vec<(u8, u8)>,
        fail_write_at: Option<usize>,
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

        fn quick_write(&mut self) -> io::Result<()> {
            self.quick_writes += 1;

            if self.quick_ok {
                Ok(())
            } else {
                Err(io::Error::other("nak"))
            }
        }
    }

    fn adapter(port_id: u16, device: u16, subsystem: (u16, u16)) -> AdapterInfo {
        AdapterInfo {
            number: 4,
            name: format!("NVIDIA i2c adapter {port_id} at 1:00.0"),
            dev_path: "/dev/i2c-4".into(),
            pci_vendor: 0x10DE,
            pci_device: device,
            pci_subsystem_vendor: subsystem.0,
            pci_subsystem_device: subsystem.1,
            port_id,
        }
    }

    fn find(models: &'static [Model], name: &str) -> &'static Model {
        models.iter().find(|model| model.name == name).unwrap()
    }

    fn signature_registers() -> HashMap<u8, u8> {
        V1_SIGNATURE
            .iter()
            .enumerate()
            .map(|(index, &letter)| (V1_REG_SIGNATURE + index as u8, letter))
            .collect()
    }

    #[test]
    fn model_tables_are_complete() {
        assert_eq!(V1_MODELS.len(), 7);
        assert_eq!(V2_MODELS.len(), 52);

        let mut names: Vec<&str> = V1_MODELS
            .iter()
            .chain(V2_MODELS.iter())
            .map(|model| model.name)
            .collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 59);

        let gtx = find(&V1_MODELS, "Palit GeForce GTX 1060");
        assert_eq!(
            (gtx.device, gtx.subsystem_vendor, gtx.subsystem_device),
            (0x1C03, 0x10DE, 0x1C03)
        );
        assert_eq!(gtx.device_id(0x08), "i2c-pci:10de:1c03:10de:1c03:0x08");

        let gainward = find(&V1_MODELS, "Gainward GeForce GTX 1080 Ti Phoenix");
        assert_eq!(
            (
                gainward.device,
                gainward.subsystem_vendor,
                gainward.subsystem_device
            ),
            (0x1B06, 0x10B0, 0x1B06)
        );

        let pny = find(&V2_MODELS, "PNY GeForce RTX 3090 XLR8 Revel EPIC-X");
        assert_eq!(
            (pny.device, pny.subsystem_vendor, pny.subsystem_device),
            (0x2204, 0x196E, 0x136A)
        );

        let palit = find(&V2_MODELS, "Palit GeForce RTX 5090 Gamerock");
        assert_eq!(
            (palit.device, palit.subsystem_vendor, palit.subsystem_device),
            (0x2B85, 0x1569, 0xF318)
        );
        assert_eq!(palit.device_id(0x49), "i2c-pci:10de:2b85:1569:f318:0x49");

        let reference = find(&V2_MODELS, "NVIDIA GeForce RTX 2080 SUPER");
        assert_eq!(
            (
                reference.device,
                reference.subsystem_vendor,
                reference.subsystem_device
            ),
            (0x1E81, 0x10DE, 0x1E81)
        );
    }

    #[test]
    fn only_port_one_matches() {
        let model = find(&V2_MODELS, "Palit GeForce RTX 5090 Gamerock");

        assert!(model.matches(&adapter(1, 0x2B85, (0x1569, 0xF318))));
        assert!(!model.matches(&adapter(2, 0x2B85, (0x1569, 0xF318))));
        assert!(!model.matches(&adapter(1, 0x2B85, (0x1569, 0xF320))));
        assert!(!model.matches(&adapter(1, 0x2B84, (0x1569, 0xF318))));
    }

    #[test]
    fn v1_accepts_the_palit_signature() {
        let mut fake = Fake {
            registers: signature_registers(),
            ..Fake::default()
        };

        assert!(probe_v1(&mut fake, 0x08));
        assert_eq!(fake.quick_writes, 0);
    }

    #[test]
    fn v1_rejects_a_wrong_signature_without_acknowledge() {
        let mut registers = signature_registers();
        registers.insert(V1_REG_SIGNATURE + 4, b'X');
        let mut fake = Fake {
            registers,
            quick_ok: false,
            ..Fake::default()
        };

        assert!(!probe_v1(&mut fake, 0x08));
        assert_eq!(fake.quick_writes, 1);
    }

    #[test]
    fn v1_gainward_fallback_needs_an_acknowledge() {
        let mut fake = Fake {
            quick_ok: true,
            ..Fake::default()
        };
        assert!(probe_v1(&mut fake, 0x08));
        assert_eq!(fake.quick_writes, 1);

        // Only address 0x08 gets the fallback
        let mut fake = Fake {
            quick_ok: true,
            ..Fake::default()
        };
        assert!(!probe_v1(&mut fake, 0x09));
        assert_eq!(fake.quick_writes, 0);
    }

    #[test]
    fn v2_probe() {
        let mut fake = Fake {
            registers: HashMap::from([(0x00, 0x00), (0xE0, 0x04)]),
            ..Fake::default()
        };
        assert!(probe_v2(&mut fake, 0x49));
        assert!(!probe_v2(&mut fake, 0x48));

        fake.registers.insert(0xE0, 0x05);
        assert!(!probe_v2(&mut fake, 0x49));

        fake.registers.insert(0xE0, 0x00);
        fake.registers.insert(0x00, 0x01);
        assert!(!probe_v2(&mut fake, 0x49));

        // A failed mode read rejects (OpenRGB would accept)
        let mut fake = Fake {
            registers: HashMap::from([(0x00, 0x00)]),
            ..Fake::default()
        };
        assert!(!probe_v2(&mut fake, 0x49));
        assert!(!probe_v2(&mut Fake::default(), 0x49));
        assert_eq!(fake.quick_writes, 0);
    }

    #[test]
    fn v1_write_sequence() {
        let mut fake = Fake::default();
        write_v1(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            [(0x03, 0x11), (0x04, 0x22), (0x05, 0x33), (0x06, 0xFF)]
        );
    }

    #[test]
    fn v2_write_sequence() {
        let mut fake = Fake::default();
        write_v2(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            [
                (0xE0, 0x00),
                (0x60, 0x01),
                (0x6C, 0x11),
                (0x6E, 0x33),
                (0x6D, 0x22),
                (0x6F, 0xFF),
            ]
        );
    }

    #[test]
    fn a_failed_write_stops_the_sequence() {
        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };

        assert!(write_v2(&mut fake, Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 2);
    }

    #[test]
    fn driver_names_and_addresses() {
        let drivers = drivers();
        let names: Vec<&str> = drivers.iter().map(|driver| driver.name()).collect();

        assert_eq!(names, ["palit_gpu_v1", "palit_gpu_v2"]);
        assert_eq!(Version::V1.address(), 0x08);
        assert_eq!(Version::V2.address(), 0x49);
    }

    #[test]
    fn imports_the_openrgb_controllers() {
        let profile = r#"{"controllers": [
            {"name": "Palit GeForce RTX 5080 GameRock", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-5), address 0x49",
             "colors": [65280]},
            {"name": "Gainward GeForce GTX 1080 Phoenix", "active_mode": 0,
             "modes": [{"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x08",
             "colors": [255]},
            {"name": "Palit GeForce RTX 4090", "location": "I2C: x (/dev/i2c-1), address 0x49",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 2);
        assert_eq!(devices[0].id, "i2c-pci:10de:2c02:1569:f320:0x49");
        assert_eq!(devices[0].colors, vec![Rgb::new(0, 255, 0)]);
        assert_eq!(devices[1].id, "i2c-pci:10de:1b80:10b0:1b80:0x08");
        assert_eq!(result.skipped.len(), 1);
    }
}
