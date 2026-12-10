// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA GeForce RTX 20 series ("Turing", RGB v2) graphics cards, lit
//! through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `EVGATuringGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the 26
//! cards it registers, the register map and the write sequences.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x49): the PCI
//! vendor, device, subsystem vendor and subsystem device of an adapter must
//! match one of the cards below exactly, and the adapter's `port_id` must be
//! 1 (the NVIDIA adapter that carries the RGB controller). OpenRGB creates
//! the device without probing; bootrgb additionally requires that register
//! 0x60 (the mode register, which OpenRGB reads right after creating the
//! device) can be read, so a card without an answering controller is not
//! listed. Detection only reads.
//!
//! Writes happen in [`Device::set_colors`] and follow OpenRGB's
//! `SetMode(Static)`: unlock (0x0E = E5, E9, F5, F9), mode register 0x60 =
//! Static, colour A in 0x6C-0x6F with full brightness (0x64), then lock
//! (0x08 = 0x01, 0x0E = F0, E0). OpenRGB's separate "save to device"
//! sequence (`SaveSettings`, registers 0x0E/0x1F/0x23) is never sent.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x49;

/// OpenRGB `port_id` of the NVIDIA adapter that carries the controller.
const PORT_ID: u16 = 1;

const SUBSYSTEM_VENDOR_EVGA: u16 = 0x3842;

const REG_MODE: u8 = 0x60;
const REG_COLOR_A_RED: u8 = 0x6C;
/// Write-enable / write-commit handshake register.
const REG_UNLOCK: u8 = 0x0E;
const REG_APPLY: u8 = 0x08;

const MODE_STATIC: u8 = 0x01;
/// OpenRGB `EVGA_GPU_V2_BRIGHTNESS_DEFAULT` (percent).
const BRIGHTNESS_FULL: u8 = 0x64;

/// Register writes of OpenRGB `EnableWrite(true)`.
const UNLOCK_SEQUENCE: [u8; 4] = [0xE5, 0xE9, 0xF5, 0xF9];
/// Register writes of OpenRGB `EnableWrite(false)`: apply, then lock.
const LOCK_SEQUENCE: [(u8, u8); 3] = [(REG_APPLY, 0x01), (REG_UNLOCK, 0xF0), (REG_UNLOCK, 0xE0)];

/// One card the OpenRGB detector registers.
#[derive(Debug, PartialEq, Eq)]
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

const fn model(name: &'static str, device: u16, subsystem_device: u16) -> Model {
    Model {
        name,
        device,
        subsystem_device,
    }
}

const MODELS: [Model; 26] = [
    model("EVGA GeForce RTX 2070 XC Black", 0x1F02, 0x2071),
    model("EVGA GeForce RTX 2070 XC Gaming", 0x1F07, 0x2172),
    model("EVGA GeForce RTX 2070 XC OC", 0x1F07, 0x2173),
    model("EVGA GeForce RTX 2070 FTW3 Ultra OC", 0x1F07, 0x2277),
    model("EVGA GeForce RTX 2070 SUPER XC Gaming", 0x1E84, 0x3172),
    model("EVGA GeForce RTX 2070 SUPER XC Ultra", 0x1E84, 0x3173),
    model("EVGA GeForce RTX 2070 SUPER XC Ultra+", 0x1E84, 0x3175),
    model("EVGA GeForce RTX 2070 SUPER FTW3 Ultra", 0x1E84, 0x3277),
    model("EVGA GeForce RTX 2070 SUPER FTW3 Ultra+", 0x1E84, 0x3377),
    model("EVGA GeForce RTX 2080 Black", 0x1E82, 0x2081),
    model("EVGA GeForce RTX 2080 XC Black", 0x1E87, 0x2082),
    model("EVGA GeForce RTX 2080 XC Gaming", 0x1E87, 0x2182),
    model("EVGA GeForce RTX 2080 XC Ultra Gaming", 0x1E87, 0x2183),
    model("EVGA GeForce RTX 2080 XC Hybrid Gaming", 0x1E87, 0x2184),
    model("EVGA GeForce RTX 2080 SUPER XC Gaming", 0x1E81, 0x3182),
    model("EVGA GeForce RTX 2080 SUPER XC Ultra", 0x1E81, 0x3183),
    model(
        "EVGA GeForce RTX 2080 SUPER XC Hybrid Gaming",
        0x1E81,
        0x3188,
    ),
    model("EVGA GeForce RTX 2080 SUPER FTW3 Ultra", 0x1E81, 0x3287),
    model("EVGA GeForce RTX 2080 SUPER FTW3 Hybrid OC", 0x1E81, 0x3288),
    model(
        "EVGA GeForce RTX 2080 SUPER FTW3 Ultra Hydro Copper",
        0x1E81,
        0x3289,
    ),
    model("EVGA GeForce RTX 2080 Ti Black", 0x1E04, 0x2281),
    model("EVGA GeForce RTX 2080 Ti XC Ultra", 0x1E07, 0x2383),
    model("EVGA GeForce RTX 2080 Ti XC HYBRID GAMING", 0x1E07, 0x2384),
    model("EVGA GeForce RTX 2080 Ti XC HYDRO COPPER", 0x1E04, 0x2389),
    model("EVGA GeForce RTX 2080 Ti FTW3 Ultra", 0x1E07, 0x2487),
    model(
        "EVGA GeForce RTX 2080 Ti FTW3 Ultra Hydro Copper",
        0x1E07,
        0x2489,
    ),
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
    vec![Box::new(EvgaTuringGpu)]
}

/// The register accesses the driver needs, so the protocol can be tested
/// without hardware.
trait Port {
    fn read_register(&mut self, register: u8) -> io::Result<u8>;
    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn read_register(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, register)
    }

    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(self.address, register, value)
    }
}

/// OpenRGB `SetMode(EVGA_GPU_V2_RGB_MODE_STATIC, color, ...)` with the
/// lock handshake around it. The lock sequence is sent even when a write
/// failed, so the controller does not stay unlocked; the first error is
/// returned.
fn write_static(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    let mut result = Ok(());

    for value in UNLOCK_SEQUENCE {
        result = result.and_then(|()| port.write_register(REG_UNLOCK, value));
    }

    if result.is_ok() {
        let writes = [
            (REG_MODE, MODE_STATIC),
            (REG_COLOR_A_RED, color.r),
            (REG_COLOR_A_RED + 1, color.g),
            (REG_COLOR_A_RED + 2, color.b),
            (REG_COLOR_A_RED + 3, BRIGHTNESS_FULL),
        ];

        for (register, value) in writes {
            result = result.and_then(|()| port.write_register(register, value));
        }
    }

    for (register, value) in LOCK_SEQUENCE {
        let locked = port.write_register(register, value);
        result = result.and(locked);
    }

    result
}

struct EvgaTuringGpu;

impl EvgaTuringGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<EvgaGpu> {
        let mode = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };
            port.read_register(REG_MODE)
        };

        if mode.is_err() {
            ctx.log(format!(
                "{}: no answer at {} address 0x{ADDRESS:02x}, skipping",
                model.name, adapter.info.name
            ));
            return None;
        }

        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(ADDRESS),
            name: model.name.to_string(),
            vendor: "EVGA".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("GPU Zone", 1)],
        };

        Some(EvgaGpu {
            info,
            bus: adapter.bus.clone(),
        })
    }
}

impl Driver for EvgaTuringGpu {
    fn name(&self) -> &'static str {
        "evga_turing_gpu"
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
                if let Some(mut gpu) = self.detect_on(ctx, adapter, model) {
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

/// A detected card.
struct EvgaGpu {
    info: DeviceInfo,
    bus: SharedBus,
}

impl Device for EvgaGpu {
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
            address: ADDRESS,
        };

        write_static(&mut port, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashSet;

    #[derive(Default)]
    struct Fake {
        writes: Vec<(u8, u8)>,
        fail_at: Option<usize>,
    }

    impl Port for Fake {
        fn read_register(&mut self, _register: u8) -> io::Result<u8> {
            Ok(0)
        }

        fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_at == Some(self.writes.len()) {
                // The failed write is recorded as attempted
                self.writes.push((register, value));
                self.fail_at = None;
                return Err(io::Error::other("nak"));
            }

            self.writes.push((register, value));
            Ok(())
        }
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 26);
        assert_eq!(MODELS[0].name, "EVGA GeForce RTX 2070 XC Black");
        assert_eq!(MODELS[0].device, 0x1F02);
        assert_eq!(MODELS[0].subsystem_device, 0x2071);
        assert_eq!(
            MODELS[25].name,
            "EVGA GeForce RTX 2080 Ti FTW3 Ultra Hydro Copper"
        );
        assert_eq!(MODELS[25].device, 0x1E07);
        assert_eq!(MODELS[25].subsystem_device, 0x2489);

        let pairs: HashSet<(u16, u16)> = MODELS
            .iter()
            .map(|model| (model.device, model.subsystem_device))
            .collect();
        assert_eq!(pairs.len(), MODELS.len(), "PCI id pairs must be unique");
        assert_eq!(
            MODELS[0].device_id(0x49),
            "i2c-pci:10de:1f02:3842:2071:0x49"
        );
    }

    #[test]
    fn static_sequence_is_unlock_mode_colour_lock() {
        let mut fake = Fake::default();
        write_static(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            [
                (0x0E, 0xE5),
                (0x0E, 0xE9),
                (0x0E, 0xF5),
                (0x0E, 0xF9),
                (0x60, 0x01),
                (0x6C, 0x11),
                (0x6D, 0x22),
                (0x6E, 0x33),
                (0x6F, 0x64),
                (0x08, 0x01),
                (0x0E, 0xF0),
                (0x0E, 0xE0),
            ]
        );
    }

    #[test]
    fn never_sends_the_save_sequence() {
        let mut fake = Fake::default();
        write_static(&mut fake, Rgb::WHITE).unwrap();

        // OpenRGB SaveSettings touches 0x1F and 0x23
        assert!(fake
            .writes
            .iter()
            .all(|&(register, _)| register != 0x1F && register != 0x23));
    }

    #[test]
    fn a_failed_write_still_locks_the_controller() {
        let mut fake = Fake {
            fail_at: Some(5),
            ..Fake::default()
        };
        assert!(write_static(&mut fake, Rgb::WHITE).is_err());

        // Unlock, mode, the failed colour write, then the lock handshake
        assert_eq!(fake.writes.len(), 6 + 3);
        assert_eq!(
            &fake.writes[6..],
            [(0x08, 0x01), (0x0E, 0xF0), (0x0E, 0xE0)]
        );
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "EVGA GeForce RTX 2080 Ti FTW3 Ultra", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-5), address 0x49",
             "colors": [65280]},
            {"name": "EVGA GeForce RTX 3080 XC3", "location": "I2C: x (/dev/i2c-1), address 0x49",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:1e07:3842:2487:0x49");
        assert_eq!(devices[0].colors, vec![Rgb::new(0, 255, 0)]);
        assert_eq!(result.skipped.len(), 1);
    }
}
