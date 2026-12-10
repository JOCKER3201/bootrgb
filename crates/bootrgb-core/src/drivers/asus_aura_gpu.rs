// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG STRIX / AREZ STRIX / TUF graphics cards with the Aura GPU
//! controller (GeForce GTX 10 to RTX 20 series, one TUF RTX 3060 Ti and
//! Radeon RX 400 to RX 5700 XT cards).
//!
//! Ported from OpenRGB's `AsusAuraGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the 74
//! cards its detector registers (`REGISTER_I2C_PCI_DETECTOR`: vendor, the
//! card's device id, subsystem vendor ASUS 0x1043, the card's subsystem
//! device id and the controller address 0x29 or 0x2A), the magic-number
//! identification and the register map.
//!
//! Detection (OpenRGB `TestForAsusAuraGPUController`), read-only:
//!
//! 1. On AMD adapters only the GPU's OEM buses count (names starting with
//!    `AMD ADL`, `AMDGPU DM i2c OEM bus` or `AMDGPU i2c bit bus OEM 0x97`,
//!    OpenRGB `is_amd_gpu_i2c_bus`); the card's other buses are skipped.
//! 2. Registers 0x20 and 0x21 must read 0x15 and 0x89 (magic 0x1589). A
//!    failed read is a mismatch.
//!
//! Colours: OpenRGB's "Direct" mode is the firmware's static mode (register
//! 0x07 = 1) with colours written to registers 0x04-0x06 (R, G, B) and no
//! apply. bootrgb does the same. The "save/apply" register (0x0E) is never
//! written: on some cards it stores the colour in flash, and OpenRGB itself
//! treats the effect as unknown on all models but the Vega 64.
//!
//! # Lighting modes
//!
//! The six modes of OpenRGB's `RGBController_AuraGPU` are ported: Direct
//! (static mode, no colour write beyond `set_colors`), Off (colour 0,0,0 in
//! static mode, the firmware has no off mode), Static, Breathing, Flashing
//! and Spectrum Cycle. OpenRGB's `DeviceUpdateMode` writes the mode register
//! (0x07) and `DeviceUpdateLEDs` the colour registers; the per-LED colour
//! modes get both, in that order. The `MODE_FLAG_MANUAL_SAVE` OpenRGB puts on
//! the effects (its `SaveOnlyApplies()` is false for every model) is not
//! ported, and neither is `DeviceSaveMode`: the apply/save register 0x0E is
//! never written.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::{ATI_VEN, NVIDIA_VEN};
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// OpenRGB `AMD_GPU_VEN`.
const AMD_GPU_VEN: u16 = ATI_VEN;
const SUBSYSTEM_VENDOR_ASUS: u16 = 0x1043;

const REG_MAGIC_HIGH: u8 = 0x20;
const REG_MAGIC_LOW: u8 = 0x21;
const MAGIC: u16 = 0x1589;

const REG_RED: u8 = 0x04;
const REG_GREEN: u8 = 0x05;
const REG_BLUE: u8 = 0x06;
const REG_MODE: u8 = 0x07;
const MODE_OFF: u8 = 0;
const MODE_STATIC: u8 = 1;
const MODE_BREATHING: u8 = 2;
const MODE_FLASHING: u8 = 3;
const MODE_SPECTRUM_CYCLE: u8 = 4;
/// OpenRGB's value of "Direct", which is not a firmware mode.
const MODE_DIRECT: u8 = 5;

/// Names of the AMD OEM buses that carry the lighting controller; a bus
/// matches when its name starts with one of them.
const AMD_OEM_BUS_PREFIXES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
];

/// One card the OpenRGB detector registers.
struct Card {
    /// OpenRGB detector and controller name.
    name: &'static str,
    vendor: u16,
    device: u16,
    subsystem_device: u16,
    address: u8,
}

const fn card(
    name: &'static str,
    vendor: u16,
    device: u16,
    subsystem_device: u16,
    address: u8,
) -> Card {
    Card {
        name,
        vendor,
        device,
        subsystem_device,
        address,
    }
}

/// OpenRGB's registration order: the NVIDIA cards, then the AMD cards.
const CARDS: &[Card] = &[
    card(
        "ASUS ROG STRIX GeForce GTX 1050 Gaming OC",
        NVIDIA_VEN,
        0x1C81,
        0x85D8,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1050 Ti Gaming",
        NVIDIA_VEN,
        0x1C82,
        0x8611,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1050 Ti Gaming OC",
        NVIDIA_VEN,
        0x1C82,
        0x85CD,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1050 Ti Gaming OC",
        NVIDIA_VEN,
        0x1C82,
        0x85D1,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1060 Gaming",
        NVIDIA_VEN,
        0x1C03,
        0x85A4,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1060 Gaming",
        NVIDIA_VEN,
        0x1C03,
        0x85AC,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1060 Gaming",
        NVIDIA_VEN,
        0x1C03,
        0x865B,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1070 Gaming",
        NVIDIA_VEN,
        0x1B81,
        0x8598,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1070 Gaming OC",
        NVIDIA_VEN,
        0x1B81,
        0x8599,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1070 OC",
        NVIDIA_VEN,
        0x1B81,
        0x85A2,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1070 Ti Gaming",
        NVIDIA_VEN,
        0x1B82,
        0x861D,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1070 A8G Ti Gaming",
        NVIDIA_VEN,
        0x1B82,
        0x861E,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Gaming OC",
        NVIDIA_VEN,
        0x1B80,
        0x8592,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 A8G Gaming",
        NVIDIA_VEN,
        0x1B80,
        0x85AA,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Gaming OC",
        NVIDIA_VEN,
        0x1B80,
        0x85F9,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Gaming OC 11Gbps",
        NVIDIA_VEN,
        0x1B80,
        0x85E8,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Ti Gaming",
        NVIDIA_VEN,
        0x1B06,
        0x85EB,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Ti Gaming",
        NVIDIA_VEN,
        0x1B06,
        0x85F1,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Ti Gaming OC",
        NVIDIA_VEN,
        0x1B06,
        0x85EA,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1080 Ti Gaming OC",
        NVIDIA_VEN,
        0x1B06,
        0x85E4,
        0x29,
    ),
    card(
        "ASUS ROG Poseidon GeForce GTX 1080 Ti",
        NVIDIA_VEN,
        0x1B06,
        0x85EC,
        0x29,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1650 SUPER A4G Gaming",
        NVIDIA_VEN,
        0x2187,
        0x8750,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1650 SUPER Gaming OC",
        NVIDIA_VEN,
        0x2187,
        0x874F,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1660 SUPER Gaming OC",
        NVIDIA_VEN,
        0x21C4,
        0x8752,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1660 SUPER Gaming",
        NVIDIA_VEN,
        0x21C4,
        0x8754,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce GTX 1660 Ti Gaming OC",
        NVIDIA_VEN,
        0x2182,
        0x86A5,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 Gaming",
        NVIDIA_VEN,
        0x1F08,
        0x8690,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 Gaming OC",
        NVIDIA_VEN,
        0x1F08,
        0x868E,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 Gaming OC",
        NVIDIA_VEN,
        0x1F08,
        0x86D2,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 EVO Gaming",
        NVIDIA_VEN,
        0x1F08,
        0x86D3,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 EVO V2 Gaming",
        NVIDIA_VEN,
        0x1F08,
        0x880B,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 EVO Gaming OC",
        NVIDIA_VEN,
        0x1E89,
        0x8775,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 SUPER Gaming",
        NVIDIA_VEN,
        0x1F06,
        0x8730,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 SUPER A8G EVO Gaming",
        NVIDIA_VEN,
        0x1F47,
        0x8703,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 SUPER Gaming OC",
        NVIDIA_VEN,
        0x1F06,
        0x86FB,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 SUPER Gaming",
        NVIDIA_VEN,
        0x1F47,
        0x8702,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 SUPER A8G Gaming",
        NVIDIA_VEN,
        0x1F06,
        0x86FC,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2060 SUPER A8G Gaming",
        NVIDIA_VEN,
        0x1F06,
        0x86FD,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 A8G Gaming",
        NVIDIA_VEN,
        0x1F07,
        0x8671,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 Gaming OC",
        NVIDIA_VEN,
        0x1F07,
        0x8670,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 SUPER A8G Gaming",
        NVIDIA_VEN,
        0x1EC7,
        0x86FF,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 SUPER A8G Gaming",
        NVIDIA_VEN,
        0x1E84,
        0x8728,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 SUPER A8G Gaming",
        NVIDIA_VEN,
        0x1E84,
        0x8706,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 SUPER Gaming OC",
        NVIDIA_VEN,
        0x1E84,
        0x8729,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 SUPER Gaming",
        NVIDIA_VEN,
        0x1E84,
        0x8707,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2070 SUPER Gaming OC",
        NVIDIA_VEN,
        0x1E84,
        0x8727,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 Gaming",
        NVIDIA_VEN,
        0x1E82,
        0x867F,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 Gaming OC",
        NVIDIA_VEN,
        0x1E87,
        0x865F,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 V2 Gaming OC",
        NVIDIA_VEN,
        0x1E87,
        0x8661,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 SUPER A8G Gaming",
        NVIDIA_VEN,
        0x1E81,
        0x8712,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 SUPER Gaming OC",
        NVIDIA_VEN,
        0x1E81,
        0x8711,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 SUPER White OC",
        NVIDIA_VEN,
        0x1E81,
        0x876B,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 Ti Gaming",
        NVIDIA_VEN,
        0x1E04,
        0x8687,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 Ti Gaming",
        NVIDIA_VEN,
        0x1E07,
        0x866C,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 Ti A11G Gaming",
        NVIDIA_VEN,
        0x1E07,
        0x866B,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX GeForce RTX 2080 Ti Gaming OC",
        NVIDIA_VEN,
        0x1E07,
        0x866A,
        0x2A,
    ),
    card(
        "ASUS TUF GeForce RTX 3060 Ti Gaming OC",
        NVIDIA_VEN,
        0x2489,
        0x87C6,
        0x2A,
    ),
    card(
        "ASUS AREZ STRIX Radeon RX Vega 56 Gaming OC",
        AMD_GPU_VEN,
        0x687F,
        0x0555,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon Vega 64",
        AMD_GPU_VEN,
        0x687F,
        0x04C4,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 470 Gaming OC",
        AMD_GPU_VEN,
        0x67DF,
        0x04B0,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 480 Gaming",
        AMD_GPU_VEN,
        0x67DF,
        0x04FD,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 480 Gaming OC",
        AMD_GPU_VEN,
        0x67DF,
        0x04FB,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 560 Gaming",
        AMD_GPU_VEN,
        0x67FF,
        0x04BC,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 560 Gaming",
        AMD_GPU_VEN,
        0x67FF,
        0x04BE,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 570 Gaming OC",
        AMD_GPU_VEN,
        0x67DF,
        0x04C2,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 570 Gaming OC",
        AMD_GPU_VEN,
        0x67DF,
        0x0588,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 580 Gaming OC",
        AMD_GPU_VEN,
        0x67DF,
        0x0517,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 580 Gaming TOP",
        AMD_GPU_VEN,
        0x67DF,
        0x0519,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 590 Gaming",
        AMD_GPU_VEN,
        0x67DF,
        0x056A,
        0x29,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 5600 XT Gaming OC",
        AMD_GPU_VEN,
        0x731F,
        0x04EC,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 5700 Gaming OC",
        AMD_GPU_VEN,
        0x731F,
        0x04E4,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 5700 XT Gaming OC",
        AMD_GPU_VEN,
        0x731F,
        0x04E2,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 5700 XT Gaming OC",
        AMD_GPU_VEN,
        0x731F,
        0x05C1,
        0x2A,
    ),
    card(
        "ASUS ROG STRIX Radeon RX 5700 XT Gaming OC",
        AMD_GPU_VEN,
        0x731F,
        0x05C3,
        0x2A,
    ),
];

impl Card {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            self.vendor,
            self.device,
            SUBSYSTEM_VENDOR_ASUS,
            self.subsystem_device,
        )
    }

    fn device_id(&self) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{:02x}",
            self.vendor, self.device, SUBSYSTEM_VENDOR_ASUS, self.subsystem_device, self.address
        )
    }
}

/// OpenRGB `is_amd_gpu_i2c_bus`.
fn is_amd_gpu_i2c_bus(name: &str) -> bool {
    AMD_OEM_BUS_PREFIXES
        .iter()
        .any(|prefix| name.starts_with(prefix))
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

/// OpenRGB `TestForAsusAuraGPUController` after the AMD bus check.
fn has_magic(port: &mut dyn Port) -> bool {
    let high = port.read_register(REG_MAGIC_HIGH);
    let low = port.read_register(REG_MAGIC_LOW);

    match (high, low) {
        (Ok(high), Ok(low)) => u16::from_be_bytes([high, low]) == MAGIC,
        _ => false,
    }
}

/// Static mode, then the colour; no apply or save.
fn write_color(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write_register(REG_MODE, MODE_STATIC)?;
    port.write_register(REG_RED, color.r)?;
    port.write_register(REG_GREEN, color.g)?;
    port.write_register(REG_BLUE, color.b)
}

/// The modes OpenRGB's `RGBController_AuraGPU` constructor pushes. The
/// `MODE_FLAG_MANUAL_SAVE` it adds to all but Direct is not ported.
fn aura_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
        ModeInfo::new("Off", u32::from(MODE_OFF)),
        ModeInfo::new("Static", u32::from(MODE_STATIC)).with_per_led_colors(),
        ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors(),
        ModeInfo::new("Flashing", u32::from(MODE_FLASHING)).with_per_led_colors(),
        ModeInfo::new("Spectrum Cycle", u32::from(MODE_SPECTRUM_CYCLE)),
    ]
}

/// The colour registers only (OpenRGB `SetLEDColors`).
fn write_rgb(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write_register(REG_RED, color.r)?;
    port.write_register(REG_GREEN, color.g)?;
    port.write_register(REG_BLUE, color.b)
}

/// OpenRGB `DeviceUpdateMode` for `mode`, plus `DeviceUpdateLEDs` when the
/// mode shows per-LED colours. Neither the apply register nor anything else
/// that could store the mode is written.
fn write_mode(
    port: &mut dyn Port,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> io::Result<()> {
    match u8::try_from(mode.value) {
        // "Direct" is the static mode with the colours written after it
        Ok(MODE_DIRECT) => match colors {
            [color] => write_color(port, *color),
            _ => Err(io::Error::other("the card takes exactly one colour")),
        },
        // No off mode exists: black in static mode
        Ok(MODE_OFF) => {
            write_rgb(port, Rgb::BLACK)?;
            port.write_register(REG_MODE, MODE_STATIC)
        }
        Ok(value) => {
            let color = match (settings.color_mode, colors) {
                (ColorMode::PerLed, [color]) => Some(*color),
                (ColorMode::PerLed, _) => {
                    return Err(io::Error::other("the card takes exactly one colour"));
                }
                _ => None,
            };

            port.write_register(REG_MODE, value)?;

            match color {
                Some(color) => write_rgb(port, color),
                None => Ok(()),
            }
        }
        Err(_) => Err(io::Error::other("unknown mode value")),
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsusAuraGpu)]
}

struct AsusAuraGpu;

impl Driver for AsusAuraGpu {
    fn name(&self) -> &'static str {
        "asus_aura_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<AuraGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for card in CARDS {
            for adapter in adapters
                .iter()
                .filter(|adapter| card.matches(&adapter.info))
            {
                if adapter.info.pci_vendor == AMD_GPU_VEN && !is_amd_gpu_i2c_bus(&adapter.info.name)
                {
                    continue;
                }

                let present = {
                    let mut bus = smbus::lock(&adapter.bus);
                    has_magic(&mut BusPort {
                        bus: &mut bus,
                        address: card.address,
                    })
                };

                if !present {
                    continue;
                }

                if !ctx.claim(format!(
                    "i2c-{}:0x{:02x}",
                    adapter.info.number, card.address
                )) {
                    continue;
                }

                let mut gpu = AuraGpu {
                    info: DeviceInfo {
                        id: id::i2c_pci(&adapter.info, card.address),
                        name: card.name.to_string(),
                        vendor: "ASUS".to_string(),
                        kind: DeviceKind::Gpu,
                        location: format!(
                            "{} ({}), address 0x{:02x}",
                            adapter.info.dev_path.display(),
                            adapter.info.name,
                            card.address
                        ),
                        driver: self.name().to_string(),
                        zones: vec![ZoneInfo::fixed("GPU", 1)],
                    },
                    bus: adapter.bus.clone(),
                    address: card.address,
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
        let (adapter, address) = parse_location(&controller.location)?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        let id = import_id(
            &controller.name,
            &adapter,
            address,
            &smbus::enumerate_adapters(),
        )?;

        Some(DeviceConfig::new(id, controller.name.clone(), colors))
    }
}

/// `(adapter name, address)` of OpenRGB's location. This controller's
/// location is `<adapter> (/dev/i2c-N), address 0xNN`; some OpenRGB
/// versions put `I2C: ` in front, which is accepted too.
fn parse_location(location: &str) -> Option<(String, u8)> {
    let text = location.strip_prefix("I2C: ").unwrap_or(location);
    let adapter_end = text.find(" (/dev/").or_else(|| text.find(", address 0x"))?;
    let adapter = text[..adapter_end]
        .split_whitespace()
        .collect::<Vec<&str>>()
        .join(" ");

    const MARKER: &str = "address 0x";
    let start = text.rfind(MARKER)? + MARKER.len();
    let hex: String = text[start..]
        .chars()
        .take_while(char::is_ascii_hexdigit)
        .collect();

    Some((adapter, u8::from_str_radix(&hex, 16).ok()?))
}

/// The device id of an OpenRGB controller: the PCI ids of the running
/// system's adapter of that name when the card is one of ours, otherwise
/// the ids of the only card with that name and address.
fn import_id(name: &str, adapter: &str, address: u8, adapters: &[AdapterInfo]) -> Option<String> {
    let candidates: Vec<&Card> = CARDS
        .iter()
        .filter(|card| card.name == name && card.address == address)
        .collect();

    if candidates.is_empty() {
        return None;
    }

    if let Some(info) = adapters
        .iter()
        .find(|info| info.name.split_whitespace().eq(adapter.split_whitespace()))
        .filter(|info| candidates.iter().any(|card| card.matches(info)))
    {
        return Some(id::i2c_pci(info, address));
    }

    match candidates.as_slice() {
        [card] => Some(card.device_id()),
        _ => None,
    }
}

/// A detected card.
struct AuraGpu {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
}

impl Device for AuraGpu {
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
            address: self.address,
        };

        write_color(&mut port, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        aura_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = aura_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        write_mode(&mut port, mode, settings, colors).map_err(|err| {
            Error::io(
                format!("setting the {} mode of {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use crate::openrgb;
    use std::collections::HashMap;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        registers: HashMap<u8, u8>,
        writes: Vec<(u8, u8)>,
    }

    impl Port for Fake {
        fn read_register(&mut self, register: u8) -> io::Result<u8> {
            self.registers
                .get(&register)
                .copied()
                .ok_or_else(|| io::Error::other("nak"))
        }

        fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
            self.writes.push((register, value));
            Ok(())
        }
    }

    fn with_magic(high: u8, low: u8) -> Fake {
        Fake {
            registers: HashMap::from([(0x20, high), (0x21, low)]),
            ..Fake::default()
        }
    }

    #[test]
    fn table_matches_openrgb() {
        assert_eq!(CARDS.len(), 74);

        let first = &CARDS[0];
        assert_eq!(first.name, "ASUS ROG STRIX GeForce GTX 1050 Gaming OC");
        assert_eq!(
            (
                first.vendor,
                first.device,
                first.subsystem_device,
                first.address
            ),
            (0x10DE, 0x1C81, 0x85D8, 0x29)
        );

        let amd: Vec<&Card> = CARDS.iter().filter(|c| c.vendor == AMD_GPU_VEN).collect();
        assert_eq!(amd.len(), 17);
        assert!(CARDS[..57].iter().all(|card| card.vendor == NVIDIA_VEN));
        assert_eq!(
            CARDS.last().unwrap().name,
            "ASUS ROG STRIX Radeon RX 5700 XT Gaming OC"
        );
        assert!(CARDS.iter().all(|card| matches!(card.address, 0x29 | 0x2A)));
    }

    #[test]
    fn magic_number_is_checked_and_nothing_is_written() {
        let mut port = with_magic(0x15, 0x89);
        assert!(has_magic(&mut port));
        assert!(port.writes.is_empty());

        assert!(!has_magic(&mut with_magic(0x89, 0x15)));
        assert!(!has_magic(&mut with_magic(0xFF, 0xFF)));
        assert!(!has_magic(&mut Fake::default()));
    }

    #[test]
    fn amd_buses_are_filtered_by_name() {
        assert!(is_amd_gpu_i2c_bus("AMDGPU DM i2c OEM bus"));
        assert!(is_amd_gpu_i2c_bus("AMDGPU i2c bit bus OEM 0x97"));
        assert!(is_amd_gpu_i2c_bus("AMD ADL"));
        assert!(!is_amd_gpu_i2c_bus("AMDGPU DM aux hw bus 0"));
        assert!(!is_amd_gpu_i2c_bus("NVIDIA i2c adapter 1 at 1:00.0"));
    }

    #[test]
    fn colour_write_is_static_mode_then_rgb_without_apply() {
        let mut port = Fake::default();
        write_color(&mut port, Rgb::new(10, 20, 30)).unwrap();

        assert_eq!(
            port.writes,
            vec![(0x07, 1), (0x04, 10), (0x05, 20), (0x06, 30)]
        );
        assert!(port.writes.iter().all(|(register, _)| *register != 0x0E));
    }

    fn run(name: &str, settings_of: impl Fn(&ModeInfo) -> ModeSettings, colors: &[Rgb]) -> Fake {
        let modes = aura_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        let mut port = Fake::default();
        write_mode(
            &mut port,
            &modes[index],
            &settings_of(&modes[index]),
            colors,
        )
        .unwrap();
        port
    }

    #[test]
    fn mode_list_is_consistent_and_matches_openrgb() {
        let modes = aura_modes();
        assert!(check_modes(&modes).is_empty());

        let summary: Vec<(&str, u32, ColorMode)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value, mode.defaults.color_mode))
            .collect();
        assert_eq!(
            summary,
            vec![
                ("Direct", 5, ColorMode::PerLed),
                ("Off", 0, ColorMode::None),
                ("Static", 1, ColorMode::PerLed),
                ("Breathing", 2, ColorMode::PerLed),
                ("Flashing", 3, ColorMode::PerLed),
                ("Spectrum Cycle", 4, ColorMode::None),
            ]
        );
        assert!(modes.iter().all(|mode| !mode.has_speed()
            && !mode.has_brightness()
            && !mode.saves_automatically()));
    }

    #[test]
    fn direct_mode_is_the_colour_write() {
        let port = run("Direct", |mode| mode.defaults.clone(), &[Rgb::new(1, 2, 3)]);
        assert_eq!(
            port.writes,
            vec![(0x07, 1), (0x04, 1), (0x05, 2), (0x06, 3)]
        );
    }

    #[test]
    fn off_writes_black_before_static() {
        let port = run("Off", |mode| mode.defaults.clone(), &[Rgb::new(9, 9, 9)]);
        assert_eq!(
            port.writes,
            vec![(0x04, 0), (0x05, 0), (0x06, 0), (0x07, 1)]
        );
    }

    #[test]
    fn per_led_effects_write_mode_then_colour() {
        let port = run(
            "Breathing",
            |mode| mode.defaults.clone(),
            &[Rgb::new(10, 20, 30)],
        );
        assert_eq!(
            port.writes,
            vec![(0x07, 2), (0x04, 10), (0x05, 20), (0x06, 30)]
        );

        let port = run(
            "Flashing",
            |mode| mode.defaults.clone(),
            &[Rgb::new(1, 1, 1)],
        );
        assert_eq!(port.writes[0], (0x07, 3));
        assert_eq!(port.writes.len(), 4);

        let port = run("Static", |mode| mode.defaults.clone(), &[Rgb::new(1, 1, 1)]);
        assert_eq!(port.writes[0], (0x07, 1));
    }

    #[test]
    fn spectrum_cycle_writes_only_the_mode_and_nothing_is_saved() {
        let port = run(
            "Spectrum Cycle",
            |mode| mode.defaults.clone(),
            &[Rgb::WHITE],
        );
        assert_eq!(port.writes, vec![(0x07, 4)]);

        for name in [
            "Direct",
            "Off",
            "Static",
            "Breathing",
            "Flashing",
            "Spectrum Cycle",
        ] {
            let port = run(name, |mode| mode.defaults.clone(), &[Rgb::WHITE]);
            assert!(port.writes.iter().all(|(register, _)| *register != 0x0E));
        }
    }

    #[test]
    fn effects_reject_a_wrong_colour_count() {
        let modes = aura_modes();
        let mut port = Fake::default();
        let settings = modes[3].defaults.clone();
        assert!(write_mode(&mut port, &modes[3], &settings, &[]).is_err());
    }

    #[test]
    fn parses_locations_with_and_without_prefix() {
        assert_eq!(
            parse_location("NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x2A"),
            Some(("NVIDIA i2c adapter 1 at 1:00.0".to_string(), 0x2A))
        );
        assert_eq!(
            parse_location("I2C: AMDGPU DM i2c OEM bus (/dev/i2c-9), address 0x29"),
            Some(("AMDGPU DM i2c OEM bus".to_string(), 0x29))
        );
        assert_eq!(parse_location("HID: /dev/hidraw3"), None);
    }

    fn adapter(name: &str, vendor: u16, device: u16, subsystem_device: u16) -> AdapterInfo {
        AdapterInfo {
            number: 7,
            name: name.to_string(),
            dev_path: PathBuf::from("/dev/i2c-7"),
            pci_vendor: vendor,
            pci_device: device,
            pci_subsystem_vendor: SUBSYSTEM_VENDOR_ASUS,
            pci_subsystem_device: subsystem_device,
            port_id: 1,
        }
    }

    #[test]
    fn import_prefers_the_running_system() {
        // Three RX 570/580 cards share the Polaris device id; the adapter
        // decides
        let name = "ASUS ROG STRIX Radeon RX 570 Gaming OC";
        let same_name: Vec<&Card> = CARDS.iter().filter(|c| c.name == name).collect();
        assert_eq!(same_name.len(), 2);

        let card = same_name[1];
        let adapters = [adapter(
            "AMDGPU DM i2c OEM bus",
            card.vendor,
            card.device,
            card.subsystem_device,
        )];
        let id = import_id(name, "AMDGPU DM i2c OEM bus", 0x29, &adapters).unwrap();
        assert_eq!(id, format!("i2c-pci:{}:0x29", adapters[0].pci_ids()));

        assert_eq!(import_id(name, "elsewhere", 0x29, &[]), None);
        assert_eq!(import_id("Not a card", "x", 0x29, &[]), None);
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let profile = r#"{"controllers":[{
            "name":"ASUS ROG STRIX GeForce GTX 1050 Gaming OC",
            "location":"NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x29",
            "active_mode":0,"modes":[{"name":"Direct"}],"colors":[16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let config = AsusAuraGpu.import_openrgb(&controllers[0]).unwrap();

        assert_eq!(config.colors, vec![Rgb::new(0, 0, 255)]);
        assert_eq!(config.id, "i2c-pci:10de:1c81:1043:85d8:0x29");
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The Device is bound to a real SMBus handle, so this exercises the
        // two register sequences it sends: set_mode's `write_mode` and
        // set_colors' `write_color`. The latter is stateless and starts with
        // the static mode register, which replaces any running effect.
        let colors = [Rgb::new(4, 5, 6)];
        for name in ["Breathing", "Flashing", "Spectrum Cycle", "Off"] {
            let mut port = run(name, |mode| mode.defaults.clone(), &colors);
            let before = port.writes.len();
            write_color(&mut port, colors[0]).unwrap();

            let mut fresh = Fake::default();
            write_color(&mut fresh, colors[0]).unwrap();
            assert_eq!(port.writes[before..], fresh.writes[..], "{name}");
            assert_eq!(fresh.writes[0], (0x07, 1));
        }
    }
}
