// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! Lighting modes (OpenRGB `RGBController_SapphireNitroGlowV1` and `V3`):
//! - V1 has Sapphire Blue, Rainbow Wave, PCB Temperature, Fan Speed, Static
//!   and Off. Every mode writes its number to register 0x00 and its
//!   brightness to register 0x01 (0 brightest, 2 dimmest, as the controller
//!   counts); Static then writes its colour.
//! - V3 has Static (custom), Rainbow Wave, Runway, Spectrum Cycle, Serial,
//!   External Control and Off. Every mode but External Control clears the
//!   external-control register 0x0F first; the animated ones write their
//!   speed register (0x15 Rainbow, 0x11 Runway, 0x13 Spectrum Cycle, 0x16
//!   Serial) before the mode register 0x10; Off writes black before mode 7;
//!   External Control only sets register 0x0F to 1.
//!
//! OpenRGB reads the animation speeds from the V3 card when it builds the
//! modes; the mode list here never does I/O, so the speeds start in the
//! middle of their range. Static writes the mode and then the colour, as
//! OpenRGB does for a per-LED mode.
//!
//! The cards have a single LED each, so every card is one zone with one
//! LED. No save or flash command exists in either protocol and none is sent.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ModeInfo, ModeSettings};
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
const V3_REG_RUNWAY_SPEED: u8 = 0x11;
const V3_REG_COLOR_CYCLE_SPEED: u8 = 0x13;
const V3_REG_RAINBOW_SPEED: u8 = 0x15;
const V3_REG_SERIAL_SPEED: u8 = 0x16;
const V3_MODE_RAINBOW: u32 = 0x00;
const V3_MODE_RUNWAY: u32 = 0x01;
const V3_MODE_COLOR_CYCLE: u32 = 0x02;
const V3_MODE_SERIAL: u32 = 0x03;
const V3_MODE_OFF: u32 = 0x07;
const V3_MODE_EXTERNAL_CONTROL: u32 = 0xFF;

const V1_MODE_SAPPHIRE_BLUE: u32 = 0x00;
const V1_MODE_RAINBOW: u32 = 0x01;
const V1_MODE_BOARD_TEMPERATURE: u32 = 0x02;
const V1_MODE_FAN_SPEED: u32 = 0x03;
const V1_MODE_OFF: u32 = 0x05;
/// `SAPPHITE_NITRO_GLOW_V1_BRIGHTNESS_MIN`: 2 is the dimmest setting.
const V1_BRIGHTNESS_DIMMEST: u32 = 0x02;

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

/// The modes of `RGBController_SapphireNitroGlowV1` / `V3`, in OpenRGB's
/// order.
fn nitro_modes(version: Version) -> Vec<ModeInfo> {
    match version {
        Version::V1 => {
            let brightness = |name: &str, value: u32| {
                ModeInfo::new(name, value).with_brightness(
                    V1_BRIGHTNESS_DIMMEST,
                    u32::from(V1_BRIGHTNESS_FULL),
                    u32::from(V1_BRIGHTNESS_FULL),
                )
            };

            vec![
                brightness("Sapphire Blue", V1_MODE_SAPPHIRE_BLUE),
                brightness("Rainbow Wave", V1_MODE_RAINBOW),
                brightness("PCB Temperature", V1_MODE_BOARD_TEMPERATURE),
                brightness("Fan Speed", V1_MODE_FAN_SPEED),
                brightness("Static", u32::from(V1_MODE_CUSTOM)).with_per_led_colors(),
                ModeInfo::new("Off", V1_MODE_OFF),
            ]
        }
        Version::V3 => vec![
            ModeInfo::new("Static", u32::from(V3_MODE_CUSTOM)).with_per_led_colors(),
            ModeInfo::new("Rainbow Wave", V3_MODE_RAINBOW).with_speed(10, 250, 130),
            ModeInfo::new("Runway", V3_MODE_RUNWAY).with_speed(5, 50, 28),
            ModeInfo::new("Spectrum Cycle", V3_MODE_COLOR_CYCLE).with_speed(30, 1, 15),
            ModeInfo::new("Serial", V3_MODE_SERIAL).with_speed(255, 5, 130),
            ModeInfo::new("External Control", V3_MODE_EXTERNAL_CONTROL),
            ModeInfo::new("Off", V3_MODE_OFF),
        ],
    }
}

/// OpenRGB `DeviceUpdateMode()` (plus `DeviceUpdateLEDs()` for Static): the
/// register writes that start `mode`, in order.
fn mode_writes(
    version: Version,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<(u8, u8)> {
    let color = colors.first().copied().unwrap_or(Rgb::BLACK);

    match version {
        Version::V1 => {
            let mut writes = vec![
                (V1_REG_MODE, mode.value as u8),
                (V1_REG_BRIGHTNESS, settings.brightness as u8),
            ];

            if mode.value == u32::from(V1_MODE_CUSTOM) {
                writes.extend([
                    (V1_REG_RED, color.r),
                    (V1_REG_GREEN, color.g),
                    (V1_REG_BLUE, color.b),
                ]);
            }

            writes
        }
        Version::V3 => {
            let speed_register = match mode.value {
                V3_MODE_RAINBOW => Some(V3_REG_RAINBOW_SPEED),
                V3_MODE_RUNWAY => Some(V3_REG_RUNWAY_SPEED),
                V3_MODE_COLOR_CYCLE => Some(V3_REG_COLOR_CYCLE_SPEED),
                V3_MODE_SERIAL => Some(V3_REG_SERIAL_SPEED),
                _ => None,
            };

            match mode.value {
                V3_MODE_EXTERNAL_CONTROL => vec![(V3_REG_EXTERNAL_CONTROL, 1)],
                V3_MODE_OFF => vec![
                    (V3_REG_EXTERNAL_CONTROL, 0),
                    (V3_REG_RED, 0),
                    (V3_REG_GREEN, 0),
                    (V3_REG_BLUE, 0),
                    (V3_REG_MODE, mode.value as u8),
                ],
                _ => {
                    let mut writes = vec![(V3_REG_EXTERNAL_CONTROL, 0)];

                    if let Some(register) = speed_register {
                        writes.push((register, settings.speed as u8));
                    }

                    writes.push((V3_REG_MODE, mode.value as u8));

                    if mode.value == u32::from(V3_MODE_CUSTOM) {
                        writes.extend([
                            (V3_REG_RED, color.r),
                            (V3_REG_GREEN, color.g),
                            (V3_REG_BLUE, color.b),
                        ]);
                    }

                    writes
                }
            }
        }
    }
}

fn write_mode(
    port: &mut dyn Port,
    version: Version,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> io::Result<()> {
    for (register, value) in mode_writes(version, mode, settings, colors) {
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

    fn modes(&self) -> Vec<ModeInfo> {
        nitro_modes(self.version)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = self.modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if colors.len() != 1 {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.version.address(),
        };

        write_mode(&mut port, self.version, mode, settings, colors).map_err(|err| {
            Error::io(
                format!("setting mode {} on {}", mode.name, self.info.name),
                err,
            )
        })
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
    use crate::mode::{check_modes, find_mode, ModeChoice};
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

    /// The card is not built in tests (it needs a locked `Bus`), so this
    /// runs what `set_mode` and `set_colors` run, `write_mode` and
    /// `write_static`, on one port. The card keeps no host-side state: the
    /// colour path writes the custom mode register (and clears the V3
    /// external-control register) itself.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(9, 8, 7);

        for version in [Version::V1, Version::V3] {
            let mut fresh = Fake::default();
            write_static(&mut fresh, version, color).unwrap();

            for mode in nitro_modes(version)
                .iter()
                .filter(|mode| !mode.name.eq_ignore_ascii_case("Static"))
            {
                let mut fake = Fake::default();
                write_mode(&mut fake, version, mode, &mode.defaults, &[Rgb::WHITE]).unwrap();
                let before = fake.writes.len();

                write_static(&mut fake, version, color).unwrap();
                assert_eq!(
                    fake.writes[before..],
                    fresh.writes[..],
                    "{version:?} after {}",
                    mode.name
                );
            }

            // The custom mode register is part of the colour path
            let mode_register = match version {
                Version::V1 => (V1_REG_MODE, V1_MODE_CUSTOM),
                Version::V3 => (V3_REG_MODE, V3_MODE_CUSTOM),
            };
            assert!(fresh.writes.contains(&mode_register));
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

    /// The writes of the mode `choice` names.
    fn writes_for(version: Version, choice: &ModeChoice, colors: &[Rgb]) -> Vec<(u8, u8)> {
        let modes = nitro_modes(version);
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(choice);
        let mut port = Fake::default();

        write_mode(&mut port, version, &modes[index], &settings, colors).unwrap();
        port.writes
    }

    #[test]
    fn mode_lists_are_consistent_and_match_openrgb() {
        let v1 = nitro_modes(Version::V1);
        let v3 = nitro_modes(Version::V3);

        assert!(check_modes(&v1).is_empty());
        assert!(check_modes(&v3).is_empty());
        assert_eq!(
            v1.iter().map(|m| m.name.as_str()).collect::<Vec<_>>(),
            [
                "Sapphire Blue",
                "Rainbow Wave",
                "PCB Temperature",
                "Fan Speed",
                "Static",
                "Off"
            ]
        );
        assert_eq!(
            v3.iter()
                .map(|m| (m.name.as_str(), m.value))
                .collect::<Vec<_>>(),
            [
                ("Static", 0x06),
                ("Rainbow Wave", 0x00),
                ("Runway", 0x01),
                ("Spectrum Cycle", 0x02),
                ("Serial", 0x03),
                ("External Control", 0xFF),
                ("Off", 0x07)
            ]
        );

        // V1 counts brightness down: 0 is the brightest
        assert_eq!((v1[0].brightness_min, v1[0].brightness_max), (2, 0));
        assert_eq!(v1[0].defaults.brightness, 0);
        assert!(!v1[5].has_brightness());
        assert_eq!((v3[1].speed_min, v3[1].speed_max), (10, 250));
        assert_eq!((v3[2].speed_min, v3[2].speed_max), (5, 50));
        assert_eq!((v3[3].speed_min, v3[3].speed_max), (30, 1));
        assert_eq!((v3[4].speed_min, v3[4].speed_max), (255, 5));
        assert!(v3.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn v1_modes_write_mode_and_brightness() {
        let choice = ModeChoice {
            brightness: Some(1),
            ..ModeChoice::new("Rainbow Wave")
        };
        assert_eq!(
            writes_for(Version::V1, &choice, &[Rgb::WHITE]),
            [(0x00, 0x01), (0x01, 0x01)]
        );

        // Off has no brightness: OpenRGB still writes its (zero) value
        assert_eq!(
            writes_for(Version::V1, &ModeChoice::new("Off"), &[Rgb::WHITE]),
            [(0x00, 0x05), (0x01, 0x00)]
        );
    }

    #[test]
    fn v1_static_adds_the_colour() {
        let choice = ModeChoice {
            brightness: Some(2),
            ..ModeChoice::new("Static")
        };
        assert_eq!(
            writes_for(Version::V1, &choice, &[Rgb::new(1, 2, 3)]),
            [(0x00, 0x04), (0x01, 0x02), (0x03, 1), (0x04, 2), (0x05, 3)]
        );
    }

    #[test]
    fn v3_animations_write_speed_before_the_mode() {
        let speed = |name: &str, value: u32| {
            writes_for(
                Version::V3,
                &ModeChoice {
                    speed: Some(value),
                    ..ModeChoice::new(name)
                },
                &[Rgb::WHITE],
            )
        };

        assert_eq!(
            speed("Rainbow Wave", 100),
            [(0x0F, 0), (0x15, 100), (0x10, 0x00)]
        );
        assert_eq!(speed("Runway", 20), [(0x0F, 0), (0x11, 20), (0x10, 0x01)]);
        assert_eq!(
            speed("Spectrum Cycle", 3),
            [(0x0F, 0), (0x13, 3), (0x10, 0x02)]
        );
        assert_eq!(speed("Serial", 200), [(0x0F, 0), (0x16, 200), (0x10, 0x03)]);
        // Out-of-range speeds are clamped by the mode settings
        assert_eq!(speed("Runway", 255)[1], (0x11, 50));
    }

    #[test]
    fn v3_static_off_and_external_control() {
        assert_eq!(
            writes_for(
                Version::V3,
                &ModeChoice::new("Static"),
                &[Rgb::new(10, 20, 30)]
            ),
            [(0x0F, 0), (0x10, 0x06), (0x1A, 10), (0x1B, 20), (0x1C, 30)]
        );
        assert_eq!(
            writes_for(Version::V3, &ModeChoice::new("Off"), &[Rgb::WHITE]),
            [(0x0F, 0), (0x1A, 0), (0x1B, 0), (0x1C, 0), (0x10, 0x07)]
        );
        assert_eq!(
            writes_for(
                Version::V3,
                &ModeChoice::new("External Control"),
                &[Rgb::WHITE]
            ),
            [(0x0F, 1)]
        );
    }

    #[test]
    fn mode_write_errors_stop_the_sequence() {
        let modes = nitro_modes(Version::V3);
        let settings = modes[1].settings(&ModeChoice::new("Rainbow Wave"));
        let mut port = Fake {
            fail_at: Some(1),
            ..Fake::default()
        };

        assert!(write_mode(&mut port, Version::V3, &modes[1], &settings, &[Rgb::WHITE]).is_err());
        assert_eq!(port.writes, [(0x0F, 0)]);
    }
}
