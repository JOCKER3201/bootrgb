// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//!
//! Lighting modes ([`Device::modes`] and [`Device::set_mode`]) are
//! OpenRGB's `RGBController_GalaxGPUv1` and `RGBController_GalaxGPUv2`
//! lists; none of them has a zone-specific mode:
//!
//! - V1: Direct, Breathing, Rainbow, Cycle Breathing. A mode is selected by
//!   the register pair 0x05/0x06, the per-LED colour modes then write the
//!   colour to registers 0x02-0x04.
//! - V2: Direct, Breathing, Rainbow, External Sync, Off. `DeviceUpdateMode`
//!   writes sync (0x27), mode (0x30), speed (0x21 and 0x22 alike) and
//!   brightness (0x2D) for every mode, so modes without a speed or
//!   brightness setting write 0 (the dark "Off" included); then per-LED
//!   modes write the colour. Direct is the static mode like in
//!   [`Device::set_colors`]: it leaves the speed registers alone and takes
//!   its brightness from the settings (3 unless changed).
//!
//! Deviations from OpenRGB's initial settings (detection stores no mode
//! state and the lists never do I/O): OpenRGB reads the active V2 mode's
//! brightness and speed from the card and leaves the others at 0, which is
//! outside its own brightness range 1-3; here every V2 mode starts at the
//! brightest setting 3, like [`Device::set_colors`], and speed 0. OpenRGB's
//! `MODE_FLAG_MANUAL_SAVE` is not offered: the save register is never
//! written, so no V2 mode is stored in the card's memory.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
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
const V1_BREATHING_1: u8 = 0x04;
const V1_BREATHING_2: u8 = 0x00;
const V1_RAINBOW_1: u8 = 0x84;
const V1_RAINBOW_2: u8 = 0x02;
const V1_CYCLE_BREATHING_1: u8 = 0x84;
const V1_CYCLE_BREATHING_2: u8 = 0x40;

// OpenRGB mode values of the V1 modes
const V1_MODE_DIRECT: u32 = 1;
const V1_MODE_BREATHING: u32 = 2;
const V1_MODE_RAINBOW: u32 = 3;
const V1_MODE_CYCLE_BREATHING: u32 = 4;

// V2
const V2_REG_SPEED_A: u8 = 0x21;
const V2_REG_SPEED_B: u8 = 0x22;
const V2_REG_SYNC: u8 = 0x27;
const V2_REG_BRIGHTNESS: u8 = 0x2D;
const V2_REG_MODE: u8 = 0x30;
const V2_SYNC_OFF: u8 = 0x00;
const V2_SYNC_ON: u8 = 0x01;
const V2_MODE_STATIC: u8 = 0x01;
const V2_MODE_BREATHING: u8 = 0x02;
const V2_MODE_RAINBOW: u8 = 0x16;
const V2_MODE_OFF: u8 = 0x19;
const V2_BRIGHTNESS_MIN: u32 = 0x01;
const V2_BRIGHTNESS_MAX: u8 = 0x03;
const V2_SPEED_MIN: u32 = 0x00;
const V2_SPEED_MAX: u32 = 0x09;

// OpenRGB mode values of the V2 modes
const V2_MODE_ID_DIRECT: u32 = 0;
const V2_MODE_ID_BREATHING: u32 = 1;
const V2_MODE_ID_RAINBOW: u32 = 2;
const V2_MODE_ID_SYNC: u32 = 3;
const V2_MODE_ID_OFF: u32 = 4;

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

/// OpenRGB's `RGBController_GalaxGPUv1` mode list.
fn v1_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", V1_MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Breathing", V1_MODE_BREATHING).with_per_led_colors(),
        ModeInfo::new("Rainbow", V1_MODE_RAINBOW),
        ModeInfo::new("Cycle Breathing", V1_MODE_CYCLE_BREATHING),
    ]
}

/// OpenRGB's `RGBController_GalaxGPUv2` mode list. OpenRGB's initial
/// brightness is 0, outside its range, and the card's own value is read
/// after construction; the initial brightness here is the maximum.
fn v2_modes() -> Vec<ModeInfo> {
    let brightness = u32::from(V2_BRIGHTNESS_MAX);

    vec![
        ModeInfo::new("Direct", V2_MODE_ID_DIRECT)
            .with_speed(0, 0, 0)
            .with_brightness(V2_BRIGHTNESS_MIN, brightness, brightness)
            .with_per_led_colors(),
        ModeInfo::new("Breathing", V2_MODE_ID_BREATHING)
            .with_speed(V2_SPEED_MIN, V2_SPEED_MAX, 0)
            .with_brightness(V2_BRIGHTNESS_MIN, brightness, brightness)
            .with_per_led_colors(),
        ModeInfo::new("Rainbow", V2_MODE_ID_RAINBOW)
            .with_speed(V2_SPEED_MIN, V2_SPEED_MAX, 0)
            .with_brightness(V2_BRIGHTNESS_MIN, brightness, brightness),
        ModeInfo::new("External Sync", V2_MODE_ID_SYNC),
        ModeInfo::new("Off", V2_MODE_ID_OFF),
    ]
}

/// OpenRGB `GalaxGPUv1Controller::SetMode`: the register pair of a mode.
fn write_v1_mode(port: &mut dyn Port, value: u32) -> io::Result<()> {
    let (first, second) = match value {
        V1_MODE_DIRECT => (V1_STATIC_1, V1_STATIC_2),
        V1_MODE_BREATHING => (V1_BREATHING_1, V1_BREATHING_2),
        V1_MODE_RAINBOW => (V1_RAINBOW_1, V1_RAINBOW_2),
        V1_MODE_CYCLE_BREATHING => (V1_CYCLE_BREATHING_1, V1_CYCLE_BREATHING_2),
        _ => return Ok(()),
    };

    port.write(V1_REG_MODE_1, first)?;
    port.write(V1_REG_MODE_2, second)
}

/// OpenRGB `RGBController_GalaxGPUv2::DeviceUpdateMode`: sync, mode, speed
/// and brightness. The Direct mode is the static mode of
/// [`write_v2`] and leaves the speed registers alone.
fn write_v2_mode(port: &mut dyn Port, mode: &ModeInfo, settings: &ModeSettings) -> io::Result<()> {
    let (sync, value) = match mode.value {
        V2_MODE_ID_BREATHING => (V2_SYNC_OFF, V2_MODE_BREATHING),
        V2_MODE_ID_RAINBOW => (V2_SYNC_OFF, V2_MODE_RAINBOW),
        V2_MODE_ID_SYNC => (V2_SYNC_ON, V2_MODE_STATIC),
        V2_MODE_ID_OFF => (V2_SYNC_OFF, V2_MODE_OFF),
        _ => (V2_SYNC_OFF, V2_MODE_STATIC),
    };

    port.write(V2_REG_SYNC, sync)?;
    port.write(V2_REG_MODE, value)?;

    if mode.value != V2_MODE_ID_DIRECT {
        // OpenRGB `SetSpeed` copies the value to both registers
        port.write(V2_REG_SPEED_A, settings.speed as u8)?;
        port.write(V2_REG_SPEED_B, settings.speed as u8)?;
    }

    port.write(V2_REG_BRIGHTNESS, settings.brightness as u8)
}

/// OpenRGB's `DeviceUpdateMode`, followed by `DeviceUpdateLEDs` when the
/// mode shows a colour of its own per LED (`color`).
fn write_mode(
    port: &mut dyn Port,
    version: Version,
    mode: &ModeInfo,
    settings: &ModeSettings,
    color: Option<Rgb>,
) -> io::Result<()> {
    match version {
        Version::V1 => write_v1_mode(port, mode.value)?,
        Version::V2 => write_v2_mode(port, mode, settings)?,
    }

    match color {
        Some(color) => write_rgb(port, color),
        None => Ok(()),
    }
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

    fn modes(&self) -> Vec<ModeInfo> {
        match self.version {
            Version::V1 => v1_modes(),
            Version::V2 => v2_modes(),
        }
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = self.modes();
        let mode = modes.get(index).ok_or_else(|| {
            Error::unsupported(format!("{} has no mode number {index}", self.info.name))
        })?;

        // The colour of a per-LED mode; every card has exactly one LED
        let color = if settings.color_mode == ColorMode::PerLed {
            let [color] = colors else {
                return Err(Error::protocol(format!(
                    "{} takes one colour, got {}",
                    self.info.name,
                    colors.len()
                )));
            };
            Some(*color)
        } else {
            None
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        write_mode(&mut port, self.version, mode, settings, color).map_err(|err| {
            Error::io(
                format!("setting mode {} of {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice, ModeFlags};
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

    fn settings_of(mode: &ModeInfo, speed: u32, brightness: u32) -> ModeSettings {
        let mut choice = ModeChoice::new(mode.name.clone());
        choice.speed = Some(speed);
        choice.brightness = Some(brightness);
        mode.settings(&choice)
    }

    fn v2_writes(name: &str, speed: u32, brightness: u32) -> Vec<(u8, u8)> {
        let modes = v2_modes();
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let mut fake = Fake::default();
        write_v2_mode(&mut fake, mode, &settings_of(mode, speed, brightness)).unwrap();
        fake.writes
    }

    #[test]
    fn mode_lists_are_consistent() {
        assert!(check_modes(&v1_modes()).is_empty());
        assert!(check_modes(&v2_modes()).is_empty());

        let names = |modes: Vec<ModeInfo>| -> Vec<String> {
            modes.into_iter().map(|mode| mode.name).collect()
        };
        assert_eq!(
            names(v1_modes()),
            ["Direct", "Breathing", "Rainbow", "Cycle Breathing"]
        );
        assert_eq!(
            names(v2_modes()),
            ["Direct", "Breathing", "Rainbow", "External Sync", "Off"]
        );

        // Nothing is stored in the card, so no mode carries a save flag
        for mode in v1_modes().into_iter().chain(v2_modes()) {
            assert!(!mode.saves_automatically(), "{}", mode.name);
        }
    }

    #[test]
    fn mode_values_and_ranges_follow_openrgb() {
        let values: Vec<u32> = v1_modes().iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 2, 3, 4]);
        assert!(v1_modes()[1].has(ModeFlags::PER_LED_COLOR));
        assert!(!v1_modes()[2].has(ModeFlags::PER_LED_COLOR));

        let modes = v2_modes();
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 3, 4]);

        let breathing = &modes[1];
        assert!(breathing.has_speed() && breathing.has_brightness());
        assert_eq!((breathing.speed_min, breathing.speed_max), (0, 9));
        assert_eq!((breathing.brightness_min, breathing.brightness_max), (1, 3));
        assert_eq!(breathing.defaults.color_mode, ColorMode::PerLed);

        let rainbow = &modes[2];
        assert_eq!(rainbow.defaults.color_mode, ColorMode::None);
        assert!(!rainbow.has(ModeFlags::PER_LED_COLOR));

        assert!(!modes[3].has_speed() && !modes[3].has_brightness());
        assert!(!modes[4].has_speed() && !modes[4].has_brightness());
    }

    #[test]
    fn v1_mode_registers() {
        let expected = [
            (1, [(0x05, 0x00), (0x06, 0x01)]),
            (2, [(0x05, 0x04), (0x06, 0x00)]),
            (3, [(0x05, 0x84), (0x06, 0x02)]),
            (4, [(0x05, 0x84), (0x06, 0x40)]),
        ];

        for (value, writes) in expected {
            let mut fake = Fake::default();
            write_v1_mode(&mut fake, value).unwrap();
            assert_eq!(fake.writes, writes, "mode {value}");
        }

        let mut fake = Fake::default();
        write_v1_mode(&mut fake, 9).unwrap();
        assert!(fake.writes.is_empty());
    }

    #[test]
    fn v2_direct_matches_set_colors() {
        let modes = v2_modes();
        let direct = &modes[0];
        let settings = direct.settings(&ModeChoice::new("Direct"));
        assert_eq!(settings.brightness, 3);

        let mut fake = Fake::default();
        write_v2_mode(&mut fake, direct, &settings).unwrap();
        write_rgb(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        let mut reference = Fake::default();
        write_v2(&mut reference, Rgb::new(0x11, 0x22, 0x33)).unwrap();
        assert_eq!(fake.writes, reference.writes);
    }

    #[test]
    fn v2_breathing_sends_speed_and_brightness() {
        assert_eq!(
            v2_writes("Breathing", 5, 2),
            [
                (0x27, 0x00),
                (0x30, 0x02),
                (0x21, 0x05),
                (0x22, 0x05),
                (0x2D, 0x02),
            ]
        );
        // Values outside the ranges are clamped before they get here
        assert_eq!(v2_writes("Breathing", 99, 0)[2], (0x21, 0x09));
        assert_eq!(v2_writes("Breathing", 99, 0)[4], (0x2D, 0x01));
    }

    #[test]
    fn v2_rainbow_sync_and_off() {
        assert_eq!(
            v2_writes("Rainbow", 9, 3),
            [
                (0x27, 0x00),
                (0x30, 0x16),
                (0x21, 0x09),
                (0x22, 0x09),
                (0x2D, 0x03),
            ]
        );
        // Like OpenRGB, modes without settings write 0 for speed and brightness
        assert_eq!(
            v2_writes("External Sync", 0, 0),
            [
                (0x27, 0x01),
                (0x30, 0x01),
                (0x21, 0x00),
                (0x22, 0x00),
                (0x2D, 0x00),
            ]
        );
        assert_eq!(
            v2_writes("Off", 0, 0),
            [
                (0x27, 0x00),
                (0x30, 0x19),
                (0x21, 0x00),
                (0x22, 0x00),
                (0x2D, 0x00),
            ]
        );
    }

    #[test]
    fn per_led_modes_send_the_colour_after_the_mode() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        let modes = v1_modes();
        let mut fake = Fake::default();
        let settings = modes[1].defaults.clone();
        write_mode(&mut fake, Version::V1, &modes[1], &settings, Some(color)).unwrap();
        assert_eq!(
            fake.writes,
            [
                (0x05, 0x04),
                (0x06, 0x00),
                (0x02, 0x11),
                (0x03, 0x22),
                (0x04, 0x33)
            ]
        );

        // Rainbow shows no colour of its own
        let mut fake = Fake::default();
        let settings = modes[2].defaults.clone();
        write_mode(&mut fake, Version::V1, &modes[2], &settings, None).unwrap();
        assert_eq!(fake.writes, [(0x05, 0x84), (0x06, 0x02)]);

        let modes = v2_modes();
        let mut fake = Fake::default();
        let settings = settings_of(&modes[1], 4, 1);
        write_mode(&mut fake, Version::V2, &modes[1], &settings, Some(color)).unwrap();
        assert_eq!(
            fake.writes,
            [
                (0x27, 0x00),
                (0x30, 0x02),
                (0x21, 0x04),
                (0x22, 0x04),
                (0x2D, 0x01),
                (0x02, 0x11),
                (0x03, 0x22),
                (0x04, 0x33),
            ]
        );
    }

    /// `GalaxCard` has no mock seam (it owns an I2C bus), so this checks the
    /// register sequences `set_mode` and `set_colors` are built from. The
    /// card keeps no host-side state: `set_colors` always re-selects the
    /// static mode.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        for (version, name) in [
            (Version::V1, "Cycle Breathing"),
            (Version::V1, "Breathing"),
            (Version::V2, "Rainbow"),
            (Version::V2, "Breathing"),
            (Version::V2, "Off"),
            (Version::V2, "External Sync"),
        ] {
            let modes = match version {
                Version::V1 => v1_modes(),
                Version::V2 => v2_modes(),
            };
            let mode = &modes[find_mode(&modes, name).unwrap()];
            let write_colors = |fake: &mut Fake| match version {
                Version::V1 => write_v1(fake, color),
                Version::V2 => write_v2(fake, color),
            };

            let mut fresh = Fake::default();
            write_colors(&mut fresh).unwrap();

            let mut fake = Fake::default();
            write_mode(&mut fake, version, mode, &mode.defaults, None).unwrap();
            fake.writes.clear();
            write_colors(&mut fake).unwrap();

            assert_eq!(fake.writes, fresh.writes, "{version:?} {name}");
        }

        // The colour path starts with the static mode switch
        let mut fake = Fake::default();
        write_v1(&mut fake, color).unwrap();
        assert_eq!(&fake.writes[..2], [(0x05, 0x00), (0x06, 0x01)]);
        let mut fake = Fake::default();
        write_v2(&mut fake, color).unwrap();
        assert_eq!(
            &fake.writes[..3],
            [(0x27, 0x00), (0x30, 0x01), (0x2D, 0x03)]
        );
    }

    #[test]
    fn mode_writes_never_save() {
        for name in ["Direct", "Breathing", "Rainbow", "External Sync", "Off"] {
            assert!(v2_writes(name, 1, 1)
                .iter()
                .all(|&(register, _)| register != 0x40));
        }
    }

    #[test]
    fn a_failed_mode_write_stops_the_sequence() {
        let modes = v2_modes();
        let mode = &modes[1];
        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };

        assert!(write_v2_mode(&mut fake, mode, &mode.defaults).is_err());
        assert_eq!(fake.writes.len(), 2);
    }
}
