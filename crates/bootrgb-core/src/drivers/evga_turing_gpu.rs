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
//!
//! Lighting modes: the five of OpenRGB's `RGBController_EVGAGPUv2` (Off,
//! Direct, Spectrum Cycle, Breathing, Flashing), each sent as
//! `EVGAGPUv2Controller::SetMode` does (same unlock/lock handshake around
//! it). OpenRGB's initial mode colours are read from the card; bootrgb
//! lists one white colour, as `modes()` never does I/O. "Direct" is the
//! Static sequence of [`Device::set_colors`] with the chosen brightness.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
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

const REG_COLOR_B_RED: u8 = 0x70;
const REG_A_TO_B_SPEED: u8 = 0x62;
const REG_B_TO_A_SPEED: u8 = 0x64;
const REG_COLOR_A_ONTIME: u8 = 0x66;
const REG_COLOR_B_ONTIME: u8 = 0x68;
const REG_COLOR_B_UN: u8 = 0x74;

/// Hardware values written to [`REG_MODE`] (`EVGA_GPU_V2_MODE_*`).
const MODE_OFF: u8 = 0x00;
const MODE_STATIC: u8 = 0x01;
const MODE_RAINBOW: u8 = 0x0F;
const MODE_BREATHING: u8 = 0x22;

/// OpenRGB's mode values (`EVGA_GPU_V2_RGB_MODE_*`).
const RGB_MODE_OFF: u32 = 0x00;
const RGB_MODE_STATIC: u32 = 0x01;
const RGB_MODE_RAINBOW: u32 = 0x02;
const RGB_MODE_BREATHING: u32 = 0x03;
const RGB_MODE_PULSE: u32 = 0x04;

/// OpenRGB `EVGA_GPU_V2_BRIGHTNESS_*` (percent).
const BRIGHTNESS_MIN: u32 = 0x01;
const BRIGHTNESS_MAX: u32 = 0x64;
const BRIGHTNESS_FULL: u8 = 0x64;

/// OpenRGB `EVGA_GPU_V2_SPEED_*`; the controller multiplies by
/// `SPEED_MULTIPLIER`.
const SPEED_BREATHING_SLOWEST: u32 = 0x7D;
const SPEED_BREATHING_NORMAL: u32 = 0x4B;
const SPEED_BREATHING_FASTEST: u32 = 0x19;
const SPEED_PULSE_SLOWEST: u32 = 0xFA;
const SPEED_PULSE_NORMAL: u32 = 0x96;
const SPEED_PULSE_FASTEST: u32 = 0x32;
const SPEED_MULTIPLIER: u32 = 10;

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

/// One effect as `EVGAGPUv2Controller::SetMode` sends it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Effect {
    Off,
    Static {
        color: Rgb,
        brightness: u8,
    },
    Rainbow {
        brightness: u8,
    },
    /// `Breathing` rises and falls over `speed`; `Pulse` (Flashing)
    /// switches instantly.
    Breathing {
        pulse: bool,
        color_a: Rgb,
        color_b: Rgb,
        speed: u16,
        brightness: u8,
    },
}

/// `SendColor`: red, green, blue and brightness from `register` on.
fn color_writes(register: u8, color: Rgb, brightness: u8) -> [(u8, u8); 4] {
    [
        (register, color.r),
        (register + 1, color.g),
        (register + 2, color.b),
        (register + 3, brightness),
    ]
}

/// The register writes between unlock and lock for `effect`, in OpenRGB's
/// order.
fn effect_writes(effect: Effect) -> Vec<(u8, u8)> {
    match effect {
        Effect::Off => vec![(REG_MODE, MODE_OFF)],
        Effect::Static { color, brightness } => {
            let mut writes = vec![(REG_MODE, MODE_STATIC)];
            writes.extend(color_writes(REG_COLOR_A_RED, color, brightness));
            writes
        }
        Effect::Rainbow { brightness } => vec![
            (REG_MODE, MODE_RAINBOW),
            // SendBrightness: the brightness byte of colour A
            (REG_COLOR_A_RED + 3, brightness),
            (0x19, 0x11),
        ],
        Effect::Breathing {
            pulse,
            color_a,
            color_b,
            speed,
            brightness,
        } => {
            let mut writes = vec![(REG_MODE, MODE_BREATHING)];
            writes.extend(color_writes(REG_COLOR_A_RED, color_a, brightness));
            writes.extend(color_writes(REG_COLOR_B_RED, color_b, brightness));

            // `SendSpeed(speed, speed, rise, rise, rise)`: Flashing has
            // instant rise and fall times
            let on_time = speed.to_le_bytes();
            let rise = if pulse { [0, 0] } else { on_time };

            for (register, bytes) in [
                (REG_COLOR_B_UN, rise),
                (REG_B_TO_A_SPEED, rise),
                (REG_COLOR_B_ONTIME, on_time),
                (REG_A_TO_B_SPEED, rise),
                (REG_COLOR_A_ONTIME, on_time),
            ] {
                writes.push((register, bytes[0]));
                writes.push((register + 1, bytes[1]));
            }

            writes.extend([(0x61, 0x01), (0x6A, 0x00), (0x6B, 0x00)]);
            writes
        }
    }
}

/// `EVGAGPUv2Controller::SetMode` with the lock handshake around it. The
/// lock sequence is sent even when a write failed, so the controller does
/// not stay unlocked; the first error is returned.
fn write_effect(port: &mut dyn Port, effect: Effect) -> io::Result<()> {
    let mut result = Ok(());

    for value in UNLOCK_SEQUENCE {
        result = result.and_then(|()| port.write_register(REG_UNLOCK, value));
    }

    if result.is_ok() {
        for (register, value) in effect_writes(effect) {
            result = result.and_then(|()| port.write_register(register, value));
        }
    }

    for (register, value) in LOCK_SEQUENCE {
        let locked = port.write_register(register, value);
        result = result.and(locked);
    }

    result
}

/// OpenRGB `SetMode(EVGA_GPU_V2_RGB_MODE_STATIC, color, ...)` at full
/// brightness.
fn write_static(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    write_effect(
        port,
        Effect::Static {
            color,
            brightness: BRIGHTNESS_FULL,
        },
    )
}

/// The modes `RGBController_EVGAGPUv2` pushes, in its order.
fn evga_modes() -> Vec<ModeInfo> {
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    let white = [Rgb::WHITE];

    vec![
        ModeInfo::new("Off", RGB_MODE_OFF),
        brightness(ModeInfo::new("Direct", RGB_MODE_STATIC)).with_per_led_colors(),
        brightness(ModeInfo::new("Spectrum Cycle", RGB_MODE_RAINBOW)),
        brightness(ModeInfo::new("Breathing", RGB_MODE_BREATHING).with_speed(
            SPEED_BREATHING_SLOWEST,
            SPEED_BREATHING_FASTEST,
            SPEED_BREATHING_NORMAL,
        ))
        .with_mode_colors(1, 2, &white),
        brightness(ModeInfo::new("Flashing", RGB_MODE_PULSE).with_speed(
            SPEED_PULSE_SLOWEST,
            SPEED_PULSE_FASTEST,
            SPEED_PULSE_NORMAL,
        ))
        .with_mode_colors(1, 2, &white),
    ]
}

/// `DeviceUpdateMode()` for `mode` (and `DeviceUpdateLEDs()` for Direct,
/// which is the same Static write).
fn effect_for(mode: &ModeInfo, settings: &ModeSettings, colors: &[Rgb]) -> Option<Effect> {
    let brightness = settings.brightness as u8;

    match mode.value {
        RGB_MODE_OFF => Some(Effect::Off),
        RGB_MODE_STATIC => Some(Effect::Static {
            color: *colors.first()?,
            brightness,
        }),
        RGB_MODE_RAINBOW => Some(Effect::Rainbow { brightness }),
        RGB_MODE_BREATHING | RGB_MODE_PULSE => {
            // One colour: colour B stays black
            let color_a = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
            let color_b = match settings.colors.as_slice() {
                [_, second] => *second,
                _ => Rgb::BLACK,
            };

            Some(Effect::Breathing {
                pulse: mode.value == RGB_MODE_PULSE,
                color_a,
                color_b,
                speed: (settings.speed * SPEED_MULTIPLIER) as u16,
                brightness,
            })
        }
        _ => None,
    }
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

    fn modes(&self) -> Vec<ModeInfo> {
        evga_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = evga_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        let effect = effect_for(&mode, settings, colors)
            .ok_or_else(|| Error::protocol(format!("{} needs a colour", mode.name)))?;
        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_effect(&mut port, effect).map_err(|err| {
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

    /// The colour path keeps no state: after any mode, `write_static` unlocks,
    /// selects the Static mode, writes the colour and locks, exactly as on a
    /// fresh card.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(0x11, 0x22, 0x33);
        let mut fresh = Fake::default();
        write_static(&mut fresh, color).unwrap();
        assert_eq!(fresh.writes[4], (REG_MODE, MODE_STATIC));

        for mode in &evga_modes() {
            if mode.value == RGB_MODE_STATIC {
                continue;
            }

            let effect = effect_for(mode, &mode.defaults, &[color])
                .unwrap_or_else(|| panic!("{} has no effect", mode.name));
            let mut fake = Fake::default();
            write_effect(&mut fake, effect).unwrap();
            let before = fake.writes.len();
            write_static(&mut fake, color).unwrap();

            assert_ne!(fake.writes[4], (REG_MODE, MODE_STATIC), "{}", mode.name);
            assert_eq!(
                fake.writes[before..],
                fresh.writes[..],
                "{} must be ended by the next colour write",
                mode.name
            );
        }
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

    const UNLOCK: [(u8, u8); 4] = [(0x0E, 0xE5), (0x0E, 0xE9), (0x0E, 0xF5), (0x0E, 0xF9)];
    const LOCK: [(u8, u8); 3] = [(0x08, 0x01), (0x0E, 0xF0), (0x0E, 0xE0)];

    fn run(effect: Effect) -> Vec<(u8, u8)> {
        let mut fake = Fake::default();
        write_effect(&mut fake, effect).unwrap();
        assert_eq!(fake.writes[..4], UNLOCK);
        assert_eq!(fake.writes[fake.writes.len() - 3..], LOCK);
        fake.writes[4..fake.writes.len() - 3].to_vec()
    }

    fn mode_effect(name: &str, settings: &ModeSettings, colors: &[Rgb]) -> Effect {
        let modes = evga_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        effect_for(&modes[index], settings, colors).unwrap()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = evga_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            ["Off", "Direct", "Spectrum Cycle", "Breathing", "Flashing"]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 3, 4]);

        assert_eq!(modes[0].flags.bits(), 0);
        assert_eq!(modes[1].flags.bits(), (1 << 4) | (1 << 5));
        assert_eq!(modes[2].flags.bits(), 1 << 4);
        assert_eq!(modes[3].flags.bits(), 1 | (1 << 4) | (1 << 6));
        assert_eq!(modes[4].flags.bits(), 1 | (1 << 4) | (1 << 6));
        assert_eq!((modes[1].brightness_min, modes[1].brightness_max), (1, 100));
        assert_eq!(modes[1].defaults.brightness, 100);
        assert_eq!(
            (
                modes[3].speed_min,
                modes[3].speed_max,
                modes[3].defaults.speed
            ),
            (0x7D, 0x19, 0x4B)
        );
        assert_eq!(
            (
                modes[4].speed_min,
                modes[4].speed_max,
                modes[4].defaults.speed
            ),
            (0xFA, 0x32, 0x96)
        );
        assert_eq!((modes[3].colors_min, modes[3].colors_max), (1, 2));
    }

    #[test]
    fn off_and_direct_writes() {
        let modes = evga_modes();
        let off = mode_effect("Off", &modes[0].defaults, &[Rgb::WHITE]);
        assert_eq!(run(off), [(0x60, 0x00)]);

        let mut settings = modes[1].defaults.clone();
        settings.brightness = 40;
        let direct = mode_effect("Direct", &settings, &[Rgb::new(1, 2, 3)]);
        assert_eq!(
            run(direct),
            [(0x60, 0x01), (0x6C, 1), (0x6D, 2), (0x6E, 3), (0x6F, 40)]
        );

        // At full brightness Direct is exactly what set_colors writes
        let mut fake = Fake::default();
        write_static(&mut fake, Rgb::new(1, 2, 3)).unwrap();
        let full = mode_effect("Direct", &modes[1].defaults, &[Rgb::new(1, 2, 3)]);
        assert_eq!(run(full), fake.writes[4..fake.writes.len() - 3]);
    }

    #[test]
    fn rainbow_writes() {
        let modes = evga_modes();
        let mut settings = modes[2].defaults.clone();
        settings.brightness = 77;
        let effect = mode_effect("Spectrum Cycle", &settings, &[Rgb::BLACK]);
        assert_eq!(run(effect), [(0x60, 0x0F), (0x6F, 77), (0x19, 0x11)]);
    }

    #[test]
    fn breathing_writes_speed_colours_and_brightness() {
        let modes = evga_modes();
        let mut settings = modes[3].defaults.clone();
        settings.speed = 0x4B;
        settings.brightness = 100;
        settings.colors = vec![Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)];
        let effect = mode_effect("Breathing", &settings, &[Rgb::BLACK]);

        // 0x4B * 10 = 750 = 0x02EE
        assert_eq!(
            run(effect),
            [
                (0x60, 0x22),
                (0x6C, 10),
                (0x6D, 20),
                (0x6E, 30),
                (0x6F, 100),
                (0x70, 40),
                (0x71, 50),
                (0x72, 60),
                (0x73, 100),
                (0x74, 0xEE),
                (0x75, 0x02),
                (0x64, 0xEE),
                (0x65, 0x02),
                (0x68, 0xEE),
                (0x69, 0x02),
                (0x62, 0xEE),
                (0x63, 0x02),
                (0x66, 0xEE),
                (0x67, 0x02),
                (0x61, 0x01),
                (0x6A, 0x00),
                (0x6B, 0x00),
            ]
        );
    }

    #[test]
    fn flashing_has_instant_edges_and_a_black_second_colour() {
        let modes = evga_modes();
        let mut settings = modes[4].defaults.clone();
        settings.speed = 0x96;
        settings.brightness = 50;
        settings.colors = vec![Rgb::new(255, 0, 0)];
        let writes = run(mode_effect("Flashing", &settings, &[Rgb::BLACK]));

        // Colour B stays black
        assert_eq!(writes[5..9], [(0x70, 0), (0x71, 0), (0x72, 0), (0x73, 50)]);
        // 0x96 * 10 = 1500 = 0x05DC on time, no rise and fall time
        assert_eq!(
            writes[9..19],
            [
                (0x74, 0),
                (0x75, 0),
                (0x64, 0),
                (0x65, 0),
                (0x68, 0xDC),
                (0x69, 0x05),
                (0x62, 0),
                (0x63, 0),
                (0x66, 0xDC),
                (0x67, 0x05),
            ]
        );
    }

    #[test]
    fn modes_never_send_the_save_sequence() {
        let modes = evga_modes();

        for (index, mode) in modes.iter().enumerate() {
            let effect = effect_for(mode, &mode.defaults, &[Rgb::WHITE]).unwrap();
            let writes = run(effect);
            assert!(
                writes
                    .iter()
                    .all(|&(register, _)| register != 0x1F && register != 0x23),
                "mode {index}"
            );
        }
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
