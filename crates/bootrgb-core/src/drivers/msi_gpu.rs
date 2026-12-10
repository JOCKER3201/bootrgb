// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI graphics cards (GeForce GTX 10/16, RTX 20/30/40/50 and Radeon RX
//! 5000/6000/7000 Gaming, Trio, Suprim, Vanguard, ...) lit through the GPU's
//! I2C adapter.
//!
//! Ported from OpenRGB release 1.1, `Controllers/MSIGPUController`
//! (`MSIGPUController` for version 1, `MSIGPUv2Controller` for the ITE9
//! based version 2; GPL-2.0-or-later). The module exports two drivers,
//! `msi_gpu_v1` (83 registered cards) and `msi_gpu_v2` (47 cards); the
//! card tables are in `msi_gpu/cards.rs`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_I2C_PCI_DETECTOR`: an adapter matches a card when the
//! PCI vendor, device, subsystem vendor (always MSI, 0x1462) and subsystem
//! device agree exactly; the lighting controller is at I2C address 0x68. The
//! adapter must then pass the controller's own filter:
//!
//! * NVIDIA GPUs expose several I2C adapters; only `port_id == 1`
//!   (`NVIDIA i2c adapter 1 at ...`) is used.
//! * Version 1 on AMD GPUs (PCI vendor 0x1002) additionally needs an
//!   adapter named like OpenRGB's `is_amd_gpu_i2c_bus()` list (`AMD ADL`,
//!   `AMDGPU DM i2c OEM bus`, `AMDGPU i2c bit bus OEM 0x97`, as a prefix).
//!
//! OpenRGB writes nothing while detecting. Its version 1 controller reads
//! the mode, speed, brightness and colour registers when it is created;
//! here detection performs exactly one of those reads (register 0x22, the
//! mode register) and skips the card when it fails, so a bus that does not
//! answer is never written to. Version 2 reads nothing in OpenRGB and
//! nothing here: its detection is a pure PCI match.
//!
//! # What `set_colors` writes (OpenRGB "Direct" mode)
//!
//! The card is one zone `GPU` with one LED. Both versions have a static
//! mode (value 0x13) at full brightness (5 steps of 20 = 100). The sequence
//! is the one OpenRGB sends when the "Direct" mode is selected and its LED
//! update follows.
//!
//! Version 1, one register write each (`write_byte_data`), no pauses:
//!
//! 1. `0x36` brightness = 100
//! 2. `0x22` mode = 0x13
//! 3. `0x26` (unknown, always 0) = 0x00
//! 4. `0x30`, `0x31`, `0x32` = red, green, blue of colour 1
//!
//! Version 2, 20 ms pause after every write (the controller needs it):
//!
//! 1. `0x2E` (unknown) = 0x00
//! 2. `0x22` mode = 0x1C (idle, "programming")
//! 3. `0x30`, `0x31`, `0x32` = red, green, blue
//! 4. `0x36` brightness = 100
//! 5. `0x22` mode = 0x13
//!
//! The "Save" register 0x3F is never written (OpenRGB sends 0x01 on
//! version 1 and 0x00 on version 2 for "Save to device"). The version 1
//! card has three colour register sets (0x30, 0x27, 0x2A); the static mode
//! uses only the first, so the device exposes one LED, and an OpenRGB
//! profile's three colours are cut down to the first one on import.
//!
//! The firmware keeps its brightness register across power cycles: bootrgb
//! overrides it with full brightness, like OpenRGB's Direct mode does.
//!
//! # Lighting modes
//!
//! [`Device::modes`] lists the modes of `RGBController_MSIGPU` (version 1,
//! 20 modes) and `RGBController_MSIGPUv2` (version 2, 15 to 21 modes). Both
//! use the mode register 0x22 with the speed (0x38, values 0x04, 0x02,
//! 0x01 for speed 0, 1, 2) and brightness (0x36, steps of 20) registers;
//! OpenRGB marks every mode `MODE_FLAG_MANUAL_SAVE` and never saves
//! implicitly, so no mode here writes anything persistent. The version 2
//! list depends on the card, which detection already knows from its PCI
//! ids: the six slim cards listed in `RGBController_MSIGPUv2.cpp` have no
//! Stack and Rhythm, and RTX 50 cards get the rainbow variants (random
//! colours on Flowing, Whirling, Stack, Meteor and Rhythm) plus Twisting,
//! Laminating, Marquee and Arrow.
//!
//! Version 1 `set_mode` (`DeviceUpdateMode`, then `DeviceUpdateLEDs` for
//! per-LED colours): for a mode with brightness, brightness x 20 to 0x36,
//! the speed value to 0x38 when the mode has speed, then the mode value to
//! 0x22; per-LED modes follow with `0x26 = 0` and the colour registers
//! (0x30..0x32, but Fadein sets the second and third colour sets 0x27 and
//! 0x2A). The card exposes one LED here, so Fadein writes that colour to
//! both sets. OpenRGB's version 1 "Off" mode sends nothing (see "Differences
//! from OpenRGB" below); this driver writes the OFF mode value 0x01 to
//! register 0x22 so that "Off" does something.
//!
//! Version 2 `set_mode` is `DeviceUpdateAll`: `0x2E = 0`, `0x22 = 0x1C`, the
//! colours the mode needs (register 0x30..0x32 for the single-colour
//! modes, the colour blocks 0x27, 0x28 and 0x29 holding blue, green, red
//! for the version 2 colour modes), the direction/control register 0x46 for
//! the two rainbow-based modes, brightness and speed, and finally the mode
//! value (plus one for the rainbow variant of a random-colour mode on RTX
//! 50 cards), each write followed by 20 ms.
//!
//! The driver keeps no state between calls: [`Device::set_colors`] always
//! starts with the static mode sequence above (the mode register 0x22 is
//! written with 0x13 last), so the next colours after any effect, "Off"
//! included, replace the effect, in the same process or in a later one.
//!
//! # Differences from OpenRGB
//!
//! * Version 1 "Off" writes register 0x22 (the mode register) = 0x01. In
//!   OpenRGB 1.1 the version 1 `DeviceUpdateMode` writes nothing for a mode
//!   without a brightness setting, and "Off" has none, so selecting it there
//!   does nothing. The mode register is the same volatile register every
//!   other mode uses; the "Save" register 0x3F is not touched.
//! * Detection of a version 1 card performs one read (register 0x22)
//!   instead of the constructor's reads of the mode, speed, brightness and
//!   colour registers, and nothing is ever written during detection.
//! * The card is one LED here; the version 1 colour sets 2 and 3 only appear
//!   in Fadein, which writes the LED colour to both.

mod cards;

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::{ATI_VEN, NVIDIA_VEN};
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

pub use cards::{Card, MSI_SUBSYSTEM_VENDOR, V1_CARDS, V2_CARDS};

const VENDOR: &str = "MSI";

/// The register map shared by both versions; the version 1 constants carry
/// the OpenRGB names (`MSI_GPU_REG_*`, `MSI_GPU_V2_REG_*`).
const REG_MODE: u8 = 0x22;
const REG_BRIGHTNESS: u8 = 0x36;
/// Red of colour 1; green and blue follow in 0x31 and 0x32.
const REG_R1: u8 = 0x30;
/// Version 1 `MSI_GPU_REG_UNKNOWN`.
const V1_REG_UNKNOWN: u8 = 0x26;
/// Version 2 `MSI_GPU_V2_REG_UNKNOWN`.
const V2_REG_UNKNOWN: u8 = 0x2E;

/// `MSI_GPU_REG_SPEED`.
const REG_SPEED: u8 = 0x38;
/// Version 1 `MSI_GPU_REG_R2` and `MSI_GPU_REG_R3`: the first register of the
/// second and third colour sets (red, green, blue in a row).
const V1_REG_COLOR2: u8 = 0x27;
const V1_REG_COLOR3: u8 = 0x2A;
/// Version 2 `MSI_GPU_V2_REG_CONTROL` (direction and colour source).
const V2_REG_CONTROL: u8 = 0x46;
/// Version 2 `MSI_GPU_V2_REG_COLOR_BLOCK{1,2,3}_BASE`: three bytes each, blue,
/// green, red.
const V2_COLOR_BLOCKS: [u8; 3] = [0x27, 0x28, 0x29];

const V2_CONTROL_DIRECTION_RIGHT: u8 = 0x00;
const V2_CONTROL_DIRECTION_LEFT: u8 = 0x02;
/// `MSI_GPU_V2_CONTROL_NON_RGBMODE`: the colours come from the colour blocks.
const V2_CONTROL_NON_RGBMODE: u8 = 0x01;

const MODE_OFF: u8 = 0x01;
const MODE_STATIC: u8 = 0x13;
/// Version 2 `MSI_GPU_V2_MODE_IDLE`.
const V2_MODE_IDLE: u8 = 0x1C;

/// `MSI_GPU_BRIGHTNESS_MULTI`: register value per brightness step.
const BRIGHTNESS_MULTI: u8 = 20;
/// `MSI_GPU_BRIGHTNESS_MAX` steps of `MSI_GPU_BRIGHTNESS_MULTI`.
const BRIGHTNESS_STEPS: u32 = 5;
const BRIGHTNESS_FULL: u8 = BRIGHTNESS_STEPS as u8 * BRIGHTNESS_MULTI;

/// `speed_values`: the speed register value for speed 0, 1 and 2.
const SPEED_VALUES: [u8; 3] = [0x04, 0x02, 0x01];

/// Version 2 sleeps this long after every register write.
const V2_WRITE_PAUSE: Duration = Duration::from_millis(20);

/// `RECOGNIZED_I2C_BUS_NAMES` of OpenRGB's `i2c_amd_gpu.h`.
const AMD_GPU_BUS_NAMES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
];

/// The two controller generations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Version {
    V1,
    V2,
}

impl Version {
    fn driver_name(self) -> &'static str {
        match self {
            Version::V1 => "msi_gpu_v1",
            Version::V2 => "msi_gpu_v2",
        }
    }

    fn cards(self) -> &'static [Card] {
        match self {
            Version::V1 => &V1_CARDS,
            Version::V2 => &V2_CARDS,
        }
    }

    fn write_pause(self) -> Duration {
        match self {
            Version::V1 => Duration::ZERO,
            Version::V2 => V2_WRITE_PAUSE,
        }
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(MsiGpuDriver {
            version: Version::V1,
        }),
        Box::new(MsiGpuDriver {
            version: Version::V2,
        }),
    ]
}

/// OpenRGB `is_amd_gpu_i2c_bus()`: the adapter name starts with one of the
/// recognised names.
pub fn is_amd_gpu_i2c_bus(adapter_name: &str) -> bool {
    AMD_GPU_BUS_NAMES
        .iter()
        .any(|name| adapter_name.starts_with(name))
}

/// The bus filter of `DetectMSIGPUControllers` / `DetectMSIGPUv2Controllers`.
fn bus_accepted(version: Version, adapter: &AdapterInfo) -> bool {
    let nvidia_ok = adapter.pci_vendor != NVIDIA_VEN || adapter.port_id == 1;

    match version {
        Version::V1 => {
            nvidia_ok && (adapter.pci_vendor != ATI_VEN || is_amd_gpu_i2c_bus(&adapter.name))
        }
        Version::V2 => nvidia_ok,
    }
}

fn card_matches(card: &Card, adapter: &AdapterInfo) -> bool {
    adapter.matches_pci(
        card.vendor,
        card.device,
        MSI_SUBSYSTEM_VENDOR,
        card.subsystem_device,
    )
}

/// The register accesses the driver needs, so the detection probe and the
/// write sequences can be tested without hardware.
trait Registers {
    fn read(&mut self, register: u8) -> io::Result<u8>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
    /// An I2C block write of `bytes` starting at `register`.
    fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

/// The registers of the controller at one address of a locked bus.
struct BusRegisters<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Registers for BusRegisters<'_> {
    fn read(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, register)
    }

    fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(self.address, register, value)
    }

    fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()> {
        self.bus.write_i2c_block_data(self.address, register, bytes)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// One register write followed by the version's pause.
fn write_paced(
    port: &mut impl Registers,
    version: Version,
    register: u8,
    value: u8,
) -> io::Result<()> {
    port.write(register, value)?;

    let pause = version.write_pause();

    if !pause.is_zero() {
        port.pause(pause);
    }

    Ok(())
}

/// One block write followed by the version's pause (`MSIGPUBlockWrite`).
fn write_block_paced(
    port: &mut impl Registers,
    version: Version,
    register: u8,
    bytes: &[u8],
) -> io::Result<()> {
    port.write_block(register, bytes)?;

    let pause = version.write_pause();

    if !pause.is_zero() {
        port.pause(pause);
    }

    Ok(())
}

/// Shows `color` in the static mode at full brightness.
fn write_static(port: &mut impl Registers, version: Version, color: Rgb) -> io::Result<()> {
    write_direct(port, version, color, BRIGHTNESS_FULL)
}

/// Shows `color` in the static mode with the brightness register set to
/// `brightness` (the Direct mode of both controllers).
fn write_direct(
    port: &mut impl Registers,
    version: Version,
    color: Rgb,
    brightness: u8,
) -> io::Result<()> {
    match version {
        Version::V1 => {
            write_paced(port, version, REG_BRIGHTNESS, brightness)?;
            write_paced(port, version, REG_MODE, MODE_STATIC)?;
            write_paced(port, version, V1_REG_UNKNOWN, 0x00)?;
            write_color(port, version, color)
        }
        Version::V2 => {
            write_paced(port, version, V2_REG_UNKNOWN, 0x00)?;
            write_paced(port, version, REG_MODE, V2_MODE_IDLE)?;
            write_color(port, version, color)?;
            write_paced(port, version, REG_BRIGHTNESS, brightness)?;
            write_paced(port, version, REG_MODE, MODE_STATIC)
        }
    }
}

/// `SetRGB1`.
fn write_color(port: &mut impl Registers, version: Version, color: Rgb) -> io::Result<()> {
    write_rgb(port, version, REG_R1, color)
}

/// `SetRGB1`, `SetRGB2` or `SetRGB3` of version 1: red, green and blue in
/// three consecutive registers starting at `first`.
fn write_rgb(port: &mut impl Registers, version: Version, first: u8, color: Rgb) -> io::Result<()> {
    write_paced(port, version, first, color.r)?;
    write_paced(port, version, first + 1, color.g)?;
    write_paced(port, version, first + 2, color.b)
}

/// The mode values of both controllers (`MSI_GPU_MODE_*`,
/// `MSI_GPU_V2_MODE_*`).
mod mode_value {
    pub const RAINBOW: u8 = 0x08;
    pub const RAINDROP: u8 = 0x1A;
    pub const MAGIC: u8 = 0x07;
    pub const PATROLLING: u8 = 0x05;
    pub const STREAMING: u8 = 0x06;
    pub const LIGHTNING: u8 = 0x15;
    pub const WAVE: u8 = 0x1F;
    pub const METEOR: u8 = 0x16;
    pub const STACK: u8 = 0x0D;
    /// Version 1 `MSI_GPU_MODE_RHYTHM`.
    pub const V1_RHYTHM: u8 = 0x0B;
    /// Version 2 `MSI_GPU_V2_MODE_RHYTHM`.
    pub const RHYTHM: u8 = 0x0C;
    /// Version 2 `MSI_GPU_V2_MODE_RHYTHM_COLOR`.
    pub const RHYTHM_COLOR: u8 = 0x0B;
    pub const FLOWING: u8 = 0x09;
    pub const WHIRLING: u8 = 0x0F;
    pub const TWISTING: u8 = 0x11;
    pub const LAMINATING: u8 = 0x1D;
    pub const FADEIN: u8 = 0x14;
    pub const BREATHING: u8 = 0x04;
    pub const FLASHING: u8 = 0x02;
    pub const DOUBLEFLASHING: u8 = 0x03;
    pub const MARQUEE: u8 = 0x18;
    pub const ARROW: u8 = 0x21;
}

/// An effect of version 1: speed 0 to 2 (initially 1) and brightness 0 to
/// 5 (initially 5), with per-LED colours or none.
fn v1_effect(name: &str, value: u8, per_led: bool) -> ModeInfo {
    let mode = ModeInfo::new(name, value.into())
        .with_speed(0, 2, 1)
        .with_brightness(0, BRIGHTNESS_STEPS, BRIGHTNESS_STEPS);

    if per_led {
        mode.with_per_led_colors()
    } else {
        mode
    }
}

/// The modes of `RGBController_MSIGPU`, in its order.
fn v1_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", MODE_STATIC.into())
            .with_brightness(0, BRIGHTNESS_STEPS, BRIGHTNESS_STEPS)
            .with_per_led_colors(),
        v1_effect("Rainbow", mode_value::RAINBOW, false),
        v1_effect("Raindrop", mode_value::RAINDROP, true),
        v1_effect("Magic", mode_value::MAGIC, false),
        v1_effect("Patrolling", mode_value::PATROLLING, true),
        v1_effect("Streaming", mode_value::STREAMING, false),
        v1_effect("Lightning", mode_value::LIGHTNING, false),
        v1_effect("Wave", mode_value::WAVE, true),
        v1_effect("Meteor", mode_value::METEOR, true),
        v1_effect("Stack", mode_value::STACK, true),
        v1_effect("Rhythm", mode_value::V1_RHYTHM, true),
        v1_effect("Flowing", mode_value::FLOWING, true),
        v1_effect("Whirling", mode_value::WHIRLING, true),
        v1_effect("Twisting", mode_value::TWISTING, true),
        v1_effect("Laminating", mode_value::LAMINATING, true),
        v1_effect("Fadein", mode_value::FADEIN, true),
        v1_effect("Breathing", mode_value::BREATHING, true),
        v1_effect("Flashing", mode_value::FLASHING, true),
        // The only effect whose initial speed is the slowest
        ModeInfo::new("Doubleflashing", mode_value::DOUBLEFLASHING.into())
            .with_speed(0, 2, 0)
            .with_brightness(0, BRIGHTNESS_STEPS, BRIGHTNESS_STEPS)
            .with_per_led_colors(),
        ModeInfo::new("Off", MODE_OFF.into()),
    ]
}

/// The version 2 cards without Stack and Rhythm, as (PCI device, subsystem
/// device) pairs, from the `msi_gpu_id` switch of `RGBController_MSIGPUv2`.
const V2_WITHOUT_STACK_RHYTHM: [(u16, u16); 6] = [
    // RTX 4060 Ti 16GB Gaming X Slim White
    (0x2805, 0x5171),
    // RTX 4070 SUPER Gaming X Slim
    (0x2783, 0x513F),
    // RTX 4070 Ti SUPER Gaming X Trio White
    (0x2705, 0x5139),
    // RTX 4080 SUPER Gaming X Trio
    (0x2702, 0x5111),
    // RTX 4080 Gaming X Slim White
    (0x2704, 0x511A),
    // RTX 4080 SUPER Gaming X Slim White
    (0x2702, 0x511A),
];

/// The PCI devices of the RTX 50 cards (`rainbow_variants`): 5060, 5060 Ti,
/// 5070, 5070 Ti, 5080, 5090, 5090D and 5090D v2.
const V2_RAINBOW_VARIANT_DEVICES: [u16; 8] = [
    0x2D05, 0x2D04, 0x2F04, 0x2C05, 0x2C02, 0x2B85, 0x2B87, 0x2B8C,
];

/// The initial effect colours of the version 2 modes with colours of their
/// own: red, green, blue.
const V2_EFFECT_COLORS: [Rgb; 3] = [
    Rgb::new(0xFF, 0, 0),
    Rgb::new(0, 0xFF, 0),
    Rgb::new(0, 0, 0xFF),
];

/// An effect of version 2: speed 0 to 2 (initially 1) and brightness 1 to
/// 5 (initially 5); the colour options are added by the caller.
fn v2_effect(name: &str, value: u8) -> ModeInfo {
    ModeInfo::new(name, value.into())
        .with_speed(0, 2, 1)
        .with_brightness(1, BRIGHTNESS_STEPS, BRIGHTNESS_STEPS)
}

/// The modes of `RGBController_MSIGPUv2` for the card with PCI device
/// `device` and subsystem device `subsystem`, in its order.
fn v2_modes(device: u16, subsystem: u16) -> Vec<ModeInfo> {
    let rainbow_variants = V2_RAINBOW_VARIANT_DEVICES.contains(&device);
    let mut modes = vec![
        ModeInfo::new("Off", MODE_OFF.into()),
        ModeInfo::new("Direct", MODE_STATIC.into())
            .with_brightness(1, BRIGHTNESS_STEPS, BRIGHTNESS_STEPS)
            .with_per_led_colors(),
        v2_effect("Rainbow Wave", mode_value::RAINBOW)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
            .with_random_colors(),
        v2_effect("Magic", mode_value::MAGIC).with_random_colors(),
        v2_effect("Color Cycle", mode_value::MAGIC).with_mode_colors(1, 3, &V2_EFFECT_COLORS),
        v2_effect("Patrolling", mode_value::PATROLLING).with_per_led_colors(),
        v2_effect("Streaming", mode_value::STREAMING).with_random_colors(),
        v2_effect("Lightning", mode_value::LIGHTNING).with_random_colors(),
        // Rainbow has two modes now
        v2_effect("Wave", mode_value::RAINBOW)
            .with_mode_colors(1, 3, &V2_EFFECT_COLORS)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        v2_effect("Meteor", mode_value::METEOR).with_per_led_colors(),
    ];

    if !V2_WITHOUT_STACK_RHYTHM.contains(&(device, subsystem)) {
        modes.push(v2_effect("Stack", mode_value::STACK).with_per_led_colors());
        modes.push(v2_effect("Rhythm", mode_value::RHYTHM).with_per_led_colors());
    }

    modes.extend([
        v2_effect("Flowing", mode_value::FLOWING).with_per_led_colors(),
        v2_effect("Whirling", mode_value::WHIRLING).with_per_led_colors(),
        v2_effect("Fade In", mode_value::FADEIN).with_mode_colors(1, 2, &V2_EFFECT_COLORS[..2]),
        v2_effect("Breathing", mode_value::BREATHING).with_mode_colors(
            1,
            2,
            &V2_EFFECT_COLORS[..2],
        ),
        v2_effect("Flashing", mode_value::FLASHING).with_per_led_colors(),
        v2_effect("Double Flashing", mode_value::DOUBLEFLASHING).with_per_led_colors(),
    ]);

    if rainbow_variants {
        // A rainbow variant of the single-colour effects at the next mode
        // value; Rhythm switches to the value of its coloured form
        for mode in &mut modes {
            match mode.value as u8 {
                mode_value::RHYTHM => {
                    mode.value = mode_value::RHYTHM_COLOR.into();
                    *mode = mode
                        .clone()
                        .with_random_colors()
                        .with_color_mode(ColorMode::Random);
                }
                mode_value::FLOWING
                | mode_value::WHIRLING
                | mode_value::STACK
                | mode_value::METEOR => {
                    *mode = mode.clone().with_random_colors();
                }
                _ => {}
            }
        }

        modes.extend([
            v2_effect("Twisting", mode_value::TWISTING)
                .with_per_led_colors()
                .with_random_colors(),
            v2_effect("Laminating", mode_value::LAMINATING)
                .with_per_led_colors()
                .with_random_colors(),
            v2_effect("Marquee", mode_value::MARQUEE)
                .with_per_led_colors()
                .with_random_colors(),
            v2_effect("Arrow", mode_value::ARROW).with_mode_colors(1, 2, &V2_EFFECT_COLORS[..2]),
        ]);
    }

    modes
}

/// The register value of `brightness` steps.
fn brightness_register(settings: &ModeSettings) -> u8 {
    u8::try_from(
        settings
            .brightness
            .saturating_mul(u32::from(BRIGHTNESS_MULTI)),
    )
    .unwrap_or(u8::MAX)
}

/// The speed register value of `settings.speed`.
fn speed_register(settings: &ModeSettings) -> u8 {
    let index = usize::try_from(settings.speed).unwrap_or(usize::MAX);

    SPEED_VALUES
        .get(index)
        .copied()
        .unwrap_or(SPEED_VALUES[SPEED_VALUES.len() - 1])
}

/// Version 1 `DeviceUpdateMode()` and, for per-LED colours,
/// `DeviceUpdateLEDs()`.
fn write_mode_v1(
    port: &mut impl Registers,
    mode: &ModeInfo,
    settings: &ModeSettings,
    color: Rgb,
) -> io::Result<()> {
    let version = Version::V1;
    let value = mode.value as u8;

    if mode.has_brightness() {
        write_paced(port, version, REG_BRIGHTNESS, brightness_register(settings))?;

        if mode.has_speed() {
            write_paced(port, version, REG_SPEED, speed_register(settings))?;
        }
    }

    // OpenRGB sends nothing for a mode without brightness ("Off"); the
    // mode register is what turns the lighting off
    write_paced(port, version, REG_MODE, value)?;

    if settings.color_mode == ColorMode::PerLed {
        write_paced(port, version, V1_REG_UNKNOWN, 0x00)?;

        if value == mode_value::FADEIN {
            // OpenRGB writes colours 2 and 3 here; the card shows one LED
            write_rgb(port, version, V1_REG_COLOR2, color)?;
            write_rgb(port, version, V1_REG_COLOR3, color)?;
        } else {
            write_color(port, version, color)?;
        }
    }

    Ok(())
}

/// One of the three version 2 colour blocks (`SetRGB1V2` to `SetRGB3V2`):
/// the bytes go out as blue, green, red.
fn write_color_block(port: &mut impl Registers, block: usize, color: Rgb) -> io::Result<()> {
    write_block_paced(
        port,
        Version::V2,
        V2_COLOR_BLOCKS[block],
        &[color.b, color.g, color.r],
    )
}

/// The start of every version 2 update: `0x2E = 0`, then the idle
/// ("programming") mode.
fn write_idle(port: &mut impl Registers) -> io::Result<()> {
    write_paced(port, Version::V2, V2_REG_UNKNOWN, 0x00)?;
    write_paced(port, Version::V2, REG_MODE, V2_MODE_IDLE)
}

/// Version 2 `DeviceUpdateAll()`: `color` is the card's LED colour and the
/// mode's own colours come from `settings`.
fn write_mode_v2(
    port: &mut impl Registers,
    mode: &ModeInfo,
    settings: &ModeSettings,
    color: Rgb,
    rainbow_variants: bool,
) -> io::Result<()> {
    let version = Version::V2;
    let value = mode.value as u8;
    let left = settings.direction == Direction::Left;
    // OpenRGB's colour vector always has its full length
    let effect_color = |index: usize| {
        settings
            .colors
            .get(index)
            .or_else(|| mode.defaults.colors.get(index))
            .copied()
            .unwrap_or(Rgb::BLACK)
    };
    let direction = if left {
        V2_CONTROL_DIRECTION_LEFT
    } else {
        V2_CONTROL_DIRECTION_RIGHT
    };

    match value {
        mode_value::RAINBOW if mode.has_mode_colors() => {
            write_paced(
                port,
                version,
                V2_REG_CONTROL,
                direction | V2_CONTROL_NON_RGBMODE,
            )?;
            write_idle(port)?;

            for block in 0..3 {
                write_color_block(port, block, effect_color(block))?;
            }
        }
        mode_value::RAINBOW => {
            write_paced(port, version, V2_REG_CONTROL, direction)?;
            write_idle(port)?;
        }
        mode_value::MAGIC if mode.has_mode_colors() => {
            write_idle(port)?;
            write_paced(port, version, V2_REG_CONTROL, V2_CONTROL_NON_RGBMODE)?;

            for block in 0..3 {
                write_color_block(port, block, effect_color(block))?;
            }
        }
        mode_value::MAGIC => {
            write_idle(port)?;
            write_paced(port, version, V2_REG_CONTROL, V2_CONTROL_DIRECTION_RIGHT)?;
        }
        mode_value::BREATHING | mode_value::FADEIN | mode_value::ARROW => {
            write_idle(port)?;

            for block in 0..2 {
                write_color_block(port, block, effect_color(block))?;
            }
        }
        mode_value::FLOWING
        | mode_value::WHIRLING
        | mode_value::PATROLLING
        | mode_value::FLASHING
        | mode_value::DOUBLEFLASHING
        | MODE_STATIC
        | mode_value::RHYTHM
        | mode_value::STACK
        | mode_value::METEOR => {
            write_idle(port)?;
            write_color(port, version, color)?;
        }
        mode_value::TWISTING
        | mode_value::LAMINATING
        | mode_value::MARQUEE
        | mode_value::RHYTHM_COLOR => {
            write_idle(port)?;
            write_color_block(port, 0, color)?;
        }
        mode_value::STREAMING | mode_value::LIGHTNING | MODE_OFF => write_idle(port)?,
        _ => {
            write_idle(port)?;
            write_paced(port, version, REG_MODE, MODE_OFF)?;
        }
    }

    if mode.has_brightness() {
        write_paced(port, version, REG_BRIGHTNESS, brightness_register(settings))?;

        if mode.has_speed() {
            write_paced(port, version, REG_SPEED, speed_register(settings))?;
        }
    }

    // The rainbow variant of a single-colour effect is the next mode value
    let rainbow = rainbow_variants
        && mode.has(ModeFlags::PER_LED_COLOR)
        && mode.has(ModeFlags::RANDOM_COLOR)
        && settings.color_mode == ColorMode::Random;

    write_paced(
        port,
        version,
        REG_MODE,
        if rainbow { value + 1 } else { value },
    )
}

struct MsiGpuDriver {
    version: Version,
}

impl MsiGpuDriver {
    fn detect_on(&self, ctx: &mut DetectContext, adapter: &Adapter, card: &Card) -> Option<MsiGpu> {
        if self.version == Version::V1 {
            // Stands in for the register reads of the OpenRGB constructor
            let probe = {
                let mut bus = smbus::lock(&adapter.bus);
                BusRegisters {
                    bus: &mut bus,
                    address: card.address,
                }
                .read(REG_MODE)
            };

            if let Err(err) = probe {
                ctx.log(format!(
                    "{}: no answer from address 0x{:02x} on {}: {err}",
                    card.name, card.address, adapter.info.name
                ));
                return None;
            }
        }

        if !ctx.claim(format!(
            "i2c-{}:0x{:02x}",
            adapter.info.number, card.address
        )) {
            return None;
        }

        let info = DeviceInfo {
            id: crate::id::i2c_pci(&adapter.info, card.address),
            name: card.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                card.address
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("GPU", 1)],
        };

        Some(MsiGpu {
            info,
            bus: adapter.bus.clone(),
            address: card.address,
            version: self.version,
            pci_device: card.device,
            subsystem_device: card.subsystem_device,
        })
    }
}

impl Driver for MsiGpuDriver {
    fn name(&self) -> &'static str {
        self.version.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<MsiGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for card in self.version.cards() {
            for adapter in adapters.iter().filter(|adapter| {
                card_matches(card, &adapter.info) && bus_accepted(self.version, &adapter.info)
            }) {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, card) {
                    // Two identical cards share their PCI ids
                    let same = found
                        .iter()
                        .filter(|other| other.info.id.split('#').next() == Some(&gpu.info.id))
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
        import_with(self.version.cards(), controller, smbus::enumerate_adapters)
    }
}

/// Maps an OpenRGB MSI GPU controller to its device id. Several cards share
/// a name (they differ in the PCI ids only); those are told apart by the
/// adapter the controller's location names, looked up on the running system.
fn import_with(
    cards: &[Card],
    controller: &OpenRgbController,
    adapters: impl FnOnce() -> Vec<AdapterInfo>,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let candidates: Vec<&Card> = cards
        .iter()
        .filter(|card| card.name == controller.name)
        .collect();
    let (adapter_name, _) = controller.i2c_location()?;

    let card = match candidates.as_slice() {
        [] => return None,
        [only] => *only,
        _ => {
            let adapters = adapters();

            candidates.iter().copied().find(|card| {
                adapters
                    .iter()
                    .any(|adapter| adapter.name == adapter_name && card_matches(card, adapter))
            })?
        }
    };

    let mut colors = controller.effective_colors();

    // The static mode shows the first colour only
    colors.truncate(1);

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(card.device_id(), card.name, colors))
}

/// A detected card.
struct MsiGpu {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    version: Version,
    /// PCI device and subsystem device of the card, which pick the version 2
    /// mode list.
    pci_device: u16,
    subsystem_device: u16,
}

impl Device for MsiGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes {} colour, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusRegisters {
            bus: &mut bus,
            address: self.address,
        };

        write_static(&mut port, self.version, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = self.mode_list();
        let mode = modes.get(index).ok_or_else(|| {
            Error::unsupported(format!("{} has no mode number {index}", self.info.name))
        })?;
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes {} colour, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusRegisters {
            bus: &mut bus,
            address: self.address,
        };

        match self.version {
            Version::V1 => write_mode_v1(&mut port, mode, settings, *color),
            Version::V2 => write_mode_v2(
                &mut port,
                mode,
                settings,
                *color,
                V2_RAINBOW_VARIANT_DEVICES.contains(&self.pci_device),
            ),
        }
        .map_err(|err| {
            Error::io(
                format!("writing mode {} to {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

impl MsiGpu {
    fn mode_list(&self) -> Vec<ModeInfo> {
        match self.version {
            Version::V1 => v1_modes(),
            Version::V2 => v2_modes(self.pci_device, self.subsystem_device),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use std::collections::HashSet;

    #[derive(Default)]
    struct Fake {
        read_result: Option<u8>,
        writes: Vec<(u8, u8)>,
        /// Every write and block write in order.
        log: Vec<(u8, Vec<u8>)>,
        pauses: Vec<Duration>,
        fail_write_at: Option<usize>,
    }

    impl Registers for Fake {
        fn read(&mut self, _register: u8) -> io::Result<u8> {
            self.read_result.ok_or_else(|| io::Error::other("no ack"))
        }

        fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, value));
            self.log.push((register, vec![value]));
            Ok(())
        }

        fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()> {
            self.log.push((register, bytes.to_vec()));
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn adapter(vendor: u16, device: u16, subsystem: u16, name: &str, port_id: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: name.to_string(),
            dev_path: "/dev/i2c-3".into(),
            pci_vendor: vendor,
            pci_device: device,
            pci_subsystem_vendor: MSI_SUBSYSTEM_VENDOR,
            pci_subsystem_device: subsystem,
            port_id,
        }
    }

    #[test]
    fn tables_match_openrgb_counts() {
        assert_eq!(V1_CARDS.len(), 83);
        assert_eq!(V2_CARDS.len(), 47);
        assert!(V1_CARDS
            .iter()
            .chain(&V2_CARDS)
            .all(|card| card.address == 0x68));
        assert_eq!(
            V1_CARDS
                .iter()
                .filter(|card| card.vendor == ATI_VEN)
                .count(),
            15
        );
        assert!(V2_CARDS.iter().all(|card| card.vendor == NVIDIA_VEN));
    }

    #[test]
    fn card_keys_are_unique_across_versions() {
        let keys: HashSet<(u16, u16, u16)> = V1_CARDS
            .iter()
            .chain(&V2_CARDS)
            .map(|card| (card.vendor, card.device, card.subsystem_device))
            .collect();

        assert_eq!(keys.len(), V1_CARDS.len() + V2_CARDS.len());
    }

    #[test]
    fn known_cards_have_their_ids() {
        let find = |cards: &'static [Card], name: &str| {
            cards
                .iter()
                .find(|card| card.name == name)
                .copied()
                .unwrap()
        };

        let suprim = find(&V2_CARDS, "MSI GeForce RTX 5090 SUPRIM SOC");
        assert_eq!(
            (suprim.vendor, suprim.device, suprim.subsystem_device),
            (0x10DE, 0x2B85, 0x5301)
        );
        assert_eq!(
            suprim.device_id(),
            "i2c-pci:10de:2b85:1462:5301:0x68".to_string()
        );

        let gtx = find(&V1_CARDS, "MSI GeForce GTX 1070 Gaming X");
        assert_eq!(
            (gtx.vendor, gtx.device, gtx.subsystem_device),
            (0x10DE, 0x1B81, 0x3306)
        );

        let radeon = find(&V1_CARDS, "MSI Radeon RX 7900 XTX Gaming X Trio");
        assert_eq!(radeon.vendor, 0x1002);
    }

    #[test]
    fn device_id_matches_the_core_scheme() {
        let card = V2_CARDS[0];
        let info = adapter(card.vendor, card.device, card.subsystem_device, "x", 1);

        assert_eq!(card.device_id(), crate::id::i2c_pci(&info, card.address));
    }

    #[test]
    fn nvidia_needs_port_one() {
        let card = V2_CARDS[0];
        let port1 = adapter(
            card.vendor,
            card.device,
            card.subsystem_device,
            "NVIDIA i2c adapter 1 at 1:00.0",
            1,
        );
        let port4 = adapter(
            card.vendor,
            card.device,
            card.subsystem_device,
            "NVIDIA i2c adapter 4 at 1:00.0",
            4,
        );

        assert!(card_matches(&card, &port1));
        assert!(bus_accepted(Version::V2, &port1));
        assert!(!bus_accepted(Version::V2, &port4));
        assert!(!bus_accepted(Version::V1, &port4));
    }

    #[test]
    fn amd_needs_a_recognised_bus_name_in_version_one() {
        let ok = adapter(ATI_VEN, 0x73BF, 0x3951, "AMDGPU DM i2c OEM bus 3", 0);
        let bit = adapter(ATI_VEN, 0x73BF, 0x3951, "AMDGPU i2c bit bus OEM 0x97", 0);
        let aux = adapter(ATI_VEN, 0x73BF, 0x3951, "AMDGPU DM aux hw bus 2", 2);

        assert!(bus_accepted(Version::V1, &ok));
        assert!(bus_accepted(Version::V1, &bit));
        assert!(!bus_accepted(Version::V1, &aux));
        assert!(is_amd_gpu_i2c_bus("AMD ADL i2c"));
        assert!(!is_amd_gpu_i2c_bus("the AMD ADL"));
    }

    #[test]
    fn version_one_writes_the_static_mode_sequence() {
        let mut fake = Fake::default();

        write_static(&mut fake, Version::V1, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            vec![
                (0x36, 100),
                (0x22, 0x13),
                (0x26, 0x00),
                (0x30, 0x11),
                (0x31, 0x22),
                (0x32, 0x33),
            ]
        );
        assert!(fake.pauses.is_empty());
    }

    #[test]
    fn version_two_writes_the_static_mode_sequence_with_pauses() {
        let mut fake = Fake::default();

        write_static(&mut fake, Version::V2, Rgb::new(0xAA, 0xBB, 0xCC)).unwrap();

        assert_eq!(
            fake.writes,
            vec![
                (0x2E, 0x00),
                (0x22, 0x1C),
                (0x30, 0xAA),
                (0x31, 0xBB),
                (0x32, 0xCC),
                (0x36, 100),
                (0x22, 0x13),
            ]
        );
        assert_eq!(fake.pauses, vec![V2_WRITE_PAUSE; 7]);
    }

    #[test]
    fn never_writes_the_save_register() {
        for version in [Version::V1, Version::V2] {
            let mut fake = Fake::default();

            write_static(&mut fake, version, Rgb::WHITE).unwrap();

            assert!(fake.writes.iter().all(|(register, _)| *register != 0x3F));
        }
    }

    #[test]
    fn a_failed_write_stops_the_sequence() {
        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };

        assert!(write_static(&mut fake, Version::V1, Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 2);
    }

    #[test]
    fn probe_reads_only() {
        let mut fake = Fake {
            read_result: Some(0x13),
            ..Fake::default()
        };

        assert_eq!(fake.read(REG_MODE).unwrap(), 0x13);
        assert!(fake.writes.is_empty());
    }

    fn profile_controller(name: &str, location: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: "MSI".to_string(),
            location: location.to_string(),
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_a_uniquely_named_card_without_looking_at_the_system() {
        let controller = profile_controller(
            "MSI GeForce RTX 5090 SUPRIM SOC",
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x68",
            vec![Rgb::new(1, 2, 3)],
        );

        let config =
            import_with(&V2_CARDS, &controller, || panic!("no enumeration needed")).unwrap();

        assert_eq!(config.id, "i2c-pci:10de:2b85:1462:5301:0x68");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
    }

    #[test]
    fn imports_keep_the_first_of_three_colours() {
        let controller = profile_controller(
            "MSI GeForce RTX 3090 Suprim X",
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x68",
            vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)],
        );

        let config = import_with(&V1_CARDS, &controller, Vec::new).unwrap();

        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
    }

    #[test]
    fn imports_tell_same_named_cards_apart_by_the_adapter() {
        let controller = profile_controller(
            "MSI GeForce RTX 2060 Gaming Z",
            "I2C: NVIDIA i2c adapter 1 at 2:00.0 (/dev/i2c-7), address 0x68",
            vec![Rgb::new(9, 9, 9)],
        );
        let candidates: Vec<&Card> = V1_CARDS
            .iter()
            .filter(|card| card.name == "MSI GeForce RTX 2060 Gaming Z")
            .collect();
        assert!(candidates.len() > 1);

        let wanted = candidates[1];
        let system = vec![
            adapter(0x10DE, 0x1111, 0x2222, "NVIDIA i2c adapter 1 at 1:00.0", 1),
            adapter(
                wanted.vendor,
                wanted.device,
                wanted.subsystem_device,
                "NVIDIA i2c adapter 1 at 2:00.0",
                1,
            ),
        ];

        let config = import_with(&V1_CARDS, &controller, || system).unwrap();
        assert_eq!(config.id, wanted.device_id());

        // Not installed: nothing to import
        assert!(import_with(&V1_CARDS, &controller, Vec::new).is_none());
    }

    #[test]
    fn imports_ignore_other_vendors_and_unknown_names() {
        let mut controller = profile_controller(
            "MSI GeForce RTX 5090 SUPRIM SOC",
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x68",
            vec![Rgb::WHITE],
        );

        assert!(import_with(&V1_CARDS, &controller, Vec::new).is_none());

        controller.vendor = "ASUS".to_string();
        assert!(import_with(&V2_CARDS, &controller, Vec::new).is_none());
    }

    #[test]
    fn driver_names_are_well_formed() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();

        assert_eq!(names, vec!["msi_gpu_v1", "msi_gpu_v2"]);
    }

    /// A card that is not in the exception list and not an RTX 50.
    const RTX_4090: (u16, u16) = (0x2684, 0x5110);
    const RTX_5090: (u16, u16) = (0x2B85, 0x5301);
    /// The RTX 4060 Ti 16GB Gaming X Slim White.
    const SLIM: (u16, u16) = (0x2805, 0x5171);

    fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    fn v1_log(name: &str, choice: ModeChoice, color: Rgb) -> Fake {
        let modes = v1_modes();
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let settings = mode.settings(&choice);
        let mut fake = Fake::default();

        write_mode_v1(&mut fake, mode, &settings, color).unwrap();
        fake
    }

    fn v2_log(card: (u16, u16), name: &str, choice: ModeChoice, color: Rgb) -> Fake {
        let modes = v2_modes(card.0, card.1);
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let settings = mode.settings(&choice);
        let mut fake = Fake::default();

        write_mode_v2(
            &mut fake,
            mode,
            &settings,
            color,
            V2_RAINBOW_VARIANT_DEVICES.contains(&card.0),
        )
        .unwrap();
        fake
    }

    fn choice(name: &str) -> ModeChoice {
        ModeChoice::new(name)
    }

    #[test]
    fn version_one_lists_the_openrgb_modes() {
        let modes = v1_modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 20);
        assert_eq!(
            names(&modes),
            [
                "Direct",
                "Rainbow",
                "Raindrop",
                "Magic",
                "Patrolling",
                "Streaming",
                "Lightning",
                "Wave",
                "Meteor",
                "Stack",
                "Rhythm",
                "Flowing",
                "Whirling",
                "Twisting",
                "Laminating",
                "Fadein",
                "Breathing",
                "Flashing",
                "Doubleflashing",
                "Off",
            ]
        );

        let raindrop = &modes[2];
        assert_eq!(raindrop.value, 0x1A);
        assert_eq!((raindrop.speed_min, raindrop.speed_max), (0, 2));
        assert_eq!(raindrop.defaults.speed, 1);
        assert_eq!((raindrop.brightness_min, raindrop.brightness_max), (0, 5));
        assert_eq!(raindrop.defaults.brightness, 5);
        assert_eq!(raindrop.defaults.color_mode, ColorMode::PerLed);
        assert!(modes[1].color_modes() == [ColorMode::None]);
        assert!(!modes[0].has_speed());
        assert_eq!(modes[10].value, 0x0B, "version 1 Rhythm");
        assert_eq!(modes[18].defaults.speed, 0, "Doubleflashing starts slow");
        assert!(modes[19].flags == ModeFlags::NONE);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn version_one_direct_is_the_static_sequence() {
        let color = Rgb::new(1, 2, 3);
        let direct = v1_log("Direct", choice("Direct"), color);
        let mut expected = Fake::default();

        write_static(&mut expected, Version::V1, color).unwrap();

        assert_eq!(direct.log, expected.log);
        assert_eq!(direct.writes[0], (0x36, 100));
    }

    #[test]
    fn version_one_effects_write_brightness_speed_and_mode() {
        let rainbow = v1_log(
            "Rainbow",
            ModeChoice {
                speed: Some(2),
                brightness: Some(3),
                ..choice("Rainbow")
            },
            Rgb::WHITE,
        );

        // No per-LED colours, so nothing after the mode register
        assert_eq!(rainbow.writes, vec![(0x36, 60), (0x38, 0x01), (0x22, 0x08)]);

        let breathing = v1_log("Breathing", choice("Breathing"), Rgb::new(9, 8, 7));

        assert_eq!(
            breathing.writes,
            vec![
                (0x36, 100),
                (0x38, 0x02),
                (0x22, 0x04),
                (0x26, 0x00),
                (0x30, 9),
                (0x31, 8),
                (0x32, 7),
            ]
        );

        let slow = v1_log(
            "Doubleflashing",
            ModeChoice {
                speed: Some(0),
                brightness: Some(0),
                ..choice("Doubleflashing")
            },
            Rgb::BLACK,
        );

        assert_eq!(slow.writes[..3], [(0x36, 0), (0x38, 0x04), (0x22, 0x03)]);
    }

    #[test]
    fn version_one_fadein_writes_the_second_and_third_colour_sets() {
        let fadein = v1_log("Fadein", choice("Fadein"), Rgb::new(1, 2, 3));

        assert_eq!(
            fadein.writes,
            vec![
                (0x36, 100),
                (0x38, 0x02),
                (0x22, 0x14),
                (0x26, 0x00),
                (0x27, 1),
                (0x28, 2),
                (0x29, 3),
                (0x2A, 1),
                (0x2B, 2),
                (0x2C, 3),
            ]
        );
    }

    #[test]
    fn version_one_off_sets_the_off_mode_only() {
        assert_eq!(
            v1_log("Off", choice("Off"), Rgb::WHITE).writes,
            vec![(0x22, 0x01)]
        );
    }

    #[test]
    fn version_two_lists_depend_on_the_card() {
        let generic = v2_modes(RTX_4090.0, RTX_4090.1);
        let slim = v2_modes(SLIM.0, SLIM.1);
        let rtx50 = v2_modes(RTX_5090.0, RTX_5090.1);

        for list in [&generic, &slim, &rtx50] {
            assert!(check_modes(list).is_empty());
        }

        assert_eq!(generic.len(), 18);
        assert_eq!(slim.len(), 16);
        assert_eq!(rtx50.len(), 22);
        assert_eq!(
            names(&generic),
            [
                "Off",
                "Direct",
                "Rainbow Wave",
                "Magic",
                "Color Cycle",
                "Patrolling",
                "Streaming",
                "Lightning",
                "Wave",
                "Meteor",
                "Stack",
                "Rhythm",
                "Flowing",
                "Whirling",
                "Fade In",
                "Breathing",
                "Flashing",
                "Double Flashing",
            ]
        );
        assert!(find_mode(&slim, "Stack").is_none() && find_mode(&slim, "Rhythm").is_none());
        assert_eq!(
            names(&rtx50)[18..],
            ["Twisting", "Laminating", "Marquee", "Arrow"]
        );

        for (device, subsystem) in V2_WITHOUT_STACK_RHYTHM {
            assert!(find_mode(&v2_modes(device, subsystem), "Rhythm").is_none());
        }

        // Every registered card yields a consistent list
        for card in V2_CARDS.iter() {
            assert!(check_modes(&v2_modes(card.device, card.subsystem_device)).is_empty());
        }
    }

    #[test]
    fn version_two_mode_parameters_match_openrgb() {
        let generic = v2_modes(RTX_4090.0, RTX_4090.1);
        let direct = &generic[1];

        assert_eq!((direct.brightness_min, direct.brightness_max), (1, 5));
        assert!(!direct.has_speed());

        let rainbow = &generic[2];
        assert_eq!(rainbow.value, 0x08);
        assert_eq!(rainbow.defaults.color_mode, ColorMode::Random);
        assert_eq!(rainbow.directions(), [Direction::Left, Direction::Right]);
        assert_eq!(rainbow.defaults.direction, Direction::Left);

        let cycle = &generic[4];
        assert_eq!(cycle.value, 0x07);
        assert_eq!((cycle.colors_min, cycle.colors_max), (1, 3));
        assert_eq!(cycle.defaults.colors, V2_EFFECT_COLORS.to_vec());

        let wave = &generic[8];
        assert_eq!(wave.value, 0x08);
        assert!(wave.has_mode_colors() && wave.directions().len() == 2);

        let fade = &generic[14];
        assert_eq!((fade.colors_min, fade.colors_max), (1, 2));
        assert_eq!(fade.defaults.colors, V2_EFFECT_COLORS[..2].to_vec());

        // RTX 50: rainbow variants
        let rtx50 = v2_modes(RTX_5090.0, RTX_5090.1);
        let rhythm = &rtx50[find_mode(&rtx50, "Rhythm").unwrap()];
        assert_eq!(rhythm.value, 0x0B);
        assert_eq!(rhythm.defaults.color_mode, ColorMode::Random);
        assert!(rhythm.has(ModeFlags::PER_LED_COLOR | ModeFlags::RANDOM_COLOR));

        let flowing = &rtx50[find_mode(&rtx50, "Flowing").unwrap()];
        assert_eq!(flowing.defaults.color_mode, ColorMode::PerLed);
        assert!(flowing.has(ModeFlags::RANDOM_COLOR));
        assert!(!generic[find_mode(&generic, "Flowing").unwrap()].has(ModeFlags::RANDOM_COLOR));
        assert_eq!(generic[find_mode(&generic, "Rhythm").unwrap()].value, 0x0C);
    }

    #[test]
    fn version_two_direct_is_the_static_sequence() {
        let color = Rgb::new(0xAA, 0xBB, 0xCC);
        let direct = v2_log(RTX_4090, "Direct", choice("Direct"), color);
        let mut expected = Fake::default();

        write_static(&mut expected, Version::V2, color).unwrap();

        assert_eq!(direct.log, expected.log);
        assert_eq!(direct.pauses.len(), 7);
    }

    #[test]
    fn version_two_rainbow_wave_sets_direction_speed_and_brightness() {
        let wave = v2_log(
            RTX_4090,
            "Rainbow Wave",
            ModeChoice {
                speed: Some(0),
                brightness: Some(2),
                direction: Some(Direction::Right),
                ..choice("Rainbow Wave")
            },
            Rgb::WHITE,
        );

        assert_eq!(
            wave.writes,
            vec![
                (0x46, 0x00),
                (0x2E, 0x00),
                (0x22, 0x1C),
                (0x36, 40),
                (0x38, 0x04),
                (0x22, 0x08),
            ]
        );
        assert_eq!(wave.pauses, vec![V2_WRITE_PAUSE; 6]);

        let left = v2_log(RTX_4090, "Rainbow Wave", choice("Rainbow Wave"), Rgb::WHITE);
        assert_eq!(left.writes[0], (0x46, 0x02));
    }

    #[test]
    fn version_two_colour_modes_write_the_colour_blocks() {
        let colors = vec![
            Rgb::new(0x11, 0x22, 0x33),
            Rgb::new(0x44, 0x55, 0x66),
            Rgb::new(0x77, 0x88, 0x99),
        ];
        let wave = v2_log(
            RTX_4090,
            "Wave",
            ModeChoice {
                colors: Some(colors.clone()),
                direction: Some(Direction::Left),
                ..choice("Wave")
            },
            Rgb::WHITE,
        );

        assert_eq!(
            wave.log,
            vec![
                (0x46, vec![0x02 | 0x01]),
                (0x2E, vec![0x00]),
                (0x22, vec![0x1C]),
                (0x27, vec![0x33, 0x22, 0x11]),
                (0x28, vec![0x66, 0x55, 0x44]),
                (0x29, vec![0x99, 0x88, 0x77]),
                (0x36, vec![100]),
                (0x38, vec![0x02]),
                (0x22, vec![0x08]),
            ]
        );
        // The block writes are paced like the register writes
        assert_eq!(wave.pauses.len(), 9);

        let cycle = v2_log(
            RTX_4090,
            "Color Cycle",
            ModeChoice {
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..choice("Color Cycle")
            },
            Rgb::WHITE,
        );

        // One colour chosen: the other two keep OpenRGB's initial colours
        assert_eq!(
            cycle.log,
            vec![
                (0x2E, vec![0x00]),
                (0x22, vec![0x1C]),
                (0x46, vec![0x01]),
                (0x27, vec![3, 2, 1]),
                (0x28, vec![0x00, 0xFF, 0x00]),
                (0x29, vec![0xFF, 0x00, 0x00]),
                (0x36, vec![100]),
                (0x38, vec![0x02]),
                (0x22, vec![0x07]),
            ]
        );

        let breathing = v2_log(
            RTX_4090,
            "Breathing",
            ModeChoice {
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..choice("Breathing")
            },
            Rgb::WHITE,
        );

        assert_eq!(
            breathing.log[2..5],
            [
                (0x27, vec![3, 2, 1]),
                (0x28, vec![6, 5, 4]),
                (0x36, vec![100]),
            ]
        );
        assert_eq!(breathing.log.last(), Some(&(0x22, vec![0x04])));
    }

    #[test]
    fn version_two_random_modes_send_no_colours() {
        let magic = v2_log(RTX_4090, "Magic", choice("Magic"), Rgb::WHITE);

        assert_eq!(
            magic.writes,
            vec![
                (0x2E, 0x00),
                (0x22, 0x1C),
                (0x46, 0x00),
                (0x36, 100),
                (0x38, 0x02),
                (0x22, 0x07),
            ]
        );

        let off = v2_log(RTX_4090, "Off", choice("Off"), Rgb::WHITE);

        assert_eq!(off.writes, vec![(0x2E, 0x00), (0x22, 0x1C), (0x22, 0x01)]);
    }

    #[test]
    fn version_two_per_led_modes_send_the_led_colour() {
        let flashing = v2_log(RTX_4090, "Flashing", choice("Flashing"), Rgb::new(7, 8, 9));

        assert_eq!(
            flashing.writes,
            vec![
                (0x2E, 0x00),
                (0x22, 0x1C),
                (0x30, 7),
                (0x31, 8),
                (0x32, 9),
                (0x36, 100),
                (0x38, 0x02),
                (0x22, 0x02),
            ]
        );
    }

    #[test]
    fn rtx_50_rainbow_variants_use_the_next_mode_value() {
        let per_led = v2_log(RTX_5090, "Marquee", choice("Marquee"), Rgb::new(1, 2, 3));

        assert_eq!(
            per_led.log,
            vec![
                (0x2E, vec![0x00]),
                (0x22, vec![0x1C]),
                (0x27, vec![3, 2, 1]),
                (0x36, vec![100]),
                (0x38, vec![0x02]),
                (0x22, vec![0x18]),
            ]
        );

        let rainbow = v2_log(
            RTX_5090,
            "Marquee",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..choice("Marquee")
            },
            Rgb::new(1, 2, 3),
        );

        // The colour is still sent; the mode value moves to the variant
        assert_eq!(rainbow.log.last(), Some(&(0x22, vec![0x19])));
        assert_eq!(rainbow.log[2], (0x27, vec![3, 2, 1]));

        // Rhythm starts as its rainbow variant: 0x0B + 1 = 0x0C
        let rhythm = v2_log(RTX_5090, "Rhythm", choice("Rhythm"), Rgb::new(1, 2, 3));

        assert_eq!(rhythm.log.last(), Some(&(0x22, vec![0x0C])));
        assert_eq!(rhythm.log[2], (0x27, vec![3, 2, 1]));

        let arrow = v2_log(RTX_5090, "Arrow", choice("Arrow"), Rgb::WHITE);

        assert_eq!(arrow.log.last(), Some(&(0x22, vec![0x21])));

        // Without the RTX 50 variants a random choice does not exist
        let generic = v2_modes(RTX_4090.0, RTX_4090.1);
        assert!(!generic[find_mode(&generic, "Flashing").unwrap()].has(ModeFlags::RANDOM_COLOR));
    }

    #[test]
    fn no_mode_ever_writes_the_save_register() {
        for card in [RTX_4090, RTX_5090, SLIM] {
            for mode in v2_modes(card.0, card.1) {
                let settings = mode.settings(&ModeChoice::new(&mode.name));
                let mut fake = Fake::default();

                write_mode_v2(
                    &mut fake,
                    &mode,
                    &settings,
                    Rgb::WHITE,
                    V2_RAINBOW_VARIANT_DEVICES.contains(&card.0),
                )
                .unwrap();

                assert!(fake.log.iter().all(|(register, _)| *register != 0x3F));
            }
        }

        for mode in v1_modes() {
            let settings = mode.settings(&ModeChoice::new(&mode.name));
            let mut fake = Fake::default();

            write_mode_v1(&mut fake, &mode, &settings, Rgb::WHITE).unwrap();

            assert!(fake.log.iter().all(|(register, _)| *register != 0x3F));
            assert!(fake.pauses.is_empty());
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The card keeps no state in the driver: set_colors always writes
        // the static mode (and for version 2 the idle mode first), so after
        // any effect, Off included, it sends what a fresh instance sends and
        // the last mode register write is the static mode
        let color = Rgb::new(1, 2, 3);

        for version in [Version::V1, Version::V2] {
            let mut fresh = Fake::default();

            write_static(&mut fresh, version, color).unwrap();
            assert_eq!(
                fresh.writes.iter().rev().find(|write| write.0 == REG_MODE),
                Some(&(REG_MODE, MODE_STATIC))
            );
        }

        let mut checked = 0;

        for (version, modes, rainbow) in [
            (Version::V1, v1_modes(), false),
            (Version::V2, v2_modes(RTX_4090.0, RTX_4090.1), false),
            (Version::V2, v2_modes(RTX_5090.0, RTX_5090.1), true),
            (Version::V2, v2_modes(SLIM.0, SLIM.1), false),
        ] {
            let mut fresh = Fake::default();

            write_static(&mut fresh, version, color).unwrap();

            for mode in modes.iter().filter(|mode| mode.name != "Direct") {
                let settings = mode.defaults.clone();
                let mut fake = Fake::default();

                match version {
                    Version::V1 => write_mode_v1(&mut fake, mode, &settings, color),
                    Version::V2 => write_mode_v2(&mut fake, mode, &settings, color, rainbow),
                }
                .unwrap();

                // The effect ends with its own mode value, never the static
                // mode (Direct and Static share the value 0x13)
                assert_ne!(
                    fake.writes.last(),
                    Some(&(REG_MODE, MODE_STATIC)),
                    "{}",
                    mode.name
                );

                let before = fake.log.len();

                write_static(&mut fake, version, color).unwrap();
                assert_eq!(fake.log[before..], fresh.log[..], "{}", mode.name);
                checked += 1;
            }
        }

        assert!(checked > 60, "{checked} modes checked");
    }
}
