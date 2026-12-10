// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ZOTAC GAMING GeForce RTX 30 and 40 series graphics cards ("ZOTAC V2"
//! controller), lit through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `ZotacV2GPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the cards it registers, the
//! firmware-version to zone-layout table and the packet layout.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x49 on an
//! adapter whose PCI ids match one of the cards below exactly):
//!
//! 1. A plain 32-byte I2C read from 0x49 must succeed.
//! 2. The firmware version is requested with the packet
//!    `A0 F1 00 00 00 00 00 00` and read back as a 32-byte block; the text
//!    up to the first NUL is the version (for example `N612E-1011`).
//! 3. The version must be in the table of known controllers, otherwise the
//!    card is skipped and the version is logged (OpenRGB behaves the same).
//!
//! Step 2 is OpenRGB's own identification request; it changes nothing on the
//! card and is also done in a dry run. Detection never writes colours.
//!
//! [`Device::set_colors`] shows one colour in the firmware's Static mode at
//! full brightness, like OpenRGB's synchronised mode: the card is switched
//! on, then the Static configuration is written to the "synchronized" zone of
//! the idle and of the active profile. All zones of the card therefore
//! share the colour. The controller has no separate save command and none is
//! sent; OpenRGB marks every mode of this controller "automatic save", so the
//! firmware itself may keep the last written configuration across power
//! cycles. The reset command is never used.
//!
//! Lighting modes: the 15 or 16 modes of OpenRGB's `RGBController_ZotacV2GPU`
//! (Static, Breath, Fade, Wink, Flash on cards with more than one zone,
//! Random, Slide, Rainbow, Marquee, Drip, Duet and Path, with the "(circuit)"
//! variants), all with OpenRGB's `MODE_FLAG_AUTOMATIC_SAVE`. Like OpenRGB,
//! only the synchronised configuration is used (one effect for the whole
//! card) and the sound-activated effects Shine and Dance are left out.
//! [`Device::set_mode`] sends what `DeviceUpdateMode()` sends: the card is
//! switched on, then the configuration goes to the "synchronized" zone of the
//! idle and of the active profile. No reset command and no zone modes
//! (OpenRGB has none for this controller).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller on every known card.
const ADDRESS: u8 = 0x49;

/// First byte of every packet.
const REG_RGB: u8 = 0xA0;
/// `I2C_SMBUS_BLOCK_MAX`, the size of OpenRGB's read buffers.
const BLOCK_LEN: usize = 32;

/// Packet command that asks for the firmware version.
const CMD_GET_VERSION: u8 = 0xF1;

const CONFIG_IDLE: u8 = 0x00;
const CONFIG_ACTIVE: u8 = 0x01;

/// All internal zones synchronised, the external strip separate.
const SYNC_SYNCHRONIZED: u8 = 0x01;

const MODE_STATIC: u8 = 0x00;
const MODE_BREATH: u8 = 0x01;
const MODE_FADE: u8 = 0x02;
const MODE_WINK: u8 = 0x03;
const MODE_FLASH: u8 = 0x04;
const MODE_RANDOM: u8 = 0x06;
const MODE_SLIDE: u8 = 0x07;
const MODE_RAINBOW: u8 = 0x08;
const MODE_MARQUEE: u8 = 0x09;
const MODE_DRIP: u8 = 0x0A;
const MODE_DUET: u8 = 0x17;
const MODE_PATH: u8 = 0x18;
const BRIGHTNESS_FULL: u8 = 100;

const DIRECTION_LEFT: u8 = 0x00;
const DIRECTION_RIGHT: u8 = 0x01;

const CIRCUIT_ON: u8 = 0x00;
const CIRCUIT_OFF: u8 = 0x01;

/// OpenRGB's speed and brightness ranges and initial values.
const SPEED_MIN: u32 = 0;
const SPEED_MAX: u32 = 100;
const SPEED_DEFAULT: u32 = 20;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 100;

/// `ZOTAC_V2_GPU_DUET_PRESETS`: the two colours of each Duet preset.
const DUET_PRESETS: [(Rgb, Rgb); 4] = [
    (Rgb::new(0x32, 0xCF, 0xA7), Rgb::new(0x93, 0x34, 0xC2)),
    (Rgb::new(0x00, 0xC9, 0x14), Rgb::new(0x00, 0x20, 0xF5)),
    (Rgb::new(0xD1, 0xFC, 0x00), Rgb::new(0xF1, 0x0C, 0x00)),
    (Rgb::new(0xFF, 0x68, 0x7C), Rgb::new(0xD4, 0x00, 0x4D)),
];

/// The initial colour of every single-colour mode.
const INITIAL_COLOR: Rgb = Rgb::new(0, 0, 255);

/// Suffix of the "circuit" variants of Rainbow, Marquee, Drip and Duet.
const CIRCUIT_SUFFIX: &str = "(circuit)";

const SUBSYSTEM_VENDOR_ZOTAC: u16 = 0x19DA;

// PCI device ids (OpenRGB pci_ids.h)
const DEV_RTX3070_LHR: u16 = 0x2488;
const DEV_RTX3070TI: u16 = 0x2482;
const DEV_RTX3070TI_GA102: u16 = 0x2207;
const DEV_RTX3080: u16 = 0x2206;
const DEV_RTX3080_LHR: u16 = 0x2216;
const DEV_RTX3080_12G_LHR: u16 = 0x220A;
const DEV_RTX3080TI: u16 = 0x2208;
const DEV_RTX3090: u16 = 0x2204;
const DEV_RTX4070TI: u16 = 0x2782;
const DEV_RTX4080: u16 = 0x2704;
const DEV_RTX4090: u16 = 0x2684;

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

impl Model {
    const fn new(name: &'static str, device: u16, subsystem_device: u16) -> Model {
        Model {
            name,
            device,
            subsystem_device,
        }
    }

    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            NVIDIA_VEN,
            self.device,
            SUBSYSTEM_VENDOR_ZOTAC,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR_ZOTAC, self.subsystem_device
        )
    }
}

/// The 17 registrations of `ZotacV2GPUControllerDetect.cpp`, in order.
const MODELS: [Model; 17] = [
    Model::new(
        "ZOTAC GAMING GeForce RTX 3070 AMP Holo LHR",
        DEV_RTX3070_LHR,
        0x8617,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3070 Ti",
        DEV_RTX3070TI_GA102,
        0xC612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3070 Ti Trinity OC/AMP Holo",
        DEV_RTX3070TI,
        0x1653,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3080 Trinity OC",
        DEV_RTX3080,
        0x1612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3080 Trinity LHR",
        DEV_RTX3080_LHR,
        0x1612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3080 AMP Holo",
        DEV_RTX3080,
        0x3612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3080 AMP Holo LHR",
        DEV_RTX3080_LHR,
        0x3612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3080 12GB Trinity OC LHR",
        DEV_RTX3080_12G_LHR,
        0xB612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3080 Ti AMP Holo",
        DEV_RTX3080TI,
        0x2612,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 3090 AMP Extreme Holo",
        DEV_RTX3090,
        0x1619,
    ),
    Model::new("ZOTAC GAMING GeForce RTX 3090 Trinity", DEV_RTX3090, 0x1613),
    Model::new(
        "ZOTAC GAMING GeForce RTX 4070 Ti Trinity OC",
        DEV_RTX4070TI,
        0x1696,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 4070 Ti Trinity OC",
        DEV_RTX4070TI,
        0x5696,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 4080 AMP Extreme AIRO",
        DEV_RTX4080,
        0x1688,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 4080 AMP Extreme AIRO",
        DEV_RTX4080,
        0x2688,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 4090 Trinity OC",
        DEV_RTX4090,
        0x3675,
    ),
    Model::new(
        "ZOTAC GAMING GeForce RTX 4090 AMP Extreme AIRO",
        DEV_RTX4090,
        0x4675,
    ),
];

/// The LED layout of one controller firmware (OpenRGB `ZotacV2GPUConfig`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Layout {
    /// Independently configurable zones of the card itself.
    zones: u8,
    /// The card has a connector for an external LED strip.
    external_strip: bool,
}

impl Layout {
    /// Index of the "synchronized" pseudo zone (OpenRGB
    /// `FindSynchronizedZoneNum(ZOTAC_V2_GPU_SYNC_SYNCHRONIZED)`): the zone
    /// after the last real one, the external strip counting as a real one.
    fn synchronized_zone(&self) -> u8 {
        self.zones + u8::from(self.external_strip)
    }
}

/// OpenRGB's `ZOTAC_V2_GPU_CONFIG`, keyed by firmware version.
const LAYOUTS: [(&str, Layout); 12] = [
    // RTX 3070 Ti Trinity OC
    ("N653E-1013", Layout::new(2, false)),
    // RTX 3070 Ti AMP Holo
    ("N653A-1013", Layout::new(1, false)),
    // RTX 3080 Trinity OC LHR 12GB, 3090 Trinity, 3070 Ti
    ("N612E-1011", Layout::new(2, false)),
    // RTX 3080 Ti AMP Holo
    ("N612A-1012", Layout::new(2, false)),
    // RTX 3070 AMP Holo LHR
    ("N617E-1011", Layout::new(3, false)),
    // RTX 3090 AMP Core Holo
    ("N618E-1013", Layout::new(4, true)),
    // RTX 3090 AMP Extreme Holo
    ("N618A-1015", Layout::new(4, true)),
    // RTX 4070 Ti Trinity OC
    ("N696E-1040", Layout::new(1, false)),
    // RTX 4090 Trinity OC
    ("N675E-1019", Layout::new(1, true)),
    // RTX 4090 Trinity OC, alternate controller version
    ("N675E-1062", Layout::new(1, true)),
    // RTX 4080 16GB AMP Extreme AIRO
    ("N675A-1019", Layout::new(5, true)),
    // RTX 4090 AMP Extreme AIRO
    ("N675A-1062", Layout::new(5, true)),
];

impl Layout {
    const fn new(zones: u8, external_strip: bool) -> Layout {
        Layout {
            zones,
            external_strip,
        }
    }
}

fn layout_for(version: &str) -> Option<Layout> {
    LAYOUTS
        .iter()
        .find(|(known, _)| *known == version)
        .map(|(_, layout)| *layout)
}

/// What OpenRGB's `ZotacV2GPUZone` carries to the controller.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct ZoneConfig {
    mode: u8,
    color1: Rgb,
    color2: Rgb,
    color_preset: u8,
    speed: u8,
    brightness: u8,
    direction: u8,
    circuit: u8,
}

impl ZoneConfig {
    /// OpenRGB's Static mode as `DeviceUpdateMode` builds it: one colour,
    /// full brightness, no speed, left direction.
    fn static_color(color: Rgb) -> ZoneConfig {
        ZoneConfig {
            mode: MODE_STATIC,
            color1: color,
            brightness: BRIGHTNESS_FULL,
            ..ZoneConfig::default()
        }
    }
}

/// OpenRGB `SendCommand`: the 21-byte command packet.
#[allow(clippy::too_many_arguments)]
fn command_packet(
    on: bool,
    reset: bool,
    zone: u8,
    idle_active: u8,
    sync_mode: u8,
    config: &ZoneConfig,
) -> [u8; 21] {
    [
        REG_RGB,
        u8::from(on),
        u8::from(reset),
        0x00,
        0x00,
        idle_active,
        zone,
        config.mode,
        config.color1.r,
        config.color1.g,
        config.color1.b,
        config.speed,
        config.brightness,
        config.direction,
        0x00,
        sync_mode,
        config.circuit,
        config.color2.r,
        config.color2.g,
        config.color2.b,
        config.color_preset,
    ]
}

/// OpenRGB `ReadVersion`'s request packet.
const VERSION_REQUEST: [u8; 8] = [REG_RGB, CMD_GET_VERSION, 0, 0, 0, 0, 0, 0];

/// The version text of a read-back block: up to the first NUL.
fn parse_version(block: &[u8]) -> String {
    let end = block.iter().position(|&b| b == 0).unwrap_or(block.len());
    block[..end].iter().map(|&b| char::from(b)).collect()
}

/// The two I2C transfers the driver needs, so the sequences can be tested
/// without hardware.
trait Link {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusLink<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Link for BusLink<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.bus.i2c_write(self.address, bytes)
    }

    fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
        self.bus.i2c_read(self.address, buffer)
    }
}

/// OpenRGB's detector check: any successful read means something answers.
fn answers(link: &mut dyn Link) -> bool {
    let mut block = [0u8; BLOCK_LEN];
    link.read(&mut block).is_ok()
}

/// OpenRGB `ReadVersion`; `None` when either transfer fails.
fn read_version(link: &mut dyn Link) -> Option<String> {
    link.write(&VERSION_REQUEST).ok()?;

    let mut block = [0u8; BLOCK_LEN];
    link.read(&mut block).ok()?;
    Some(parse_version(&block))
}

/// Which parameters an effect of OpenRGB's mode list offers.
#[derive(Clone, Copy)]
struct Params {
    brightness: bool,
    speed: bool,
    direction: bool,
}

impl Params {
    const NONE: Params = Params {
        brightness: false,
        speed: false,
        direction: false,
    };
}

/// One mode as the OpenRGB constructor builds it: automatic save, the
/// parameters in `params`, and `colors` as the mode's own colours.
fn effect(name: &str, value: u8, params: Params, colors: &[Rgb]) -> ModeInfo {
    let mut mode = ModeInfo::new(name, u32::from(value)).with_flags(ModeFlags::AUTOMATIC_SAVE);

    if params.brightness {
        mode = mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, u32::from(BRIGHTNESS_FULL));
    }

    if params.speed {
        mode = mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT);
    }

    if params.direction {
        mode = mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    }

    if !colors.is_empty() {
        mode = mode.with_mode_colors(colors.len(), colors.len(), colors);
    }

    mode
}

/// The modes of OpenRGB's `RGBController_ZotacV2GPU` constructor. Flash
/// spans several zones, so only cards with more than one have it.
fn mode_list(layout: Layout) -> Vec<ModeInfo> {
    let blue = [INITIAL_COLOR];
    let speed = Params {
        speed: true,
        ..Params::NONE
    };
    let brightness_speed = Params {
        brightness: true,
        speed: true,
        direction: false,
    };
    let moving = Params {
        direction: true,
        ..speed
    };
    let brightness_moving = Params {
        brightness: true,
        ..moving
    };
    let duet = [DUET_PRESETS[1].0, DUET_PRESETS[1].1];

    let mut modes = vec![
        effect(
            "Static",
            MODE_STATIC,
            Params {
                brightness: true,
                ..Params::NONE
            },
            &blue,
        ),
        effect("Breath", MODE_BREATH, brightness_speed, &blue),
        effect("Fade", MODE_FADE, speed, &[]),
        effect("Wink", MODE_WINK, brightness_speed, &blue),
    ];

    if layout.zones > 1 {
        modes.push(effect("Flash", MODE_FLASH, speed, &[]));
    }

    modes.push(effect("Random", MODE_RANDOM, brightness_speed, &blue));
    modes.push(effect("Slide", MODE_SLIDE, brightness_moving, &blue));
    modes.push(effect("Rainbow", MODE_RAINBOW, moving, &[]));
    modes.push(effect("Rainbow (circuit)", MODE_RAINBOW, moving, &[]));
    modes.push(effect("Marquee", MODE_MARQUEE, brightness_moving, &blue));
    modes.push(effect(
        "Marquee (circuit)",
        MODE_MARQUEE,
        brightness_moving,
        &blue,
    ));
    modes.push(effect("Drip", MODE_DRIP, brightness_moving, &blue));
    modes.push(effect(
        "Drip (circuit)",
        MODE_DRIP,
        brightness_moving,
        &blue,
    ));
    modes.push(effect("Duet", MODE_DUET, moving, &duet));
    modes.push(effect("Duet (circuit)", MODE_DUET, moving, &duet));
    modes.push(effect(
        "Path",
        MODE_PATH,
        Params {
            brightness: true,
            ..moving
        },
        &[],
    ));

    modes
}

/// The configuration OpenRGB's `DeviceUpdateMode()` builds from the active
/// mode and its settings.
fn mode_config(mode: &ModeInfo, settings: &ModeSettings) -> ZoneConfig {
    let value = mode.value as u8;
    let color1 = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
    let color2 = settings.colors.get(1).copied().unwrap_or(Rgb::BLACK);

    // "This is probably not strictly necessary" in OpenRGB: Duet names its
    // preset when the colours match one, else the "custom" index after them
    let color_preset = if value == MODE_DUET {
        DUET_PRESETS
            .iter()
            .position(|&(first, second)| first == color1 && second == color2)
            .unwrap_or(DUET_PRESETS.len())
    } else {
        0
    };

    let circuit = if matches!(value, MODE_RAINBOW | MODE_MARQUEE | MODE_DRIP | MODE_DUET) {
        if mode.name.contains(CIRCUIT_SUFFIX) {
            CIRCUIT_ON
        } else {
            CIRCUIT_OFF
        }
    } else {
        0
    };

    ZoneConfig {
        mode: value,
        color1,
        color2,
        color_preset: color_preset as u8,
        speed: settings.speed as u8,
        brightness: settings.brightness as u8,
        direction: if settings.direction == Direction::Right {
            DIRECTION_RIGHT
        } else {
            DIRECTION_LEFT
        },
        circuit,
    }
}

/// Shows `color` on the whole card: `TurnOnOff(true)`, then the Static
/// configuration for the idle and the active profile.
fn write_color(link: &mut dyn Link, layout: Layout, color: Rgb) -> io::Result<()> {
    write_config(link, layout, &ZoneConfig::static_color(color))
}

/// OpenRGB's `DeviceUpdateMode()`: `TurnOnOff(true)`, then `config` for the
/// idle and the active profile of the synchronized zone.
fn write_config(link: &mut dyn Link, layout: Layout, config: &ZoneConfig) -> io::Result<()> {
    // TurnOnOff(true): everything else zero
    link.write(&command_packet(
        true,
        false,
        0,
        0,
        0,
        &ZoneConfig::default(),
    ))?;

    let zone = layout.synchronized_zone();

    for profile in [CONFIG_IDLE, CONFIG_ACTIVE] {
        link.write(&command_packet(
            true,
            false,
            zone,
            profile,
            SYNC_SYNCHRONIZED,
            config,
        ))?;
    }

    Ok(())
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ZotacV2Gpu)]
}

struct ZotacV2Gpu;

impl ZotacV2Gpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<ZotacGpu> {
        let version = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut link = BusLink {
                bus: &mut bus,
                address: ADDRESS,
            };

            if !answers(&mut link) {
                return None;
            }

            read_version(&mut link).unwrap_or_default()
        };

        let Some(layout) = layout_for(&version) else {
            ctx.log(format!(
                "{}: unrecognised controller version `{version}` on {}, card skipped",
                model.name, adapter.info.name
            ));
            return None;
        };

        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(ADDRESS),
            name: model.name.to_string(),
            vendor: "ZOTAC".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}, firmware {version}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("GPU Zone", 1)],
        };

        Some(ZotacGpu {
            info,
            bus: adapter.bus.clone(),
            layout,
        })
    }
}

impl Driver for ZotacV2Gpu {
    fn name(&self) -> &'static str {
        "zotac_v2_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<ZotacGpu> = Vec::new();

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
                        .filter(|other| {
                            other.info.id.split('#').next() == Some(gpu.info.id.as_str())
                        })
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
        import_with(controller, &smbus::enumerate_adapters())
    }
}

/// The `N` of a `(/dev/i2c-N)` location.
fn location_adapter_number(location: &str) -> Option<u32> {
    let rest = &location[location.find("(/dev/i2c-")? + "(/dev/i2c-".len()..];
    let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
    digits.parse().ok()
}

/// Maps an OpenRGB controller to the id `detect()` would give the card.
/// Two registrations share the names of the RTX 4070 Ti Trinity OC and the
/// RTX 4080 AMP Extreme AIRO; the adapter named in the location tells them
/// apart.
fn import_with(controller: &OpenRgbController, adapters: &[AdapterInfo]) -> Option<DeviceConfig> {
    let candidates: Vec<&Model> = MODELS
        .iter()
        .filter(|model| model.name == controller.name)
        .collect();
    let (_, address) = controller.i2c_location()?;
    let adapter = location_adapter_number(&controller.location)
        .and_then(|number| adapters.iter().find(|adapter| adapter.number == number));

    let model = match (candidates.as_slice(), adapter) {
        ([], _) => return None,
        ([only], _) => *only,
        (several, Some(adapter)) => *several.iter().find(|model| model.matches(adapter))?,
        // Ambiguous and the card is not in this system
        (_, None) => return None,
    };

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

/// A detected card.
struct ZotacGpu {
    info: DeviceInfo,
    bus: SharedBus,
    layout: Layout,
}

impl Device for ZotacGpu {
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
        let mut link = BusLink {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_color(&mut link, self.layout, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.layout)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = self.modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let config = mode_config(mode, settings);

        let mut bus = smbus::lock(&self.bus);
        let mut link = BusLink {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_config(&mut link, self.layout, &config).map_err(|err| {
            Error::io(
                format!("writing mode {} to {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use crate::openrgb;
    use std::collections::HashSet;

    /// A scripted controller that records what is written to it.
    #[derive(Default)]
    struct Fake {
        /// Answers to successive reads; the last one repeats.
        reads: Vec<io::Result<Vec<u8>>>,
        read_count: usize,
        writes: Vec<Vec<u8>>,
        fail_write_at: Option<usize>,
    }

    impl Link for Fake {
        fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push(bytes.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            let index = self.read_count.min(self.reads.len() - 1);
            self.read_count += 1;

            match &self.reads[index] {
                Ok(bytes) => {
                    buffer.fill(0);
                    buffer[..bytes.len()].copy_from_slice(bytes);
                    Ok(())
                }
                Err(_) => Err(io::Error::other("nak")),
            }
        }
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 17);

        // No adapter can match two registrations
        let keys: HashSet<(u16, u16)> = MODELS
            .iter()
            .map(|model| (model.device, model.subsystem_device))
            .collect();
        assert_eq!(keys.len(), MODELS.len());

        let first = &MODELS[0];
        assert_eq!(first.name, "ZOTAC GAMING GeForce RTX 3070 AMP Holo LHR");
        assert_eq!(first.device_id(0x49), "i2c-pci:10de:2488:19da:8617:0x49");

        let last = &MODELS[16];
        assert_eq!(last.name, "ZOTAC GAMING GeForce RTX 4090 AMP Extreme AIRO");
        assert_eq!(last.device_id(0x49), "i2c-pci:10de:2684:19da:4675:0x49");

        // The two registrations that share a name differ in the subsystem
        assert_eq!(MODELS[11].name, MODELS[12].name);
        assert_eq!(
            [MODELS[11].subsystem_device, MODELS[12].subsystem_device],
            [0x1696, 0x5696]
        );
        assert_eq!(MODELS[13].name, MODELS[14].name);
    }

    #[test]
    fn layouts_and_synchronized_zone() {
        assert_eq!(LAYOUTS.len(), 12);
        let versions: HashSet<&str> = LAYOUTS.iter().map(|(version, _)| *version).collect();
        assert_eq!(versions.len(), 12);

        assert_eq!(layout_for("N612E-1011"), Some(Layout::new(2, false)));
        assert_eq!(layout_for("N612E-1011").unwrap().synchronized_zone(), 2);
        // The external strip counts as a real zone
        assert_eq!(layout_for("N618A-1015").unwrap().synchronized_zone(), 5);
        assert_eq!(layout_for("N675E-1019").unwrap().synchronized_zone(), 2);
        assert_eq!(layout_for("N675A-1062").unwrap().synchronized_zone(), 6);
        assert_eq!(layout_for("N653A-1013").unwrap().synchronized_zone(), 1);
        assert_eq!(layout_for("N696E-1040").unwrap().synchronized_zone(), 1);
        assert_eq!(layout_for("N000X-0000"), None);
        assert_eq!(layout_for(""), None);
    }

    #[test]
    fn parses_versions() {
        let mut block = [0u8; 32];
        block[..10].copy_from_slice(b"N612E-1011");
        assert_eq!(parse_version(&block), "N612E-1011");
        assert_eq!(parse_version(b"AB\0CD"), "AB");
        assert_eq!(parse_version(&[0; 32]), "");
        assert_eq!(parse_version(b"full"), "full");
    }

    #[test]
    fn version_request_and_read() {
        // The bytes of the NvAPI trace in OpenRGB's documentation
        let mut fake = Fake {
            reads: vec![Ok(vec![
                0x4E, 0x36, 0x31, 0x32, 0x45, 0x2D, 0x31, 0x30, 0x31, 0x31,
            ])],
            ..Fake::default()
        };

        assert_eq!(read_version(&mut fake).as_deref(), Some("N612E-1011"));
        assert_eq!(
            fake.writes,
            vec![vec![0xA0, 0xF1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]]
        );

        let mut broken = Fake {
            fail_write_at: Some(0),
            reads: vec![Ok(vec![])],
            ..Fake::default()
        };
        assert_eq!(read_version(&mut broken), None);
        assert_eq!(broken.read_count, 0);

        let mut silent = Fake {
            reads: vec![Err(io::Error::other("nak"))],
            ..Fake::default()
        };
        assert_eq!(read_version(&mut silent), None);
        assert!(!answers(&mut silent));
        assert!(answers(&mut Fake {
            reads: vec![Ok(vec![])],
            ..Fake::default()
        }));
    }

    #[test]
    fn packet_layout() {
        let config = ZoneConfig {
            mode: 0x17,
            color1: Rgb::new(1, 2, 3),
            color2: Rgb::new(4, 5, 6),
            color_preset: 7,
            speed: 8,
            brightness: 9,
            direction: 10,
            circuit: 11,
        };

        assert_eq!(
            command_packet(true, true, 12, 1, 2, &config),
            [0xA0, 1, 1, 0, 0, 1, 12, 0x17, 1, 2, 3, 8, 9, 10, 0, 2, 11, 4, 5, 6, 7]
        );
        assert_eq!(
            command_packet(false, false, 0, 0, 0, &ZoneConfig::default()),
            [0xA0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn writes_static_to_idle_and_active() {
        let mut fake = Fake::default();
        let layout = Layout::new(2, false);
        write_color(&mut fake, layout, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(fake.writes.len(), 3);

        // TurnOnOff(true)
        assert_eq!(
            fake.writes[0],
            vec![0xA0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );

        // SetMode(idle) then SetMode(active), zone 2, synchronized, static,
        // full brightness
        for (index, profile) in [(1, 0u8), (2, 1u8)] {
            assert_eq!(
                fake.writes[index],
                vec![
                    0xA0, 1, 0, 0, 0, profile, 2, 0, 0x11, 0x22, 0x33, 0, 100, 0, 0, 1, 0, 0, 0, 0,
                    0
                ]
            );
        }
    }

    fn mode_index(modes: &[ModeInfo], name: &str) -> usize {
        modes
            .iter()
            .position(|mode| mode.name == name)
            .unwrap_or_else(|| panic!("no mode {name}"))
    }

    /// What `set_mode` would send for the named mode with `choice`.
    fn mode_packets(layout: Layout, name: &str, choice: &ModeChoice) -> Vec<Vec<u8>> {
        let modes = mode_list(layout);
        let mode = &modes[mode_index(&modes, name)];
        let config = mode_config(mode, &mode.settings(choice));
        let mut fake = Fake::default();

        write_config(&mut fake, layout, &config).unwrap();
        fake.writes
    }

    #[test]
    fn mode_lists_are_consistent() {
        for (version, layout) in LAYOUTS {
            let modes = mode_list(layout);

            assert!(check_modes(&modes).is_empty(), "{version}");
            assert_eq!(
                modes.len(),
                if layout.zones > 1 { 16 } else { 15 },
                "{version}"
            );
            assert!(modes.iter().all(ModeInfo::saves_automatically));
            assert_eq!(
                modes.iter().any(|mode| mode.name == "Flash"),
                layout.zones > 1,
                "{version}"
            );
        }
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list(Layout::new(2, false));
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Static",
                "Breath",
                "Fade",
                "Wink",
                "Flash",
                "Random",
                "Slide",
                "Rainbow",
                "Rainbow (circuit)",
                "Marquee",
                "Marquee (circuit)",
                "Drip",
                "Drip (circuit)",
                "Duet",
                "Duet (circuit)",
                "Path",
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0, 1, 2, 3, 4, 6, 7, 8, 8, 9, 9, 10, 10, 0x17, 0x17, 0x18]
        );

        let automatic = ModeFlags::AUTOMATIC_SAVE;
        let statik = &modes[0];
        assert_eq!(
            statik.flags,
            automatic | ModeFlags::BRIGHTNESS | ModeFlags::MODE_SPECIFIC_COLOR
        );
        assert_eq!(statik.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(statik.defaults.colors, vec![Rgb::new(0, 0, 255)]);
        assert_eq!((statik.colors_min, statik.colors_max), (1, 1));
        assert_eq!(
            (
                statik.brightness_min,
                statik.brightness_max,
                statik.defaults.brightness
            ),
            (0, 100, 100)
        );

        let fade = &modes[2];
        assert_eq!(fade.flags, automatic | ModeFlags::SPEED);
        assert_eq!(fade.defaults.color_mode, ColorMode::None);
        assert_eq!(
            (fade.speed_min, fade.speed_max, fade.defaults.speed),
            (0, 100, 20)
        );

        let slide = &modes[mode_index(&modes, "Slide")];
        assert_eq!(
            slide.flags,
            automatic
                | ModeFlags::BRIGHTNESS
                | ModeFlags::SPEED
                | ModeFlags::MODE_SPECIFIC_COLOR
                | ModeFlags::DIRECTION_LR
        );
        assert_eq!(slide.defaults.direction, Direction::Left);

        let rainbow = &modes[mode_index(&modes, "Rainbow")];
        assert_eq!(
            rainbow.flags,
            automatic | ModeFlags::SPEED | ModeFlags::DIRECTION_LR
        );

        let duet = &modes[mode_index(&modes, "Duet")];
        assert_eq!(
            duet.flags,
            automatic | ModeFlags::SPEED | ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::DIRECTION_LR
        );
        assert_eq!((duet.colors_min, duet.colors_max), (2, 2));
        assert_eq!(
            duet.defaults.colors,
            vec![Rgb::new(0x00, 0xC9, 0x14), Rgb::new(0x00, 0x20, 0xF5)]
        );

        let path = &modes[mode_index(&modes, "Path")];
        assert_eq!(
            path.flags,
            automatic | ModeFlags::BRIGHTNESS | ModeFlags::SPEED | ModeFlags::DIRECTION_LR
        );
        assert_eq!(path.defaults.color_mode, ColorMode::None);

        // Without the Flash mode the later ones keep their order
        let single = mode_list(Layout::new(1, true));
        assert_eq!(single[4].name, "Random");
    }

    #[test]
    fn static_mode_equals_set_colors() {
        // The Static mode with the colour set_colors shows, at full brightness
        let blue = Rgb::new(1, 2, 3);
        let choice = ModeChoice {
            name: "Static".into(),
            colors: Some(vec![blue]),
            ..ModeChoice::default()
        };
        let layout = Layout::new(2, false);
        let mut direct = Fake::default();
        write_color(&mut direct, layout, blue).unwrap();

        assert_eq!(mode_packets(layout, "Static", &choice), direct.writes);
    }

    /// `ZotacGpu::set_colors` needs a real bus, so [`write_color`], which it
    /// calls, is tested: it keeps no state and rewrites the whole Static
    /// configuration (power on, idle and active profile) every time.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);

        for (version, layout) in LAYOUTS {
            let mut fresh = Fake::default();
            write_color(&mut fresh, layout, color).unwrap();
            assert_eq!(fresh.writes.len(), 3, "{version}");

            for mode in mode_list(layout) {
                let config = mode_config(&mode, &mode.defaults);
                let mut fake = Fake::default();
                write_config(&mut fake, layout, &config).unwrap();
                fake.writes.clear();

                write_color(&mut fake, layout, color).unwrap();

                assert_eq!(fake.writes, fresh.writes, "{version} after {}", mode.name);
                // Every profile is back to the Static mode
                assert!(fake.writes[1..]
                    .iter()
                    .all(|packet| packet[7] == MODE_STATIC));
            }
        }
    }

    #[test]
    fn breath_sends_speed_brightness_and_colour() {
        let choice = ModeChoice {
            name: "Breath".into(),
            speed: Some(55),
            brightness: Some(40),
            colors: Some(vec![Rgb::new(0x11, 0x22, 0x33)]),
            ..ModeChoice::default()
        };
        let packets = mode_packets(Layout::new(1, true), "Breath", &choice);

        assert_eq!(packets.len(), 3);
        assert_eq!(
            packets[0],
            vec![0xA0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );

        // Zone 2 (one zone plus the external strip, then the synchronized one)
        for (index, profile) in [(1, 0u8), (2, 1u8)] {
            assert_eq!(
                packets[index],
                vec![
                    0xA0, 1, 0, 0, 0, profile, 2, 0x01, 0x11, 0x22, 0x33, 55, 40, 0, 0, 1, 0, 0, 0,
                    0, 0
                ]
            );
        }
    }

    #[test]
    fn modes_without_brightness_or_speed_send_zero() {
        let packets = mode_packets(Layout::new(2, false), "Fade", &ModeChoice::default());

        // Speed 20 (initial), brightness 0, no colours
        assert_eq!(
            packets[1],
            vec![0xA0, 1, 0, 0, 0, 0, 2, 0x02, 0, 0, 0, 20, 0, 0, 0, 1, 0, 0, 0, 0, 0]
        );

        let packets = mode_packets(Layout::new(2, false), "Static", &ModeChoice::default());
        // Static has no speed: byte 11 is 0, brightness 100
        assert_eq!(packets[1][11..13], [0, 100]);
    }

    #[test]
    fn direction_and_circuit() {
        let right = ModeChoice {
            direction: Some(Direction::Right),
            ..ModeChoice::default()
        };
        let layout = Layout::new(2, false);

        // Rainbow: direction right, circuit off (0x01)
        let rainbow = mode_packets(layout, "Rainbow", &right);
        assert_eq!(rainbow[1][7], 0x08);
        assert_eq!(rainbow[1][13], 1);
        assert_eq!(rainbow[1][16], CIRCUIT_OFF);

        // The circuit variant: same value, circuit on (0x00), left by default
        let circuit = mode_packets(layout, "Rainbow (circuit)", &ModeChoice::default());
        assert_eq!(circuit[1][7], 0x08);
        assert_eq!(circuit[1][13], 0);
        assert_eq!(circuit[1][16], CIRCUIT_ON);

        // Modes outside the circuit family send 0
        assert_eq!(mode_packets(layout, "Slide", &right)[1][16], 0);
        assert_eq!(mode_packets(layout, "Path", &right)[1][16], 0);
        assert_eq!(mode_packets(layout, "Path", &right)[1][13], 1);

        let marquee = mode_packets(layout, "Marquee (circuit)", &right);
        assert_eq!(marquee[1][7], 0x09);
        assert_eq!(marquee[1][16], CIRCUIT_ON);
        let drip = mode_packets(layout, "Drip", &ModeChoice::default());
        assert_eq!(drip[1][7], 0x0A);
        assert_eq!(drip[1][16], CIRCUIT_OFF);
    }

    #[test]
    fn duet_sends_two_colours_and_the_preset() {
        let layout = Layout::new(5, true);

        // The initial colours are preset 1
        let initial = mode_packets(layout, "Duet", &ModeChoice::default());
        assert_eq!(
            initial[1],
            vec![
                0xA0,
                1,
                0,
                0,
                0,
                0,
                6,
                0x17,
                0x00,
                0xC9,
                0x14,
                20,
                0,
                0,
                0,
                1,
                CIRCUIT_OFF,
                0x00,
                0x20,
                0xF5,
                1
            ]
        );

        // Any other pair is the custom preset, one past the four presets
        let custom = ModeChoice {
            colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
            ..ModeChoice::default()
        };
        let packets = mode_packets(layout, "Duet (circuit)", &custom);
        assert_eq!(packets[2][5..9], [1, 6, 0x17, 1]);
        assert_eq!(packets[2][16], CIRCUIT_ON);
        assert_eq!(packets[2][17..21], [4, 5, 6, 4]);

        // The last preset
        let last = ModeChoice {
            colors: Some(vec![DUET_PRESETS[3].0, DUET_PRESETS[3].1]),
            ..ModeChoice::default()
        };
        assert_eq!(mode_packets(layout, "Duet", &last)[1][20], 3);

        // Other modes never send a preset
        assert_eq!(
            mode_packets(layout, "Path", &ModeChoice::default())[1][20],
            0
        );
    }

    #[test]
    fn modes_never_send_a_reset() {
        for (_, layout) in LAYOUTS {
            for mode in mode_list(layout) {
                let packets = mode_packets(
                    layout,
                    &mode.name,
                    &ModeChoice {
                        name: mode.name.clone(),
                        ..ModeChoice::default()
                    },
                );

                assert_eq!(packets.len(), 3, "{}", mode.name);
                assert!(packets.iter().all(|packet| packet[2] == 0), "{}", mode.name);
                // Always the synchronized zone, never another zone
                assert!(packets[1..]
                    .iter()
                    .all(|packet| packet[6] == layout.synchronized_zone()));
            }
        }
    }

    #[test]
    fn a_failed_write_stops_the_sequence() {
        let mut fake = Fake {
            fail_write_at: Some(1),
            ..Fake::default()
        };
        assert!(write_color(&mut fake, Layout::new(1, true), Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 1);
    }

    #[test]
    fn never_sends_a_reset() {
        let mut fake = Fake::default();
        write_color(&mut fake, Layout::new(5, true), Rgb::new(9, 9, 9)).unwrap();
        // Byte 2 of every packet is the reset flag
        assert!(fake.writes.iter().all(|packet| packet[2] == 0));
    }

    fn adapter(number: u32, device: u16, subsystem_device: u16) -> AdapterInfo {
        AdapterInfo {
            number,
            name: "NVIDIA i2c adapter 1 at 1:00.0".into(),
            dev_path: format!("/dev/i2c-{number}").into(),
            pci_vendor: NVIDIA_VEN,
            pci_device: device,
            pci_subsystem_vendor: SUBSYSTEM_VENDOR_ZOTAC,
            pci_subsystem_device: subsystem_device,
            port_id: 1,
        }
    }

    fn profile(name: &str, number: u32) -> OpenRgbController {
        let profile = format!(
            r#"{{"controllers": [{{"name": "{name}", "active_mode": 0,
            "modes": [{{"name": "Static"}}],
            "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-{number}), address 0x49",
            "colors": [65280]}}]}}"#
        );
        openrgb::parse_profile(&profile).unwrap().remove(0)
    }

    #[test]
    fn matches_adapters_by_all_four_pci_ids() {
        assert!(MODELS[15].matches(&adapter(3, DEV_RTX4090, 0x3675)));
        assert!(!MODELS[15].matches(&adapter(3, DEV_RTX4090, 0x4675)));
        assert!(!MODELS[15].matches(&adapter(3, DEV_RTX4080, 0x3675)));

        let mut other_vendor = adapter(3, DEV_RTX4090, 0x3675);
        other_vendor.pci_subsystem_vendor = 0x1043;
        assert!(!MODELS[15].matches(&other_vendor));
    }

    #[test]
    fn imports_unique_and_ambiguous_names() {
        let adapters = [
            adapter(5, DEV_RTX4070TI, 0x5696),
            adapter(6, DEV_RTX3090, 0x1613),
        ];

        let unique = import_with(
            &profile("ZOTAC GAMING GeForce RTX 3090 Trinity", 6),
            &adapters,
        )
        .expect("unique name");
        assert_eq!(unique.id, "i2c-pci:10de:2204:19da:1613:0x49");
        assert_eq!(unique.colors, vec![Rgb::new(0, 255, 0)]);

        // The shared name is resolved through the adapter in the location
        let ambiguous = import_with(
            &profile("ZOTAC GAMING GeForce RTX 4070 Ti Trinity OC", 5),
            &adapters,
        )
        .expect("ambiguous name");
        assert_eq!(ambiguous.id, "i2c-pci:10de:2782:19da:5696:0x49");

        // Card not in the system: ambiguous names cannot be mapped
        assert!(import_with(
            &profile("ZOTAC GAMING GeForce RTX 4070 Ti Trinity OC", 9),
            &adapters
        )
        .is_none());

        assert!(import_with(
            &profile("ZOTAC GAMING GeForce RTX 5090 SOLID OC", 6),
            &adapters
        )
        .is_none());
    }

    #[test]
    fn location_parsing() {
        assert_eq!(
            location_adapter_number(
                "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-12), address 0x49"
            ),
            Some(12)
        );
        assert_eq!(location_adapter_number("HID: /dev/hidraw3"), None);
    }
}
