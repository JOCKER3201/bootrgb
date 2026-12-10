// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ZOTAC GAMING GeForce RTX 50 series graphics cards, lit through the
//! NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `ZotacBlackwellGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! register map, the cards it registers, their zone tables and the write
//! sequence. One difference: OpenRGB gives the RTX 5090 SOLID OC two zones,
//! but the card has a third one, zone index 2, the infinity mirror on its
//! front. Writing a colour to zone 2 lit the mirror on real hardware
//! (firmware N762A-2008e, 10 Dec 2026) while zones 0 and 1 kept theirs. The
//! RTX 5090 D SOLID OC keeps OpenRGB's two zones until that is checked on
//! one.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x4B on an
//! adapter whose PCI ids match one of the cards below exactly):
//!
//! 1. `read_byte_data(0x4B, 0x10)` must succeed.
//! 2. The firmware version is read from register 0xF0 as a 32-byte I2C
//!    block: bytes up to the first NUL, trailing 0xFF and spaces trimmed,
//!    non-empty, printable ASCII only.
//! 3. On the RTX 5090 SOLID OC (device 0x2B85, subsystem 0x1761) a bus is
//!    accepted only when step 2 yields a valid string; the read is tried up
//!    to three times, 50 ms apart. That card exposes the same ACK on two
//!    NVIDIA adapters and only one is the controller. Other cards are
//!    accepted with the version "Unknown" when step 2 fails. This phantom
//!    rule is a local OpenRGB patch (not in upstream release 1.1).
//!
//! Detection only reads. Writes happen in [`Device::set_colors`]: for each
//! zone the 16 registers 0x20-0x2F are written byte by byte (3 ms apart),
//! then 0x17 = 0x01 commits them (10 ms pause). The zone is shown in the
//! firmware's Static mode at full brightness. There is no separate flash
//! command on this controller and none is ever sent; OpenRGB marks all of
//! its modes "automatic save", so the firmware itself may keep the last
//! committed state across power cycles.
//!
//! Lighting modes ([`Device::modes`]) are OpenRGB's 13 firmware effects, in
//! its order and with its values, flags and ranges: Static, Breathe, Fade,
//! Wink, Glide, Prism, Bokeh, Beacon, Tandem, Tidal, Astra, Cosmic and Volta,
//! all flagged automatic save. There is no "Direct" mode. [`Device::set_mode`]
//! does what OpenRGB's `DeviceUpdateMode()` does: for every zone in order the
//! same 16 staged registers (mode value in 0x22, the zone's per-LED colour or
//! black in 0x23-0x25, black in 0x26-0x28, brightness 0-100 in 0x29, speed
//! 0-100 in 0x2A, direction 0x01 for right and 0x00 otherwise in 0x2B), then
//! the commit. Modes without a brightness (Fade, Prism) send brightness 0
//! and Static sends speed 0, OpenRGB's initial values for parameters a mode
//! does not have. Fade and Prism are sent byte for byte as OpenRGB 1.1
//! sends them: OpenRGB gives them no brightness flag, so their mode
//! brightness stays at its initial 0 and register 0x29 gets 0. Whether the
//! firmware shows these two effects with that brightness has not been
//! checked on hardware yet. The mode list is the same on every card. While
//! the motherboard drives the LEDs no mode is sent either.
//!
//! Colours end effects without any cached state: every
//! [`Device::set_colors`] stages Static at full brightness on every zone in
//! order (zone 2, the Infinity Mirror of the RTX 5090 SOLID OC, included)
//! and commits each one, the same bytes whether a mode ran before in this
//! process, was left running by an earlier one (another `bootrgb` command,
//! the boot service) or never ran. The Static mode is the colour path
//! itself: [`Device::set_mode`] with Static, its per-LED colours and
//! brightness 100 sends exactly what `set_colors` sends.
//!
//! Lighting source (option `lighting_source`, not in OpenRGB): register 0x18
//! selects what drives the LEDs. 0x01 is the card's own effects (the
//! registers above), 0x02 is the ARGB signal of the motherboard header the
//! card's sync cable goes to (ZOTAC calls this SPECTRA LINK). ZOTAC's
//! FireStorm utility switches it with a single `write_byte_data(0x18, value)`
//! and no commit; the value reads back with `read_byte_data(0x18)`, which
//! detection does. While the motherboard drives the LEDs, colours are not
//! sent ([`Device::external_control`]). Whether the controller keeps the
//! setting across power cycles has not been measured.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, DeviceOption, OptionChoice, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x4B;

const SUBSYSTEM_VENDOR_ZOTAC: u16 = 0x19DA;

const DEVICE_RTX5080: u16 = 0x2C02;
const DEVICE_RTX5090: u16 = 0x2B85;
const DEVICE_RTX5090D: u16 = 0x2B87;

const SUBSYSTEM_RTX5080_AMP_EXTREME: u16 = 0x1762;
const SUBSYSTEM_RTX5090_SOLID_OC: u16 = 0x1761;
const SUBSYSTEM_RTX5090D_SOLID_OC: u16 = 0x2761;

/// First of the 16 staged registers (0x20-0x2F).
const REG_FIXED: u8 = 0x20;
/// Presence probe used by the detector.
const REG_PROBE: u8 = 0x10;
const REG_COMMIT: u8 = 0x17;
/// 32-byte ASCII firmware version.
const REG_VERSION: u8 = 0xF0;
/// What drives the LEDs, see [`LightingSource`].
const REG_LIGHTING_SOURCE: u8 = 0x18;

/// Mode values (register 0x22), from OpenRGB.
const MODE_STATIC: u8 = 0x01;
const MODE_BREATHE: u8 = 0x02;
const MODE_FADE: u8 = 0x03;
const MODE_WINK: u8 = 0x04;
const MODE_GLIDE: u8 = 0x08;
const MODE_PRISM: u8 = 0x09;
const MODE_BOKEH: u8 = 0x0A;
const MODE_BEACON: u8 = 0x0B;
const MODE_TANDEM: u8 = 0x18;
const MODE_TIDAL: u8 = 0x19;
const MODE_ASTRA: u8 = 0x20;
const MODE_COSMIC: u8 = 0x21;
const MODE_VOLTA: u8 = 0x22;

const DIRECTION_LEFT: u8 = 0x00;
const DIRECTION_RIGHT: u8 = 0x01;
const BRIGHTNESS_FULL: u8 = 100;
/// The Static mode has no speed setting; OpenRGB leaves it at 0.
const SPEED_NONE: u8 = 0;

/// Speed and brightness ranges of every mode that has them, and OpenRGB's
/// initial speed.
const SPEED_MIN: u32 = 0;
const SPEED_MAX: u32 = 100;
const SPEED_DEFAULT: u32 = 20;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 100;

const VERSION_BLOCK_LEN: usize = 32;
const VERSION_ATTEMPTS: u32 = 3;
const VERSION_RETRY_DELAY: Duration = Duration::from_millis(50);

const REGISTER_DELAY: Duration = Duration::from_micros(3000);
const COMMIT_DELAY: Duration = Duration::from_micros(10_000);
/// Before the lighting source is read back after a write.
const SOURCE_DELAY: Duration = Duration::from_micros(3000);
/// Before the second and last read-back.
const SOURCE_RETRY_DELAY: Duration = Duration::from_millis(50);

/// Configuration key of the lighting source option.
pub const OPTION_LIGHTING_SOURCE: &str = "lighting_source";

/// What drives the LEDs (register 0x18).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LightingSource {
    /// The card's own effects (0x01).
    Card,
    /// The ARGB signal of the motherboard header, ZOTAC SPECTRA LINK (0x02).
    Motherboard,
}

impl LightingSource {
    const ALL: [LightingSource; 2] = [LightingSource::Card, LightingSource::Motherboard];

    fn from_register(value: u8) -> Option<LightingSource> {
        match value {
            0x01 => Some(LightingSource::Card),
            0x02 => Some(LightingSource::Motherboard),
            _ => None,
        }
    }

    fn register(self) -> u8 {
        match self {
            LightingSource::Card => 0x01,
            LightingSource::Motherboard => 0x02,
        }
    }

    /// The configuration value.
    fn value(self) -> &'static str {
        match self {
            LightingSource::Card => "card",
            LightingSource::Motherboard => "motherboard",
        }
    }

    fn label(self) -> &'static str {
        match self {
            LightingSource::Card => "Graphics card",
            LightingSource::Motherboard => "Motherboard (SPECTRA LINK)",
        }
    }

    fn from_value(value: &str) -> Option<LightingSource> {
        LightingSource::ALL
            .into_iter()
            .find(|source| source.value() == value)
    }
}

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
    /// Zone names; each zone is one LED and its position is the zone index
    /// written to register 0x21.
    zones: &'static [&'static str],
}

const MODELS: [Model; 3] = [
    Model {
        name: "ZOTAC GAMING GeForce RTX 5080 AMP Extreme INFINITY",
        device: DEVICE_RTX5080,
        subsystem_device: SUBSYSTEM_RTX5080_AMP_EXTREME,
        zones: &["Logo", "Side Bar", "Infinity Mirror"],
    },
    Model {
        name: "ZOTAC GAMING GeForce RTX 5090 SOLID OC",
        device: DEVICE_RTX5090,
        subsystem_device: SUBSYSTEM_RTX5090_SOLID_OC,
        // OpenRGB lists only the first two; zone 2 was confirmed on the card
        zones: &["ZOTAC Gaming", "Logo", "Infinity Mirror"],
    },
    Model {
        name: "ZOTAC GAMING GeForce RTX 5090 D SOLID OC",
        device: DEVICE_RTX5090D,
        subsystem_device: SUBSYSTEM_RTX5090D_SOLID_OC,
        zones: &["ZOTAC Gaming", "Logo"],
    },
];

impl Model {
    fn matches(&self, adapter: &smbus::AdapterInfo) -> bool {
        adapter.matches_pci(
            NVIDIA_VEN,
            self.device,
            SUBSYSTEM_VENDOR_ZOTAC,
            self.subsystem_device,
        )
    }

    /// The phantom rule: this card's second adapter ACKs the probe but is
    /// not the controller.
    fn requires_version(&self) -> bool {
        self.device == DEVICE_RTX5090 && self.subsystem_device == SUBSYSTEM_RTX5090_SOLID_OC
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR_ZOTAC, self.subsystem_device
        )
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ZotacBlackwell)]
}

/// The register accesses the driver needs, so the detection and write
/// logic can be tested without hardware.
trait Port {
    fn read_probe(&mut self) -> io::Result<u8>;
    fn read_version_block(&mut self) -> io::Result<Vec<u8>>;
    fn read_register(&mut self, register: u8) -> io::Result<u8>;
    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn read_probe(&mut self) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, REG_PROBE)
    }

    fn read_version_block(&mut self) -> io::Result<Vec<u8>> {
        self.bus
            .read_i2c_block_data(self.address, REG_VERSION, VERSION_BLOCK_LEN)
    }

    fn read_register(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, register)
    }

    fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(self.address, register, value)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// OpenRGB `ProbeVersion`: the printable ASCII string in a version block,
/// cut at the first NUL with trailing 0xFF padding and spaces removed.
fn parse_version(block: &[u8]) -> Option<String> {
    let end = block
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(block.len());
    let mut text = &block[..end];

    while let [rest @ .., 0xFF | b' '] = text {
        text = rest;
    }

    if text.is_empty() || !text.iter().all(|byte| (0x20..=0x7E).contains(byte)) {
        return None;
    }

    Some(text.iter().map(|&byte| char::from(byte)).collect())
}

fn probe_version(port: &mut dyn Port) -> Option<String> {
    parse_version(&port.read_version_block().ok()?)
}

/// What the detector decided for one adapter.
#[derive(Debug, PartialEq, Eq)]
enum Verdict {
    /// The controller; the firmware version ("Unknown" when it could not be
    /// read on a card that does not require it).
    Accept(String),
    /// Nothing answers at the controller address.
    Absent,
    /// The address ACKs but there is no valid version (phantom bus).
    Phantom,
}

fn verdict(port: &mut dyn Port, require_version: bool) -> Verdict {
    if port.read_probe().is_err() {
        return Verdict::Absent;
    }

    let attempts = if require_version { VERSION_ATTEMPTS } else { 1 };

    for attempt in 0..attempts {
        if attempt > 0 {
            port.pause(VERSION_RETRY_DELAY);
        }

        if let Some(version) = probe_version(port) {
            return Verdict::Accept(version);
        }
    }

    if require_version {
        Verdict::Phantom
    } else {
        Verdict::Accept("Unknown".to_string())
    }
}

/// The 16 staged registers 0x20-0x2F of OpenRGB's `SetMode`.
fn zone_registers(
    zone: u8,
    mode: u8,
    color1: Rgb,
    color2: Rgb,
    brightness: u8,
    speed: u8,
    direction: u8,
) -> [u8; 16] {
    [
        0x00, // 0x20 fixed
        zone, // 0x21
        mode, // 0x22
        color1.r, color1.g, color1.b, // 0x23-0x25
        color2.r, color2.g, color2.b,   // 0x26-0x28
        brightness, // 0x29
        speed,      // 0x2A
        direction,  // 0x2B
        0x00, 0x00, 0x00, 0x00, // 0x2C-0x2F reserved
    ]
}

/// The lighting source the controller reports; `None` when the read fails
/// or the value is not one of the two known ones.
fn read_source(port: &mut dyn Port) -> Option<LightingSource> {
    port.read_register(REG_LIGHTING_SOURCE)
        .ok()
        .and_then(LightingSource::from_register)
}

/// Writes the lighting source the way FireStorm does (one byte, no commit)
/// and reads it back, once more after a longer pause if needed.
fn write_source(port: &mut dyn Port, source: LightingSource) -> io::Result<()> {
    port.write_register(REG_LIGHTING_SOURCE, source.register())?;
    port.pause(SOURCE_DELAY);

    for attempt in 0..2 {
        if attempt > 0 {
            port.pause(SOURCE_RETRY_DELAY);
        }

        if port.read_register(REG_LIGHTING_SOURCE)? == source.register() {
            return Ok(());
        }
    }

    Err(io::Error::other(format!(
        "register 0x{REG_LIGHTING_SOURCE:02x} did not take 0x{:02x}",
        source.register()
    )))
}

/// Stages and commits every zone in Static mode. A failing write aborts
/// before the commit of that zone, so no half-written state is applied.
fn write_zones(port: &mut dyn Port, colors: &[Rgb]) -> io::Result<()> {
    let zone_colors: Vec<(Rgb, Rgb)> = colors.iter().map(|&color| (color, Rgb::BLACK)).collect();

    write_zone_modes(
        port,
        MODE_STATIC,
        &zone_colors,
        BRIGHTNESS_FULL,
        SPEED_NONE,
        DIRECTION_LEFT,
    )
}

/// OpenRGB's `DeviceUpdateMode()`: for every zone in order, `SetMode()`
/// (the 16 staged registers, 3 ms apart) and `Commit()`. `zone_colors`
/// holds colour 1 and colour 2 of each zone. A failing write aborts before
/// the commit of that zone.
fn write_zone_modes(
    port: &mut dyn Port,
    mode: u8,
    zone_colors: &[(Rgb, Rgb)],
    brightness: u8,
    speed: u8,
    direction: u8,
) -> io::Result<()> {
    for (zone, &(color1, color2)) in zone_colors.iter().enumerate() {
        let registers = zone_registers(
            zone as u8, mode, color1, color2, brightness, speed, direction,
        );

        for (offset, value) in registers.into_iter().enumerate() {
            port.write_register(REG_FIXED + offset as u8, value)?;
            port.pause(REGISTER_DELAY);
        }

        port.write_register(REG_COMMIT, 0x01)?;
        port.pause(COMMIT_DELAY);
    }

    Ok(())
}

/// The modes OpenRGB's `RGBController_ZotacBlackwellGPU` constructor
/// pushes, in its order; the same for every card.
fn lighting_modes() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value)).with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT);
    let left_right =
        |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    // Brightness, speed and per-LED colours, the most common combination
    let colored =
        |name: &str, value: u8| speed(brightness(effect(name, value))).with_per_led_colors();

    vec![
        brightness(effect("Static", MODE_STATIC)).with_per_led_colors(),
        colored("Breathe", MODE_BREATHE),
        speed(effect("Fade", MODE_FADE)),
        colored("Wink", MODE_WINK),
        left_right(colored("Glide", MODE_GLIDE)),
        left_right(speed(effect("Prism", MODE_PRISM))),
        colored("Bokeh", MODE_BOKEH),
        colored("Beacon", MODE_BEACON),
        colored("Tandem", MODE_TANDEM),
        left_right(colored("Tidal", MODE_TIDAL)),
        colored("Astra", MODE_ASTRA),
        colored("Cosmic", MODE_COSMIC),
        colored("Volta", MODE_VOLTA),
    ]
}

/// Colour 1 and colour 2 of each of `zone_count` zones for a mode, as
/// OpenRGB's `DeviceUpdateZoneLEDs()` picks them: the zone's own LED colour
/// for per-LED colours, the first two mode colours for mode-specific
/// colours, black otherwise. Colour 2 is black unless the mode has its own
/// colours. `colors` must hold `zone_count` colours for per-LED colours.
fn mode_zone_colors(settings: &ModeSettings, colors: &[Rgb], zone_count: usize) -> Vec<(Rgb, Rgb)> {
    (0..zone_count)
        .map(|zone| match settings.color_mode {
            ColorMode::PerLed => (colors[zone], Rgb::BLACK),
            ColorMode::ModeSpecific => (
                settings.colors.first().copied().unwrap_or(Rgb::BLACK),
                settings.colors.get(1).copied().unwrap_or(Rgb::BLACK),
            ),
            ColorMode::None | ColorMode::Random => (Rgb::BLACK, Rgb::BLACK),
        })
        .collect()
}

/// Sends `mode` with `settings` to all `zone_count` zones.
fn write_mode(
    port: &mut dyn Port,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
    zone_count: usize,
) -> io::Result<()> {
    let direction = if settings.direction == Direction::Right {
        DIRECTION_RIGHT
    } else {
        DIRECTION_LEFT
    };

    write_zone_modes(
        port,
        mode.value as u8,
        &mode_zone_colors(settings, colors, zone_count),
        settings.brightness.min(BRIGHTNESS_MAX) as u8,
        settings.speed.min(SPEED_MAX) as u8,
        direction,
    )
}

struct ZotacBlackwell;

impl ZotacBlackwell {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<ZotacGpu> {
        let (verdict, source) = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };
            let verdict = verdict(&mut port, model.requires_version());
            let source = match verdict {
                Verdict::Accept(_) => read_source(&mut port),
                _ => None,
            };
            (verdict, source)
        };

        let version = match verdict {
            Verdict::Absent => return None,
            Verdict::Phantom => {
                ctx.log(format!(
                    "{}: skipping {} address 0x{ADDRESS:02x}: no valid firmware version, \
                     likely not the RGB controller",
                    model.name, adapter.info.name
                ));
                return None;
            }
            Verdict::Accept(version) => version,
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
            zones: model
                .zones
                .iter()
                .map(|name| ZoneInfo::fixed(*name, 1))
                .collect(),
        };

        Some(ZotacGpu {
            info,
            bus: adapter.bus.clone(),
            source,
        })
    }
}

impl Driver for ZotacBlackwell {
    fn name(&self) -> &'static str {
        "zotac_blackwell"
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
struct ZotacGpu {
    info: DeviceInfo,
    bus: SharedBus,
    /// As read at detection or after the last switch.
    source: Option<LightingSource>,
}

/// The lighting source option with `current` as its value.
fn source_option(current: Option<LightingSource>) -> DeviceOption {
    DeviceOption {
        key: OPTION_LIGHTING_SOURCE.to_string(),
        label: "Lighting source".to_string(),
        description: "What drives the card's LEDs: its own effects, or the ARGB \
                      header on the motherboard that the card's sync cable goes to"
            .to_string(),
        choices: LightingSource::ALL
            .into_iter()
            .map(|source| OptionChoice::new(source.value(), source.label()))
            .collect(),
        current: current.map(|source| source.value().to_string()),
    }
}

/// Why colours are not sent while the motherboard drives the LEDs.
const MOTHERBOARD_CONTROL: &str =
    "its LEDs follow the motherboard (SPECTRA LINK); switch the lighting source to \
     the graphics card to set colours";

impl Device for ZotacGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if self.source == Some(LightingSource::Motherboard) {
            return Err(Error::unsupported(format!(
                "{}: {MOTHERBOARD_CONTROL}",
                self.info.name
            )));
        }

        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_zones(&mut port, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        lighting_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = lighting_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if self.source == Some(LightingSource::Motherboard) {
            return Err(Error::unsupported(format!(
                "{}: {MOTHERBOARD_CONTROL}",
                self.info.name
            )));
        }

        let zone_count = self.info.zones.len();

        if settings.color_mode == ColorMode::PerLed && colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_mode(&mut port, &mode, settings, colors, zone_count).map_err(|err| {
            Error::io(
                format!("setting mode {} on {}", mode.name, self.info.name),
                err,
            )
        })
    }

    fn options(&self) -> Vec<DeviceOption> {
        vec![source_option(self.source)]
    }

    fn set_option(&mut self, key: &str, value: &str) -> Result<(), Error> {
        if key != OPTION_LIGHTING_SOURCE {
            return Err(Error::unsupported(format!(
                "{} has no option `{key}`",
                self.info.name
            )));
        }

        let source = LightingSource::from_value(value).ok_or_else(|| {
            Error::config(format!(
                "{}: `{value}` is not a lighting source (use card or motherboard)",
                self.info.name
            ))
        })?;

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        let result = write_source(&mut port, source);
        // Whatever happened, show what the card reports now
        self.source = read_source(&mut port);

        result.map_err(|err| {
            Error::io(
                format!("switching the lighting source of {}", self.info.name),
                err,
            )
        })
    }

    fn external_control(&self) -> Option<String> {
        external_control(self.source)
    }
}

fn external_control(source: Option<LightingSource>) -> Option<String> {
    (source == Some(LightingSource::Motherboard)).then(|| MOTHERBOARD_CONTROL.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;

    /// A scripted controller that records what is written to it.
    #[derive(Default)]
    struct Fake {
        probe_ok: bool,
        /// Answers to successive version reads; the last one repeats.
        versions: Vec<io::Result<Vec<u8>>>,
        version_reads: usize,
        pauses: Vec<Duration>,
        writes: Vec<(u8, u8)>,
        fail_write_at: Option<usize>,
        /// Register 0x18; `None` makes its reads fail.
        source: Option<u8>,
        /// The controller ignores writes to 0x18.
        ignore_source_writes: bool,
        source_reads: usize,
    }

    impl Port for Fake {
        fn read_probe(&mut self) -> io::Result<u8> {
            if self.probe_ok {
                Ok(0)
            } else {
                Err(io::Error::other("no ack"))
            }
        }

        fn read_version_block(&mut self) -> io::Result<Vec<u8>> {
            let index = self.version_reads.min(self.versions.len() - 1);
            self.version_reads += 1;

            match &self.versions[index] {
                Ok(bytes) => Ok(bytes.clone()),
                Err(_) => Err(io::Error::other("nak")),
            }
        }

        fn read_register(&mut self, register: u8) -> io::Result<u8> {
            assert_eq!(register, REG_LIGHTING_SOURCE, "unexpected register read");
            self.source_reads += 1;
            self.source.ok_or_else(|| io::Error::other("nak"))
        }

        fn write_register(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, value));

            if register == REG_LIGHTING_SOURCE && !self.ignore_source_writes {
                self.source = Some(value);
            }
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn version_block(text: &str) -> Vec<u8> {
        let mut block = text.as_bytes().to_vec();
        block.resize(VERSION_BLOCK_LEN, 0xFF);
        block
    }

    #[test]
    fn parses_versions() {
        assert_eq!(parse_version(b"N762A-2008e"), Some("N762A-2008e".into()));
        assert_eq!(
            parse_version(&version_block("N762A-2008e")),
            Some("N762A-2008e".into())
        );
        assert_eq!(parse_version(b"AB  \0junk"), Some("AB".into()));
        assert_eq!(parse_version(b"AB \xFF\xFF "), Some("AB".into()));
        assert_eq!(parse_version(b""), None);
        assert_eq!(parse_version(&[0xFF; 32]), None);
        assert_eq!(parse_version(&[0; 32]), None);
        assert_eq!(parse_version(b"   "), None);
        assert_eq!(parse_version(b"AB\x01C"), None);
        assert_eq!(parse_version(b"A\x7FB"), None);
        assert_eq!(parse_version(b"A\xC3\xA9"), None);
    }

    #[test]
    fn model_table_and_ids() {
        assert_eq!(MODELS.len(), 3);
        let solid = &MODELS[1];
        assert_eq!(solid.name, "ZOTAC GAMING GeForce RTX 5090 SOLID OC");
        assert_eq!(solid.zones, ["ZOTAC Gaming", "Logo", "Infinity Mirror"]);
        assert_eq!(MODELS[2].zones, ["ZOTAC Gaming", "Logo"]);
        assert_eq!(solid.device_id(0x4B), "i2c-pci:10de:2b85:19da:1761:0x4b");
        assert_eq!(MODELS[0].zones.len(), 3);
        assert_eq!(
            MODELS[2].device_id(0x4B),
            "i2c-pci:10de:2b87:19da:2761:0x4b"
        );
        assert!(solid.requires_version());
        assert!(!MODELS[0].requires_version());
        assert!(!MODELS[2].requires_version());
    }

    #[test]
    fn absent_without_probe_ack() {
        let mut fake = Fake {
            versions: vec![Ok(version_block("N762A"))],
            ..Fake::default()
        };
        assert_eq!(verdict(&mut fake, true), Verdict::Absent);
        assert_eq!(fake.version_reads, 0);
    }

    #[test]
    fn accepts_a_valid_version() {
        let mut fake = Fake {
            probe_ok: true,
            versions: vec![Ok(version_block("N762A-2008e"))],
            ..Fake::default()
        };
        assert_eq!(
            verdict(&mut fake, true),
            Verdict::Accept("N762A-2008e".into())
        );
        assert_eq!(fake.version_reads, 1);
        assert!(fake.pauses.is_empty());
    }

    #[test]
    fn solid_oc_retries_then_rejects_the_phantom() {
        let mut fake = Fake {
            probe_ok: true,
            versions: vec![Err(io::Error::other("nak"))],
            ..Fake::default()
        };
        assert_eq!(verdict(&mut fake, true), Verdict::Phantom);
        assert_eq!(fake.version_reads, 3);
        assert_eq!(fake.pauses, [VERSION_RETRY_DELAY; 2]);

        // An all-0xFF block is not a version either
        let mut fake = Fake {
            probe_ok: true,
            versions: vec![Ok(vec![0xFF; 32])],
            ..Fake::default()
        };
        assert_eq!(verdict(&mut fake, true), Verdict::Phantom);
    }

    #[test]
    fn solid_oc_tolerates_a_transient_nak() {
        let mut fake = Fake {
            probe_ok: true,
            versions: vec![
                Err(io::Error::other("nak")),
                Ok(version_block("N762A-2008e")),
            ],
            ..Fake::default()
        };
        assert_eq!(
            verdict(&mut fake, true),
            Verdict::Accept("N762A-2008e".into())
        );
        assert_eq!(fake.version_reads, 2);
        assert_eq!(fake.pauses.len(), 1);
    }

    #[test]
    fn other_models_keep_the_original_behaviour() {
        let mut fake = Fake {
            probe_ok: true,
            versions: vec![Err(io::Error::other("nak"))],
            ..Fake::default()
        };
        assert_eq!(verdict(&mut fake, false), Verdict::Accept("Unknown".into()));
        assert_eq!(fake.version_reads, 1);
        assert!(fake.pauses.is_empty());
    }

    #[test]
    fn stages_registers_like_openrgb() {
        let registers = zone_registers(
            1,
            MODE_STATIC,
            Rgb::new(0x11, 0x22, 0x33),
            Rgb::BLACK,
            100,
            0,
            0,
        );
        assert_eq!(
            registers,
            [0x00, 1, 1, 0x11, 0x22, 0x33, 0, 0, 0, 100, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn writes_every_zone_then_commits() {
        let mut fake = Fake::default();
        write_zones(&mut fake, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]).unwrap();

        // 2 zones x (16 registers + commit)
        assert_eq!(fake.writes.len(), 34);
        assert_eq!(fake.pauses.len(), 34);
        assert_eq!(fake.writes[0], (0x20, 0x00));
        assert_eq!(fake.writes[1], (0x21, 0));
        assert_eq!(fake.writes[2], (0x22, 1));
        assert_eq!(&fake.writes[3..6], [(0x23, 1), (0x24, 2), (0x25, 3)]);
        assert_eq!(fake.writes[9], (0x29, 100));
        assert_eq!(fake.writes[15], (0x2F, 0));
        assert_eq!(fake.writes[16], (0x17, 1));
        assert_eq!(fake.pauses[15], REGISTER_DELAY);
        assert_eq!(fake.pauses[16], COMMIT_DELAY);
        assert_eq!(fake.writes[18], (0x21, 1));
        assert_eq!(&fake.writes[20..23], [(0x23, 4), (0x24, 5), (0x25, 6)]);
        assert_eq!(fake.writes[33], (0x17, 1));

        // Only the staging registers and the commit register are touched
        assert!(fake
            .writes
            .iter()
            .all(|&(register, _)| (0x20..=0x2F).contains(&register) || register == REG_COMMIT));
    }

    #[test]
    fn a_failed_write_is_not_committed() {
        let mut fake = Fake {
            fail_write_at: Some(5),
            ..Fake::default()
        };
        assert!(write_zones(&mut fake, &[Rgb::WHITE, Rgb::WHITE]).is_err());
        assert_eq!(fake.writes.len(), 5);
        assert!(fake
            .writes
            .iter()
            .all(|&(register, _)| register != REG_COMMIT));
    }

    /// OpenRGB's `MODE_FLAG_*` numbers.
    const OPENRGB_SPEED: u32 = 1 << 0;
    const OPENRGB_DIRECTION_LR: u32 = 1 << 1;
    const OPENRGB_BRIGHTNESS: u32 = 1 << 4;
    const OPENRGB_PER_LED_COLOR: u32 = 1 << 5;
    const OPENRGB_AUTOMATIC_SAVE: u32 = 1 << 9;

    fn mode_named(name: &str) -> (usize, ModeInfo) {
        let modes = lighting_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].clone())
    }

    /// The 16 staged registers and the commit of one zone, as OpenRGB's
    /// `SetMode()` and `Commit()` write them.
    fn openrgb_zone_writes(zone: u8, registers: [u8; 16]) -> Vec<(u8, u8)> {
        let mut writes: Vec<(u8, u8)> = registers
            .into_iter()
            .enumerate()
            .map(|(offset, value)| (0x20 + offset as u8, value))
            .collect();
        assert_eq!(writes[1], (0x21, zone));
        writes.push((0x17, 0x01));
        writes
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = lighting_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());

        let a = OPENRGB_AUTOMATIC_SAVE;
        let b = OPENRGB_BRIGHTNESS;
        let s = OPENRGB_SPEED;
        let d = OPENRGB_DIRECTION_LR;
        let p = OPENRGB_PER_LED_COLOR;
        let expected: [(&str, u32, u32); 13] = [
            ("Static", 0x01, a | b | p),
            ("Breathe", 0x02, a | b | s | p),
            ("Fade", 0x03, a | s),
            ("Wink", 0x04, a | b | s | p),
            ("Glide", 0x08, a | b | s | d | p),
            ("Prism", 0x09, a | s | d),
            ("Bokeh", 0x0A, a | b | s | p),
            ("Beacon", 0x0B, a | b | s | p),
            ("Tandem", 0x18, a | b | s | p),
            ("Tidal", 0x19, a | b | s | d | p),
            ("Astra", 0x20, a | b | s | p),
            ("Cosmic", 0x21, a | b | s | p),
            ("Volta", 0x22, a | b | s | p),
        ];
        assert_eq!(modes.len(), expected.len());

        for (mode, (name, value, flags)) in modes.iter().zip(expected) {
            assert_eq!(mode.name, name);
            assert_eq!(mode.value, value, "{name}");
            assert_eq!(mode.flags.bits(), flags, "{name}");
            assert!(mode.saves_automatically(), "{name}");
            assert!(!mode.requires_entire_device(), "{name}");
            assert_eq!(mode.colors_min, 0, "{name}");
            assert_eq!(mode.colors_max, 0, "{name}");
            assert!(mode.defaults.colors.is_empty(), "{name}");
            assert_eq!(mode.defaults.direction, Direction::Left, "{name}");

            if mode.has_speed() {
                assert_eq!((mode.speed_min, mode.speed_max), (0, 100), "{name}");
                assert_eq!(mode.defaults.speed, 20, "{name}");
            } else {
                assert_eq!(mode.defaults.speed, 0, "{name}");
            }
            if mode.has_brightness() {
                assert_eq!(
                    (mode.brightness_min, mode.brightness_max),
                    (0, 100),
                    "{name}"
                );
                assert_eq!(mode.defaults.brightness, 100, "{name}");
            } else {
                assert_eq!(mode.defaults.brightness, 0, "{name}");
            }

            let color_mode = if flags & p != 0 {
                ColorMode::PerLed
            } else {
                ColorMode::None
            };
            assert_eq!(mode.defaults.color_mode, color_mode, "{name}");
        }
    }

    #[test]
    fn static_mode_sends_what_set_colors_sends() {
        let (_, stat) = mode_named("Static");
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

        let mut by_mode = Fake::default();
        write_mode(&mut by_mode, &stat, &stat.defaults, &colors, 3).unwrap();
        let mut by_colors = Fake::default();
        write_zones(&mut by_colors, &colors).unwrap();

        assert_eq!(by_mode.writes, by_colors.writes);
        assert_eq!(by_mode.pauses, by_colors.pauses);
        assert_eq!(by_mode.writes.len(), 3 * 17);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect_on_every_zone() {
        // `ZotacGpu` holds a real bus, so this drives the two write plans
        // it uses, `write_mode` and `write_zones`, through the fake port.
        // Three zones, as on the RTX 5090 SOLID OC (zone 2 = Infinity Mirror)
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let mut fresh = Fake::default();
        write_zones(&mut fresh, &colors).unwrap();

        let mut expected = Vec::new();
        for (zone, color) in colors.iter().enumerate() {
            expected.extend(openrgb_zone_writes(
                zone as u8,
                [
                    0, zone as u8, 0x01, color.r, color.g, color.b, 0, 0, 0, 100, 0, 0, 0, 0, 0, 0,
                ],
            ));
        }
        assert_eq!(fresh.writes, expected);

        for (index, mode) in lighting_modes().iter().enumerate() {
            for color_mode in mode.color_modes() {
                let settings = mode.settings(&crate::mode::ModeChoice {
                    color_mode: Some(color_mode),
                    ..crate::mode::ModeChoice::new(mode.name.clone())
                });
                let mut fake = Fake::default();
                write_mode(&mut fake, mode, &settings, &[Rgb::WHITE; 3], 3).unwrap();
                assert_eq!(fake.writes.len(), 3 * 17, "{}", mode.name);
                assert_eq!(fake.writes[34..36], [(0x20, 0), (0x21, 2)], "{}", mode.name);
                fake.writes.clear();
                fake.pauses.clear();

                write_zones(&mut fake, &colors).unwrap();
                assert_eq!(fake.writes, fresh.writes, "mode {index} ({})", mode.name);
                assert_eq!(fake.pauses, fresh.pauses, "mode {index} ({})", mode.name);
            }
        }
    }

    #[test]
    fn breathe_sends_speed_brightness_and_per_led_colours() {
        let (_, breathe) = mode_named("Breathe");
        let settings = breathe.settings(&crate::mode::ModeChoice {
            speed: Some(55),
            brightness: Some(40),
            ..crate::mode::ModeChoice::new("Breathe")
        });
        let colors = [Rgb::new(0xFF, 0, 0), Rgb::new(0, 0xFF, 0)];

        let mut fake = Fake::default();
        write_mode(&mut fake, &breathe, &settings, &colors, 2).unwrap();

        let mut expected =
            openrgb_zone_writes(0, [0, 0, 0x02, 0xFF, 0, 0, 0, 0, 0, 40, 55, 0, 0, 0, 0, 0]);
        expected.extend(openrgb_zone_writes(
            1,
            [0, 1, 0x02, 0, 0xFF, 0, 0, 0, 0, 40, 55, 0, 0, 0, 0, 0],
        ));
        assert_eq!(fake.writes, expected);

        let mut pauses = vec![REGISTER_DELAY; 16];
        pauses.push(COMMIT_DELAY);
        assert_eq!(fake.pauses, pauses.repeat(2));
    }

    #[test]
    fn glide_sends_the_direction() {
        let (_, glide) = mode_named("Glide");
        let colors = [Rgb::new(9, 8, 7)];

        for (direction, register) in [(Direction::Left, 0x00), (Direction::Right, 0x01)] {
            let settings = glide.settings(&crate::mode::ModeChoice {
                direction: Some(direction),
                ..crate::mode::ModeChoice::new("Glide")
            });
            let mut fake = Fake::default();
            write_mode(&mut fake, &glide, &settings, &colors, 1).unwrap();

            assert_eq!(
                fake.writes,
                openrgb_zone_writes(
                    0,
                    [0, 0, 0x08, 9, 8, 7, 0, 0, 0, 100, 20, register, 0, 0, 0, 0]
                )
            );
        }
    }

    #[test]
    fn prism_and_fade_send_black_and_brightness_zero() {
        let (_, prism) = mode_named("Prism");
        let settings = prism.settings(&crate::mode::ModeChoice {
            speed: Some(100),
            direction: Some(Direction::Right),
            // Not offered: OpenRGB's initial brightness 0 stays
            brightness: Some(80),
            ..crate::mode::ModeChoice::new("Prism")
        });
        let colors = [Rgb::WHITE; 3];

        let mut fake = Fake::default();
        write_mode(&mut fake, &prism, &settings, &colors, 3).unwrap();
        assert_eq!(fake.writes.len(), 3 * 17);
        assert_eq!(
            &fake.writes[34..],
            openrgb_zone_writes(2, [0, 2, 0x09, 0, 0, 0, 0, 0, 0, 0, 100, 0x01, 0, 0, 0, 0])
                .as_slice()
        );

        let (_, fade) = mode_named("Fade");
        let mut fake = Fake::default();
        write_mode(&mut fake, &fade, &fade.defaults, &[], 2).unwrap();
        assert_eq!(
            &fake.writes[17..],
            openrgb_zone_writes(1, [0, 1, 0x03, 0, 0, 0, 0, 0, 0, 0, 20, 0, 0, 0, 0, 0]).as_slice()
        );
    }

    #[test]
    fn mode_colours_go_to_colour_one_and_two() {
        // No ZOTAC mode has mode-specific colours; this is OpenRGB's
        // `MODE_COLORS_MODE_SPECIFIC` branch of `DeviceUpdateZoneLEDs()`
        let settings = ModeSettings {
            color_mode: ColorMode::ModeSpecific,
            colors: vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)],
            ..ModeSettings::default()
        };
        assert_eq!(
            mode_zone_colors(&settings, &[], 2),
            [(Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)); 2]
        );

        let one = ModeSettings {
            colors: vec![Rgb::new(1, 2, 3)],
            ..settings.clone()
        };
        assert_eq!(
            mode_zone_colors(&one, &[], 1),
            [(Rgb::new(1, 2, 3), Rgb::BLACK)]
        );

        let random = ModeSettings {
            color_mode: ColorMode::Random,
            ..ModeSettings::default()
        };
        assert_eq!(
            mode_zone_colors(&random, &[Rgb::WHITE], 1),
            [(Rgb::BLACK, Rgb::BLACK)]
        );
    }

    #[test]
    fn a_failed_mode_write_is_not_committed() {
        let (_, volta) = mode_named("Volta");
        let mut fake = Fake {
            fail_write_at: Some(20),
            ..Fake::default()
        };
        assert!(write_mode(&mut fake, &volta, &volta.defaults, &[Rgb::WHITE; 2], 2).is_err());
        assert_eq!(fake.writes.len(), 20);
        assert_eq!(
            fake.writes
                .iter()
                .filter(|&&(register, _)| register == REG_COMMIT)
                .count(),
            1
        );
        assert!(fake
            .writes
            .iter()
            .all(|&(register, _)| (0x20..=0x2F).contains(&register) || register == REG_COMMIT));
    }

    #[test]
    fn reads_the_lighting_source() {
        for (register, expected) in [
            (Some(0x01), Some(LightingSource::Card)),
            (Some(0x02), Some(LightingSource::Motherboard)),
            (Some(0x00), None),
            (Some(0x07), None),
            (None, None),
        ] {
            let mut fake = Fake {
                source: register,
                ..Fake::default()
            };
            assert_eq!(read_source(&mut fake), expected, "{register:?}");
            assert!(fake.writes.is_empty());
        }
    }

    #[test]
    fn switches_the_lighting_source_like_firestorm() {
        let mut fake = Fake {
            source: Some(0x02),
            ..Fake::default()
        };
        write_source(&mut fake, LightingSource::Card).unwrap();

        // One byte, no commit, then a read-back
        assert_eq!(fake.writes, [(0x18, 0x01)]);
        assert_eq!(fake.pauses, [SOURCE_DELAY]);
        assert_eq!(fake.source_reads, 1);
        assert_eq!(read_source(&mut fake), Some(LightingSource::Card));

        write_source(&mut fake, LightingSource::Motherboard).unwrap();
        assert_eq!(fake.writes[1], (0x18, 0x02));
    }

    #[test]
    fn a_lighting_source_that_does_not_stick_is_an_error() {
        let mut fake = Fake {
            source: Some(0x02),
            ignore_source_writes: true,
            ..Fake::default()
        };
        assert!(write_source(&mut fake, LightingSource::Card).is_err());
        assert_eq!(fake.writes, [(0x18, 0x01)]);
        assert_eq!(fake.pauses, [SOURCE_DELAY, SOURCE_RETRY_DELAY]);
        assert_eq!(fake.source_reads, 2);

        // A failing write is not read back
        let mut fake = Fake {
            source: Some(0x02),
            fail_write_at: Some(0),
            ..Fake::default()
        };
        assert!(write_source(&mut fake, LightingSource::Card).is_err());
        assert_eq!(fake.source_reads, 0);
    }

    #[test]
    fn lighting_source_option() {
        let option = source_option(Some(LightingSource::Motherboard));
        assert_eq!(option.key, "lighting_source");
        assert_eq!(option.current.as_deref(), Some("motherboard"));
        let values: Vec<&str> = option
            .choices
            .iter()
            .map(|choice| choice.value.as_str())
            .collect();
        assert_eq!(values, ["card", "motherboard"]);
        assert!(option.choice("card").is_some());
        assert_eq!(source_option(None).current, None);

        for source in LightingSource::ALL {
            assert_eq!(LightingSource::from_value(source.value()), Some(source));
            assert_eq!(
                LightingSource::from_register(source.register()),
                Some(source)
            );
        }
        assert_eq!(LightingSource::from_value("both"), None);

        assert!(external_control(Some(LightingSource::Motherboard)).is_some());
        assert!(external_control(Some(LightingSource::Card)).is_none());
        assert!(external_control(None).is_none());
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "ZOTAC GAMING GeForce RTX 5090 SOLID OC", "active_mode": 0,
             "modes": [{"name": "Static"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-5), address 0x4B",
             "colors": [65280, 255]},
            {"name": "ZOTAC GAMING GeForce RTX 4090", "location": "I2C: x (/dev/i2c-1), address 0x49",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:2b85:19da:1761:0x4b");
        assert_eq!(devices[0].name, "ZOTAC GAMING GeForce RTX 5090 SOLID OC");
        assert_eq!(
            devices[0].colors,
            vec![Rgb::new(0, 255, 0), Rgb::new(255, 0, 0)]
        );
        assert_eq!(result.skipped.len(), 1);
    }
}
