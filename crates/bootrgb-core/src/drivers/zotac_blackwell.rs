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

const MODE_STATIC: u8 = 0x01;
const DIRECTION_LEFT: u8 = 0x00;
const BRIGHTNESS_FULL: u8 = 100;
/// The Static mode has no speed setting; OpenRGB leaves it at 0.
const SPEED_NONE: u8 = 0;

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
    for (zone, &color) in colors.iter().enumerate() {
        let registers = zone_registers(
            zone as u8,
            MODE_STATIC,
            color,
            Rgb::BLACK,
            BRIGHTNESS_FULL,
            SPEED_NONE,
            DIRECTION_LEFT,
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
