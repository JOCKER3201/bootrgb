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

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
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
const BRIGHTNESS_FULL: u8 = 100;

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

/// Shows `color` on the whole card: `TurnOnOff(true)`, then the Static
/// configuration for the idle and the active profile.
fn write_color(link: &mut dyn Link, layout: Layout, color: Rgb) -> io::Result<()> {
    // TurnOnOff(true): everything else zero
    link.write(&command_packet(
        true,
        false,
        0,
        0,
        0,
        &ZoneConfig::default(),
    ))?;

    let config = ZoneConfig::static_color(color);
    let zone = layout.synchronized_zone();

    for profile in [CONFIG_IDLE, CONFIG_ACTIVE] {
        link.write(&command_packet(
            true,
            false,
            zone,
            profile,
            SYNC_SYNCHRONIZED,
            &config,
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
}

#[cfg(test)]
mod tests {
    use super::*;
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
