//! Gigabyte RGB Fusion 2 "Blackwell" graphics cards (GeForce RTX 50 and
//! Radeon RX 9000 series), lit through the GPU's I2C adapter.
//!
//! Ported from OpenRGB's `GigabyteRGBFusion2BlackwellGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB, release
//! 1.1): the 32 registered cards, the six zone layouts, the 64-byte packet
//! format and the identification handshake.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x75 on an
//! adapter whose PCI vendor, device and subsystem ids match a card below,
//! subsystem vendor Gigabyte 0x1458):
//!
//! 1. On AMD graphics cards (vendor 0x1002) the adapter name must start
//!    with one of OpenRGB's `RECOGNIZED_I2C_BUS_NAMES` (`AMD ADL`,
//!    `AMDGPU DM i2c OEM bus`, `AMDGPU i2c bit bus OEM 0x97`); the many
//!    other adapters of such a card are never touched.
//! 2. **Detection writes:** one 64-byte I2C write to 0x75 with the packet
//!    `10 01 00 ...` (an identification query, never a mode, colour or
//!    save command) followed by a 4-byte I2C read. The device is accepted
//!    when the reply starts `01 01|02 01`. Unlike OpenRGB, a failed query
//!    write ends detection of that adapter at once (OpenRGB ignores the
//!    write result and reads anyway). The query is not a state change as
//!    far as OpenRGB's reverse engineering shows, so it is also sent in a
//!    dry run; it is skipped only when the address is already claimed.
//!
//! Writes happen in [`Device::set_colors`] only: for every hardware zone
//! one 64-byte packet `12 01 01 ...` (command 0x12, Static mode, speed 0,
//! brightness 0x0A) with the zone colour. OpenRGB's "Direct" mode (command
//! 0x16) is not used because OpenRGB itself notes that some cards (the
//! Gaming layout) do not keep the colours it sets; Static is what a boot
//! service needs. The AORUS MASTER 5090 D V2 ICE uses Static for Direct in
//! OpenRGB as well. The save packet (`13 01 ...`, OpenRGB `SaveConfig`) is
//! never sent.
//!
//! Deviations from OpenRGB (all deterministic simplifications):
//!
//! - bytes 5-7 of a packet always carry the zone's first colour; OpenRGB
//!   keeps a per-zone colour in uninitialised controller memory, which
//!   only shows when a zone with differing LED colours is written;
//! - the colour count of a packet is computed per hardware zone;
//!   OpenRGB reuses one configuration object and lets a count of 8 from a
//!   fan zone leak into the following one-LED zones.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::pci::{ATI_VEN as AMD_GPU_VEN, NVIDIA_VEN};
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x75;

const SUBSYSTEM_VENDOR_GIGABYTE: u16 = 0x1458;

const PACKET_LEN: usize = 64;
const REPLY_LEN: usize = 4;

/// Identification query.
const CMD_QUERY: u8 = 0x10;
/// "Mode" command: limits updates to about 9 per second.
const CMD_MODE: u8 = 0x12;

const MODE_STATIC: u8 = 0x01;
/// Static mode has no speed setting; OpenRGB leaves it at 0.
const SPEED_NONE: u8 = 0;
const BRIGHTNESS_MAX: u8 = 0x0A;

/// Most colours a packet can carry (OpenRGB `fusion2_config::colors`).
const MAX_PACKET_COLORS: usize = 8;

/// OpenRGB `RECOGNIZED_I2C_BUS_NAMES`: the adapters of AMD cards that
/// carry the RGB controller.
const AMD_I2C_BUS_PREFIXES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
];

/// How a card's LEDs map to zones and hardware zone indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    /// One "Side" zone.
    SingleZone,
    /// Right, left and centre fan plus the side logo.
    Gaming,
    /// Waterblock and backplate.
    Waterforce,
    /// AORUS WATERFORCE: hardware zone 0 does not exist.
    AorusWaterforce,
    /// AORUS 5080 MASTER: three fans of 8 LEDs, two logos.
    AorusMaster5080,
    /// AORUS 5090 D V2 MASTER ICE: three fans, backplate, side logo.
    AorusMaster5090DV2Ice,
}

/// Where the colour of a hardware zone comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    /// The LEDs of the zone with this index.
    Zone(usize),
    /// The last LED of the card (OpenRGB `colors.back()`), used for the
    /// hardware zones that have no zone of their own.
    LastLed,
}

impl Layout {
    /// The zones with their LED counts, in OpenRGB's order.
    fn zones(self) -> &'static [(&'static str, usize)] {
        match self {
            Layout::SingleZone => &[("Side", 1)],
            Layout::Gaming => &[
                ("Right fan", 1),
                ("Left fan", 1),
                ("Center fan", 1),
                ("Side", 1),
            ],
            Layout::Waterforce => &[("Waterblock", 1), ("Backplate", 1)],
            Layout::AorusWaterforce => &[
                ("Bottom Logo", 1),
                ("Radiator Fans", 1),
                ("Top Logo", 1),
                ("Side Logo", 1),
            ],
            Layout::AorusMaster5080 => &[
                ("Right Fan", 8),
                ("Left Fan", 8),
                ("Middle Fan", 8),
                ("Side Logo", 1),
                ("Top Logo", 1),
            ],
            Layout::AorusMaster5090DV2Ice => &[
                ("Right Fan", 1),
                ("Left Fan", 1),
                ("Middle Fan", 1),
                ("Backplate", 1),
                ("Side Logo", 1),
            ],
        }
    }

    /// The packets OpenRGB sends for one update, as `(hardware zone,
    /// colour source)`. OpenRGB mimics Gigabyte's tool, which sends more
    /// packets than the card has zones.
    fn hardware_zones(self) -> &'static [(u8, Source)] {
        use Source::{LastLed, Zone};

        match self {
            Layout::SingleZone => &[(0, Zone(0))],
            Layout::Gaming => &[
                (0, Zone(0)),
                (1, Zone(1)),
                (2, Zone(2)),
                (3, Zone(3)),
                (4, LastLed),
                (5, LastLed),
            ],
            Layout::Waterforce => &[(0, Zone(0)), (1, Zone(1)), (2, LastLed)],
            Layout::AorusWaterforce => &[(1, Zone(0)), (2, Zone(1)), (3, Zone(2)), (4, Zone(3))],
            Layout::AorusMaster5080 | Layout::AorusMaster5090DV2Ice => &[
                (0, Zone(0)),
                (1, Zone(1)),
                (2, Zone(2)),
                (3, Zone(3)),
                (4, Zone(4)),
                (5, Zone(4)),
            ],
        }
    }

    /// Offset of the first colour of a multi-colour packet.
    fn color_list_offset(self) -> usize {
        match self {
            Layout::AorusMaster5080 | Layout::AorusMaster5090DV2Ice => 11,
            _ => 12,
        }
    }

    fn zone_infos(self) -> Vec<ZoneInfo> {
        self.zones()
            .iter()
            .map(|&(name, leds)| ZoneInfo::fixed(name, leds))
            .collect()
    }

    fn led_count(self) -> usize {
        self.zones().iter().map(|&(_, leds)| leds).sum()
    }
}

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    /// PCI vendor of the graphics chip.
    vendor: u16,
    device: u16,
    subsystem_device: u16,
    layout: Layout,
}

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            self.vendor,
            self.device,
            SUBSYSTEM_VENDOR_GIGABYTE,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            self.vendor, self.device, SUBSYSTEM_VENDOR_GIGABYTE, self.subsystem_device
        )
    }
}

/// The cards of OpenRGB's detector, in registration order.
const MODELS: [Model; 32] = [
    Model {
        name: "Gigabyte GeForce RTX 5060 Ti Aero OC",
        vendor: NVIDIA_VEN,
        device: 0x2D04,
        subsystem_device: 0x4192,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5060 Ti Gaming OC",
        vendor: NVIDIA_VEN,
        device: 0x2D04,
        subsystem_device: 0x4191,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Aero OC",
        vendor: NVIDIA_VEN,
        device: 0x2F04,
        subsystem_device: 0x4184,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Eagle OC",
        vendor: NVIDIA_VEN,
        device: 0x2F04,
        subsystem_device: 0x417D,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Eagle OC ICE",
        vendor: NVIDIA_VEN,
        device: 0x2F04,
        subsystem_device: 0x4185,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Gaming OC",
        vendor: NVIDIA_VEN,
        device: 0x2F04,
        subsystem_device: 0x4174,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Ti Eagle OC",
        vendor: NVIDIA_VEN,
        device: 0x2C05,
        subsystem_device: 0x4180,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Ti Eagle OC ICE",
        vendor: NVIDIA_VEN,
        device: 0x2C05,
        subsystem_device: 0x4182,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Ti Aero OC",
        vendor: NVIDIA_VEN,
        device: 0x2C05,
        subsystem_device: 0x417F,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5070 Ti Gaming OC",
        vendor: NVIDIA_VEN,
        device: 0x2C05,
        subsystem_device: 0x4181,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte GeForce RTX 5080 Aero OC",
        vendor: NVIDIA_VEN,
        device: 0x2C02,
        subsystem_device: 0x4179,
        layout: Layout::SingleZone,
    },
    Model {
        name: "Gigabyte GeForce RTX 5080 Gaming OC",
        vendor: NVIDIA_VEN,
        device: 0x2C02,
        subsystem_device: 0x4176,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte AORUS GeForce RTX 5080 MASTER",
        vendor: NVIDIA_VEN,
        device: 0x2C02,
        subsystem_device: 0x4178,
        layout: Layout::AorusMaster5080,
    },
    Model {
        name: "Gigabyte AORUS GeForce RTX 5080 XTREME WATERFORCE",
        vendor: NVIDIA_VEN,
        device: 0x2C02,
        subsystem_device: 0x418A,
        layout: Layout::AorusWaterforce,
    },
    Model {
        name: "Gigabyte GeForce RTX 5080 XTREME WATERFORCE",
        vendor: NVIDIA_VEN,
        device: 0x2C02,
        subsystem_device: 0x418B,
        layout: Layout::Waterforce,
    },
    Model {
        name: "Gigabyte AORUS GeForce RTX 5080 MASTER ICE",
        vendor: NVIDIA_VEN,
        device: 0x2C02,
        subsystem_device: 0x418C,
        layout: Layout::AorusMaster5080,
    },
    Model {
        name: "Gigabyte GeForce RTX 5090 Gaming OC",
        vendor: NVIDIA_VEN,
        device: 0x2B85,
        subsystem_device: 0x416F,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte GeForce RTX 5090 XTREME WATERFORCE",
        vendor: NVIDIA_VEN,
        device: 0x2B85,
        subsystem_device: 0x4171,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte GeForce RTX 5090 XTREME WATERFORCE WB",
        vendor: NVIDIA_VEN,
        device: 0x2B85,
        subsystem_device: 0x4172,
        layout: Layout::Waterforce,
    },
    Model {
        name: "Gigabyte AORUS GeForce RTX 5090 MASTER",
        vendor: NVIDIA_VEN,
        device: 0x2B85,
        subsystem_device: 0x416E,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte AORUS GeForce RTX 5090 MASTER ICE",
        vendor: NVIDIA_VEN,
        device: 0x2B85,
        subsystem_device: 0x4199,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte AORUS GeForce RTX 5090 D V2 MASTER ICE",
        vendor: NVIDIA_VEN,
        device: 0x2B8C,
        subsystem_device: 0x41CA,
        layout: Layout::AorusMaster5090DV2Ice,
    },
    Model {
        name: "Gigabyte Radeon RX 9060 GAMING OC 8G",
        vendor: AMD_GPU_VEN,
        device: 0x7590,
        subsystem_device: 0x2430,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9060 XT GAMING",
        vendor: AMD_GPU_VEN,
        device: 0x7590,
        subsystem_device: 0x2434,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9060 XT GAMING OC",
        vendor: AMD_GPU_VEN,
        device: 0x7590,
        subsystem_device: 0x2429,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9060 XT GAMING OC ICE 16G",
        vendor: AMD_GPU_VEN,
        device: 0x7590,
        subsystem_device: 0x2438,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9070 GRE GAMING OC 12G",
        vendor: AMD_GPU_VEN,
        device: 0x7550,
        subsystem_device: 0x242E,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte AORUS Radeon RX 9070 XT Elite",
        vendor: AMD_GPU_VEN,
        device: 0x7550,
        subsystem_device: 0x2426,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9070 XT GAMING OC",
        vendor: AMD_GPU_VEN,
        device: 0x7550,
        subsystem_device: 0x2424,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9070 XT GAMING OC ICE",
        vendor: AMD_GPU_VEN,
        device: 0x7550,
        subsystem_device: 0x2437,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9070 XT GAMING",
        vendor: AMD_GPU_VEN,
        device: 0x7550,
        subsystem_device: 0x2431,
        layout: Layout::Gaming,
    },
    Model {
        name: "Gigabyte Radeon RX 9070 GAMING OC",
        vendor: AMD_GPU_VEN,
        device: 0x7550,
        subsystem_device: 0x2425,
        layout: Layout::Gaming,
    },
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteFusion2BlackwellGpu)]
}

/// OpenRGB `is_amd_gpu_i2c_bus`: the adapter name starts with a recognised
/// name.
fn is_amd_gpu_i2c_bus(adapter: &AdapterInfo) -> bool {
    AMD_I2C_BUS_PREFIXES
        .iter()
        .any(|prefix| adapter.name.starts_with(prefix))
}

/// The two transfers the driver needs, so the handshake and the write
/// logic can be tested without hardware.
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

/// The identification query packet.
fn query_packet() -> [u8; PACKET_LEN] {
    let mut packet = [0; PACKET_LEN];
    packet[0] = CMD_QUERY;
    packet[1] = 0x01;
    packet
}

/// OpenRGB's acceptance test of the 4-byte reply: `01 01|02 01 xx`.
fn reply_is_valid(reply: &[u8; REPLY_LEN]) -> bool {
    reply[0] == 0x01 && (reply[1] == 0x01 || reply[1] == 0x02) && reply[2] == 0x01
}

/// Sends the query and checks the reply. `None` when nothing answers,
/// otherwise the reply (valid or not).
fn query(link: &mut dyn Link) -> Option<[u8; REPLY_LEN]> {
    link.write(&query_packet()).ok()?;

    let mut reply = [0; REPLY_LEN];
    link.read(&mut reply).ok()?;
    Some(reply)
}

/// The Static packet of OpenRGB's `SetMode` for one hardware zone, showing
/// `colors` (the LEDs of the zone, at least one).
fn zone_packet(layout: Layout, hardware_zone: u8, colors: &[Rgb]) -> [u8; PACKET_LEN] {
    let first = colors[0];
    let count = colors.len().min(MAX_PACKET_COLORS);
    let differing = colors.iter().any(|&color| color != first);
    let listed = if differing { count } else { 0 };

    let mut packet = [0; PACKET_LEN];
    packet[0] = CMD_MODE;
    packet[1] = 0x01;
    packet[2] = MODE_STATIC;
    packet[3] = SPEED_NONE;
    packet[4] = BRIGHTNESS_MAX;
    packet[5] = first.r;
    packet[6] = first.g;
    packet[7] = first.b;
    packet[9] = hardware_zone;
    packet[10] = listed as u8;

    let mut position = layout.color_list_offset();

    for color in colors.iter().take(listed) {
        packet[position] = color.r;
        packet[position + 1] = color.g;
        packet[position + 2] = color.b;
        position += 3;
    }

    packet
}

/// The packets for one update, in the order OpenRGB sends them.
fn update_packets(layout: Layout, colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let mut ranges = Vec::new();
    let mut start = 0;

    for &(_, leds) in layout.zones() {
        ranges.push(start..start + leds);
        start += leds;
    }

    layout
        .hardware_zones()
        .iter()
        .map(|&(hardware_zone, source)| {
            let zone_colors = match source {
                Source::Zone(index) => &colors[ranges[index].clone()],
                Source::LastLed => &colors[colors.len() - 1..],
            };

            zone_packet(layout, hardware_zone, zone_colors)
        })
        .collect()
}

fn write_colors(link: &mut dyn Link, layout: Layout, colors: &[Rgb]) -> io::Result<()> {
    for packet in update_packets(layout, colors) {
        link.write(&packet)?;
    }

    Ok(())
}

struct GigabyteFusion2BlackwellGpu;

impl GigabyteFusion2BlackwellGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<BlackwellGpu> {
        if model.vendor == AMD_GPU_VEN && !is_amd_gpu_i2c_bus(&adapter.info) {
            return None;
        }

        // The query writes, so the address is claimed before it is sent
        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        let reply = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut link = BusLink {
                bus: &mut bus,
                address: ADDRESS,
            };
            query(&mut link)
        };

        match reply {
            Some(reply) if reply_is_valid(&reply) => {}
            Some(reply) => {
                ctx.log(format!(
                    "{}: {} address 0x{ADDRESS:02x} answered {:02X?}, expected 01 01|02 01 xx",
                    model.name, adapter.info.name, reply
                ));
                return None;
            }
            None => return None,
        }

        let info = DeviceInfo {
            id: model.device_id(ADDRESS),
            name: model.name.to_string(),
            vendor: "Gigabyte".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: model.layout.zone_infos(),
        };

        Some(BlackwellGpu {
            info,
            bus: adapter.bus.clone(),
            layout: model.layout,
        })
    }
}

impl Driver for GigabyteFusion2BlackwellGpu {
    fn name(&self) -> &'static str {
        "gigabyte_fusion2_blackwell_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<BlackwellGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, model) {
                    // Identical cards share their PCI ids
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
struct BlackwellGpu {
    info: DeviceInfo,
    bus: SharedBus,
    layout: Layout,
}

impl Device for BlackwellGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.layout.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.layout.led_count(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut link = BusLink {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_colors(&mut link, self.layout, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;

    /// A scripted controller that records what is written to it.
    #[derive(Default)]
    struct Fake {
        reply: Option<[u8; REPLY_LEN]>,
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
            match self.reply {
                Some(reply) => {
                    buffer.copy_from_slice(&reply);
                    Ok(())
                }
                None => Err(io::Error::other("no answer")),
            }
        }
    }

    fn adapter(name: &str) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: name.to_string(),
            dev_path: "/dev/i2c-3".into(),
            pci_vendor: 0x10DE,
            pci_device: 0x2B85,
            pci_subsystem_vendor: 0x1458,
            pci_subsystem_device: 0x416E,
            port_id: 0,
        }
    }

    fn model(name: &str) -> &'static Model {
        MODELS.iter().find(|model| model.name == name).unwrap()
    }

    #[test]
    fn model_table_is_complete() {
        assert_eq!(MODELS.len(), 32);

        let amd = MODELS
            .iter()
            .filter(|model| model.vendor == AMD_GPU_VEN)
            .count();
        let nvidia = MODELS
            .iter()
            .filter(|model| model.vendor == NVIDIA_VEN)
            .count();
        assert_eq!((nvidia, amd), (22, 10));

        let mut names: Vec<&str> = MODELS.iter().map(|model| model.name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), MODELS.len());

        let master = model("Gigabyte AORUS GeForce RTX 5090 MASTER");
        assert_eq!(master.device, 0x2B85);
        assert_eq!(master.subsystem_device, 0x416E);
        assert_eq!(master.layout, Layout::Gaming);
        assert_eq!(master.device_id(0x75), "i2c-pci:10de:2b85:1458:416e:0x75");

        let ice = model("Gigabyte AORUS GeForce RTX 5090 D V2 MASTER ICE");
        assert_eq!((ice.device, ice.subsystem_device), (0x2B8C, 0x41CA));
        assert_eq!(ice.layout, Layout::AorusMaster5090DV2Ice);

        let radeon = model("Gigabyte AORUS Radeon RX 9070 XT Elite");
        assert_eq!(radeon.vendor, 0x1002);
        assert_eq!((radeon.device, radeon.subsystem_device), (0x7550, 0x2426));

        assert_eq!(
            model("Gigabyte GeForce RTX 5070 Aero OC").layout,
            Layout::SingleZone
        );
        assert_eq!(
            model("Gigabyte GeForce RTX 5080 XTREME WATERFORCE").layout,
            Layout::Waterforce
        );
        assert_eq!(
            model("Gigabyte AORUS GeForce RTX 5080 XTREME WATERFORCE").layout,
            Layout::AorusWaterforce
        );
        assert_eq!(
            model("Gigabyte AORUS GeForce RTX 5080 MASTER ICE").layout,
            Layout::AorusMaster5080
        );
    }

    #[test]
    fn matches_pci_ids_exactly() {
        let master = model("Gigabyte AORUS GeForce RTX 5090 MASTER");
        assert!(master.matches(&adapter("NVIDIA i2c adapter 1 at 1:00.0")));

        let mut other = adapter("NVIDIA i2c adapter 1 at 1:00.0");
        other.pci_subsystem_device = 0x4199;
        assert!(!master.matches(&other));
    }

    #[test]
    fn recognises_amd_buses() {
        assert!(is_amd_gpu_i2c_bus(&adapter("AMD ADL")));
        assert!(is_amd_gpu_i2c_bus(&adapter("AMDGPU DM i2c OEM bus 3")));
        assert!(is_amd_gpu_i2c_bus(&adapter("AMDGPU i2c bit bus OEM 0x97")));
        assert!(!is_amd_gpu_i2c_bus(&adapter("AMDGPU DM aux hw bus 1")));
        assert!(!is_amd_gpu_i2c_bus(&adapter(
            "NVIDIA i2c adapter 1 at 1:00.0"
        )));
    }

    #[test]
    fn query_and_reply() {
        let packet = query_packet();
        assert_eq!(packet.len(), 64);
        assert_eq!(&packet[..3], [0x10, 0x01, 0x00]);
        assert!(packet[2..].iter().all(|&byte| byte == 0));

        assert!(reply_is_valid(&[1, 1, 1, 0]));
        assert!(reply_is_valid(&[1, 2, 1, 0]));
        assert!(reply_is_valid(&[1, 1, 1, 0x10]));
        assert!(!reply_is_valid(&[1, 3, 1, 0]));
        assert!(!reply_is_valid(&[0, 1, 1, 0]));
        assert!(!reply_is_valid(&[1, 1, 0, 0]));
        assert!(!reply_is_valid(&[0xFF; 4]));
    }

    #[test]
    fn query_stops_when_the_write_fails() {
        let mut fake = Fake {
            reply: Some([1, 1, 1, 0]),
            fail_write_at: Some(0),
            ..Fake::default()
        };
        assert_eq!(query(&mut fake), None);

        let mut fake = Fake {
            reply: None,
            ..Fake::default()
        };
        assert_eq!(query(&mut fake), None);
        assert_eq!(fake.writes.len(), 1);

        let mut fake = Fake {
            reply: Some([1, 2, 1, 0]),
            ..Fake::default()
        };
        assert_eq!(query(&mut fake), Some([1, 2, 1, 0]));
        assert_eq!(fake.writes, [query_packet().to_vec()]);
    }

    #[test]
    fn single_color_packet_layout() {
        let packet = zone_packet(Layout::Gaming, 3, &[Rgb::new(0x11, 0x22, 0x33)]);

        assert_eq!(
            &packet[..12],
            [0x12, 0x01, 0x01, 0x00, 0x0A, 0x11, 0x22, 0x33, 0x00, 0x03, 0x00, 0x00]
        );
        assert!(packet[12..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn uniform_zone_uses_the_single_color_form() {
        let packet = zone_packet(Layout::AorusMaster5080, 0, &[Rgb::WHITE; 8]);

        assert_eq!(packet[10], 0);
        assert_eq!(&packet[5..8], [255, 255, 255]);
        assert!(packet[11..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn multi_color_list_offsets() {
        let colors: Vec<Rgb> = (1..=8).map(|n| Rgb::new(n, n + 10, n + 20)).collect();

        let fan = zone_packet(Layout::AorusMaster5080, 1, &colors);
        assert_eq!(fan[9], 1);
        assert_eq!(fan[10], 8);
        assert_eq!(&fan[5..8], [1, 11, 21]);
        assert_eq!(&fan[11..14], [1, 11, 21]);
        assert_eq!(&fan[32..35], [8, 18, 28]);
        assert!(fan[35..].iter().all(|&byte| byte == 0));

        let other = zone_packet(Layout::Gaming, 1, &colors);
        assert_eq!(other[10], 8);
        assert_eq!(other[11], 0);
        assert_eq!(&other[12..15], [1, 11, 21]);
    }

    #[test]
    fn layouts_have_consistent_tables() {
        for layout in [
            Layout::SingleZone,
            Layout::Gaming,
            Layout::Waterforce,
            Layout::AorusWaterforce,
            Layout::AorusMaster5080,
            Layout::AorusMaster5090DV2Ice,
        ] {
            let zones = layout.zones().len();

            for &(hardware_zone, source) in layout.hardware_zones() {
                assert!(hardware_zone < 6);

                if let Source::Zone(index) = source {
                    assert!(index < zones, "{layout:?}");
                }
            }
        }

        assert_eq!(Layout::SingleZone.led_count(), 1);
        assert_eq!(Layout::Gaming.led_count(), 4);
        assert_eq!(Layout::Waterforce.led_count(), 2);
        assert_eq!(Layout::AorusWaterforce.led_count(), 4);
        assert_eq!(Layout::AorusMaster5080.led_count(), 26);
        assert_eq!(Layout::AorusMaster5090DV2Ice.led_count(), 5);
    }

    fn palette(count: usize) -> Vec<Rgb> {
        (0..count)
            .map(|n| Rgb::new(n as u8 + 1, 0x20 + n as u8, 0x40 + n as u8))
            .collect()
    }

    fn zones_of(packets: &[[u8; PACKET_LEN]]) -> Vec<u8> {
        packets.iter().map(|packet| packet[9]).collect()
    }

    #[test]
    fn gaming_layout_sends_six_packets() {
        let colors = palette(4);
        let packets = update_packets(Layout::Gaming, &colors);

        assert_eq!(zones_of(&packets), [0, 1, 2, 3, 4, 5]);
        assert_eq!(&packets[0][5..8], [1, 0x20, 0x40]);
        assert_eq!(&packets[3][5..8], [4, 0x23, 0x43]);
        // The extra hardware zones repeat the last LED
        assert_eq!(&packets[4][5..8], [4, 0x23, 0x43]);
        assert_eq!(&packets[5][5..8], [4, 0x23, 0x43]);
        assert!(packets
            .iter()
            .all(|packet| packet[0] == CMD_MODE && packet[2] == MODE_STATIC));
    }

    #[test]
    fn waterforce_layouts() {
        let colors = palette(2);
        let packets = update_packets(Layout::Waterforce, &colors);
        assert_eq!(zones_of(&packets), [0, 1, 2]);
        assert_eq!(&packets[2][5..8], [2, 0x21, 0x41]);

        let colors = palette(4);
        let packets = update_packets(Layout::AorusWaterforce, &colors);
        assert_eq!(zones_of(&packets), [1, 2, 3, 4]);
        assert_eq!(&packets[0][5..8], [1, 0x20, 0x40]);
        assert_eq!(&packets[3][5..8], [4, 0x23, 0x43]);
    }

    #[test]
    fn master_layouts_send_the_last_zone_twice() {
        let colors = palette(26);
        let packets = update_packets(Layout::AorusMaster5080, &colors);

        assert_eq!(zones_of(&packets), [0, 1, 2, 3, 4, 5]);
        // Fans carry their eight LEDs
        assert_eq!(packets[0][10], 8);
        assert_eq!(&packets[0][11..14], [1, 0x20, 0x40]);
        assert_eq!(&packets[1][11..14], [9, 0x28, 0x48]);
        assert_eq!(&packets[2][11..14], [17, 0x30, 0x50]);
        // Side and top logo: one LED each
        assert_eq!(packets[3][10], 0);
        assert_eq!(&packets[3][5..8], [25, 0x38, 0x58]);
        assert_eq!(&packets[4][5..8], [26, 0x39, 0x59]);
        assert_eq!(&packets[5][5..8], [26, 0x39, 0x59]);

        let colors = palette(5);
        let packets = update_packets(Layout::AorusMaster5090DV2Ice, &colors);
        assert_eq!(zones_of(&packets), [0, 1, 2, 3, 4, 5]);
        assert_eq!(&packets[5][5..8], [5, 0x24, 0x44]);
    }

    #[test]
    fn writes_every_packet_and_never_saves() {
        let mut fake = Fake::default();
        write_colors(&mut fake, Layout::Gaming, &palette(4)).unwrap();

        assert_eq!(fake.writes.len(), 6);
        assert!(fake.writes.iter().all(|packet| packet.len() == 64));
        assert!(fake.writes.iter().all(|packet| packet[0] == CMD_MODE));

        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };
        assert!(write_colors(&mut fake, Layout::Gaming, &palette(4)).is_err());
        assert_eq!(fake.writes.len(), 2);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Gigabyte AORUS GeForce RTX 5090 MASTER", "active_mode": 0,
             "modes": [{"name": "Static"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-5), address 0x75",
             "colors": [65280, 255, 1, 2]},
            {"name": "Gigabyte GeForce RTX 4090", "location": "I2C: x (/dev/i2c-1), address 0x75",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:2b85:1458:416e:0x75");
        assert_eq!(devices[0].name, "Gigabyte AORUS GeForce RTX 5090 MASTER");
        assert_eq!(devices[0].colors.len(), 4);
        assert_eq!(devices[0].colors[0], Rgb::new(0, 255, 0));
        assert_eq!(result.skipped.len(), 1);
    }

    #[test]
    fn driver_name_is_stable() {
        let drivers = drivers();
        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "gigabyte_fusion2_blackwell_gpu");
    }
}
