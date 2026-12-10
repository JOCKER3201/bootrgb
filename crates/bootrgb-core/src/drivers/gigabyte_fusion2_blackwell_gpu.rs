// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! Lighting modes ([`Device::modes`] and [`Device::set_mode`]) are OpenRGB's
//! `RGBController_RGBFusion2BlackwellGPU` list, which depends on the
//! layout: Static, Direct, Pulse, Flash, Double Flash and Color Cycle on
//! every card; Wave, Gradient, Color Shift on all but the single-zone
//! cards, Dazzle on those but the AORUS WATERFORCE, and Claws on the AORUS
//! 5080 MASTER. There are no zone-specific modes. Every mode is the same
//! 64-byte packet per hardware zone as in [`Device::set_colors`] with the
//! mode number (byte 2), speed (byte 3), brightness (byte 4) and, for
//! Color Shift, Dazzle and Claws, the mode's own colour list. Like
//! OpenRGB, Pulse always runs at full brightness. OpenRGB marks every
//! mode `MODE_FLAG_MANUAL_SAVE` (persisting needs the save packet), which
//! is not offered because the save packet is never sent: all modes run
//! live until the card is powered off.
//!
//! "Direct" is [`Device::set_colors`]'s Static packet with the brightness
//! setting (OpenRGB's command 0x16 is not used, see above); at the default
//! brightness it is byte-identical to `set_colors`. OpenRGB's initial speed
//! of a mode without a speed setting is 0, and its brightness for Pulse
//! (no brightness flag) the maximum; both are kept. Claws has no colours in
//! OpenRGB (a colour range of 0 to 0); at most 8 colours are ever sent,
//! the size of OpenRGB's `fusion2_config::colors`.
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
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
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

const MODE_DIRECT: u8 = 0x00;
const MODE_STATIC: u8 = 0x01;
const MODE_BREATHING: u8 = 0x02;
const MODE_FLASHING: u8 = 0x03;
const MODE_DUAL_FLASHING: u8 = 0x04;
const MODE_COLOR_CYCLE: u8 = 0x05;
const MODE_WAVE: u8 = 0x06;
const MODE_GRADIENT: u8 = 0x07;
const MODE_COLOR_SHIFT: u8 = 0x08;
const MODE_DAZZLE: u8 = 0x0A;
const MODE_CLAWS: u8 = 0x0C;
/// Static mode has no speed setting; OpenRGB leaves it at 0.
const SPEED_NONE: u8 = 0;
const SPEED_SLOWEST: u8 = 0x01;
const SPEED_NORMAL: u8 = 0x03;
const SPEED_FASTEST: u8 = 0x06;
const BRIGHTNESS_MIN: u8 = 0x01;
const BRIGHTNESS_MAX: u8 = 0x0A;
/// LEDs of one fan of the AORUS 5080 MASTER (OpenRGB
/// `RGB_FUSION_2_BLACKWELL_AORUS_MASTER_FAN_LEDS`).
const MASTER_FAN_LEDS: usize = 8;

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

    /// OpenRGB's mode list of this layout.
    fn modes(self) -> Vec<ModeInfo> {
        let brightness = |mode: ModeInfo| {
            mode.with_brightness(
                u32::from(BRIGHTNESS_MIN),
                u32::from(BRIGHTNESS_MAX),
                u32::from(BRIGHTNESS_MAX),
            )
        };
        let speed = |mode: ModeInfo| {
            mode.with_speed(
                u32::from(SPEED_SLOWEST),
                u32::from(SPEED_FASTEST),
                u32::from(SPEED_NORMAL),
            )
        };

        // Pulse has a brightness range and an initial value but no
        // brightness flag
        let mut pulse =
            speed(ModeInfo::new("Pulse", u32::from(MODE_BREATHING)).with_per_led_colors());
        pulse.brightness_min = u32::from(BRIGHTNESS_MIN);
        pulse.brightness_max = u32::from(BRIGHTNESS_MAX);
        pulse.defaults.brightness = u32::from(BRIGHTNESS_MAX);

        let mut modes = vec![
            brightness(ModeInfo::new("Static", u32::from(MODE_STATIC)).with_per_led_colors()),
            brightness(ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors()),
            pulse,
            brightness(speed(
                ModeInfo::new("Flash", u32::from(MODE_FLASHING)).with_per_led_colors(),
            )),
            brightness(speed(
                ModeInfo::new("Double Flash", u32::from(MODE_DUAL_FLASHING)).with_per_led_colors(),
            )),
            brightness(speed(ModeInfo::new(
                "Color Cycle",
                u32::from(MODE_COLOR_CYCLE),
            ))),
        ];

        // OpenRGB resizes the colour list of Color Shift and Dazzle to 8
        let black = [Rgb::BLACK; MAX_PACKET_COLORS];

        if self != Layout::SingleZone {
            modes.push(brightness(speed(ModeInfo::new(
                "Wave",
                u32::from(MODE_WAVE),
            ))));
            modes.push(brightness(speed(
                ModeInfo::new("Gradient", u32::from(MODE_GRADIENT)).with_per_led_colors(),
            )));
            modes.push(brightness(speed(
                ModeInfo::new("Color Shift", u32::from(MODE_COLOR_SHIFT))
                    .with_mode_colors(1, 8, &black),
            )));

            if self != Layout::AorusWaterforce {
                modes.push(brightness(speed(
                    ModeInfo::new("Dazzle", u32::from(MODE_DAZZLE)).with_mode_colors(1, 8, &black),
                )));
            }
        }

        if self == Layout::AorusMaster5080 {
            modes.push(brightness(speed(
                ModeInfo::new("Claws", u32::from(MODE_CLAWS)).with_mode_colors(0, 0, &[]),
            )));

            // OpenRGB gives the per-LED modes of this card a colour range
            for mode in &mut modes {
                if mode.defaults.color_mode == ColorMode::PerLed {
                    mode.colors_min = 1;
                    mode.colors_max = MASTER_FAN_LEDS;
                    mode.defaults.colors = vec![Rgb::BLACK; MASTER_FAN_LEDS];
                }
            }
        }

        modes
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

/// What a packet says about the mode, apart from the zone and colours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ModeParams {
    /// Byte 2: the hardware mode number.
    mode: u8,
    speed: u8,
    brightness: u8,
}

/// The parameters of [`Device::set_colors`]: Static, no speed, full
/// brightness.
const STATIC_PARAMS: ModeParams = ModeParams {
    mode: MODE_STATIC,
    speed: SPEED_NONE,
    brightness: BRIGHTNESS_MAX,
};

/// The packet of OpenRGB's `SetMode` for one hardware zone: the main colour
/// `first` (bytes 5-7) and, when `listed` is not empty, that colour list.
fn mode_packet(
    layout: Layout,
    hardware_zone: u8,
    params: ModeParams,
    first: Rgb,
    listed: &[Rgb],
) -> [u8; PACKET_LEN] {
    let listed = &listed[..listed.len().min(MAX_PACKET_COLORS)];

    let mut packet = [0; PACKET_LEN];
    packet[0] = CMD_MODE;
    packet[1] = 0x01;
    packet[2] = params.mode;
    packet[3] = params.speed;
    packet[4] = params.brightness;
    packet[5] = first.r;
    packet[6] = first.g;
    packet[7] = first.b;
    packet[9] = hardware_zone;
    packet[10] = listed.len() as u8;

    let mut position = layout.color_list_offset();

    for color in listed {
        packet[position] = color.r;
        packet[position + 1] = color.g;
        packet[position + 2] = color.b;
        position += 3;
    }

    packet
}

/// A packet of OpenRGB's `SetMode` that shows the LED colours of a zone
/// (at least one): the first colour and, when the LEDs differ, all of them.
fn zone_mode_packet(
    layout: Layout,
    hardware_zone: u8,
    params: ModeParams,
    colors: &[Rgb],
) -> [u8; PACKET_LEN] {
    let first = colors[0];
    let differing = colors.iter().any(|&color| color != first);
    let listed = if differing { colors } else { &[] };

    mode_packet(layout, hardware_zone, params, first, listed)
}

/// The packets for one update of a mode, in the order OpenRGB sends them.
/// `mode_colors` is the mode's own colour list ([`ColorMode::ModeSpecific`]),
/// sent with every packet; `colors` are the LED colours.
fn mode_update_packets(
    layout: Layout,
    params: ModeParams,
    mode_colors: Option<&[Rgb]>,
    colors: &[Rgb],
) -> Vec<[u8; PACKET_LEN]> {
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

            match mode_colors {
                // OpenRGB keeps the main colour of such a packet in
                // uninitialised memory; the first of the list stands in
                Some(list) if !list.is_empty() => {
                    mode_packet(layout, hardware_zone, params, list[0], list)
                }
                // No colours of its own (Claws): the LED colour, no list
                Some(_) => mode_packet(layout, hardware_zone, params, zone_colors[0], &[]),
                None => zone_mode_packet(layout, hardware_zone, params, zone_colors),
            }
        })
        .collect()
}

/// The packets for one update, in the order OpenRGB sends them.
fn update_packets(layout: Layout, colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    mode_update_packets(layout, STATIC_PARAMS, None, colors)
}

/// The packets that run `mode` with `settings` (OpenRGB's
/// `DeviceUpdateLEDs` after a mode change). Direct is the Static packet of
/// [`update_packets`]; Pulse always runs at full brightness (OpenRGB's
/// `SetZone`).
fn mode_packets(
    layout: Layout,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<[u8; PACKET_LEN]> {
    let value = if mode.value == u32::from(MODE_DIRECT) {
        MODE_STATIC
    } else {
        mode.value as u8
    };
    let brightness = if value == MODE_BREATHING {
        BRIGHTNESS_MAX
    } else {
        settings.brightness as u8
    };
    let params = ModeParams {
        mode: value,
        speed: settings.speed as u8,
        brightness,
    };
    let mode_colors =
        (settings.color_mode == ColorMode::ModeSpecific).then_some(settings.colors.as_slice());

    mode_update_packets(layout, params, mode_colors, colors)
}

fn write_packets(link: &mut dyn Link, packets: &[[u8; PACKET_LEN]]) -> io::Result<()> {
    for packet in packets {
        link.write(packet)?;
    }

    Ok(())
}

fn write_colors(link: &mut dyn Link, layout: Layout, colors: &[Rgb]) -> io::Result<()> {
    write_packets(link, &update_packets(layout, colors))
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

    fn modes(&self) -> Vec<ModeInfo> {
        self.layout.modes()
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

        if colors.len() != self.layout.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.layout.led_count(),
                colors.len()
            )));
        }

        let packets = mode_packets(self.layout, mode, settings, colors);
        let mut bus = smbus::lock(&self.bus);
        let mut link = BusLink {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_packets(&mut link, &packets).map_err(|err| {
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

    /// The Static packet of one hardware zone showing `colors`.
    fn zone_packet(layout: Layout, hardware_zone: u8, colors: &[Rgb]) -> [u8; PACKET_LEN] {
        zone_mode_packet(layout, hardware_zone, STATIC_PARAMS, colors)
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

    const LAYOUTS: [Layout; 6] = [
        Layout::SingleZone,
        Layout::Gaming,
        Layout::Waterforce,
        Layout::AorusWaterforce,
        Layout::AorusMaster5080,
        Layout::AorusMaster5090DV2Ice,
    ];

    fn names(layout: Layout) -> Vec<String> {
        layout.modes().into_iter().map(|mode| mode.name).collect()
    }

    /// The packets of `name` with the speed, brightness and colours the
    /// choice sets.
    fn packets_of(
        layout: Layout,
        name: &str,
        colors: &[Rgb],
        choice: impl FnOnce(&mut ModeChoice),
    ) -> Vec<[u8; PACKET_LEN]> {
        let modes = layout.modes();
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let mut mode_choice = ModeChoice::new(name);
        choice(&mut mode_choice);

        mode_packets(layout, mode, &mode.settings(&mode_choice), colors)
    }

    #[test]
    fn every_mode_list_is_consistent() {
        for layout in LAYOUTS {
            assert!(check_modes(&layout.modes()).is_empty(), "{layout:?}");

            // Nothing is stored in the card (no save packet is ever sent)
            for mode in layout.modes() {
                assert!(!mode.saves_automatically(), "{layout:?} {}", mode.name);
                assert!(!mode.requires_entire_device());
            }
        }
    }

    #[test]
    fn mode_lists_depend_on_the_layout() {
        let common = [
            "Static",
            "Direct",
            "Pulse",
            "Flash",
            "Double Flash",
            "Color Cycle",
        ];
        assert_eq!(names(Layout::SingleZone), common);

        let mut with_effects = common.to_vec();
        with_effects.extend(["Wave", "Gradient", "Color Shift"]);
        assert_eq!(names(Layout::AorusWaterforce), with_effects);

        with_effects.push("Dazzle");
        for layout in [
            Layout::Gaming,
            Layout::Waterforce,
            Layout::AorusMaster5090DV2Ice,
        ] {
            assert_eq!(names(layout), with_effects, "{layout:?}");
        }

        with_effects.push("Claws");
        assert_eq!(names(Layout::AorusMaster5080), with_effects);
    }

    #[test]
    fn mode_values_ranges_and_flags_follow_openrgb() {
        let modes = Layout::AorusMaster5080.modes();
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 0, 2, 3, 4, 5, 6, 7, 8, 0x0A, 0x0C]);

        let static_mode = &modes[0];
        assert!(static_mode.has_brightness() && !static_mode.has_speed());
        assert_eq!(static_mode.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(
            (static_mode.brightness_min, static_mode.brightness_max),
            (1, 10)
        );
        assert_eq!(static_mode.defaults.brightness, 10);

        // Pulse: a speed and no brightness flag, initial brightness 10
        let pulse = &modes[2];
        assert!(pulse.has_speed() && !pulse.has_brightness());
        assert_eq!(
            (pulse.speed_min, pulse.speed_max, pulse.defaults.speed),
            (1, 6, 3)
        );
        assert_eq!(pulse.defaults.brightness, 10);

        let cycle = &modes[5];
        assert!(cycle.has_speed() && cycle.has_brightness());
        assert_eq!(cycle.color_modes(), [ColorMode::None]);

        let shift = &modes[8];
        assert!(shift.has(ModeFlags::MODE_SPECIFIC_COLOR));
        assert_eq!((shift.colors_min, shift.colors_max), (1, 8));
        assert_eq!(shift.defaults.colors, vec![Rgb::BLACK; 8]);

        let claws = &modes[10];
        assert_eq!((claws.colors_min, claws.colors_max), (0, 0));
        assert!(claws.defaults.colors.is_empty());

        // Only this card gives the per-LED modes a colour range
        assert_eq!((static_mode.colors_min, static_mode.colors_max), (1, 8));
        assert_eq!(static_mode.defaults.colors.len(), 8);
        let gaming = Layout::Gaming.modes();
        assert_eq!((gaming[0].colors_min, gaming[0].colors_max), (0, 0));
    }

    #[test]
    fn direct_is_the_static_packet_of_set_colors() {
        for layout in LAYOUTS {
            let colors = palette(layout.led_count());
            let direct = packets_of(layout, "Direct", &colors, |_| {});
            assert_eq!(direct, update_packets(layout, &colors), "{layout:?}");

            let still = packets_of(layout, "Static", &colors, |_| {});
            assert_eq!(still, direct, "{layout:?}");
        }
    }

    #[test]
    fn static_takes_the_brightness_setting() {
        let colors = palette(4);
        let packets = packets_of(Layout::Gaming, "Static", &colors, |choice| {
            choice.brightness = Some(4);
        });

        assert_eq!(packets.len(), 6);
        assert_eq!(
            &packets[0][..12],
            [0x12, 0x01, 0x01, 0x00, 0x04, 1, 0x20, 0x40, 0x00, 0x00, 0x00, 0x00]
        );
        assert!(packets.iter().all(|packet| packet[4] == 4));
    }

    #[test]
    fn pulse_sends_the_speed_and_always_full_brightness() {
        let colors = palette(4);
        let packets = packets_of(Layout::Gaming, "Pulse", &colors, |choice| {
            choice.speed = Some(5);
            choice.brightness = Some(2);
        });

        assert_eq!(zones_of(&packets), [0, 1, 2, 3, 4, 5]);
        assert_eq!(
            &packets[1][..12],
            [0x12, 0x01, 0x02, 0x05, 0x0A, 2, 0x21, 0x41, 0x00, 0x01, 0x00, 0x00]
        );
    }

    #[test]
    fn flash_modes_send_mode_speed_and_brightness() {
        let colors = palette(1);
        let flash = packets_of(Layout::SingleZone, "Flash", &colors, |choice| {
            choice.speed = Some(6);
            choice.brightness = Some(7);
        });
        assert_eq!(&flash[0][2..5], [0x03, 6, 7]);

        let double = packets_of(Layout::SingleZone, "Double Flash", &colors, |choice| {
            choice.speed = Some(1);
        });
        assert_eq!(&double[0][2..5], [0x04, 1, 0x0A]);

        // Out-of-range speeds are clamped by the settings
        let fast = packets_of(Layout::SingleZone, "Flash", &colors, |choice| {
            choice.speed = Some(99);
        });
        assert_eq!(fast[0][3], 6);
    }

    #[test]
    fn colour_less_modes_still_carry_the_led_colour() {
        let colors = palette(4);
        let cycle = packets_of(Layout::Gaming, "Color Cycle", &colors, |choice| {
            choice.speed = Some(2);
        });
        assert_eq!(&cycle[2][2..8], [0x05, 2, 0x0A, 3, 0x22, 0x42]);
        assert_eq!(cycle[2][10], 0);

        let wave = packets_of(Layout::Gaming, "Wave", &colors, |_| {});
        assert_eq!(&wave[0][2..5], [0x06, 3, 0x0A]);
    }

    #[test]
    fn per_led_modes_list_differing_colours() {
        let colors = palette(26);
        let packets = packets_of(Layout::AorusMaster5080, "Gradient", &colors, |_| {});

        assert_eq!(packets[0][2], 0x07);
        assert_eq!(packets[0][10], 8);
        assert_eq!(&packets[0][11..14], [1, 0x20, 0x40]);
        assert_eq!(&packets[0][32..35], [8, 0x27, 0x47]);
        // The logos are single LEDs
        assert_eq!(packets[3][10], 0);
        assert_eq!(&packets[3][5..8], [25, 0x38, 0x58]);
    }

    #[test]
    fn mode_colours_go_into_every_packet() {
        let colors = palette(4);
        let list = vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let packets = packets_of(Layout::Gaming, "Color Shift", &colors, |choice| {
            choice.speed = Some(4);
            choice.colors = Some(list.clone());
        });

        assert_eq!(packets.len(), 6);
        for (index, packet) in packets.iter().enumerate() {
            assert_eq!(
                &packet[..12],
                [
                    0x12,
                    0x01,
                    0x08,
                    4,
                    0x0A,
                    1,
                    2,
                    3,
                    0x00,
                    index as u8,
                    3,
                    0x00
                ],
                "packet {index}"
            );
            assert_eq!(&packet[12..21], [1, 2, 3, 4, 5, 6, 7, 8, 9]);
            assert!(packet[21..].iter().all(|&byte| byte == 0));
        }

        // The AORUS 5080 MASTER's lists start one byte earlier
        let colors = palette(26);
        let packets = packets_of(Layout::AorusMaster5080, "Dazzle", &colors, |choice| {
            choice.colors = Some(list.clone());
        });
        assert_eq!(packets[0][2], 0x0A);
        assert_eq!(packets[0][10], 3);
        assert_eq!(&packets[0][11..20], [1, 2, 3, 4, 5, 6, 7, 8, 9]);
    }

    #[test]
    fn claws_sends_no_list() {
        let colors = palette(26);
        let packets = packets_of(Layout::AorusMaster5080, "Claws", &colors, |choice| {
            choice.speed = Some(3);
            choice.brightness = Some(9);
        });

        assert_eq!(packets.len(), 6);
        assert_eq!(&packets[0][2..5], [0x0C, 3, 9]);
        assert_eq!(packets[0][10], 0);
        assert!(packets[0][11..].iter().all(|&byte| byte == 0));
        // The main colour is the LED colour
        assert_eq!(&packets[0][5..8], [1, 0x20, 0x40]);
    }

    #[test]
    fn mode_packets_never_save() {
        for layout in LAYOUTS {
            let colors = palette(layout.led_count());

            for mode in layout.modes() {
                let settings = mode.settings(&ModeChoice::new(mode.name.clone()));

                for packet in mode_packets(layout, &mode, &settings, &colors) {
                    assert_eq!(packet[0], CMD_MODE, "{layout:?} {}", mode.name);
                    assert_ne!(packet[0], 0x13);
                    assert_eq!(packet.len(), 64);
                }
            }
        }
    }

    /// `BlackwellGpu` has no mock seam (it owns an I2C bus), so this checks
    /// the packet writes `set_mode` and `set_colors` are built from. The
    /// card keeps no host-side state: `set_colors` always sends the Static
    /// packet of every zone.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for layout in LAYOUTS {
            let colors = palette(layout.led_count());

            let mut fresh = Fake::default();
            write_colors(&mut fresh, layout, &colors).unwrap();

            for mode in layout.modes() {
                let mut fake = Fake::default();
                let packets = mode_packets(layout, &mode, &mode.defaults, &colors);
                write_packets(&mut fake, &packets).unwrap();
                fake.writes.clear();
                write_colors(&mut fake, layout, &colors).unwrap();

                assert_eq!(fake.writes, fresh.writes, "{layout:?} {}", mode.name);
                // Command 0x12, Static mode in every packet
                assert!(fake
                    .writes
                    .iter()
                    .all(|packet| packet[..3] == [CMD_MODE, 0x01, MODE_STATIC]));
            }
        }
    }

    #[test]
    fn writes_every_mode_packet() {
        let colors = palette(4);
        let modes = Layout::Gaming.modes();
        let mode = &modes[2];
        let packets = mode_packets(Layout::Gaming, mode, &mode.defaults, &colors);

        let mut fake = Fake::default();
        write_packets(&mut fake, &packets).unwrap();
        assert_eq!(fake.writes.len(), 6);
        assert_eq!(fake.writes[0], packets[0].to_vec());

        let mut fake = Fake {
            fail_write_at: Some(1),
            ..Fake::default()
        };
        assert!(write_packets(&mut fake, &packets).is_err());
        assert_eq!(fake.writes.len(), 1);
    }
}
