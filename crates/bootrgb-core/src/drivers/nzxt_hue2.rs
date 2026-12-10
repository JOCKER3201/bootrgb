// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NZXT Hue 2 family: Hue 2, Hue 2 Ambient, Smart Device V2, RGB
//! Controller, RGB & Fan Controller (2 and 6 channel variants), NZXT
//! motherboard controllers and the Kraken X3 / 2024 Elite pump heads.
//!
//! Ported from OpenRGB 1.1 `Controllers/NZXTHue2Controller`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `NZXTHue2ControllerDetect.cpp` (21 `REGISTER_HID_DETECTOR` entries on
//! vendor 0x1E71, matched by vendor and product id only, no interface or
//! usage check), `NZXTHue2Controller` (packets, device list) and the zone
//! layout of `RGBController_NZXTHue2`.
//!
//! Protocol (64-byte reports, the first byte is sent as the report id like
//! hidapi does):
//! - firmware request `[0x10, 0x01]`, answered by a report starting with
//!   `[0x11, 0x01]` with the version in bytes 0x11..=0x13;
//! - device list request `[0x20, 0x03]`, answered by `[0x21, 0x03]`; for
//!   channel `c` (0-based) the six attached device ids are at
//!   `0x0F + 6 * c`; every id maps to a LED count, the zone of the channel
//!   holds the sum;
//! - direct colours `[0x22, 0x10 | group, 1 << channel, 0x00, G R B ...]`
//!   with up to 20 LEDs per packet (group 0 and group 1, at most 40 LEDs
//!   per channel), followed by the apply packet
//!   `[0x22, 0xA0, 1 << channel, 0, 0x01, 0, 0, 0x28, 0, 0, 0x80, 0, 0x32,
//!   0, 0, 0x01]`. The colour byte order is green, red, blue.
//!
//! Detection sends only the two read-style requests above (firmware and
//! device list). They do not change device state, so they are identical in
//! a dry run. They are required: the zone sizes come from the device list.
//!
//! Differences from OpenRGB, all on the safe side:
//! - the waits for the two answers are bounded by a deadline (OpenRGB loops
//!   forever on the firmware answer); a node that does not answer the
//!   firmware request is skipped and logged. When the device list does not
//!   arrive the device is still created with empty zones (as OpenRGB does),
//!   so the zones can be sized by hand through the configuration;
//! - a channel with more than 40 LEDs (more devices attached than the
//!   controller can drive, OpenRGB overflows a buffer there) is capped at
//!   40 LEDs;
//! - channels without LEDs are skipped by `set_colors` instead of sending
//!   an empty direct packet;
//! - the fan commands of OpenRGB (`SendFan`) are not ported: bootrgb only
//!   sets colours and effects, and the fan status polling is disabled in
//!   OpenRGB as well.
//!
//! Modes (OpenRGB `RGBController_NZXTHue2::SetupModes`): "Direct" (value
//! 0xFFFF, `REQUIRES_ENTIRE_DEVICE`, does what `set_colors` does) and 13
//! hardware effects. Every effect is also a zone mode (`zone_modes`, one
//! channel each). `set_mode` sends one effect packet per channel (also to
//! channels without LEDs, as OpenRGB does), `set_zone_mode` one packet to
//! its channel. The packet is `[0x28, 0x03, 1 << channel, 0x28, mode,
//! speed, 1, direction, colour count, 0, G R B ...]`; the Kraken 2024 Elite
//! (0x3012) uses OpenRGB's `SendEffect2023` layout `[0x2A, 0x04, ...]` with
//! its speed tables instead. Direction "left" is sent as 1 (2 in the 2023
//! layout), up to eight effect colours as G R B. No effect packet is
//! followed by an apply or save packet, as in OpenRGB.
//!
//! Zones can be resized between 0 and 40 LEDs (OpenRGB `leds_min` and
//! `leds_max`); this is a host-side setting and nothing is written.

use std::collections::HashMap;
use std::io;
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const NZXT_VID: u16 = 0x1E71;
const VENDOR: &str = "NZXT";
/// The description OpenRGB gives all controllers of this family.
const OPENRGB_DESCRIPTION: &str = "NZXT Hue 2 Device";

const REPORT_LEN: usize = 64;
/// Channels have at most this many LEDs (OpenRGB `leds_max`).
const MAX_CHANNEL_LEDS: usize = 40;
/// LEDs per direct packet.
const LEDS_PER_PACKET: usize = 20;
/// Devices that can hang off one channel.
const DEVICES_PER_CHANNEL: usize = 6;
/// Offset of channel 0 in the device list answer.
const DEVICE_LIST_OFFSET: usize = 0x0F;

/// How long to wait for the firmware answer.
const FIRMWARE_DEADLINE: Duration = Duration::from_secs(3);
/// How long to wait for the device list. OpenRGB allows ten reads of one
/// second; the device needs 100 to 200 ms.
const DEVICE_LIST_DEADLINE: Duration = Duration::from_secs(5);
/// Longest single read while waiting.
const READ_SLICE: Duration = Duration::from_millis(1000);

/// OpenRGB `HUE_2_MODE_*` values.
const MODE_FIXED: u32 = 0x00;
const MODE_FADING: u32 = 0x01;
const MODE_SPECTRUM: u32 = 0x02;
const MODE_MARQUEE: u32 = 0x03;
const MODE_COVER_MARQUEE: u32 = 0x04;
const MODE_ALTERNATING: u32 = 0x05;
const MODE_PULSING: u32 = 0x06;
const MODE_BREATHING: u32 = 0x07;
const MODE_CANDLE: u32 = 0x08;
const MODE_STARRY_NIGHT: u32 = 0x09;
const MODE_RAINBOW_FLOW: u32 = 0x0B;
const MODE_SUPER_RAINBOW: u32 = 0x0C;
const MODE_RAINBOW_PULSE: u32 = 0x0D;
/// OpenRGB's dummy mode id of Direct.
const MODE_DIRECT: u32 = 0xFFFF;

/// OpenRGB `HUE_2_SPEED_SLOWEST`, `_NORMAL` and `_FASTEST`.
const SPEED_SLOWEST: u32 = 0;
const SPEED_NORMAL: u32 = 2;
const SPEED_FASTEST: u32 = 4;
/// Most colours of an effect (`color_data[24]` in OpenRGB).
const MAX_EFFECT_COLORS: usize = 8;

/// The effect modes, which OpenRGB also pushes onto every zone, in
/// `SetupModes` order. Mode colours start as one black colour
/// (`colors.resize(1)`).
fn effect_modes() -> Vec<ModeInfo> {
    let timed = |name: &str, value: u32| {
        ModeInfo::new(name, value).with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
    };
    let moving = |name: &str, value: u32| {
        timed(name, value).with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
    };
    let black = [Rgb::BLACK];

    vec![
        ModeInfo::new("Static", MODE_FIXED).with_mode_colors(1, 1, &black),
        timed("Fading", MODE_FADING).with_mode_colors(1, 8, &black),
        moving("Rainbow Wave", MODE_SPECTRUM),
        moving("Marquee", MODE_MARQUEE).with_mode_colors(1, 1, &black),
        moving("Cover Marquee", MODE_COVER_MARQUEE).with_mode_colors(1, 8, &black),
        moving("Alternating", MODE_ALTERNATING).with_mode_colors(1, 2, &black),
        timed("Pulsing", MODE_PULSING).with_mode_colors(1, 8, &black),
        timed("Breathing", MODE_BREATHING)
            .with_mode_colors(1, 8, &black)
            .with_per_led_colors(),
        timed("Candle", MODE_CANDLE).with_mode_colors(1, 8, &black),
        timed("Starry Night", MODE_STARRY_NIGHT).with_mode_colors(1, 1, &black),
        moving("Super Rainbow", MODE_SUPER_RAINBOW),
        moving("Rainbow Pulse", MODE_RAINBOW_PULSE),
        moving("Rainbow Flow", MODE_RAINBOW_FLOW),
    ]
}

/// The device's modes: Direct, then the effects.
fn hue2_modes() -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Direct", MODE_DIRECT)
        .with_per_led_colors()
        .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE)];
    modes.extend(effect_modes());
    modes
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NzxtHue2)]
}

/// One `REGISTER_HID_DETECTOR` entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Model {
    product_id: u16,
    name: &'static str,
    rgb_channels: usize,
    kind: DeviceKind,
}

const fn model(
    product_id: u16,
    name: &'static str,
    rgb_channels: usize,
    kind: DeviceKind,
) -> Model {
    Model {
        product_id,
        name,
        rgb_channels,
        kind,
    }
}

const FAN_CONTROLLER: &str = "NZXT RGB & Fan Controller";

/// Every detector registration of OpenRGB, with the channel count of its
/// detect function (`spawn_hue(info, name, rgb_channels, fan_channels)`).
const MODELS: [Model; 21] = [
    model(0x2009, FAN_CONTROLLER, 2, DeviceKind::LedStrip),
    model(0x2010, FAN_CONTROLLER, 2, DeviceKind::LedStrip),
    model(0x200E, FAN_CONTROLLER, 2, DeviceKind::LedStrip),
    model(0x2011, FAN_CONTROLLER, 6, DeviceKind::LedStrip),
    model(0x2019, FAN_CONTROLLER, 6, DeviceKind::LedStrip),
    model(0x2020, FAN_CONTROLLER, 6, DeviceKind::LedStrip),
    model(0x201F, FAN_CONTROLLER, 6, DeviceKind::LedStrip),
    model(
        0x2022,
        "NZXT RGB & Fan Controller 2024",
        6,
        DeviceKind::LedStrip,
    ),
    model(0x201B, "NZXT B650E Motherboard", 6, DeviceKind::LedStrip),
    model(0x2001, "NZXT Hue 2", 4, DeviceKind::LedStrip),
    model(0x2002, "NZXT Hue 2 Ambient", 2, DeviceKind::LedStrip),
    model(0x2005, "NZXT Hue 2 Motherboard", 2, DeviceKind::LedStrip),
    model(0x200B, "NZXT Hue 2 Motherboard", 2, DeviceKind::LedStrip),
    model(0x2007, "NZXT Kraken X3 Series", 3, DeviceKind::Cooler),
    model(0x2014, "NZXT Kraken X3 Series RGB", 3, DeviceKind::Cooler),
    model(
        0x3012,
        "NZXT Kraken 2024 ELITE Series RGB",
        2,
        DeviceKind::Cooler,
    ),
    model(0x2012, "NZXT RGB Controller", 3, DeviceKind::LedStrip),
    model(0x2021, "NZXT RGB Controller", 3, DeviceKind::LedStrip),
    model(0x2006, "NZXT Smart Device V2", 2, DeviceKind::LedStrip),
    model(0x200D, "NZXT Smart Device V2", 2, DeviceKind::LedStrip),
    model(0x200F, "NZXT Smart Device V2", 2, DeviceKind::LedStrip),
];

fn model_for(vendor_id: u16, product_id: u16) -> Option<&'static Model> {
    if vendor_id != NZXT_VID {
        return None;
    }

    MODELS.iter().find(|model| model.product_id == product_id)
}

/// The Kraken 2024 Elite is the only controller OpenRGB spawns with
/// `use_2023_effects`.
fn uses_2023_effects(product_id: u16) -> bool {
    product_id == 0x3012
}

fn is_kraken_x3(product_id: u16) -> bool {
    matches!(product_id, 0x2007 | 0x2014)
}

/// Device ids of the device list answer: name and LED count.
const ATTACHED: [(u8, &str, usize); 23] = [
    (0x01, "Hue 1 strip", 10),
    (0x02, "Aer 1 fan", 8),
    (0x04, "Hue 2 strip (10 LEDs)", 10),
    (0x05, "Hue 2 strip (8 LEDs)", 8),
    (0x06, "Hue 2 strip (6 LEDs)", 6),
    (0x08, "Hue 2 Cable Comb (14 LEDs)", 14),
    (0x09, "Hue 2 Underglow (300mm) (15 LEDs)", 15),
    (0x0A, "Hue 2 Underglow (200mm) (10 LEDs)", 10),
    (0x0B, "Aer 2 fan (120mm)", 8),
    (0x0C, "Aer 2 fan (140mm)", 8),
    (0x10, "Kraken X3 ring", 8),
    (0x11, "Kraken X3 logo", 1),
    (0x13, "F120 fan (120mm)", 18),
    (0x14, "F140 fan (140mm)", 18),
    (0x15, "F120 Duo fan (120mm)", 20),
    (0x16, "F140 Duo fan (140mm)", 20),
    (0x17, "F120 Core fan (120mm)", 8),
    (0x18, "F140 Core fan (140mm)", 8),
    (0x19, "F120 Core fan case version (120mm)", 8),
    (0x1C, "F280 Core fan case version (280mm)", 16),
    (0x1D, "F360 Core fan case version (360mm)", 24),
    (0x1E, "Kraken Elite Ring", 24),
    (0x1F, "F420 Core fan case version", 24),
];

fn attached_device(id: u8) -> Option<(&'static str, usize)> {
    ATTACHED
        .iter()
        .find(|(known, _, _)| *known == id)
        .map(|&(_, name, leds)| (name, leds))
}

/// What the device list says about one channel.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Channel {
    /// Device ids of the six slots (0 = empty or unknown).
    device_ids: [u8; DEVICES_PER_CHANNEL],
    /// Sum of the LEDs of the attached devices (uncapped).
    leds: usize,
}

impl Channel {
    /// Names of the recognised attached devices, in slot order.
    fn device_names(&self) -> Vec<&'static str> {
        self.device_ids
            .iter()
            .filter_map(|&id| attached_device(id).map(|(name, _)| name))
            .collect()
    }
}

/// Reads the channels out of a `[0x21, 0x03]` device list answer.
fn parse_device_list(report: &[u8; REPORT_LEN], channels: usize) -> Vec<Channel> {
    (0..channels)
        .map(|channel| {
            let start = DEVICE_LIST_OFFSET + DEVICES_PER_CHANNEL * channel;
            let mut layout = Channel::default();

            for slot in 0..DEVICES_PER_CHANNEL {
                let id = report.get(start + slot).copied().unwrap_or(0);
                layout.device_ids[slot] = id;
                layout.leds += attached_device(id).map_or(0, |(_, leds)| leds);
            }

            layout
        })
        .collect()
}

/// `major.minor.patch` out of a `[0x11, 0x01]` firmware answer.
fn parse_firmware(report: &[u8; REPORT_LEN]) -> String {
    format!("{}.{}.{}", report[0x11], report[0x12], report[0x13])
}

fn zone_name(product_id: u16, channel: usize) -> String {
    if is_kraken_x3(product_id) {
        match channel {
            0 => return "RGB Header".to_string(),
            1 => return "Ring".to_string(),
            2 => return "Logo".to_string(),
            _ => return format!("Channel {}", channel + 1),
        }
    }

    format!("Hue 2 Channel {}", channel + 1)
}

fn firmware_request() -> [u8; REPORT_LEN] {
    let mut packet = [0u8; REPORT_LEN];
    packet[0x00] = 0x10;
    packet[0x01] = 0x01;
    packet
}

fn device_list_request() -> [u8; REPORT_LEN] {
    let mut packet = [0u8; REPORT_LEN];
    packet[0x00] = 0x20;
    packet[0x01] = 0x03;
    packet
}

/// `[0x22, 0x10 | group, 1 << channel, 0, G R B ...]`; at most 20 colours.
fn direct_packet(channel: usize, group: u8, colors: &[Rgb]) -> [u8; REPORT_LEN] {
    let mut packet = [0u8; REPORT_LEN];
    packet[0x00] = 0x22;
    packet[0x01] = 0x10 | group;
    packet[0x02] = 1 << channel;
    packet[0x03] = 0x00;

    for (index, color) in colors.iter().take(LEDS_PER_PACKET).enumerate() {
        let at = 0x04 + index * 3;
        packet[at] = color.g;
        packet[at + 1] = color.r;
        packet[at + 2] = color.b;
    }

    packet
}

fn apply_packet(channel: usize) -> [u8; REPORT_LEN] {
    let mut packet = [0u8; REPORT_LEN];
    packet[0x00] = 0x22;
    packet[0x01] = 0xA0;
    packet[0x02] = 1 << channel;
    packet[0x04] = 0x01;
    packet[0x07] = 0x28;
    packet[0x0A] = 0x80;
    packet[0x0C] = 0x32;
    packet[0x0F] = 0x01;
    packet
}

/// The colour bytes of an effect: green, red, blue of up to eight colours.
fn effect_color_data(colors: &[Rgb]) -> Vec<u8> {
    colors
        .iter()
        .take(MAX_EFFECT_COLORS)
        .flat_map(|color| [color.g, color.r, color.b])
        .collect()
}

/// OpenRGB `SendEffect`.
fn effect_packet(
    channel: usize,
    mode: u8,
    speed: u8,
    left: bool,
    colors: &[Rgb],
) -> [u8; REPORT_LEN] {
    let data = effect_color_data(colors);
    let mut packet = [0u8; REPORT_LEN];
    packet[0x00] = 0x28;
    packet[0x01] = 0x03;
    packet[0x02] = 1 << channel;
    packet[0x03] = 0x28;
    packet[0x04] = mode;
    packet[0x05] = speed;
    packet[0x06] = 1;
    packet[0x07] = u8::from(left);
    packet[0x08] = (data.len() / 3) as u8;
    packet[0x0A..0x0A + data.len()].copy_from_slice(&data);
    packet
}

/// OpenRGB `SendEffect2023` (Kraken 2024 Elite).
fn effect_packet_2023(
    channel: usize,
    mode: u8,
    speed: u8,
    left: bool,
    colors: &[Rgb],
) -> [u8; REPORT_LEN] {
    const FADING: [[u8; 2]; 5] = [
        [0x50, 0x00],
        [0x3C, 0x00],
        [0x28, 0x00],
        [0x14, 0x00],
        [0x0A, 0x00],
    ];
    const RAINBOW: [[u8; 2]; 5] = [
        [0x5E, 0x01],
        [0x2C, 0x01],
        [0xFA, 0x00],
        [0x96, 0x00],
        [0x50, 0x00],
    ];
    const ALTERNATING: [[u8; 2]; 5] = [
        [0x40, 0x06],
        [0x14, 0x05],
        [0xE8, 0x03],
        [0x20, 0x03],
        [0x58, 0x02],
    ];
    const PULSING: [[u8; 2]; 5] = [
        [0x19, 0x00],
        [0x14, 0x00],
        [0x0F, 0x00],
        [0x07, 0x00],
        [0x04, 0x00],
    ];
    const BREATHING: [[u8; 2]; 5] = [
        [0x28, 0x00],
        [0x1E, 0x00],
        [0x14, 0x00],
        [0x0A, 0x00],
        [0x04, 0x00],
    ];

    let speed = if u32::from(speed) > SPEED_FASTEST {
        SPEED_NORMAL as u8
    } else {
        speed
    };
    let speed = usize::from(speed);
    let mut speed_data = [0x32u8, 0x00];
    let mut modifier = 0x00u8;

    match u32::from(mode) {
        MODE_FADING => {
            speed_data = FADING[speed];
            modifier = 0x08;
        }
        MODE_SPECTRUM | MODE_RAINBOW_FLOW | MODE_SUPER_RAINBOW | MODE_RAINBOW_PULSE => {
            speed_data = RAINBOW[speed];
        }
        MODE_ALTERNATING => speed_data = ALTERNATING[speed],
        MODE_PULSING | MODE_STARRY_NIGHT => {
            speed_data = PULSING[speed];
            modifier = if u32::from(mode) == MODE_PULSING {
                0x08
            } else {
                0x00
            };
        }
        MODE_BREATHING => {
            speed_data = BREATHING[speed];
            modifier = 0x08;
        }
        _ => {}
    }

    let data = effect_color_data(colors);
    let mut packet = [0u8; REPORT_LEN];
    packet[0x00] = 0x2A;
    packet[0x01] = 0x04;
    packet[0x02] = 1 << channel;
    packet[0x03] = packet[0x02];
    packet[0x04] = mode;
    packet[0x05] = speed_data[0];
    packet[0x06] = speed_data[1];
    packet[0x07..0x07 + data.len()].copy_from_slice(&data);
    packet[0x37] = if left { 0x02 } else { 0x00 };
    packet[0x38] = (data.len() / 3) as u8;
    packet[0x39] = modifier;
    packet[0x3A] = 0x08;
    packet[0x3B] = 0x03;
    packet
}

/// All packets that show `colors` on `channel`: one or two direct packets
/// and the apply packet. At most 40 colours are used.
fn channel_packets(channel: usize, colors: &[Rgb]) -> Vec<[u8; REPORT_LEN]> {
    let colors = &colors[..colors.len().min(MAX_CHANNEL_LEDS)];
    let mut packets = vec![direct_packet(
        channel,
        0,
        &colors[..colors.len().min(LEDS_PER_PACKET)],
    )];

    if colors.len() > LEDS_PER_PACKET {
        packets.push(direct_packet(channel, 1, &colors[LEDS_PER_PACKET..]));
    }

    packets.push(apply_packet(channel));
    packets
}

/// The transport of a device: a hidraw node, or a fake in the tests.
trait Port {
    fn send(&mut self, data: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 means nothing arrived within `timeout`.
    fn receive(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn send(&mut self, data: &[u8]) -> io::Result<usize> {
        self.write(data)
    }

    fn receive(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// Reads reports until one starts with `[kind, sub]`, discarding the rest
/// (the fan controllers send status reports on their own).
fn wait_for<P: Port>(
    port: &mut P,
    kind: u8,
    sub: u8,
    deadline: Duration,
) -> io::Result<Option<[u8; REPORT_LEN]>> {
    let start = Instant::now();

    loop {
        let elapsed = start.elapsed();

        if elapsed >= deadline {
            return Ok(None);
        }

        let mut report = [0u8; REPORT_LEN];
        let length = port.receive(&mut report, (deadline - elapsed).min(READ_SLICE))?;

        if length == REPORT_LEN && report[0] == kind && report[1] == sub {
            return Ok(Some(report));
        }
    }
}

/// What detection learns from the device.
#[derive(Debug, PartialEq, Eq)]
struct Probe {
    firmware: String,
    /// `None` when the device list never arrived.
    channels: Option<Vec<Channel>>,
}

/// OpenRGB's constructor sequence: firmware request, device list request.
/// `Ok(None)` when the device does not answer the firmware request.
fn probe<P: Port>(
    port: &mut P,
    rgb_channels: usize,
    firmware_deadline: Duration,
    list_deadline: Duration,
) -> io::Result<Option<Probe>> {
    port.send(&firmware_request())?;

    let Some(report) = wait_for(port, 0x11, 0x01, firmware_deadline)? else {
        return Ok(None);
    };
    let firmware = parse_firmware(&report);

    port.send(&device_list_request())?;

    let channels = wait_for(port, 0x21, 0x03, list_deadline)?
        .map(|report| parse_device_list(&report, rgb_channels));

    Ok(Some(Probe { firmware, channels }))
}

struct NzxtHue2;

impl Driver for NzxtHue2 {
    fn name(&self) -> &'static str {
        "nzxt_hue2"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| {
                model_for(node.vendor_id, node.product_id).map(|model| (node.clone(), model))
            })
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut seen: HashMap<String, usize> = HashMap::new();

        for (node, model) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut port = match node.open() {
                Ok(port) => port,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let probe = match probe(
                &mut port,
                model.rgb_channels,
                FIRMWARE_DEADLINE,
                DEVICE_LIST_DEADLINE,
            ) {
                Ok(Some(probe)) => probe,
                Ok(None) => {
                    ctx.log(format!(
                        "{path}: {} did not answer the firmware request",
                        model.name
                    ));
                    continue;
                }
                Err(err) => {
                    ctx.log(format!("{path}: {err}"));
                    continue;
                }
            };

            let channels = match probe.channels {
                Some(channels) => channels,
                None => {
                    ctx.log(format!(
                        "{path}: {} did not send its device list, zones are empty",
                        model.name
                    ));
                    vec![Channel::default(); model.rgb_channels]
                }
            };

            let mut id = node.stable_id();
            let count = seen.entry(id.clone()).or_insert(0);
            *count += 1;

            if *count > 1 {
                id = format!("{id}#{count}");
            }

            for (index, channel) in channels.iter().enumerate() {
                if channel.leds > MAX_CHANNEL_LEDS {
                    ctx.log(format!(
                        "{path}: channel {} reports {} LEDs, using {MAX_CHANNEL_LEDS}",
                        index + 1,
                        channel.leds
                    ));
                }

                ctx.log(format!(
                    "{path}: channel {}: {}",
                    index + 1,
                    channel.device_names().join(", ")
                ));
            }

            ctx.log(format!(
                "{path}: {} firmware {}, {} channel(s)",
                model.name,
                probe.firmware,
                channels.len()
            ));

            let info = build_info(&node, model, &channels);
            devices.push(Box::new(HueDevice {
                info,
                port,
                effects_2023: uses_2023_effects(model.product_id),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, model: &Model, channels: &[Channel]) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: model.kind,
        location: node.location(),
        driver: "nzxt_hue2".to_string(),
        zones: channels
            .iter()
            .enumerate()
            .map(|(index, channel)| {
                ZoneInfo::resizable(
                    zone_name(model.product_id, index),
                    channel.leds.min(MAX_CHANNEL_LEDS),
                    0,
                    MAX_CHANNEL_LEDS,
                )
            })
            .collect(),
    }
}

/// Maps an OpenRGB NZXT Hue 2 controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && model_for(node.vendor_id, node.product_id).is_some()
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(node.stable_id(), controller.name.clone(), colors)
    })
}

struct HueDevice<P: Port + Send> {
    info: DeviceInfo,
    port: P,
    /// Whether the effects use the `SendEffect2023` packet layout.
    effects_2023: bool,
}

impl<P: Port + Send> HueDevice<P> {
    /// OpenRGB `SetChannelEffect` for one channel.
    fn send_effect(
        &mut self,
        channel: usize,
        mode: &ModeInfo,
        settings: &ModeSettings,
    ) -> Result<(), Error> {
        let left = settings.direction == Direction::Left;
        let (value, speed) = (mode.value as u8, settings.speed as u8);
        let packet = if self.effects_2023 {
            effect_packet_2023(channel, value, speed, left, &settings.colors)
        } else {
            effect_packet(channel, value, speed, left, &settings.colors)
        };

        self.port
            .send(&packet)
            .map(drop)
            .map_err(|err| Error::io(format!("{}: writing effect", self.info.name), err))
    }
}

impl<P: Port + Send> Device for HueDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let total = self.info.led_count();

        if colors.len() < total {
            return Err(Error::config(format!(
                "{}: expected {total} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let mut offset = 0;

        for (channel, zone) in self.info.zones.iter().enumerate() {
            let zone_colors = &colors[offset..offset + zone.led_count];
            offset += zone.led_count;

            if zone_colors.is_empty() {
                continue;
            }

            for packet in channel_packets(channel, zone_colors) {
                self.port.send(&packet).map_err(|err| {
                    Error::io(format!("{}: writing colours", self.info.name), err)
                })?;
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        hue2_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = hue2_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        for channel in 0..self.info.zones.len() {
            self.send_effect(channel, &mode, settings)?;
        }

        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone < self.info.zones.len() {
            effect_modes()
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        if zone >= self.info.zones.len() {
            return Err(Error::NotFound(format!("{}: zone {zone}", self.info.name)));
        }

        let mode = effect_modes().get(index).cloned().ok_or_else(|| {
            Error::unsupported(format!("{}: no zone mode {index}", self.info.name))
        })?;

        self.send_effect(zone, &mode, settings)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let name = self.info.name.clone();
        let target = self
            .info
            .zones
            .get_mut(zone)
            .ok_or_else(|| Error::NotFound(format!("{name}: zone {zone}")))?;

        if leds > MAX_CHANNEL_LEDS {
            return Err(Error::unsupported(format!(
                "{name}: {} holds at most {MAX_CHANNEL_LEDS} LEDs",
                target.name
            )));
        }

        target.led_count = leds;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::collections::{HashSet, VecDeque};
    use std::path::PathBuf;

    #[derive(Default)]
    struct FakePort {
        sent: Vec<Vec<u8>>,
        answers: VecDeque<Vec<u8>>,
    }

    impl Port for FakePort {
        fn send(&mut self, data: &[u8]) -> io::Result<usize> {
            self.sent.push(data.to_vec());
            Ok(data.len())
        }

        fn receive(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.answers.pop_front() {
                Some(answer) => {
                    buffer[..answer.len()].copy_from_slice(&answer);
                    Ok(answer.len())
                }
                None => Ok(0),
            }
        }
    }

    fn report(kind: u8, sub: u8) -> Vec<u8> {
        let mut report = vec![0u8; REPORT_LEN];
        report[0] = kind;
        report[1] = sub;
        report
    }

    fn short() -> Duration {
        Duration::from_millis(20)
    }

    #[test]
    fn detector_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 21);

        let ids: HashSet<u16> = MODELS.iter().map(|model| model.product_id).collect();
        assert_eq!(ids.len(), 21);

        let channels = |pid| model_for(NZXT_VID, pid).unwrap().rgb_channels;
        assert_eq!(channels(0x2001), 4);
        assert_eq!(channels(0x2002), 2);
        assert_eq!(channels(0x2005), 2);
        assert_eq!(channels(0x200B), 2);
        assert_eq!(channels(0x2006), 2);
        assert_eq!(channels(0x200D), 2);
        assert_eq!(channels(0x200F), 2);
        assert_eq!(channels(0x2007), 3);
        assert_eq!(channels(0x2014), 3);
        assert_eq!(channels(0x3012), 2);
        assert_eq!(channels(0x2012), 3);
        assert_eq!(channels(0x2021), 3);

        for pid in [0x2009, 0x2010, 0x200E] {
            assert_eq!(channels(pid), 2, "{pid:#06x}");
        }

        for pid in [0x2011, 0x2019, 0x2020, 0x201F, 0x2022, 0x201B] {
            assert_eq!(channels(pid), 6, "{pid:#06x}");
        }

        assert_eq!(
            model_for(NZXT_VID, 0x201B).unwrap().name,
            "NZXT B650E Motherboard"
        );
        assert_eq!(
            model_for(NZXT_VID, 0x2022).unwrap().name,
            "NZXT RGB & Fan Controller 2024"
        );
        assert!(model_for(0x1234, 0x2001).is_none());
        assert!(model_for(NZXT_VID, 0x9999).is_none());
    }

    #[test]
    fn attached_device_table() {
        let ids: HashSet<u8> = ATTACHED.iter().map(|entry| entry.0).collect();
        assert_eq!(ids.len(), ATTACHED.len());
        assert_eq!(attached_device(0x13), Some(("F120 fan (120mm)", 18)));
        assert_eq!(attached_device(0x11), Some(("Kraken X3 logo", 1)));
        assert_eq!(
            attached_device(0x1F),
            Some(("F420 Core fan case version", 24))
        );
        assert_eq!(attached_device(0x03), None);
        assert_eq!(attached_device(0x00), None);
    }

    #[test]
    fn parses_the_device_list() {
        let mut list = [0u8; REPORT_LEN];
        list[0] = 0x21;
        list[1] = 0x03;
        // Channel 0: two F120 fans and an unknown id
        list[0x0F] = 0x13;
        list[0x10] = 0x13;
        list[0x11] = 0x03;
        // Channel 1: a Hue 2 strip (6 LEDs) and a Hue 1 strip
        list[0x15] = 0x06;
        list[0x16] = 0x01;

        let channels = parse_device_list(&list, 3);
        assert_eq!(channels.len(), 3);
        assert_eq!(channels[0].leds, 36);
        assert_eq!(
            channels[0].device_names(),
            ["F120 fan (120mm)", "F120 fan (120mm)"]
        );
        assert_eq!(channels[1].leds, 16);
        assert_eq!(channels[2].leds, 0);

        // Six channels read up to offset 0x2E
        assert_eq!(parse_device_list(&list, 6).len(), 6);
    }

    #[test]
    fn firmware_version() {
        let mut answer = [0u8; REPORT_LEN];
        answer[0x11] = 1;
        answer[0x12] = 12;
        answer[0x13] = 3;
        assert_eq!(parse_firmware(&answer), "1.12.3");
    }

    #[test]
    fn zone_names() {
        assert_eq!(zone_name(0x2007, 0), "RGB Header");
        assert_eq!(zone_name(0x2014, 1), "Ring");
        assert_eq!(zone_name(0x2014, 2), "Logo");
        assert_eq!(zone_name(0x2007, 3), "Channel 4");
        assert_eq!(zone_name(0x2006, 0), "Hue 2 Channel 1");
        assert_eq!(zone_name(0x2001, 3), "Hue 2 Channel 4");
    }

    #[test]
    fn request_packets() {
        assert_eq!(&firmware_request()[..3], [0x10, 0x01, 0x00]);
        assert_eq!(&device_list_request()[..3], [0x20, 0x03, 0x00]);
    }

    #[test]
    fn direct_packet_layout() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let packet = direct_packet(2, 1, &colors);

        assert_eq!(&packet[..10], [0x22, 0x11, 0x04, 0x00, 2, 1, 3, 5, 4, 6]);
        assert!(packet[10..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn full_direct_packet_fits() {
        let colors = vec![Rgb::new(0xAA, 0xBB, 0xCC); 25];
        let packet = direct_packet(0, 0, &colors);

        // Only 20 LEDs fit: 4 + 60 bytes
        assert_eq!(&packet[0x04..0x07], [0xBB, 0xAA, 0xCC]);
        assert_eq!(&packet[0x3D..0x40], [0xBB, 0xAA, 0xCC]);
    }

    #[test]
    fn apply_packet_layout() {
        let packet = apply_packet(3);
        let mut expected = [0u8; REPORT_LEN];
        expected[..16].copy_from_slice(&[
            0x22, 0xA0, 0x08, 0x00, 0x01, 0x00, 0x00, 0x28, 0x00, 0x00, 0x80, 0x00, 0x32, 0x00,
            0x00, 0x01,
        ]);
        assert_eq!(packet, expected);
    }

    #[test]
    fn channel_packets_split_after_twenty() {
        let colors: Vec<Rgb> = (0..25).map(|i| Rgb::new(i, 0, 0)).collect();
        let packets = channel_packets(1, &colors);

        assert_eq!(packets.len(), 3);
        assert_eq!(packets[0][1], 0x10);
        assert_eq!(packets[0][2], 0x02);
        // LED 19 is the last one of group 0 (colour order G R B)
        assert_eq!(&packets[0][0x3D..0x40], [0, 19, 0]);
        assert_eq!(packets[1][1], 0x11);
        assert_eq!(&packets[1][0x04..0x07], [0, 20, 0]);
        assert_eq!(&packets[1][0x10..0x13], [0, 24, 0]);
        assert!(packets[1][0x13..].iter().all(|&byte| byte == 0));
        assert_eq!(packets[2][1], 0xA0);

        assert_eq!(channel_packets(0, &colors[..20]).len(), 2);
    }

    #[test]
    fn channel_packets_cap_at_forty() {
        let colors = vec![Rgb::WHITE; 60];
        let packets = channel_packets(0, &colors);

        assert_eq!(packets.len(), 3);
        // 40 LEDs: group 1 carries exactly 20
        assert_eq!(&packets[1][0x3D..0x40], [0xFF, 0xFF, 0xFF]);
    }

    #[test]
    fn probe_skips_stale_reports() {
        let mut port = FakePort::default();
        let mut firmware = report(0x11, 0x01);
        firmware[0x11] = 2;
        firmware[0x12] = 5;
        firmware[0x13] = 0;
        let mut list = report(0x21, 0x03);
        list[0x0F] = 0x1D;

        port.answers.push_back(report(0x67, 0x02));
        port.answers.push_back(firmware);
        port.answers.push_back(report(0x67, 0x02));
        port.answers.push_back(vec![0x21, 0x03]); // a truncated report
        port.answers.push_back(list);

        let probe = probe(&mut port, 2, short(), short()).unwrap().unwrap();

        assert_eq!(probe.firmware, "2.5.0");
        let channels = probe.channels.unwrap();
        assert_eq!(channels[0].leds, 24);
        assert_eq!(channels[1].leds, 0);
        assert_eq!(port.sent.len(), 2);
        assert_eq!(&port.sent[0][..2], [0x10, 0x01]);
        assert_eq!(&port.sent[1][..2], [0x20, 0x03]);
    }

    #[test]
    fn probe_without_answers() {
        let mut port = FakePort::default();
        assert_eq!(probe(&mut port, 2, short(), short()).unwrap(), None);

        // The firmware answers, the device list does not
        let mut port = FakePort::default();
        port.answers.push_back(report(0x11, 0x01));
        let probe = probe(&mut port, 2, short(), short()).unwrap().unwrap();
        assert_eq!(probe.firmware, "0.0.0");
        assert_eq!(probe.channels, None);
    }

    fn fake_device(leds: &[usize]) -> HueDevice<FakePort> {
        HueDevice {
            info: DeviceInfo {
                id: "hid:1e71:2006:test".into(),
                name: "NZXT Smart Device V2".into(),
                vendor: "NZXT".into(),
                kind: DeviceKind::LedStrip,
                location: String::new(),
                driver: "nzxt_hue2".into(),
                zones: leds
                    .iter()
                    .enumerate()
                    .map(|(index, &count)| {
                        ZoneInfo::resizable(zone_name(0x2006, index), count, 0, MAX_CHANNEL_LEDS)
                    })
                    .collect(),
            },
            port: FakePort::default(),
            effects_2023: false,
        }
    }

    #[test]
    fn set_colors_writes_every_channel() {
        let mut device = fake_device(&[2, 0, 22]);
        let mut colors = vec![Rgb::new(9, 8, 7); 2];
        colors.extend(vec![Rgb::new(1, 2, 3); 22]);

        device.set_colors(&colors).unwrap();

        let sent = &device.port.sent;
        // Channel 0: direct + apply; channel 1 empty: nothing; channel 2:
        // two directs + apply
        assert_eq!(sent.len(), 5);
        assert_eq!(&sent[0][..8], [0x22, 0x10, 0x01, 0x00, 8, 9, 7, 8]);
        assert_eq!(&sent[1][..3], [0x22, 0xA0, 0x01]);
        assert_eq!(&sent[2][..8], [0x22, 0x10, 0x04, 0x00, 2, 1, 3, 2]);
        assert_eq!(&sent[3][..8], [0x22, 0x11, 0x04, 0x00, 2, 1, 3, 2]);
        assert_eq!(&sent[3][10..13], [0, 0, 0]);
        assert_eq!(&sent[4][..3], [0x22, 0xA0, 0x04]);
        assert!(sent.iter().all(|packet| packet.len() == REPORT_LEN));
    }

    fn mode_named(name: &str) -> (usize, ModeInfo) {
        let modes = hue2_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].clone())
    }

    fn settings_for(name: &str, choice: ModeChoice) -> ModeSettings {
        let (_, mode) = mode_named(name);
        mode.settings(&ModeChoice {
            name: name.to_string(),
            ..choice
        })
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let modes = hue2_modes();
        assert!(check_modes(&modes).is_empty());
        assert!(check_modes(&effect_modes()).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Fading",
                "Rainbow Wave",
                "Marquee",
                "Cover Marquee",
                "Alternating",
                "Pulsing",
                "Breathing",
                "Candle",
                "Starry Night",
                "Super Rainbow",
                "Rainbow Pulse",
                "Rainbow Flow"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0xFFFF, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x0C, 0x0D, 0x0B]
        );

        let direct = &modes[0];
        assert!(direct.requires_entire_device());
        assert_eq!(direct.color_modes(), [ColorMode::PerLed]);

        let fading = &modes[2];
        assert_eq!((fading.speed_min, fading.speed_max), (0, 4));
        assert_eq!((fading.colors_min, fading.colors_max), (1, 8));
        assert_eq!(fading.defaults.speed, 2);
        assert_eq!(fading.defaults.colors, [Rgb::BLACK]);

        let breathing = &modes[8];
        assert_eq!(
            breathing.color_modes(),
            [ColorMode::PerLed, ColorMode::ModeSpecific]
        );
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);

        let alternating = &modes[6];
        assert_eq!(alternating.colors_max, 2);
        assert_eq!(
            alternating.directions(),
            [Direction::Left, Direction::Right]
        );
        assert_eq!(alternating.defaults.direction, Direction::Right);

        assert!(modes[1].defaults.colors == [Rgb::BLACK] && modes[1].colors_max == 1);
        assert!(!modes[3].has_mode_colors() && modes[3].has_speed());
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn zones_offer_every_effect_but_direct() {
        let device = fake_device(&[2, 0]);
        let zone = device.zone_modes(1);

        assert_eq!(zone, hue2_modes()[1..]);
        assert_eq!(zone.len(), 13);
        assert!(zone.iter().all(|mode| !mode.requires_entire_device()));
        assert!(device.zone_modes(2).is_empty());
    }

    #[test]
    fn effect_packet_layout() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let packet = effect_packet(2, 0x06, 3, true, &colors);

        assert_eq!(
            &packet[..16],
            [0x28, 0x03, 0x04, 0x28, 0x06, 3, 1, 1, 2, 0, 2, 1, 3, 5, 4, 6]
        );
        assert!(packet[16..].iter().all(|&byte| byte == 0));
        assert_eq!(packet.len(), REPORT_LEN);

        // No colours, direction right
        let plain = effect_packet(0, 0x02, 2, false, &[]);
        assert_eq!(&plain[..10], [0x28, 0x03, 0x01, 0x28, 0x02, 2, 1, 0, 0, 0]);

        // Eight colours at most
        let many = effect_packet(0, 0x01, 0, false, &[Rgb::WHITE; 12]);
        assert_eq!(many[8], 8);
        assert_eq!(&many[0x0A + 21..0x0A + 24], [255, 255, 255]);
        assert_eq!(many[0x0A + 24], 0);
    }

    #[test]
    fn set_mode_sends_one_effect_per_channel() {
        let mut device = fake_device(&[2, 0, 22]);
        let (index, _) = mode_named("Cover Marquee");
        let settings = settings_for(
            "Cover Marquee",
            ModeChoice {
                speed: Some(3),
                direction: Some(Direction::Left),
                colors: Some(vec![Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)]),
                ..ModeChoice::default()
            },
        );

        device
            .set_mode(index, &settings, &[Rgb::WHITE; 24])
            .unwrap();

        // All three channels, also the empty one, and nothing else
        let sent = &device.port.sent;
        assert_eq!(sent.len(), 3);
        assert_eq!(
            &sent[0][..14],
            [0x28, 0x03, 0x01, 0x28, 0x04, 3, 1, 1, 2, 0, 20, 10, 30, 50]
        );
        assert_eq!(&sent[1][..3], [0x28, 0x03, 0x02]);
        assert_eq!(&sent[2][..3], [0x28, 0x03, 0x04]);
        assert!(sent.iter().all(|packet| packet.len() == REPORT_LEN));
    }

    #[test]
    fn effects_without_direction_send_left() {
        // OpenRGB's mode starts with direction 0 (left) and the effect
        // packet reports "left" as 1 even for modes without a direction
        let mut device = fake_device(&[2]);
        let (index, mode) = mode_named("Static");
        assert!(mode.directions().is_empty());
        let settings = mode.settings(&ModeChoice::new("Static"));

        device.set_mode(index, &settings, &[Rgb::WHITE; 2]).unwrap();

        assert_eq!(
            &device.port.sent[0][..10],
            [0x28, 0x03, 0x01, 0x28, 0x00, 0, 1, 1, 1, 0]
        );
    }

    #[test]
    fn set_zone_mode_sends_a_single_packet() {
        let mut device = fake_device(&[2, 3, 4]);
        let (index, _) = mode_named("Rainbow Flow");
        let settings = settings_for(
            "Rainbow Flow",
            ModeChoice {
                speed: Some(4),
                direction: Some(Direction::Right),
                ..ModeChoice::default()
            },
        );
        // Zone mode indices skip Direct
        assert_eq!(device.zone_modes(1)[index - 1].name, "Rainbow Flow");

        device
            .set_zone_mode(1, index - 1, &settings, &[Rgb::WHITE; 3])
            .unwrap();

        assert_eq!(device.port.sent.len(), 1);
        assert_eq!(
            &device.port.sent[0][..10],
            [0x28, 0x03, 0x02, 0x28, 0x0B, 4, 1, 0, 0, 0]
        );

        assert!(device.set_zone_mode(3, 0, &settings, &[]).is_err());
        assert!(device.set_zone_mode(0, 13, &settings, &[]).is_err());
        assert_eq!(device.port.sent.len(), 1);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..24).map(|i| Rgb::new(i, 1, 2)).collect();

        for effects_2023 in [false, true] {
            let mut fresh = fake_device(&[2, 0, 22]);
            fresh.effects_2023 = effects_2023;
            fresh.set_colors(&colors).unwrap();

            let mut device = fake_device(&[2, 0, 22]);
            device.effects_2023 = effects_2023;
            let (index, mode) = mode_named("Breathing");
            let settings = mode.settings(&ModeChoice::new("Breathing"));

            device.set_mode(index, &settings, &colors).unwrap();
            device.port.sent.clear();
            device.set_colors(&colors).unwrap();

            // Direct packets and the apply packet of every lit channel
            assert_eq!(device.port.sent, fresh.port.sent);
            assert_eq!(&device.port.sent[1][..3], [0x22, 0xA0, 0x01]);
        }
    }

    #[test]
    fn set_colors_after_zone_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..9).map(|i| Rgb::new(i, 1, 2)).collect();
        let mut fresh = fake_device(&[2, 3, 4]);
        fresh.set_colors(&colors).unwrap();

        let mut device = fake_device(&[2, 3, 4]);
        let (index, mode) = mode_named("Rainbow Flow");
        let settings = mode.settings(&ModeChoice::new("Rainbow Flow"));

        device
            .set_zone_mode(1, index - 1, &settings, &colors[2..5])
            .unwrap();
        device.port.sent.clear();
        device.set_colors(&colors).unwrap();

        // The zone that ran an effect is shown directly again
        assert_eq!(device.port.sent, fresh.port.sent);
        assert!(device
            .port
            .sent
            .iter()
            .any(|packet| packet[..3] == [0x22, 0xA0, 0x02]));
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let colors: Vec<Rgb> = (0..24).map(|i| Rgb::new(i, 1, 2)).collect();
        let mut via_mode = fake_device(&[2, 22]);
        let (index, mode) = mode_named("Direct");

        via_mode
            .set_mode(index, &mode.settings(&ModeChoice::new("Direct")), &colors)
            .unwrap();

        let mut via_colors = fake_device(&[2, 22]);
        via_colors.set_colors(&colors).unwrap();

        assert_eq!(via_mode.port.sent, via_colors.port.sent);
        assert!(via_mode.set_mode(99, &mode.defaults, &colors).is_err());
    }

    #[test]
    fn kraken_elite_uses_the_2023_layout() {
        assert!(uses_2023_effects(0x3012));
        assert!(!uses_2023_effects(0x2014));

        let red = [Rgb::new(1, 2, 3)];

        // Fading, speed 1, direction left
        let packet = effect_packet_2023(1, 0x01, 1, true, &red);
        assert_eq!(
            &packet[..10],
            [0x2A, 0x04, 0x02, 0x02, 0x01, 0x3C, 0x00, 2, 1, 3]
        );
        assert_eq!(packet[0x37], 0x02);
        assert_eq!(packet[0x38], 1);
        assert_eq!(packet[0x39], 0x08);
        assert_eq!(&packet[0x3A..0x3C], [0x08, 0x03]);

        // Rainbow Flow fastest, right: no modifier, no colours
        let packet = effect_packet_2023(0, 0x0B, 4, false, &[]);
        assert_eq!(&packet[..7], [0x2A, 0x04, 0x01, 0x01, 0x0B, 0x50, 0x00]);
        assert_eq!(&packet[0x37..0x3C], [0x00, 0x00, 0x00, 0x08, 0x03]);

        // Alternating, speed 0
        assert_eq!(
            &effect_packet_2023(0, 0x05, 0, false, &red)[5..7],
            [0x40, 0x06]
        );
        // Pulsing has the modifier, Starry Night does not, same speeds
        let pulsing = effect_packet_2023(0, 0x06, 3, false, &red);
        let starry = effect_packet_2023(0, 0x09, 3, false, &red);
        assert_eq!(&pulsing[5..7], [0x07, 0x00]);
        assert_eq!(&starry[5..7], [0x07, 0x00]);
        assert_eq!((pulsing[0x39], starry[0x39]), (0x08, 0x00));
        // Breathing
        let breathing = effect_packet_2023(0, 0x07, 2, false, &red);
        assert_eq!(
            (&breathing[5..7], breathing[0x39]),
            (&[0x14, 0x00][..], 0x08)
        );
        // Static and Candle keep the default speed bytes
        assert_eq!(
            &effect_packet_2023(0, 0x00, 0, false, &red)[5..7],
            [0x32, 0x00]
        );
        assert_eq!(
            &effect_packet_2023(0, 0x08, 4, false, &red)[5..7],
            [0x32, 0x00]
        );
        // A speed above the fastest falls back to normal
        assert_eq!(
            &effect_packet_2023(0, 0x01, 9, false, &red)[5..7],
            [0x28, 0x00]
        );
    }

    #[test]
    fn effects_2023_device_sends_the_new_layout() {
        let mut device = fake_device(&[2]);
        device.effects_2023 = true;
        let (index, _) = mode_named("Fading");
        let settings = settings_for("Fading", ModeChoice::default());

        device.set_mode(index, &settings, &[Rgb::WHITE; 2]).unwrap();

        assert_eq!(
            &device.port.sent[0][..7],
            [0x2A, 0x04, 0x01, 0x01, 0x01, 0x28, 0x00]
        );
    }

    #[test]
    fn modes_never_send_anything_but_effects() {
        let mut device = fake_device(&[2, 2]);

        for (index, mode) in hue2_modes().iter().enumerate().skip(1) {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            device.set_mode(index, &settings, &[Rgb::WHITE; 4]).unwrap();
        }

        assert!(device.port.sent.iter().all(|packet| packet[0] == 0x28));
        assert_eq!(device.port.sent.len(), 13 * 2);
    }

    #[test]
    fn set_colors_rejects_short_input() {
        let mut device = fake_device(&[4]);
        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(device.port.sent.is_empty());
    }

    #[test]
    fn resizing_is_host_side() {
        let mut device = fake_device(&[8, 8]);

        device.resize_zone(1, 30).unwrap();
        assert_eq!(device.info().zones[1].led_count, 30);
        assert_eq!(device.info().led_count(), 38);
        assert!(device.resize_zone(1, 41).is_err());
        assert!(device.resize_zone(2, 1).is_err());
        assert!(device.port.sent.is_empty());
    }

    #[test]
    fn info_caps_oversized_channels() {
        let node = test_node(0x2006, "SERIAL1");
        let channels = vec![
            Channel {
                leds: 144,
                ..Channel::default()
            },
            Channel::default(),
        ];
        let info = build_info(&node, model_for(NZXT_VID, 0x2006).unwrap(), &channels);

        assert_eq!(info.id, "hid:1e71:2006:SERIAL1");
        assert_eq!(info.zones[0].led_count, 40);
        assert_eq!(info.zones[0].resizable, Some((0, 40)));
        assert_eq!(info.zones[1].led_count, 0);
        assert_eq!(info.kind, DeviceKind::LedStrip);
    }

    fn test_node(product_id: u16, serial: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: NZXT_VID,
            product_id,
            interface_number: Some(0),
            serial: serial.to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![test_node(0x2006, "SERIAL1")];
        let controller = OpenRgbController {
            name: "NZXT Smart Device V2".into(),
            vendor: "NZXT".into(),
            description: "NZXT Hue 2 Device".into(),
            location: "HID: /dev/hidraw3".into(),
            zones: vec![
                crate::openrgb::OpenRgbZone {
                    name: "Hue 2 Channel 1".into(),
                    leds_count: 2,
                    leds_min: 0,
                    leds_max: 40,
                },
                crate::openrgb::OpenRgbZone {
                    name: "Hue 2 Channel 2".into(),
                    leds_count: 1,
                    leds_min: 0,
                    leds_max: 40,
                },
            ],
            colors: vec![Rgb::WHITE; 3],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:1e71:2006:SERIAL1");
        assert_eq!(config.colors.len(), 3);
        assert_eq!(config.zone_sizes, [2, 1]);

        let other = OpenRgbController {
            vendor: "Corsair".into(),
            ..controller.clone()
        };
        assert!(import_with(&other, &nodes).is_none());

        let moved = OpenRgbController {
            location: "HID: /dev/hidraw9".into(),
            ..controller
        };
        assert!(import_with(&moved, &nodes).is_none());
    }
}
