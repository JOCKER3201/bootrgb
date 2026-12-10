// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASRock Polychrome USB motherboard controllers (vendor 0x26CE): the RGB
//! controller on Polychrome boards and the ASRock Deskmini addressable LED
//! strip controller.
//!
//! Ported from OpenRGB 1.1 `Controllers/ASRockPolychromeUSBController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ASRockPolychromeUSBControllerDetect.cpp` (two `REGISTER_HID_DETECTOR`
//! entries, matched by vendor and product id only: 0x01A2 "ASRock
//! Polychrome USB" and 0x01A6 "ASRock Deskmini Addressable LED Strip"),
//! `PolychromeUSBController` and the zone layout of
//! `RGBController_PolychromeUSB`.
//!
//! Protocol (64-byte output reports with report id 0, so 65-byte writes
//! with a leading zero as in OpenRGB, each answered by a 64-byte report):
//! - read header `[0, 0x14, 0, cfg]`: cfg 0x02 returns the LED count of the
//!   eight zones at answer bytes 4..12 (0x1E = zone absent), cfg 0x03 the
//!   red/green swap bits at byte 4, cfg 0x01 the zone-available bits at
//!   byte 4. Bit `n` of both bytes belongs to zone `n`;
//! - zones in answer order: RGB LED 1 Header, RGB LED 2 Header,
//!   Addressable Header 1, Addressable Header 2, PCH, IO Cover, PCB,
//!   Addressable Header 3/Audio. Headers 1, 2 and 3 are addressable and
//!   resizable (0 to 100 LEDs); everything else has a fixed LED count;
//! - set zone `[0, 0x10, 0, zone, mode, a, b, blue, speed, 0xFF, ...]`
//!   where `a, b` is red, green when the zone's swap bit is set and green,
//!   red otherwise. Mode 0x0F is OpenRGB's "Direct";
//! - direct stream: the colours of all present zones back to back (three
//!   bytes per LED, same swap rule, zero padded to `(sum of zone maxima +
//!   8) * 3` bytes) in chunks: `[0, 0x10, 0, 0xFF, 0xE3, 0, 0, 0xFF, 0,
//!   <54 bytes>, ..., 0x65 at index 0x40]` first, then `[0, 0x10, 0, 0xFF,
//!   0xE4, <57 bytes>, ..., 0x65 at index 0x40]`.
//!
//! Detection sends only the three header reads. OpenRGB additionally writes
//! the red/green swap header back (and writes zeros when it enters Direct
//! mode); this port never writes that header, see the differences below.
//!
//! Modes (OpenRGB `RGBController_PolychromeUSB`, 16 entries, no zone
//! modes): `set_mode` sends what `DeviceUpdateMode` sends after its swap
//! header write, one set-zone packet per zone that has LEDs with the mode
//! value, the mode's speed (as the raw speed byte, 0xFF slowest to 0x00
//! fastest) and the zone's first LED colour. "Direct" does what
//! `set_colors` does. The firmware picks the colour of the mode from that
//! first LED, so every mode takes the device's per-LED colours. OpenRGB's
//! "Music" entry reuses the "Random" mode object (a copy and paste slip in
//! its constructor): it carries Random's value 0x05, speed range and speed
//! but only the brightness flag. It is ported as it is. OpenRGB sets
//! `MODE_FLAG_AUTOMATIC_SAVE` on none of the modes, so none is set here.
//!
//! `set_colors` shows the colours in OpenRGB's Direct mode: one set-zone
//! packet with mode 0x0F per zone that has LEDs (colour: the zone's first
//! LED), then the direct stream. The firmware may store zone writes itself
//! (the OpenRGB device list notes that ASRock Polychrome controllers "save
//! with each update"); bootrgb sends no commit command (0x12) and no other
//! save request.
//!
//! Detection quirk kept from OpenRGB: a zone whose LED count byte is 0x1E
//! (30) is treated as absent, so an addressable header set to exactly 30
//! LEDs is not offered (the byte doubles as the "zone unavailable" marker).
//! Resizing a header to 30 LEDs through `resize_zone` is therefore refused.
//!
//! Differences from OpenRGB, all on the safe side:
//! - the swap header (cfg 0x03) is not written, neither at detection nor
//!   when entering Direct mode. OpenRGB turns the swap off for Direct mode
//!   to avoid flashing on every update and keeps its own copy of the
//!   original bits in its settings file; bootrgb has no such copy, and a
//!   second run would otherwise read zeros and mix up red and green on the
//!   onboard LEDs. The swap bits come from the device only (OpenRGB can
//!   also force them per zone in its settings file);
//! - the zone state read-back (`GetZoneConfig`, command 0x11) that OpenRGB
//!   uses to show the current colours is not done;
//! - a node that does not answer the header reads is skipped (OpenRGB
//!   waits forever) and the header-1 read is sent as a 65-byte report like
//!   all others (OpenRGB sends 64 bytes there);
//! - answers are read with a timeout and a missing answer is not an error.
//!
//! `resize_zone` writes the LED count header (cfg 0x02, all eight counts)
//! exactly like OpenRGB's `SetZoneSize`, but only for addressable zones and
//! only when the count really changes. The firmware may keep that setting
//! across power cycles (it configures how many LEDs the header drives), so
//! it is only used when the user asks for a different size.

use std::collections::HashMap;
use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const ASROCK_VID: u16 = 0x26CE;
const POLYCHROME_PID: u16 = 0x01A2;
const DESKMINI_STRIP_PID: u16 = 0x01A6;
const VENDOR: &str = "ASRock";
/// The description OpenRGB gives these controllers.
const OPENRGB_DESCRIPTION: &str = "ASRock Polychrome USB Device";

/// Report id 0 plus 64 bytes.
const PACKET_LEN: usize = 65;
const REPLY_LEN: usize = 64;

const CMD_SET_ZONE: u8 = 0x10;
const CMD_READ_HEADER: u8 = 0x14;
const CMD_WRITE_HEADER: u8 = 0x15;

const CFG_AVAILABLE: u8 = 0x01;
const CFG_LED_COUNT: u8 = 0x02;
const CFG_RGSWAP: u8 = 0x03;

const MODE_OFF: u32 = 0x00;
const MODE_STATIC: u32 = 0x01;
const MODE_BREATHING: u32 = 0x02;
const MODE_STROBE: u32 = 0x03;
const MODE_SPECTRUM_CYCLE: u32 = 0x04;
const MODE_RANDOM: u32 = 0x05;
const MODE_WAVE: u32 = 0x07;
const MODE_SPRING: u32 = 0x08;
const MODE_STACK: u32 = 0x09;
const MODE_CRAM: u32 = 0x0A;
const MODE_SCAN: u32 = 0x0B;
const MODE_NEON: u32 = 0x0C;
const MODE_WATER: u32 = 0x0D;
const MODE_RAINBOW: u32 = 0x0E;
const MODE_DIRECT: u8 = 0x0F;
/// OpenRGB `POLYCHROME_USB_SPEED_MIN` (slowest), `_MAX` (fastest) and
/// `_DEFAULT`.
const SPEED_SLOWEST: u32 = 0xFF;
const SPEED_FASTEST: u32 = 0x00;
const SPEED_DEFAULT: u32 = 0xE0;
const CHUNK_FIRST: u8 = 0xE3;
const CHUNK_NEXT: u8 = 0xE4;

const ZONE_COUNT: usize = 8;
/// LED count value of a zone the board does not have.
const ZONE_UNAVAILABLE: u8 = 0x1E;
/// Most ARGB LEDs per addressable header.
const ADDRESSABLE_MAX: usize = 0x64;
/// Zeros appended to the direct stream (in LEDs).
const STREAM_PADDING_LEDS: usize = 8;

const ZONE_ARGB1: u8 = 2;
const ZONE_ARGB2: u8 = 3;
const ZONE_AUDIO: u8 = 7;

const ZONE_NAMES: [&str; ZONE_COUNT] = [
    "RGB LED 1 Header",
    "RGB LED 2 Header",
    "Addressable Header 1",
    "Addressable Header 2",
    "PCH",
    "IO Cover",
    "PCB",
    "Addressable Header 3/Audio",
];

/// How long to wait for the answer of a header read.
const HEADER_TIMEOUT: Duration = Duration::from_millis(1000);
/// How long to wait for the answer of a colour write.
const WRITE_TIMEOUT: Duration = Duration::from_millis(100);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsrockPolychromeUsb)]
}

/// Name of the registration of a product id.
fn registration_name(vendor_id: u16, product_id: u16) -> Option<&'static str> {
    if vendor_id != ASROCK_VID {
        return None;
    }

    match product_id {
        POLYCHROME_PID => Some("ASRock Polychrome USB"),
        DESKMINI_STRIP_PID => Some("ASRock Deskmini Addressable LED Strip"),
        _ => None,
    }
}

/// The three header answers (OpenRGB `configtable`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ConfigTables {
    led_counts: [u8; ZONE_COUNT],
    rgswap: u8,
    available: u8,
}

/// One zone the board has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ZoneLayout {
    /// Index into [`ZONE_NAMES`] and the zone byte of the protocol.
    zone_type: u8,
    num_leds: usize,
    addressable: bool,
    rgswap: bool,
}

impl ZoneLayout {
    /// OpenRGB `leds_max`: what the zone adds to the stream length.
    fn max_leds(&self) -> usize {
        if self.addressable {
            ADDRESSABLE_MAX.max(self.num_leds)
        } else {
            self.num_leds
        }
    }

    /// The colour bytes of one LED.
    fn pixel(&self, color: Rgb) -> [u8; 3] {
        if self.rgswap {
            [color.r, color.g, color.b]
        } else {
            [color.g, color.r, color.b]
        }
    }
}

/// The zones of the board, in protocol order (OpenRGB `SetDeviceInfo`).
fn zone_layouts(tables: &ConfigTables) -> Vec<ZoneLayout> {
    (0..ZONE_COUNT)
        .filter(|&zone| {
            tables.led_counts[zone] != ZONE_UNAVAILABLE && (tables.available >> zone) & 1 == 1
        })
        .map(|zone| {
            let zone_type = zone as u8;

            ZoneLayout {
                zone_type,
                num_leds: usize::from(tables.led_counts[zone]),
                addressable: matches!(zone_type, ZONE_ARGB1 | ZONE_ARGB2 | ZONE_AUDIO),
                rgswap: (tables.rgswap >> zone) & 1 == 1,
            }
        })
        .collect()
}

/// OpenRGB's `modes` list, in constructor order.
fn polychrome_modes() -> Vec<ModeInfo> {
    let moving = |name: &str, value: u32| {
        ModeInfo::new(name, value).with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_DEFAULT)
    };

    // OpenRGB reuses its `Random` object for "Music": Random's value and
    // speed settings, the brightness flag only (range 0..0).
    let mut music = ModeInfo::new("Music", MODE_RANDOM).with_brightness(0, 0, 0);
    music.speed_min = SPEED_SLOWEST;
    music.speed_max = SPEED_FASTEST;
    music.defaults.speed = SPEED_DEFAULT;

    vec![
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Static", MODE_STATIC).with_per_led_colors(),
        moving("Breathing", MODE_BREATHING).with_per_led_colors(),
        moving("Strobe", MODE_STROBE).with_per_led_colors(),
        moving("Spectrum Cycle", MODE_SPECTRUM_CYCLE),
        moving("Random", MODE_RANDOM),
        music,
        moving("Wave", MODE_WAVE),
        moving("Spring", MODE_SPRING),
        moving("Stack", MODE_STACK),
        moving("Cram", MODE_CRAM),
        moving("Scan", MODE_SCAN),
        ModeInfo::new("Neon", MODE_NEON),
        moving("Water", MODE_WATER),
        moving("Rainbow", MODE_RAINBOW),
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
    ]
}

fn read_header_packet(cfg: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0x01] = CMD_READ_HEADER;
    packet[0x03] = cfg;
    packet
}

/// `[0, 0x15, 0, cfg, data...]`.
fn write_header_packet(cfg: u8, data: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0x01] = CMD_WRITE_HEADER;
    packet[0x03] = cfg;
    packet[0x04..0x04 + data.len()].copy_from_slice(data);
    packet
}

/// OpenRGB `WriteZone`.
fn zone_packet(zone: &ZoneLayout, mode: u8, speed: u8, color: Rgb) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0x01] = CMD_SET_ZONE;
    packet[0x03] = zone.zone_type;
    packet[0x04] = mode;

    if zone.rgswap {
        packet[0x05] = color.r;
        packet[0x06] = color.g;
    } else {
        packet[0x05] = color.g;
        packet[0x06] = color.r;
    }

    packet[0x07] = color.b;
    packet[0x08] = speed;
    packet[0x09] = 0xFF;
    packet[0x10] = 0;
    packet
}

/// The colour bytes of the direct stream (OpenRGB `WriteAllZones`):
/// `colors` holds the zones' LEDs back to back.
fn stream_bytes(zones: &[ZoneLayout], colors: &[Rgb]) -> Vec<u8> {
    let mut bytes = Vec::new();
    let mut offset = 0;
    let mut max_leds = 0;

    for zone in zones {
        for color in &colors[offset..offset + zone.num_leds] {
            bytes.extend_from_slice(&zone.pixel(*color));
        }

        offset += zone.num_leds;
        max_leds += zone.max_leds();
    }

    bytes.resize((max_leds + STREAM_PADDING_LEDS) * 3, 0);
    bytes
}

/// Splits the stream into the E3/E4 chunk packets.
fn stream_packets(stream: &[u8]) -> Vec<[u8; PACKET_LEN]> {
    let mut packets = Vec::new();
    let mut index = 0;
    let mut first = true;

    while index < stream.len() {
        let mut packet = [0u8; PACKET_LEN];
        packet[0x01] = CMD_SET_ZONE;
        packet[0x03] = 0xFF;
        packet[0x40] = 0x65;

        let (offset, capacity) = if first {
            packet[0x04] = CHUNK_FIRST;
            packet[0x07] = 0xFF;
            (9, 54)
        } else {
            packet[0x04] = CHUNK_NEXT;
            (5, 57)
        };

        let end = (index + capacity).min(stream.len());
        packet[offset..offset + (end - index)].copy_from_slice(&stream[index..end]);
        index = end;
        first = false;
        packets.push(packet);
    }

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

/// Sends a packet and reads its answer; the answer is empty on a timeout.
fn exchange<P: Port>(
    port: &mut P,
    packet: &[u8; PACKET_LEN],
    timeout: Duration,
) -> io::Result<Vec<u8>> {
    port.send(packet)?;

    let mut reply = [0u8; REPLY_LEN];
    let length = port.receive(&mut reply, timeout)?;
    Ok(reply[..length.min(REPLY_LEN)].to_vec())
}

/// The data of a header read answer: bytes 4.. of the report.
fn read_header<P: Port>(port: &mut P, cfg: u8) -> io::Result<Option<Vec<u8>>> {
    let reply = exchange(port, &read_header_packet(cfg), HEADER_TIMEOUT)?;
    Ok((reply.len() >= 4 + ZONE_COUNT).then(|| reply[4..4 + ZONE_COUNT].to_vec()))
}

/// OpenRGB `ReadConfigTables`; `None` when the device does not answer.
fn read_tables<P: Port>(port: &mut P) -> io::Result<Option<ConfigTables>> {
    let Some(counts) = read_header(port, CFG_LED_COUNT)? else {
        return Ok(None);
    };
    let Some(rgswap) = read_header(port, CFG_RGSWAP)? else {
        return Ok(None);
    };
    let Some(available) = read_header(port, CFG_AVAILABLE)? else {
        return Ok(None);
    };

    let mut led_counts = [0u8; ZONE_COUNT];
    led_counts.copy_from_slice(&counts);

    Ok(Some(ConfigTables {
        led_counts,
        rgswap: rgswap[0],
        available: available[0],
    }))
}

struct AsrockPolychromeUsb;

impl Driver for AsrockPolychromeUsb {
    fn name(&self) -> &'static str {
        "asrock_polychrome_usb"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static str)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| {
                registration_name(node.vendor_id, node.product_id).map(|name| (node.clone(), name))
            })
            .collect();
        let board = ctx.dmi().board_name.trim().to_string();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut seen: HashMap<String, usize> = HashMap::new();

        for (node, registration) in nodes {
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

            let tables = match read_tables(&mut port) {
                Ok(Some(tables)) => tables,
                Ok(None) => {
                    ctx.log(format!("{path}: no answer to the configuration reads"));
                    continue;
                }
                Err(err) => {
                    ctx.log(format!("{path}: {err}"));
                    continue;
                }
            };

            let zones = zone_layouts(&tables);

            if zones.is_empty() {
                ctx.log(format!("{path}: the controller reports no zones"));
                continue;
            }

            let mut id = node.stable_id();
            let count = seen.entry(id.clone()).or_insert(0);
            *count += 1;

            if *count > 1 {
                id = format!("{id}#{count}");
            }

            let name = if board.is_empty() {
                registration.to_string()
            } else {
                format!("ASRock {board}")
            };
            let mut info = build_info(&node, name, &zones);
            info.id = id;

            ctx.log(format!(
                "{path}: {} zone(s), {} LED(s) (swap bits {:#04x})",
                zones.len(),
                info.led_count(),
                tables.rgswap
            ));

            devices.push(Box::new(PolychromeDevice {
                info,
                port,
                zones,
                led_counts: tables.led_counts,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, name: String, zones: &[ZoneLayout]) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name,
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: "asrock_polychrome_usb".to_string(),
        zones: zones
            .iter()
            .map(|zone| {
                let name = ZONE_NAMES[usize::from(zone.zone_type)];

                if zone.addressable {
                    ZoneInfo::resizable(name, zone.num_leds, 0, zone.max_leds())
                } else {
                    ZoneInfo::fixed(name, zone.num_leds)
                }
            })
            .collect(),
    }
}

/// Maps an OpenRGB Polychrome controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path
            && registration_name(node.vendor_id, node.product_id).is_some()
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

struct PolychromeDevice<P: Port + Send> {
    info: DeviceInfo,
    port: P,
    zones: Vec<ZoneLayout>,
    /// The LED count header as read (OpenRGB `configtable[0..8]`).
    led_counts: [u8; ZONE_COUNT],
}

impl<P: Port + Send> PolychromeDevice<P> {
    fn write_error(&self, err: io::Error) -> Error {
        Error::io(format!("{}: writing", self.info.name), err)
    }
}

impl<P: Port + Send> Device for PolychromeDevice<P> {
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

        if total == 0 {
            return Ok(());
        }

        // Enter Direct mode zone by zone, as OpenRGB's DeviceUpdateMode
        let mut offset = 0;

        for zone in &self.zones {
            if zone.num_leds > 0 {
                let packet = zone_packet(zone, MODE_DIRECT, 0, colors[offset]);
                exchange(&mut self.port, &packet, WRITE_TIMEOUT)
                    .map_err(|err| self.write_error(err))?;
            }

            offset += zone.num_leds;
        }

        let stream = stream_bytes(&self.zones, &colors[..total]);

        for packet in stream_packets(&stream) {
            exchange(&mut self.port, &packet, WRITE_TIMEOUT)
                .map_err(|err| self.write_error(err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        polychrome_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = polychrome_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        let total = self.info.led_count();

        if colors.len() < total {
            return Err(Error::config(format!(
                "{}: expected {total} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        // OpenRGB's DeviceUpdateMode (minus the swap header write): one
        // set-zone packet per zone that has LEDs
        let mut offset = 0;

        for zone in &self.zones {
            if zone.num_leds > 0 {
                let packet =
                    zone_packet(zone, mode.value as u8, settings.speed as u8, colors[offset]);
                exchange(&mut self.port, &packet, WRITE_TIMEOUT)
                    .map_err(|err| self.write_error(err))?;
            }

            offset += zone.num_leds;
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let name = self.info.name.clone();
        let layout = self
            .zones
            .get(zone)
            .copied()
            .ok_or_else(|| Error::NotFound(format!("{name}: zone {zone}")))?;

        if !layout.addressable {
            return Err(Error::unsupported(format!(
                "{name}: {} has a fixed LED count",
                ZONE_NAMES[usize::from(layout.zone_type)]
            )));
        }

        if leds > ADDRESSABLE_MAX {
            return Err(Error::unsupported(format!(
                "{name}: {} holds at most {ADDRESSABLE_MAX} LEDs",
                ZONE_NAMES[usize::from(layout.zone_type)]
            )));
        }

        if leds == layout.num_leds {
            return Ok(());
        }

        // The count byte 0x1E means "zone absent" to the controller
        if leds == usize::from(ZONE_UNAVAILABLE) {
            return Err(Error::unsupported(format!(
                "{name}: {} cannot be set to {leds} LEDs (that value marks an absent zone)",
                ZONE_NAMES[usize::from(layout.zone_type)]
            )));
        }

        let mut counts = self.led_counts;
        counts[usize::from(layout.zone_type)] = leds as u8;
        exchange(
            &mut self.port,
            &write_header_packet(CFG_LED_COUNT, &counts),
            WRITE_TIMEOUT,
        )
        .map_err(|err| self.write_error(err))?;

        self.led_counts = counts;
        self.zones[zone].num_leds = leds;
        self.info.zones[zone].led_count = leds;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{ColorMode, ModeFlags};
    use std::collections::VecDeque;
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

    fn answer(data: &[u8]) -> Vec<u8> {
        let mut reply = vec![0u8; REPLY_LEN];
        reply[4..4 + data.len()].copy_from_slice(data);
        reply
    }

    /// RGB1 (1 LED), RGB2 (1 LED), ARGB1 (32 LEDs), ARGB2 absent, PCH
    /// (2 LEDs, swapped), IO cover (absent), PCB (absent), ARGB3 (10 LEDs).
    fn example_tables() -> ConfigTables {
        ConfigTables {
            led_counts: [1, 1, 32, 0x1E, 2, 0x1E, 0x1E, 10],
            rgswap: 0b0001_0000,
            available: 0b1001_0111,
        }
    }

    fn zone(zone_type: u8, num_leds: usize, rgswap: bool) -> ZoneLayout {
        ZoneLayout {
            zone_type,
            num_leds,
            addressable: matches!(zone_type, 2 | 3 | 7),
            rgswap,
        }
    }

    #[test]
    fn detector_registrations() {
        assert_eq!(
            registration_name(0x26CE, 0x01A2),
            Some("ASRock Polychrome USB")
        );
        assert_eq!(
            registration_name(0x26CE, 0x01A6),
            Some("ASRock Deskmini Addressable LED Strip")
        );
        assert_eq!(registration_name(0x26CE, 0x01A3), None);
        assert_eq!(registration_name(0x1234, 0x01A2), None);
    }

    #[test]
    fn zones_from_the_tables() {
        let zones = zone_layouts(&example_tables());
        let types: Vec<u8> = zones.iter().map(|zone| zone.zone_type).collect();

        assert_eq!(types, [0, 1, 2, 4, 7]);
        assert_eq!(zones[0], zone(0, 1, false));
        assert_eq!(zones[2], zone(2, 32, false));
        assert_eq!(zones[3], zone(4, 2, true));
        assert!(!zones[3].addressable);
        assert_eq!(zones[4], zone(7, 10, false));
        assert!(zones[4].addressable);

        // A zone with a count but no available bit is skipped too
        let mut tables = example_tables();
        tables.available = 0b0000_0001;
        assert_eq!(zone_layouts(&tables).len(), 1);
    }

    #[test]
    fn thirty_leds_looks_like_an_absent_zone() {
        let mut tables = example_tables();
        tables.led_counts[2] = 30;

        let types: Vec<u8> = zone_layouts(&tables)
            .iter()
            .map(|zone| zone.zone_type)
            .collect();
        assert_eq!(types, [0, 1, 4, 7]);
    }

    #[test]
    fn reads_the_header_tables() {
        let mut port = FakePort::default();
        port.answers
            .push_back(answer(&[1, 1, 32, 0x1E, 2, 0x1E, 0x1E, 10]));
        port.answers.push_back(answer(&[0b0001_0000]));
        port.answers.push_back(answer(&[0b1001_0111]));

        assert_eq!(read_tables(&mut port).unwrap(), Some(example_tables()));
        assert_eq!(port.sent.len(), 3);

        for (packet, cfg) in port.sent.iter().zip([0x02, 0x03, 0x01]) {
            assert_eq!(packet.len(), PACKET_LEN);
            assert_eq!(&packet[..4], [0x00, 0x14, 0x00, cfg]);
            assert!(packet[4..].iter().all(|&byte| byte == 0));
        }
    }

    #[test]
    fn silent_device_has_no_tables() {
        let mut port = FakePort::default();
        assert_eq!(read_tables(&mut port).unwrap(), None);
        assert_eq!(port.sent.len(), 1);
    }

    #[test]
    fn zone_packet_layout() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        let plain = zone_packet(&zone(2, 32, false), MODE_DIRECT, 0xE0, color);
        assert_eq!(
            &plain[..11],
            [0x00, 0x10, 0x00, 0x02, 0x0F, 0x22, 0x11, 0x33, 0xE0, 0xFF, 0x00]
        );
        assert_eq!(plain[0x10], 0);
        assert_eq!(plain.len(), PACKET_LEN);

        let swapped = zone_packet(&zone(4, 2, true), 0x01, 0, color);
        assert_eq!(&swapped[3..8], [0x04, 0x01, 0x11, 0x22, 0x33]);
    }

    #[test]
    fn header_write_layout() {
        let packet = write_header_packet(CFG_LED_COUNT, &[1, 1, 40, 0x1E, 2, 0x1E, 0x1E, 10]);

        assert_eq!(
            &packet[..13],
            [0x00, 0x15, 0x00, 0x02, 1, 1, 40, 0x1E, 2, 0x1E, 0x1E, 10, 0]
        );
    }

    #[test]
    fn stream_has_the_openrgb_length() {
        let zones = zone_layouts(&example_tables());
        let colors = vec![Rgb::new(1, 2, 3); 1 + 1 + 32 + 2 + 10];
        let stream = stream_bytes(&zones, &colors);

        // Maxima: 1 + 1 + 100 + 2 + 100, plus 8 padding LEDs
        assert_eq!(stream.len(), (1 + 1 + 100 + 2 + 100 + 8) * 3);
        // RGB1 and RGB2 are green, red, blue; the PCH (swapped) red, green
        assert_eq!(&stream[..6], [2, 1, 3, 2, 1, 3]);
        let pch = (1 + 1 + 32) * 3;
        assert_eq!(&stream[pch..pch + 3], [1, 2, 3]);
        // The zones are contiguous, the remainder is zero
        assert!(stream[(1 + 1 + 32 + 2 + 10) * 3..]
            .iter()
            .all(|&byte| byte == 0));
    }

    #[test]
    fn stream_chunks() {
        let stream: Vec<u8> = (0..327).map(|i| (i % 251) as u8 + 1).collect();
        let packets = stream_packets(&stream);

        // 54 bytes first, then 57 per packet
        assert_eq!(packets.len(), 6);

        let first = &packets[0];
        assert_eq!(&first[..5], [0x00, 0x10, 0x00, 0xFF, 0xE3]);
        assert_eq!(first[0x07], 0xFF);
        assert_eq!(first[0x40], 0x65);
        assert_eq!(&first[9..63], &stream[..54]);
        assert_eq!(first[63], 0);

        let second = &packets[1];
        assert_eq!(&second[..5], [0x00, 0x10, 0x00, 0xFF, 0xE4]);
        assert_eq!(second[0x40], 0x65);
        assert_eq!(&second[5..62], &stream[54..111]);

        let last = &packets[5];
        assert_eq!(last[0x40], 0x65);
        assert_eq!(&last[5..5 + 327 - 54 - 57 * 4], &stream[54 + 57 * 4..]);
        assert!(last[5 + 327 - 54 - 57 * 4..0x40]
            .iter()
            .all(|&byte| byte == 0));

        assert!(stream_packets(&[]).is_empty());
        assert_eq!(stream_packets(&[1; 54]).len(), 1);
        assert_eq!(stream_packets(&[1; 55]).len(), 2);
    }

    fn info_for(zones: &[ZoneLayout]) -> DeviceInfo {
        build_info(
            &test_node(POLYCHROME_PID, "SERIAL1"),
            "ASRock B550 Taichi".to_string(),
            zones,
        )
    }

    fn fake_device() -> PolychromeDevice<FakePort> {
        let tables = example_tables();
        let zones = zone_layouts(&tables);

        PolychromeDevice {
            info: info_for(&zones),
            port: FakePort::default(),
            zones,
            led_counts: tables.led_counts,
        }
    }

    #[test]
    fn info_names_and_resizing() {
        let device = fake_device();
        let info = device.info();

        assert_eq!(info.id, "hid:26ce:01a2:SERIAL1");
        assert_eq!(info.kind, DeviceKind::Motherboard);
        assert_eq!(info.vendor, "ASRock");
        assert_eq!(info.zones.len(), 5);
        assert_eq!(info.zones[0], ZoneInfo::fixed("RGB LED 1 Header", 1));
        assert_eq!(
            info.zones[2],
            ZoneInfo::resizable("Addressable Header 1", 32, 0, 100)
        );
        assert_eq!(info.zones[3], ZoneInfo::fixed("PCH", 2));
        assert_eq!(info.zones[4].name, "Addressable Header 3/Audio");
        assert_eq!(info.led_count(), 46);
    }

    #[test]
    fn set_colors_enters_direct_mode_then_streams() {
        let mut device = fake_device();
        let colors: Vec<Rgb> = (0..46).map(|i| Rgb::new(i, 100, 200)).collect();

        device.set_colors(&colors).unwrap();

        let sent = &device.port.sent;
        // Five zone packets, then the stream (46 LEDs of 5 zones: maxima
        // 1 + 1 + 100 + 2 + 100 + 8 padding = 212 LEDs = 636 bytes)
        let chunks = 1 + (636usize - 54).div_ceil(57);
        assert_eq!(sent.len(), 5 + chunks);

        // Zone packets carry the zone's first LED, mode 0x0F, speed 0
        assert_eq!(
            &sent[0][..9],
            [0x00, 0x10, 0x00, 0x00, 0x0F, 100, 0, 200, 0]
        );
        assert_eq!(&sent[1][3..8], [0x01, 0x0F, 100, 1, 200]);
        assert_eq!(&sent[2][3..8], [0x02, 0x0F, 100, 2, 200]);
        // PCH has its swap bit set: red, green
        assert_eq!(&sent[3][3..8], [0x04, 0x0F, 34, 100, 200]);
        assert_eq!(&sent[4][3..8], [0x07, 0x0F, 100, 36, 200]);

        assert_eq!(sent[5][4], 0xE3);
        assert_eq!(&sent[5][9..15], [100, 0, 200, 100, 1, 200]);
        assert!(sent[6..].iter().all(|packet| packet[4] == 0xE4));
        assert!(sent.iter().all(|packet| packet.len() == PACKET_LEN));
    }

    #[test]
    fn set_colors_never_writes_headers_or_commits() {
        let mut device = fake_device();
        device.set_colors(&[Rgb::WHITE; 46]).unwrap();

        // Only set-zone packets: no header write (0x15) and no commit (0x12)
        assert!(device
            .port
            .sent
            .iter()
            .all(|packet| packet[1] == CMD_SET_ZONE));
    }

    #[test]
    fn set_colors_validates_input() {
        let mut device = fake_device();

        assert!(device.set_colors(&[Rgb::WHITE; 45]).is_err());
        assert!(device.port.sent.is_empty());
    }

    #[test]
    fn empty_zones_are_skipped() {
        let mut device = fake_device();
        device.resize_zone(2, 0).unwrap();
        device.port.sent.clear();

        device.set_colors(&[Rgb::WHITE; 14]).unwrap();

        let zone_bytes: Vec<u8> = device
            .port
            .sent
            .iter()
            .filter(|packet| packet[4] == MODE_DIRECT)
            .map(|packet| packet[3])
            .collect();
        assert_eq!(zone_bytes, [0, 1, 4, 7]);
    }

    #[test]
    fn resizing_writes_the_led_count_header() {
        let mut device = fake_device();

        // Unchanged size: nothing is written
        device.resize_zone(2, 32).unwrap();
        assert!(device.port.sent.is_empty());

        device.resize_zone(2, 60).unwrap();
        assert_eq!(device.port.sent.len(), 1);
        assert_eq!(
            &device.port.sent[0][..12],
            [0x00, 0x15, 0x00, 0x02, 1, 1, 60, 0x1E, 2, 0x1E, 0x1E, 10]
        );
        assert_eq!(device.info().zones[2].led_count, 60);
        assert_eq!(device.info().led_count(), 74);

        // The next write keeps the first change
        device.resize_zone(4, 5).unwrap();
        assert_eq!(
            &device.port.sent[1][4..12],
            [1, 1, 60, 0x1E, 2, 0x1E, 0x1E, 5]
        );
    }

    #[test]
    fn resizing_is_limited_to_addressable_zones() {
        let mut device = fake_device();

        assert!(device.resize_zone(0, 3).is_err());
        assert!(device.resize_zone(3, 3).is_err());
        assert!(device.resize_zone(2, 101).is_err());
        assert!(device.resize_zone(2, 30).is_err());
        assert!(device.resize_zone(9, 1).is_err());
        assert!(device.port.sent.is_empty());
    }

    fn mode_index(device: &PolychromeDevice<FakePort>, name: &str) -> usize {
        crate::mode::find_mode(&device.modes(), name).unwrap()
    }

    fn settings_of(device: &PolychromeDevice<FakePort>, name: &str) -> ModeSettings {
        let mode = &device.modes()[mode_index(device, name)];
        mode.settings(&crate::mode::ModeChoice::new(name))
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let device = fake_device();
        let modes = device.modes();

        assert!(crate::mode::check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Off",
                "Static",
                "Breathing",
                "Strobe",
                "Spectrum Cycle",
                "Random",
                "Music",
                "Wave",
                "Spring",
                "Stack",
                "Cram",
                "Scan",
                "Neon",
                "Water",
                "Rainbow",
                "Direct"
            ]
        );

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0, 1, 2, 3, 4, 5, 5, 7, 8, 9, 10, 11, 12, 13, 14, 15]
        );

        let strobe = &modes[3];
        assert_eq!(
            (strobe.speed_min, strobe.speed_max, strobe.defaults.speed),
            (0xFF, 0x00, 0xE0)
        );
        assert_eq!(strobe.defaults.color_mode, ColorMode::PerLed);
        assert!(strobe.has_speed() && !strobe.has_brightness());

        // OpenRGB's "Music" is a renamed copy of its Random object
        let music = &modes[6];
        assert!(music.has_brightness() && !music.has_speed());
        assert_eq!(music.defaults.speed, 0xE0);
        assert_eq!(music.defaults.color_mode, ColorMode::None);

        assert!(modes[0].flags == ModeFlags::NONE);
        assert!(modes[12].flags == ModeFlags::NONE);
        assert_eq!(modes[15].flags, ModeFlags::PER_LED_COLOR);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn set_mode_sends_one_packet_per_zone() {
        let mut device = fake_device();
        let colors: Vec<Rgb> = (0..46).map(|i| Rgb::new(i, 100, 200)).collect();
        let strobe = mode_index(&device, "Strobe");
        let settings = ModeSettings {
            speed: 0x40,
            ..settings_of(&device, "Strobe")
        };

        device.set_mode(strobe, &settings, &colors).unwrap();

        let sent = &device.port.sent;
        // Five zones, no stream
        assert_eq!(sent.len(), 5);
        assert!(sent.iter().all(|packet| packet.len() == PACKET_LEN));
        assert_eq!(
            &sent[0][..11],
            [0x00, 0x10, 0x00, 0x00, 0x03, 100, 0, 200, 0x40, 0xFF, 0x00]
        );
        assert_eq!(&sent[1][3..9], [0x01, 0x03, 100, 1, 200, 0x40]);
        assert_eq!(&sent[2][3..9], [0x02, 0x03, 100, 2, 200, 0x40]);
        // The PCH has its swap bit set: red, green
        assert_eq!(&sent[3][3..9], [0x04, 0x03, 34, 100, 200, 0x40]);
        assert_eq!(&sent[4][3..9], [0x07, 0x03, 100, 36, 200, 0x40]);
    }

    #[test]
    fn set_mode_without_parameters_sends_initial_speed() {
        let mut device = fake_device();
        let colors = vec![Rgb::new(1, 2, 3); 46];

        // Off has no speed: the byte is OpenRGB's initial 0
        let off = mode_index(&device, "Off");
        device
            .set_mode(off, &settings_of(&device, "Off"), &colors)
            .unwrap();
        assert!(device
            .port
            .sent
            .iter()
            .all(|packet| packet[4] == 0 && packet[8] == 0));
        device.port.sent.clear();

        // Music carries Random's value and speed 0xE0 although it has no
        // speed parameter
        let music = mode_index(&device, "Music");
        device
            .set_mode(music, &settings_of(&device, "Music"), &colors)
            .unwrap();
        assert!(device
            .port
            .sent
            .iter()
            .all(|packet| packet[4] == 0x05 && packet[8] == 0xE0));
        device.port.sent.clear();

        let wave = mode_index(&device, "Wave");
        device
            .set_mode(wave, &settings_of(&device, "Wave"), &colors)
            .unwrap();
        assert!(device
            .port
            .sent
            .iter()
            .all(|packet| packet[4] == 0x07 && packet[8] == 0xE0));
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let colors: Vec<Rgb> = (0..46).map(|i| Rgb::new(i, 100, 200)).collect();

        let mut via_mode = fake_device();
        let direct = mode_index(&via_mode, "Direct");
        let settings = settings_of(&via_mode, "Direct");
        via_mode.set_mode(direct, &settings, &colors).unwrap();

        let mut via_colors = fake_device();
        via_colors.set_colors(&colors).unwrap();

        assert_eq!(via_mode.port.sent, via_colors.port.sent);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..46).map(|i| Rgb::new(i, 100, 200)).collect();

        let mut fresh = fake_device();
        fresh.set_colors(&colors).unwrap();

        let mut device = fake_device();
        let strobe = mode_index(&device, "Strobe");
        let settings = settings_of(&device, "Strobe");
        device.set_mode(strobe, &settings, &colors).unwrap();
        device.port.sent.clear();
        device.set_colors(&colors).unwrap();

        // Every zone is switched back to Direct (0x0F) before the stream
        assert_eq!(device.port.sent, fresh.port.sent);
        assert_eq!(device.port.sent[0][4], MODE_DIRECT);
    }

    #[test]
    fn set_mode_skips_empty_zones_and_never_saves() {
        let mut device = fake_device();
        device.resize_zone(2, 0).unwrap();
        device.port.sent.clear();

        let scan = mode_index(&device, "Scan");
        let settings = settings_of(&device, "Scan");
        device.set_mode(scan, &settings, &[Rgb::WHITE; 14]).unwrap();

        let zone_bytes: Vec<u8> = device.port.sent.iter().map(|packet| packet[3]).collect();
        assert_eq!(zone_bytes, [0, 1, 4, 7]);
        // Only set-zone packets: no swap header write (0x15), no commit (0x12)
        assert!(device
            .port
            .sent
            .iter()
            .all(|packet| packet[1] == CMD_SET_ZONE));
    }

    #[test]
    fn set_mode_validates_input() {
        let mut device = fake_device();
        let settings = settings_of(&device, "Wave");

        assert!(device.set_mode(16, &settings, &[Rgb::WHITE; 46]).is_err());
        assert!(device.set_mode(7, &settings, &[Rgb::WHITE; 45]).is_err());
        assert!(device.port.sent.is_empty());
    }

    fn test_node(product_id: u16, serial: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: ASROCK_VID,
            product_id,
            interface_number: Some(0),
            serial: serial.to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".to_string(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![test_node(DESKMINI_STRIP_PID, "")];
        let controller = OpenRgbController {
            name: "ASRock Deskmini".into(),
            vendor: "ASRock".into(),
            description: "ASRock Polychrome USB Device".into(),
            location: "HID: /dev/hidraw5".into(),
            zones: vec![crate::openrgb::OpenRgbZone {
                name: "Addressable Header 1".into(),
                leds_count: 12,
                leds_min: 0,
                leds_max: 100,
            }],
            colors: vec![Rgb::new(9, 9, 9); 12],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:26ce:01a6:usb-0000:0d:00.0-3");
        assert_eq!(config.colors.len(), 12);
        assert_eq!(config.zone_sizes, [12]);

        let other = OpenRgbController {
            description: "Something else".into(),
            ..controller
        };
        assert!(import_with(&other, &nodes).is_none());
    }
}
