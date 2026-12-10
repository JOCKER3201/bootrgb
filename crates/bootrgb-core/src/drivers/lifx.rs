// SPDX-License-Identifier: GPL-2.0-or-later
//
//! LIFX bulbs, light strips and beams over the LAN protocol (UDP 56700).
//!
//! Ported from OpenRGB 1.1 `Controllers/LIFXController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `LIFXControllerDetect.cpp`, `LIFXController` and `RGBController_LIFX`.
//!
//! LIFX lights cannot be discovered by this driver, exactly as in OpenRGB:
//! the endpoints come from configuration. OpenRGB reads the settings key
//! `LIFXDevices`; bootrgb reads the key `lifx` of its configuration file
//! (the user file `~/.config/bootrgb/config.json` first, then
//! `/etc/bootrgb/config.json`), with the same member names:
//!
//! ```json
//! {
//!   "lifx": {
//!     "devices": [
//!       { "ip": "192.168.1.20", "name": "Desk strip",
//!         "multizone": true, "extended_multizone": true, "zones": 16 }
//!     ]
//!   }
//! }
//! ```
//!
//! - `ip` (required): address or host name of the light.
//! - `name` (default `Light`): shown as `LIFX <name>`.
//! - `multizone` (default false): a strip or beam with several zones.
//! - `extended_multizone` (default false): the firmware supports the
//!   extended multizone messages (LIFX Z with firmware 2.77+, Beam, Neon,
//!   Lightstrip with extended firmware); one message sets up to 82 zones.
//! - `zones` (optional, 1-255): the zone count of a multizone light. When
//!   absent, the count is queried from the light like OpenRGB's
//!   `FetchZoneCount` does (one `GetColorZones` request, answer
//!   `StateZone`, 2 s timeout); a light that does not answer is used as a
//!   single zone. Giving `zones` skips the query, which is what to do at
//!   boot before the network is up.
//!
//! Device id: `lifx:<ip>`. Location: `IP: <ip>`.
//!
//! Protocol, as OpenRGB: a 36-byte header (size, protocol 1024, addressable,
//! source 2, zero target, no acknowledgement, sequence, packet type) and
//! a payload. Colours go out as HSBK (kelvin 3500, transition 0 ms):
//! - single light: `SetColor` (102);
//! - multizone, extended: `SetExtendedColorZones` (510);
//! - multizone, plain: `SetColorZones` (501), one message per zone whose
//!   colour changed since the last call.
//!
//! The query is the only thing sent during detection; it reads. LIFX
//! lights have no flash settings that these messages write.
//!
//! Lighting modes: the only mode is OpenRGB's `Direct` (value 0, per-LED
//! colours); the controller has no hardware effects and OpenRGB's
//! `DeviceUpdateMode()` is empty. `set_mode` for it sends the colours like
//! `set_colors` does.
//!
//! Differences from OpenRGB:
//! - More than 82 zones are sent as several extended messages (OpenRGB's
//!   single message overflows its buffer); only the last one asks the light
//!   to apply, so the strip changes at once.
//! - RGB to HSBK uses the full 16-bit range (`value * 257`), OpenRGB's
//!   `value * 255` tops out at 99.2 %.
//! - The sequence counter starts at 0 (OpenRGB leaves it uninitialised).
//! - The light is not switched on: OpenRGB does not send `SetPower` either,
//!   so a light that is off stays dark.
//!
//! Core change wanted: `Config` should keep unknown top-level members when
//! the GUI saves, and `DetectContext` should hand drivers their settings,
//! so this module needs neither the file reading below nor a side channel.

use std::fs;
use std::io;
use std::net::{ToSocketAddrs, UdpSocket};
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lifx";
const VENDOR: &str = "LIFX";
const UDP_PORT: u16 = 56700;
const PROTOCOL: u16 = 1024;
const DEFAULT_KELVIN: u16 = 3500;
const ZONE_QUERY_TIMEOUT: Duration = Duration::from_secs(2);
const MAX_ZONES: usize = 255;
/// Colours one `SetExtendedColorZones` message carries.
const EXTENDED_ZONES_PER_MESSAGE: usize = 82;

const HEADER_LEN: usize = 36;
const SET_COLOR_PAYLOAD: usize = 13;
const SET_COLOR_ZONES_PAYLOAD: usize = 15;
const GET_COLOR_ZONES_PAYLOAD: usize = 2;
const STATE_ZONE_PAYLOAD: usize = 10;
const SET_EXTENDED_PAYLOAD: usize = 4 + 1 + 2 + 1 + EXTENDED_ZONES_PER_MESSAGE * 8;

const TYPE_SET_COLOR: u16 = 102;
const TYPE_SET_COLOR_ZONES: u16 = 501;
const TYPE_GET_COLOR_ZONES: u16 = 502;
const TYPE_STATE_ZONE: u16 = 503;
const TYPE_SET_EXTENDED_COLOR_ZONES: u16 = 510;

/// `MultiZoneApplicationRequest`.
const NO_APPLY: u8 = 0;
const APPLY: u8 = 1;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Lifx)]
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// One configured light.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Endpoint {
    pub ip: String,
    pub name: String,
    pub multizone: bool,
    pub extended_multizone: bool,
    /// Zone count given in the configuration; skips the query.
    pub zones: Option<usize>,
}

/// The lights of a `lifx` configuration member. Entries without `ip` are
/// ignored, like OpenRGB does.
pub fn parse_endpoints(settings: &Value) -> Vec<Endpoint> {
    let Some(devices) = settings.get("devices").and_then(Value::as_array) else {
        return Vec::new();
    };

    devices
        .iter()
        .filter_map(|entry| {
            let ip = entry.get("ip")?.as_str()?.trim();

            if ip.is_empty() {
                return None;
            }

            let flag = |key: &str| entry.get(key).and_then(Value::as_bool).unwrap_or(false);
            let zones = entry
                .get("zones")
                .and_then(Value::as_f64)
                .filter(|count| count.fract() == 0.0 && (1.0..=MAX_ZONES as f64).contains(count))
                .map(|count| count as usize);

            Some(Endpoint {
                ip: ip.to_string(),
                name: entry
                    .get("name")
                    .and_then(Value::as_str)
                    .filter(|name| !name.is_empty())
                    .unwrap_or("Light")
                    .to_string(),
                multizone: flag("multizone"),
                extended_multizone: flag("extended_multizone"),
                zones,
            })
        })
        .collect()
}

/// The `lifx` member of the user configuration, else of the system one.
fn load_settings() -> Option<Value> {
    let paths = config::user_config_path()
        .into_iter()
        .chain([config::system_config_path()]);

    for path in paths {
        let Ok(text) = fs::read_to_string(&path) else {
            continue;
        };

        if let Some(settings) = json::parse(&text)
            .ok()
            .and_then(|document| document.get("lifx").cloned())
        {
            return Some(settings);
        }
    }

    None
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// LIFX colour: all fields 0-65535.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hsbk {
    pub hue: u16,
    pub saturation: u16,
    pub brightness: u16,
    pub kelvin: u16,
}

impl Hsbk {
    pub fn from_rgb(color: Rgb) -> Hsbk {
        let r = i32::from(color.r);
        let g = i32::from(color.g);
        let b = i32::from(color.b);
        let min = r.min(g).min(b);
        let max = r.max(g).max(b);
        let delta = max - min;

        // Integer RGB to HSV as in OpenRGB's hsv.cpp: hue 0-359 degrees,
        // saturation and value 0-255
        let (hue, saturation) = if delta == 0 {
            (0, 0)
        } else {
            let mut hue = if r == max {
                (g - b) * 60 / delta
            } else if g == max {
                (b - r) * 60 / delta + 120
            } else {
                (r - g) * 60 / delta + 240
            };

            if hue < 0 {
                hue += 360;
            }

            (hue, (256 * delta - 8) / max)
        };

        Hsbk {
            hue: (hue * 65535 / 360) as u16,
            saturation: (saturation.clamp(0, 255) * 257) as u16,
            brightness: (max * 257) as u16,
            kelvin: DEFAULT_KELVIN,
        }
    }

    fn write(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.hue.to_le_bytes());
        out.extend_from_slice(&self.saturation.to_le_bytes());
        out.extend_from_slice(&self.brightness.to_le_bytes());
        out.extend_from_slice(&self.kelvin.to_le_bytes());
    }
}

/// Sets the size field once the payload is complete.
fn finish(mut data: Vec<u8>) -> Vec<u8> {
    let size = data.len() as u16;
    data[0..2].copy_from_slice(&size.to_le_bytes());
    data
}

/// A packet: the 36-byte header and `payload_len` zero bytes to fill.
fn packet(packet_type: u16, sequence: u8, payload_len: usize) -> Vec<u8> {
    let size = HEADER_LEN + payload_len;
    let mut data = vec![0u8; size];

    data[0..2].copy_from_slice(&(size as u16).to_le_bytes());
    // Protocol 1024 in the low 12 bits, then the addressable flag (0x10);
    // tagged and origin stay 0
    data[2] = (PROTOCOL & 0xFF) as u8;
    data[3] = 0x10 | ((PROTOCOL >> 8) & 0x0F) as u8;
    // Source 2, target all zeros (any device), no response, no ack
    data[4..8].copy_from_slice(&2u32.to_le_bytes());
    data[23] = sequence;
    data[32..34].copy_from_slice(&packet_type.to_le_bytes());
    data
}

/// `SetColor` (102): reserved, HSBK, transition in ms.
pub fn set_color_packet(sequence: u8, color: Rgb) -> Vec<u8> {
    let mut data = packet(TYPE_SET_COLOR, sequence, 0);
    data.push(0);
    Hsbk::from_rgb(color).write(&mut data);
    data.extend_from_slice(&0u32.to_le_bytes());
    debug_assert_eq!(data.len(), HEADER_LEN + SET_COLOR_PAYLOAD);
    finish(data)
}

/// `SetColorZones` (501) for the single zone `zone`.
pub fn set_color_zones_packet(sequence: u8, zone: u8, color: Rgb) -> Vec<u8> {
    let mut data = packet(TYPE_SET_COLOR_ZONES, sequence, 0);
    data.extend_from_slice(&[zone, zone]);
    Hsbk::from_rgb(color).write(&mut data);
    data.extend_from_slice(&0u32.to_le_bytes());
    data.push(APPLY);
    debug_assert_eq!(data.len(), HEADER_LEN + SET_COLOR_ZONES_PAYLOAD);
    finish(data)
}

/// `GetColorZones` (502) for zone 0 only; the answer carries the zone count.
pub fn get_color_zones_packet(sequence: u8) -> Vec<u8> {
    let mut data = packet(TYPE_GET_COLOR_ZONES, sequence, GET_COLOR_ZONES_PAYLOAD);
    data[HEADER_LEN] = 0;
    data[HEADER_LEN + 1] = 0;
    data
}

/// `SetExtendedColorZones` (510): up to 82 colours starting at zone `index`;
/// the packet always has room for 82.
pub fn set_extended_zones_packet(sequence: u8, index: u16, colors: &[Rgb], apply: u8) -> Vec<u8> {
    let colors = &colors[..colors.len().min(EXTENDED_ZONES_PER_MESSAGE)];
    let mut data = packet(TYPE_SET_EXTENDED_COLOR_ZONES, sequence, 0);

    data.extend_from_slice(&0u32.to_le_bytes());
    data.push(apply);
    data.extend_from_slice(&index.to_le_bytes());
    data.push(colors.len() as u8);

    for &color in colors {
        Hsbk::from_rgb(color).write(&mut data);
    }

    data.resize(HEADER_LEN + SET_EXTENDED_PAYLOAD, 0);
    finish(data)
}

/// The zone count of a `StateZone` (503) answer; `None` when it is not one.
pub fn parse_state_zone(data: &[u8]) -> Option<usize> {
    if data.len() != HEADER_LEN + STATE_ZONE_PAYLOAD {
        return None;
    }

    let size = u16::from_le_bytes([data[0], data[1]]);
    let protocol = u16::from_le_bytes([data[2], data[3]]) & 0x0FFF;
    let packet_type = u16::from_le_bytes([data[32], data[33]]);

    (usize::from(size) == data.len() && protocol == PROTOCOL && packet_type == TYPE_STATE_ZONE)
        .then(|| usize::from(data[HEADER_LEN]))
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// Where datagrams go; a trait so tests can record them.
trait Link: Send {
    fn send(&mut self, data: &[u8]) -> io::Result<()>;
}

struct Udp(UdpSocket);

impl Link for Udp {
    fn send(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.send(data).map(|_| ())
    }
}

/// Opens a UDP socket connected to `host:56700` (IPv4 preferred, like
/// OpenRGB's `AF_INET` lookup).
fn connect(host: &str) -> io::Result<UdpSocket> {
    let addresses: Vec<_> = (host, UDP_PORT).to_socket_addrs()?.collect();
    let address = addresses
        .iter()
        .find(|address| address.is_ipv4())
        .or_else(|| addresses.first())
        .copied()
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no address"))?;
    let local = if address.is_ipv4() {
        "0.0.0.0:0"
    } else {
        "[::]:0"
    };
    let socket = UdpSocket::bind(local)?;

    socket.connect(address)?;
    Ok(socket)
}

/// Asks a multizone light for its zone count. `None` when it does not
/// answer in time or answers something else.
fn fetch_zone_count(socket: &UdpSocket) -> Option<usize> {
    socket.set_read_timeout(Some(ZONE_QUERY_TIMEOUT)).ok()?;
    socket.send(&get_color_zones_packet(0)).ok()?;

    let mut buffer = [0u8; 128];
    let length = socket.recv(&mut buffer).ok()?;
    parse_state_zone(&buffer[..length])
}

struct LifxLight<L: Link> {
    info: DeviceInfo,
    link: L,
    multizone: bool,
    extended: bool,
    sequence: u8,
    /// Colours last sent to a plain multizone light, to skip unchanged zones.
    cache: Vec<Option<Rgb>>,
}

impl<L: Link> LifxLight<L> {
    fn next_sequence(&mut self) -> u8 {
        self.sequence = self.sequence.wrapping_add(1);
        self.sequence
    }

    fn send(&mut self, data: &[u8]) -> Result<(), Error> {
        self.link
            .send(data)
            .map_err(|err| Error::io(format!("LIFX {}", self.info.location), err))
    }
}

impl<L: Link> Device for LifxLight<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let led_count = self.info.led_count();

        if colors.len() != led_count {
            return Err(Error::config(format!(
                "{} takes {led_count} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if !self.multizone {
            let sequence = self.next_sequence();
            return self.send(&set_color_packet(sequence, colors[0]));
        }

        if self.extended {
            let chunks = colors.chunks(EXTENDED_ZONES_PER_MESSAGE).count();

            for (number, chunk) in colors.chunks(EXTENDED_ZONES_PER_MESSAGE).enumerate() {
                let apply = if number + 1 == chunks {
                    APPLY
                } else {
                    NO_APPLY
                };
                let index = (number * EXTENDED_ZONES_PER_MESSAGE) as u16;
                let sequence = self.next_sequence();

                self.send(&set_extended_zones_packet(sequence, index, chunk, apply))?;
            }

            return Ok(());
        }

        for (zone, &color) in colors.iter().enumerate() {
            if self.cache.get(zone).copied().flatten() == Some(color) {
                continue;
            }

            let sequence = self.next_sequence();
            self.send(&set_color_zones_packet(sequence, zone as u8, color))?;

            if let Some(slot) = self.cache.get_mut(zone) {
                *slot = Some(color);
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported("no such mode")),
        }
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        match self.info.zones.get_mut(zone) {
            Some(info) => match info.resizable {
                Some((min, max)) if (min..=max).contains(&leds) => {
                    info.led_count = leds;
                    Ok(())
                }
                Some((min, max)) => Err(Error::config(format!(
                    "{} takes {min} to {max} zones, got {leds}",
                    info.name
                ))),
                None => Err(Error::unsupported(format!(
                    "{}: zone cannot be resized",
                    info.name
                ))),
            },
            None => Err(Error::unsupported("no such zone")),
        }
    }
}

/// OpenRGB's mode list: `Direct` only.
fn modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

fn build_info(endpoint: &Endpoint, zone_count: usize) -> DeviceInfo {
    let zones = if !endpoint.multizone || zone_count <= 1 {
        vec![ZoneInfo::fixed("RGB Light", 1)]
    } else {
        vec![ZoneInfo::resizable(
            "RGB Light Strip",
            zone_count,
            1,
            zone_count,
        )]
    };

    DeviceInfo {
        id: device_id(&endpoint.ip),
        name: format!("{VENDOR} {}", endpoint.name),
        vendor: VENDOR.to_string(),
        kind: if zones[0].led_count > 1 {
            DeviceKind::LedStrip
        } else {
            DeviceKind::Other
        },
        location: format!("IP: {}", endpoint.ip),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

fn device_id(ip: &str) -> String {
    format!("lifx:{ip}")
}

struct Lifx;

impl Driver for Lifx {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let Some(settings) = load_settings() else {
            return Vec::new();
        };
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for endpoint in parse_endpoints(&settings) {
            if !ctx.claim(format!("lifx:{}", endpoint.ip)) {
                continue;
            }

            let socket = match connect(&endpoint.ip) {
                Ok(socket) => socket,
                Err(err) => {
                    ctx.log(format!("cannot reach {}: {err}", endpoint.ip));
                    continue;
                }
            };

            let zone_count = match (endpoint.multizone, endpoint.zones) {
                (false, _) => 1,
                (true, Some(count)) => count,
                (true, None) => fetch_zone_count(&socket).unwrap_or_else(|| {
                    ctx.log(format!(
                        "{} did not report its zone count, using one zone",
                        endpoint.ip
                    ));
                    1
                }),
            };

            let info = build_info(&endpoint, zone_count);
            ctx.log(format!(
                "{} at {} with {} LED(s)",
                info.name,
                endpoint.ip,
                info.led_count()
            ));
            devices.push(Box::new(LifxLight {
                cache: vec![None; info.led_count()],
                info,
                link: Udp(socket),
                multizone: endpoint.multizone,
                extended: endpoint.extended_multizone,
                sequence: 0,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != "LIFX Device" {
            return None;
        }

        let ip = controller.location.strip_prefix("IP: ")?.trim();
        let colors = controller.effective_colors();

        if ip.is_empty() || colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(device_id(ip), &controller.name, colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use std::sync::{Arc, Mutex};

    type Sent = Arc<Mutex<Vec<Vec<u8>>>>;

    struct Recorder(Sent);

    impl Link for Recorder {
        fn send(&mut self, data: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(data.to_vec());
            Ok(())
        }
    }

    fn endpoint(multizone: bool, extended: bool) -> Endpoint {
        Endpoint {
            ip: "192.168.1.20".to_string(),
            name: "Strip".to_string(),
            multizone,
            extended_multizone: extended,
            zones: None,
        }
    }

    fn light(multizone: bool, extended: bool, zones: usize) -> (LifxLight<Recorder>, Sent) {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let info = build_info(&endpoint(multizone, extended), zones);
        let light = LifxLight {
            cache: vec![None; info.led_count()],
            info,
            link: Recorder(Arc::clone(&sent)),
            multizone,
            extended,
            sequence: 0,
        };
        (light, sent)
    }

    #[test]
    fn parses_endpoints_like_openrgb() {
        let settings = json::parse(
            r#"{"devices":[
                {"ip":"10.0.0.5","name":"Lamp","multizone":false,"extended_multizone":false},
                {"ip":"10.0.0.6","name":"Strip","multizone":true,"extended_multizone":true,"zones":16},
                {"name":"No address"},
                {"ip":"10.0.0.7"},
                {"ip":"10.0.0.8","zones":300}
            ]}"#,
        )
        .unwrap();
        let endpoints = parse_endpoints(&settings);

        assert_eq!(endpoints.len(), 4);
        assert_eq!(endpoints[0].name, "Lamp");
        assert!(!endpoints[0].multizone);
        assert!(endpoints[1].multizone && endpoints[1].extended_multizone);
        assert_eq!(endpoints[1].zones, Some(16));
        assert_eq!(endpoints[2].name, "Light");
        assert_eq!(endpoints[3].zones, None);
        assert!(parse_endpoints(&Value::Null).is_empty());
    }

    #[test]
    fn converts_rgb_to_hsbk() {
        let hsbk = |r, g, b| Hsbk::from_rgb(Rgb::new(r, g, b));

        let red = hsbk(255, 0, 0);
        assert_eq!((red.hue, red.saturation, red.brightness), (0, 65535, 65535));
        assert_eq!(red.kelvin, 3500);
        assert_eq!(hsbk(0, 255, 0).hue, 21845);
        assert_eq!(hsbk(0, 0, 255).hue, 43690);

        let white = hsbk(255, 255, 255);
        assert_eq!((white.saturation, white.brightness), (0, 65535));

        let black = hsbk(0, 0, 0);
        assert_eq!((black.saturation, black.brightness), (0, 0));

        // Magenta: hue wraps below zero to 300 degrees
        assert_eq!(hsbk(255, 0, 255).hue, (300u32 * 65535 / 360) as u16);
    }

    #[test]
    fn builds_the_header() {
        let data = set_color_packet(7, Rgb::new(255, 0, 0));
        assert_eq!(data.len(), 49);
        assert_eq!(&data[0..2], &[49, 0]);
        assert_eq!(&data[2..4], &[0x00, 0x14]);
        assert_eq!(&data[4..8], &[2, 0, 0, 0]);
        assert!(data[8..16].iter().all(|&byte| byte == 0));
        assert_eq!(data[22], 0);
        assert_eq!(data[23], 7);
        assert_eq!(&data[32..34], &[102, 0]);
        // Payload: reserved, hue, saturation, brightness, kelvin, duration
        assert_eq!(
            &data[36..49],
            &[0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xAC, 0x0D, 0, 0, 0, 0]
        );
    }

    #[test]
    fn builds_zone_packets() {
        let data = set_color_zones_packet(1, 5, Rgb::new(0, 255, 0));
        assert_eq!(data.len(), 51);
        assert_eq!(&data[32..34], &[0xF5, 0x01]);
        assert_eq!(&data[36..38], &[5, 5]);
        assert_eq!(&data[38..40], &21845u16.to_le_bytes());
        assert_eq!(data[50], APPLY);

        let query = get_color_zones_packet(0);
        assert_eq!(query.len(), 38);
        assert_eq!(&query[32..34], &[0xF6, 0x01]);
        assert_eq!(&query[36..38], &[0, 0]);
    }

    #[test]
    fn builds_extended_packets() {
        let colors = [Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)];
        let data = set_extended_zones_packet(3, 82, &colors, APPLY);

        assert_eq!(data.len(), 700);
        assert_eq!(u16::from_le_bytes([data[0], data[1]]), 700);
        assert_eq!(&data[32..34], &[0xFE, 0x01]);
        assert_eq!(&data[36..40], &[0, 0, 0, 0]);
        assert_eq!(data[40], APPLY);
        assert_eq!(&data[41..43], &[82, 0]);
        assert_eq!(data[43], 2);
        assert_eq!(&data[48..50], &65535u16.to_le_bytes());
        assert_eq!(&data[44 + 8..44 + 10], &43690u16.to_le_bytes());
        assert!(data[60..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn parses_state_zone_answers() {
        let mut answer = packet(TYPE_STATE_ZONE, 1, STATE_ZONE_PAYLOAD);
        answer[HEADER_LEN] = 16;
        assert_eq!(parse_state_zone(&answer), Some(16));

        let mut wrong_type = answer.clone();
        wrong_type[32] = 0xFE;
        assert_eq!(parse_state_zone(&wrong_type), None);

        let mut wrong_size = answer.clone();
        wrong_size[0] = 40;
        assert_eq!(parse_state_zone(&wrong_size), None);

        assert_eq!(parse_state_zone(&answer[..45]), None);
        assert_eq!(parse_state_zone(&[]), None);
    }

    #[test]
    fn single_light_has_one_led() {
        let (mut light, sent) = light(false, false, 1);
        let info = light.info().clone();

        assert_eq!(info.id, "lifx:192.168.1.20");
        assert_eq!(info.name, "LIFX Strip");
        assert_eq!(info.location, "IP: 192.168.1.20");
        assert_eq!(info.zones, vec![ZoneInfo::fixed("RGB Light", 1)]);
        assert_eq!(info.kind, DeviceKind::Other);

        light.set_colors(&[Rgb::new(255, 0, 0)]).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 1);
        assert_eq!(&sent.lock().unwrap()[0][32..34], &[102, 0]);
        assert!(light.set_colors(&[]).is_err());
    }

    #[test]
    fn direct_is_the_only_mode() {
        let (mut bulb, sent) = light(false, false, 1);
        let modes = bulb.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        bulb.set_mode(0, &modes[0].defaults, &[Rgb::new(0, 0, 255)])
            .unwrap();
        assert_eq!(sent.lock().unwrap().len(), 1);
        assert_eq!(&sent.lock().unwrap()[0][32..34], &[102, 0]);
        assert!(bulb.set_mode(1, &modes[0].defaults, &[Rgb::BLACK]).is_err());
        assert_eq!(sent.lock().unwrap().len(), 1);

        let (mut strip, sent) = light(true, true, 3);
        strip
            .set_mode(0, &strip.modes()[0].defaults, &[Rgb::WHITE; 3])
            .unwrap();
        assert_eq!(&sent.lock().unwrap()[0][32..34], &[0xFE, 0x01]);
    }

    #[test]
    fn extended_strips_send_chunks_with_one_apply() {
        let (mut light, sent) = light(true, true, 100);
        let info = light.info().clone();

        assert_eq!(
            info.zones,
            vec![ZoneInfo::resizable("RGB Light Strip", 100, 1, 100)]
        );
        assert_eq!(info.kind, DeviceKind::LedStrip);

        light.set_colors(&vec![Rgb::new(0, 255, 0); 100]).unwrap();
        let packets = sent.lock().unwrap();
        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][40], NO_APPLY);
        assert_eq!(packets[0][43], 82);
        assert_eq!(&packets[1][41..43], &[82, 0]);
        assert_eq!(packets[1][43], 18);
        assert_eq!(packets[1][40], APPLY);
        // Sequence numbers count up
        assert_eq!((packets[0][23], packets[1][23]), (1, 2));
    }

    #[test]
    fn plain_strips_send_changed_zones_only() {
        let (mut light, sent) = light(true, false, 4);
        let mut colors = vec![Rgb::new(255, 0, 0); 4];

        light.set_colors(&colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 4);

        light.set_colors(&colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 4);

        colors[2] = Rgb::BLACK;
        light.set_colors(&colors).unwrap();
        let packets = sent.lock().unwrap();
        assert_eq!(packets.len(), 5);
        assert_eq!(&packets[4][36..38], &[2, 2]);
        assert_eq!(&packets[4][32..34], &[0xF5, 0x01]);
    }

    #[test]
    fn resizes_the_strip() {
        let (mut light, sent) = light(true, true, 16);

        light.resize_zone(0, 8).unwrap();
        assert_eq!(light.info().led_count(), 8);
        assert!(light.resize_zone(0, 17).is_err());
        assert!(light.resize_zone(0, 0).is_err());
        assert!(light.resize_zone(1, 4).is_err());

        light.set_colors(&[Rgb::WHITE; 8]).unwrap();
        assert_eq!(sent.lock().unwrap()[0][43], 8);

        let (mut single, _) = self::light(false, false, 1);
        assert!(single.resize_zone(0, 1).is_err());
    }

    #[test]
    fn imports_openrgb_controller() {
        let controller = OpenRgbController {
            name: "LIFX Desk".to_string(),
            vendor: "LIFX".to_string(),
            description: "LIFX Device".to_string(),
            location: "IP: 192.168.1.30".to_string(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = Lifx.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "lifx:192.168.1.30");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);

        let other = OpenRgbController {
            vendor: "Other".to_string(),
            ..controller
        };
        assert!(Lifx.import_openrgb(&other).is_none());
    }
}
