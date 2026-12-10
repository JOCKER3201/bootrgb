//! Govee Wi-Fi lighting devices, driven through Govee's LAN API (UDP, JSON).
//!
//! Ported from OpenRGB's `GoveeController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the scan
//! request, the `colorwc`, `brightness`, `turn` and `razer` commands, the
//! Razer-protocol per-LED packet and the table of known SKUs.
//!
//! Govee devices cannot be found by a bus or hardware id, so, like OpenRGB
//! (its "GoveeDevices" setting), this driver only looks at devices listed in
//! the configuration. Each entry of the top-level `"endpoints"` array of the
//! bootrgb configuration file with `"driver": "govee"` names one device:
//!
//! ```json
//! { "version": 1,
//!   "endpoints": [
//!     { "driver": "govee", "address": "192.168.1.50" },
//!     { "driver": "govee", "address": "192.168.1.51", "sku": "H6046" }
//!   ] }
//! ```
//!
//! `address` is the device's IPv4 address (LAN control must be switched on in
//! the Govee Home app). `sku` is optional: without it the SKU is learned by
//! scanning, exactly as OpenRGB does; with it nothing is scanned for that
//! device, which makes boot faster and does not depend on the reply. Until
//! the core carries `endpoints` itself (a proposed core change), the driver reads the system configuration
//! (`/etc/bootrgb/config.json`) and the user configuration itself.
//!
//! Detection (read-only network traffic, also in a dry run):
//! 1. For every endpoint without a `sku`, a scan request
//!    (`{"msg":{"cmd":"scan","data":{"account_topic":"reserve"}}}`) is sent
//!    to the endpoint's UDP port 4001 and to the /24 broadcast address of
//!    its subnet (OpenRGB sends only the latter), from a socket bound to
//!    UDP port 4002, where devices answer.
//! 2. Replies are matched by their `ip` field; the `sku` is taken from the
//!    one for the endpoint's address. All replies are awaited for up to five
//!    seconds in total (OpenRGB waits up to five seconds per device).
//! 3. Like OpenRGB, a device that never answers is still created, with an
//!    empty SKU, one LED and no Razer support, and a message is logged.
//!    When port 4002 is already taken (for example by a running OpenRGB) the
//!    scan is skipped and the same fallback applies, unless `sku` is given.
//!
//! Writing colours (`set_colors`, UDP port 4003 of the device, every
//! datagram is the JSON text plus a terminating NUL byte like OpenRGB's):
//! - one colour on every LED, or a SKU without Razer support: power on
//!   (`turn` 1), `colorwc` with the first colour, `brightness` 100, which is
//!   OpenRGB's Static mode;
//! - different colours on a SKU with Razer support: the Razer-enable packet
//!   (`BB 00 01 B1 01 0A`), the per-LED packet
//!   (`BB len len B0 01 count RGB... xor`, base64 in `razer.data.pt`) and
//!   `brightness` 100, which is OpenRGB's Direct mode. The uniform case
//!   deliberately uses Static mode, because it stays lit on the device
//!   while Razer mode falls back to the firmware's own effect when it is no
//!   longer refreshed (OpenRGB refreshes every 30 seconds; a one-shot boot
//!   tool cannot).
//!
//! Nothing is saved on the device by any of these commands.

use std::collections::HashMap;
use std::fs;
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::time::{Duration, Instant};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "govee";
const VENDOR: &str = "Govee";

/// Port devices listen on for scan requests.
const SCAN_PORT: u16 = 4001;
/// Local port scan replies arrive on.
const REPLY_PORT: u16 = 4002;
/// Port devices listen on for control commands.
const CONTROL_PORT: u16 = 4003;

const SCAN_TIMEOUT: Duration = Duration::from_secs(5);
const BRIGHTNESS_FULL: u8 = 100;

/// Largest LED count of one Razer packet (the count is one byte).
const RAZER_MAX_LEDS: usize = 255;

/// How a device's LEDs are arranged. Only the zone split differs for the
/// front ends; the LED order is the order of the Razer packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    /// One strip.
    Linear,
    /// A matrix wired bottom to top with alternating row direction.
    Matrix,
    /// Two bars: the first half of the LEDs is the right bar.
    SplitBars,
}

/// What is known about a SKU (OpenRGB `govee_device_info`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Sku {
    name: &'static str,
    led_count: usize,
    layout: Layout,
    razer: bool,
}

const SKUS: [Sku; 6] = [
    // Smart Table Lamp 2
    Sku {
        name: "H6022",
        led_count: 132,
        layout: Layout::Matrix,
        razer: true,
    },
    // RGBIC Gaming Light Bars, two 10-LED bars, right then left
    Sku {
        name: "H6046",
        led_count: 20,
        layout: Layout::SplitBars,
        razer: true,
    },
    // Strip Light S (3m)
    Sku {
        name: "H612F",
        led_count: 12,
        layout: Layout::Linear,
        razer: true,
    },
    // RGBIC LED Strip Lights
    Sku {
        name: "H619A",
        led_count: 20,
        layout: Layout::Linear,
        razer: true,
    },
    // LED Curtain Lights
    Sku {
        name: "H70B1",
        led_count: 20,
        layout: Layout::Linear,
        razer: true,
    },
    // Floor Lamp 2
    Sku {
        name: "H607C",
        led_count: 174,
        layout: Layout::Linear,
        razer: true,
    },
];

/// The shape of a SKU OpenRGB does not know: one LED, no Razer support.
const FALLBACK: Sku = Sku {
    name: "",
    led_count: 1,
    layout: Layout::Linear,
    razer: false,
};

fn sku_info(name: &str) -> Sku {
    SKUS.iter()
        .find(|sku| sku.name == name)
        .copied()
        .unwrap_or(FALLBACK)
}

fn zones_of(sku: &Sku) -> Vec<ZoneInfo> {
    match sku.layout {
        Layout::Linear => vec![ZoneInfo::fixed("Govee Strip", sku.led_count)],
        Layout::Matrix => vec![ZoneInfo::fixed("Govee Matrix", sku.led_count)],
        Layout::SplitBars => vec![
            ZoneInfo::fixed("Right Bar", sku.led_count / 2),
            ZoneInfo::fixed("Left Bar", sku.led_count - sku.led_count / 2),
        ],
    }
}

/// An entry of the configuration's `endpoints` for this driver.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Endpoint {
    address: Ipv4Addr,
    sku: Option<String>,
}

/// The Govee entries of a configuration file's text. Entries of other
/// drivers, entries without a valid IPv4 `address` and repeated addresses
/// are ignored; malformed JSON gives no endpoints.
fn parse_endpoints(text: &str) -> Vec<Endpoint> {
    let Ok(root) = json::parse(text) else {
        return Vec::new();
    };
    let mut endpoints: Vec<Endpoint> = Vec::new();

    for entry in root
        .get("endpoints")
        .and_then(Value::as_array)
        .unwrap_or(&[])
    {
        if entry.get("driver").and_then(Value::as_str) != Some(DRIVER_NAME) {
            continue;
        }

        let Some(address) = entry
            .get("address")
            .and_then(Value::as_str)
            .and_then(|text| text.trim().parse::<Ipv4Addr>().ok())
        else {
            continue;
        };
        let sku = entry
            .get("sku")
            .and_then(Value::as_str)
            .map(|text| text.trim().to_uppercase())
            .filter(|text| !text.is_empty());

        if !endpoints.iter().any(|known| known.address == address) {
            endpoints.push(Endpoint { address, sku });
        }
    }

    endpoints
}

/// The endpoints of the system and user configuration files.
fn configured_endpoints() -> Vec<Endpoint> {
    let mut paths = vec![config::system_config_path()];
    paths.extend(config::user_config_path());

    let mut endpoints: Vec<Endpoint> = Vec::new();

    for path in paths {
        let Ok(text) = fs::read_to_string(path) else {
            continue;
        };

        for endpoint in parse_endpoints(&text) {
            if !endpoints
                .iter()
                .any(|known| known.address == endpoint.address)
            {
                endpoints.push(endpoint);
            }
        }
    }

    endpoints
}

const BASE64_ALPHABET: &[u8; 64] =
    b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/// Standard base64 with padding.
fn base64_encode(input: &[u8]) -> String {
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);

    for chunk in input.chunks(3) {
        let triple = (u32::from(chunk[0]) << 16)
            | (u32::from(chunk.get(1).copied().unwrap_or(0)) << 8)
            | u32::from(chunk.get(2).copied().unwrap_or(0));

        for shift in [18, 12, 6, 0].into_iter().take(chunk.len() + 1) {
            out.push(char::from(
                BASE64_ALPHABET[((triple >> shift) & 0x3F) as usize],
            ));
        }

        for _ in chunk.len()..3 {
            out.push('=');
        }
    }

    out
}

/// The Razer-protocol packet with per-LED colours (`SendRazerData`).
fn razer_packet(colors: &[Rgb]) -> Vec<u8> {
    let count = colors.len().min(RAZER_MAX_LEDS);
    let payload_length = 2 + 3 * count;
    let mut packet = Vec::with_capacity(7 + 3 * count);

    packet.extend_from_slice(&[
        0xBB,
        (payload_length >> 8) as u8,
        payload_length as u8,
        0xB0,
        0x01, // gradient off
        count as u8,
    ]);

    for color in &colors[..count] {
        packet.extend_from_slice(&[color.r, color.g, color.b]);
    }

    let checksum = packet.iter().fold(0, |sum, &byte| sum ^ byte);
    packet.push(checksum);
    packet
}

const RAZER_ENABLE: [u8; 6] = [0xBB, 0x00, 0x01, 0xB1, 0x01, 0x0A];

fn razer_command(packet: &[u8]) -> String {
    format!(
        r#"{{"msg":{{"cmd":"razer","data":{{"pt":"{}"}}}}}}"#,
        base64_encode(packet)
    )
}

fn color_command(color: Rgb) -> String {
    format!(
        r#"{{"msg":{{"cmd":"colorwc","data":{{"color":{{"b":{},"g":{},"r":{}}},"colorTemInKelvin":"0"}}}}}}"#,
        color.b, color.g, color.r
    )
}

fn brightness_command(value: u8) -> String {
    format!(
        r#"{{"msg":{{"cmd":"brightness","data":{{"value":{}}}}}}}"#,
        value.min(100)
    )
}

fn power_command(on: bool) -> String {
    format!(
        r#"{{"msg":{{"cmd":"turn","data":{{"value":{}}}}}}}"#,
        u8::from(on)
    )
}

const SCAN_COMMAND: &str = r#"{"msg":{"cmd":"scan","data":{"account_topic":"reserve"}}}"#;

/// The commands that show `colors`, in order.
fn commands_for(sku: &Sku, colors: &[Rgb]) -> Vec<String> {
    let Some(&first) = colors.first() else {
        return Vec::new();
    };
    let uniform = colors.iter().all(|&color| color == first);

    if sku.razer && !uniform {
        vec![
            razer_command(&RAZER_ENABLE),
            razer_command(&razer_packet(colors)),
            brightness_command(BRIGHTNESS_FULL),
        ]
    } else {
        vec![
            power_command(true),
            color_command(first),
            brightness_command(BRIGHTNESS_FULL),
        ]
    }
}

/// What a scan reply tells about a device.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct ScanReply {
    ip: String,
    sku: String,
    ble_hardware: String,
    ble_software: String,
    wifi_hardware: String,
    wifi_software: String,
}

/// OpenRGB `ReceiveBroadcast`: `{"msg":{"cmd":"scan","data":{"ip":...,
/// "sku":...}}}`; anything else is not a scan reply.
fn parse_scan_reply(text: &str) -> Option<ScanReply> {
    let root = json::parse(text.trim_end_matches('\0')).ok()?;
    let msg = root.get("msg")?;

    if msg.get("cmd")?.as_str()? != "scan" {
        return None;
    }

    let data = msg.get("data")?;
    let field = |key: &str| {
        data.get(key)
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string()
    };

    Some(ScanReply {
        ip: data.get("ip")?.as_str()?.to_string(),
        sku: field("sku"),
        ble_hardware: field("bleVersionHard"),
        ble_software: field("bleVersionSoft"),
        wifi_hardware: field("wifiVersionHard"),
        wifi_software: field("wifiVersionSoft"),
    })
}

/// `a.b.c.255`, OpenRGB's broadcast address (it assumes a /24).
fn broadcast_address(address: Ipv4Addr) -> Ipv4Addr {
    let [a, b, c, _] = address.octets();
    Ipv4Addr::new(a, b, c, 255)
}

/// Sends a datagram's text, NUL-terminated like OpenRGB.
fn payload(text: &str) -> Vec<u8> {
    let mut bytes = text.as_bytes().to_vec();
    bytes.push(0);
    bytes
}

/// Sends scan requests for `addresses` and collects the replies for up to
/// `timeout`, stopping early once each address answered.
fn scan(addresses: &[Ipv4Addr], timeout: Duration) -> Result<HashMap<Ipv4Addr, ScanReply>, String> {
    let socket = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, REPLY_PORT))
        .map_err(|err| format!("cannot listen on UDP port {REPLY_PORT} for scan replies: {err}"))?;
    socket
        .set_broadcast(true)
        .map_err(|err| format!("cannot enable broadcast: {err}"))?;

    let request = payload(SCAN_COMMAND);

    for &address in addresses {
        for target in [address, broadcast_address(address)] {
            // A failing send (no route yet, ...) only means no reply
            let _ = socket.send_to(&request, SocketAddrV4::new(target, SCAN_PORT));
        }
    }

    let mut replies: HashMap<Ipv4Addr, ScanReply> = HashMap::new();
    let deadline = Instant::now() + timeout;
    let mut buffer = [0u8; 1024];

    while replies.len() < addresses.len() {
        let remaining = deadline.saturating_duration_since(Instant::now());

        if remaining.is_zero() {
            break;
        }

        socket
            .set_read_timeout(Some(remaining.min(Duration::from_millis(250))))
            .map_err(|err| format!("cannot set the receive timeout: {err}"))?;

        let Ok((size, _)) = socket.recv_from(&mut buffer) else {
            continue;
        };
        let Ok(text) = std::str::from_utf8(&buffer[..size]) else {
            continue;
        };

        if let Some(reply) = parse_scan_reply(text) {
            if let Ok(address) = reply.ip.parse::<Ipv4Addr>() {
                if addresses.contains(&address) {
                    replies.entry(address).or_insert(reply);
                }
            }
        }
    }

    Ok(replies)
}

/// Where control datagrams go.
trait Transport: Send {
    fn send(&mut self, datagram: &[u8]) -> io::Result<()>;
}

struct UdpTransport {
    socket: UdpSocket,
    target: SocketAddr,
}

impl UdpTransport {
    fn new(address: Ipv4Addr) -> io::Result<UdpTransport> {
        Ok(UdpTransport {
            socket: UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0))?,
            target: SocketAddr::V4(SocketAddrV4::new(address, CONTROL_PORT)),
        })
    }
}

impl Transport for UdpTransport {
    fn send(&mut self, datagram: &[u8]) -> io::Result<()> {
        self.socket.send_to(datagram, self.target).map(|_| ())
    }
}

struct GoveeDevice {
    info: DeviceInfo,
    sku: Sku,
    transport: Box<dyn Transport>,
}

impl GoveeDevice {
    fn new(
        address: Ipv4Addr,
        sku_name: &str,
        transport: Box<dyn Transport>,
        note: Option<String>,
    ) -> GoveeDevice {
        let sku = sku_info(sku_name);
        let mut location = format!("IP: {address}");

        if let Some(note) = note {
            location.push_str(", ");
            location.push_str(&note);
        }

        GoveeDevice {
            info: DeviceInfo {
                id: format!("net:{DRIVER_NAME}:{address}"),
                name: format!("Govee {sku_name}").trim_end().to_string(),
                vendor: VENDOR.to_string(),
                kind: if sku.layout == Layout::Linear {
                    DeviceKind::LedStrip
                } else {
                    DeviceKind::Other
                },
                location,
                driver: DRIVER_NAME.to_string(),
                zones: zones_of(&sku),
            },
            sku,
            transport,
        }
    }
}

impl Device for GoveeDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        for command in commands_for(&self.sku, colors) {
            self.transport
                .send(&payload(&command))
                .map_err(|err| Error::io(format!("sending to {}", self.info.name), err))?;
        }

        Ok(())
    }
}

struct GoveeDriver;

impl GoveeDriver {
    fn build(&self, ctx: &mut DetectContext, endpoints: &[Endpoint]) -> Vec<Box<dyn Device>> {
        let to_scan: Vec<Ipv4Addr> = endpoints
            .iter()
            .filter(|endpoint| endpoint.sku.is_none())
            .map(|endpoint| endpoint.address)
            .collect();

        let replies = if to_scan.is_empty() {
            HashMap::new()
        } else {
            scan(&to_scan, SCAN_TIMEOUT).unwrap_or_else(|message| {
                ctx.log(message);
                HashMap::new()
            })
        };

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for endpoint in endpoints {
            if !ctx.claim(format!("net:{DRIVER_NAME}:{}", endpoint.address)) {
                continue;
            }

            let (sku_name, note) = match (&endpoint.sku, replies.get(&endpoint.address)) {
                (Some(sku), _) => (sku.clone(), None),
                (None, Some(reply)) => (
                    reply.sku.clone(),
                    Some(format!(
                        "WiFi {} / {}, BLE {} / {}",
                        reply.wifi_hardware,
                        reply.wifi_software,
                        reply.ble_hardware,
                        reply.ble_software
                    )),
                ),
                (None, None) => {
                    ctx.log(format!(
                        "{} did not answer the scan; using one LED, add \"sku\" to its endpoint",
                        endpoint.address
                    ));
                    (String::new(), None)
                }
            };

            if !sku_name.is_empty() && !SKUS.iter().any(|sku| sku.name == sku_name) {
                ctx.log(format!(
                    "{}: SKU {sku_name} is not known to OpenRGB; using one LED",
                    endpoint.address
                ));
            }

            match UdpTransport::new(endpoint.address) {
                Ok(transport) => {
                    devices.push(Box::new(GoveeDevice::new(
                        endpoint.address,
                        &sku_name,
                        Box::new(transport),
                        note,
                    )));
                }
                Err(err) => ctx.log(format!("cannot open a UDP socket: {err}")),
            }
        }

        devices
    }
}

impl Driver for GoveeDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let endpoints = configured_endpoints();

        if endpoints.is_empty() {
            return Vec::new();
        }

        self.build(ctx, &endpoints)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let address: Ipv4Addr = controller
            .location
            .strip_prefix("IP: ")?
            .trim()
            .parse()
            .ok()?;
        let leds: usize = controller.zones.iter().map(|zone| zone.leds_count).sum();
        let mode = controller
            .active_mode
            .and_then(|index| controller.modes.get(index));

        let colors = match mode {
            Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
                vec![mode.colors[0]; leds.max(1)]
            }
            _ => controller.effective_colors(),
        };

        (!colors.is_empty()).then(|| {
            DeviceConfig::new(
                format!("net:{DRIVER_NAME}:{address}"),
                controller.name.clone(),
                colors,
            )
        })
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GoveeDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Vec<u8>>>>);

    impl Transport for Recorder {
        fn send(&mut self, datagram: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(datagram.to_vec());
            Ok(())
        }
    }

    fn texts(recorder: &Recorder) -> Vec<String> {
        recorder
            .0
            .lock()
            .unwrap()
            .iter()
            .map(|datagram| {
                assert_eq!(datagram.last(), Some(&0));
                String::from_utf8(datagram[..datagram.len() - 1].to_vec()).unwrap()
            })
            .collect()
    }

    fn device(sku: &str, recorder: &Recorder) -> GoveeDevice {
        GoveeDevice::new(
            Ipv4Addr::new(192, 168, 1, 50),
            sku,
            Box::new(recorder.clone()),
            None,
        )
    }

    #[test]
    fn base64_matches_the_standard() {
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foob"), "Zm9vYg==");
        assert_eq!(base64_encode(b"fooba"), "Zm9vYmE=");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
        assert_eq!(base64_encode(&[0xFB, 0xFF, 0xBF]), "+/+/");
    }

    #[test]
    fn razer_enable_and_disable_packets_have_valid_checksums() {
        // The fixed packets OpenRGB hard-codes: xor of all but the last byte
        let enable = RAZER_ENABLE;
        assert_eq!(
            enable[..5].iter().fold(0, |sum, &byte| sum ^ byte),
            enable[5]
        );
        let disable = [0xBB, 0x00, 0x01, 0xB1, 0x00, 0x0B];
        assert_eq!(
            disable[..5].iter().fold(0, |sum, &byte| sum ^ byte),
            disable[5]
        );
    }

    #[test]
    fn razer_packet_layout() {
        let packet = razer_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        assert_eq!(
            packet,
            [0xBB, 0x00, 0x08, 0xB0, 0x01, 0x02, 1, 2, 3, 4, 5, 6, 7]
        );
    }

    #[test]
    fn razer_packet_length_field_spans_two_bytes() {
        let packet = razer_packet(&[Rgb::WHITE; 174]);
        let length = 2 + 3 * 174;

        assert_eq!(packet[1], (length >> 8) as u8);
        assert_eq!(packet[2], length as u8);
        assert_eq!(packet[5], 174);
        assert_eq!(packet.len(), 6 + 3 * 174 + 1);

        // More LEDs than the count byte can hold are cut at 255
        let packet = razer_packet(&vec![Rgb::BLACK; 300]);
        assert_eq!(packet[5], 255);
        assert_eq!(packet.len(), 6 + 3 * 255 + 1);
    }

    #[test]
    fn command_texts_match_openrgb() {
        assert_eq!(
            color_command(Rgb::new(255, 128, 0)),
            r#"{"msg":{"cmd":"colorwc","data":{"color":{"b":0,"g":128,"r":255},"colorTemInKelvin":"0"}}}"#
        );
        assert_eq!(
            brightness_command(100),
            r#"{"msg":{"cmd":"brightness","data":{"value":100}}}"#
        );
        assert_eq!(
            brightness_command(200),
            r#"{"msg":{"cmd":"brightness","data":{"value":100}}}"#
        );
        assert_eq!(
            power_command(true),
            r#"{"msg":{"cmd":"turn","data":{"value":1}}}"#
        );
        assert_eq!(
            razer_command(&RAZER_ENABLE),
            r#"{"msg":{"cmd":"razer","data":{"pt":"uwABsQEK"}}}"#
        );
        assert_eq!(
            SCAN_COMMAND,
            r#"{"msg":{"cmd":"scan","data":{"account_topic":"reserve"}}}"#
        );

        // Every command is valid JSON
        for text in [
            color_command(Rgb::WHITE),
            brightness_command(5),
            power_command(false),
            razer_command(&razer_packet(&[Rgb::WHITE; 3])),
            SCAN_COMMAND.to_string(),
        ] {
            assert!(json::parse(&text).is_ok(), "{text}");
        }
    }

    #[test]
    fn known_skus() {
        assert_eq!(SKUS.len(), 6);
        assert_eq!(sku_info("H6046").led_count, 20);
        assert_eq!(sku_info("H6022").led_count, 132);
        assert_eq!(sku_info("H607C").led_count, 174);
        assert_eq!(sku_info("H9999"), FALLBACK);
        assert_eq!(sku_info(""), FALLBACK);
    }

    #[test]
    fn zones_follow_the_layout() {
        let bars = zones_of(&sku_info("H6046"));
        assert_eq!(
            bars.iter().map(|zone| zone.led_count).collect::<Vec<_>>(),
            [10, 10]
        );
        assert_eq!(bars[0].name, "Right Bar");

        assert_eq!(zones_of(&sku_info("H6022"))[0].led_count, 132);
        assert_eq!(zones_of(&FALLBACK)[0].led_count, 1);
    }

    #[test]
    fn uniform_colours_use_static_mode() {
        let recorder = Recorder::default();
        let mut device = device("H619A", &recorder);
        device.set_colors(&[Rgb::new(0, 255, 0); 20]).unwrap();

        assert_eq!(
            texts(&recorder),
            [
                power_command(true),
                color_command(Rgb::new(0, 255, 0)),
                brightness_command(100)
            ]
        );
    }

    #[test]
    fn different_colours_use_razer_mode() {
        let recorder = Recorder::default();
        let mut device = device("H6046", &recorder);
        let mut colors = vec![Rgb::new(255, 0, 0); 10];
        colors.extend(vec![Rgb::new(0, 0, 255); 10]);
        device.set_colors(&colors).unwrap();

        assert_eq!(
            texts(&recorder),
            [
                razer_command(&RAZER_ENABLE),
                razer_command(&razer_packet(&colors)),
                brightness_command(100)
            ]
        );
        assert_eq!(device.info().id, "net:govee:192.168.1.50");
        assert_eq!(device.info().name, "Govee H6046");
        assert_eq!(device.info().location, "IP: 192.168.1.50");
    }

    #[test]
    fn unknown_sku_is_one_static_led() {
        let recorder = Recorder::default();
        let mut device = device("", &recorder);
        assert_eq!(device.info().led_count(), 1);
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        assert_eq!(texts(&recorder).len(), 3);
        assert!(device.set_colors(&[Rgb::WHITE; 2]).is_err());
    }

    #[test]
    fn parses_scan_replies() {
        let reply = r#"{"msg":{"cmd":"scan","data":{"ip":"192.168.1.50","device":"AA:BB","sku":"H6046","bleVersionHard":"3.01.01","bleVersionSoft":"1.03.02","wifiVersionHard":"1.00.10","wifiVersionSoft":"1.02.03"}}}"#;
        let parsed = parse_scan_reply(&format!("{reply}\0")).unwrap();

        assert_eq!(parsed.ip, "192.168.1.50");
        assert_eq!(parsed.sku, "H6046");
        assert_eq!(parsed.wifi_software, "1.02.03");

        assert!(
            parse_scan_reply(r#"{"msg":{"cmd":"devStatus","data":{"ip":"1.2.3.4"}}}"#).is_none()
        );
        assert!(parse_scan_reply(r#"{"msg":{"cmd":"scan","data":{"sku":"H6046"}}}"#).is_none());
        assert!(parse_scan_reply("not json").is_none());
    }

    #[test]
    fn broadcast_is_the_slash_24() {
        assert_eq!(
            broadcast_address(Ipv4Addr::new(10, 0, 7, 33)),
            Ipv4Addr::new(10, 0, 7, 255)
        );
    }

    #[test]
    fn reads_endpoints_from_the_configuration() {
        let text = r#"{
            "version": 1,
            "devices": [],
            "endpoints": [
                { "driver": "govee", "address": "192.168.1.50" },
                { "driver": "govee", "address": " 192.168.1.51 ", "sku": "h6046" },
                { "driver": "govee", "address": "192.168.1.50", "sku": "H619A" },
                { "driver": "govee", "address": "not an ip" },
                { "driver": "govee", "address": "::1" },
                { "driver": "govee" },
                { "driver": "hue", "address": "192.168.1.60" },
                { "address": "192.168.1.61" }
            ]
        }"#;

        assert_eq!(
            parse_endpoints(text),
            [
                Endpoint {
                    address: Ipv4Addr::new(192, 168, 1, 50),
                    sku: None
                },
                Endpoint {
                    address: Ipv4Addr::new(192, 168, 1, 51),
                    sku: Some("H6046".into())
                },
            ]
        );
        assert!(parse_endpoints(r#"{"version": 1}"#).is_empty());
        assert!(parse_endpoints("garbage").is_empty());
    }

    #[test]
    fn imports_openrgb_controllers_by_ip() {
        let controller = OpenRgbController {
            name: "Govee H6046".into(),
            vendor: "Govee".into(),
            location: "IP: 192.168.1.50".into(),
            zones: vec![OpenRgbZone {
                name: "Light Bars".into(),
                leds_count: 20,
                leds_min: 20,
                leds_max: 20,
            }],
            modes: vec![
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![Rgb::new(1, 2, 3)],
                },
                OpenRgbMode {
                    name: "Direct".into(),
                    colors: vec![],
                },
            ],
            active_mode: Some(0),
            colors: vec![Rgb::BLACK; 20],
            ..OpenRgbController::default()
        };

        let imported = GoveeDriver.import_openrgb(&controller).unwrap();
        assert_eq!(imported.id, "net:govee:192.168.1.50");
        assert_eq!(imported.colors, vec![Rgb::new(1, 2, 3); 20]);

        let mut other = controller.clone();
        other.vendor = "Hue".into();
        assert!(GoveeDriver.import_openrgb(&other).is_none());

        let mut no_ip = controller;
        no_ip.location = "HID: /dev/hidraw1".into();
        assert!(GoveeDriver.import_openrgb(&no_ip).is_none());
    }
}
