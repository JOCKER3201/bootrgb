// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Nanoleaf light panels (Light Panels/Aurora NL22, Canvas NL29, Shapes
//! NL42, Lines NL59, 4D Screen Mirror NL69) over the local network.
//!
//! Ported from OpenRGB release 1.1, `Controllers/NanoleafController` (Nikita
//! Rushmanov, GPL-2.0-or-later): the Open API over HTTP (port 16021) and the
//! UDP "external control" streaming protocols v1 and v2
//! (<https://forum.nanoleaf.me/docs>).
//!
//! # Configuration
//!
//! A network device cannot be found by scanning buses, so its endpoint comes
//! from the configuration. OpenRGB reads `NanoleafDevices.devices` from its
//! `OpenRGB.json`; bootrgb reads the same entries from the `endpoints` object
//! of its configuration file:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "endpoints": {
//!     "nanoleaf": [
//!       { "ip": "192.168.1.50", "port": 16021, "auth_token": "AbCd..." }
//!     ]
//!   }
//! }
//! ```
//!
//! `port` is optional (16021). The authorisation token is created by
//! [`pair`] while the panels' power button is held for five to seven
//! seconds, exactly like OpenRGB's "Pair" button; bootrgb never pairs on its
//! own and never logs or prints the token.
//!
//! Until the core hands endpoints to drivers (see the core change in the
//! hand-over notes), [`configured_endpoints`] reads the file itself:
//! `/etc/bootrgb/config.json` first, the user's file when the system file
//! lists none. That function is the only place to change.
//!
//! # Detection
//!
//! One `GET /api/v1/<token>` per endpoint (read-only). The answer gives the
//! name, serial number (the device id is `nanoleaf:<serialNo>`, else
//! `nanoleaf:<ip>:<port>`), manufacturer, model and the panel ids of
//! `panelLayout.layout.positionData`. An endpoint that does not answer with
//! HTTP 200 within three seconds is skipped. A model other than the five
//! above is listed (as in OpenRGB) but cannot be written to.
//!
//! # Colours
//!
//! One zone, `Nanoleaf Layout`, with one LED per panel id in layout order.
//! `set_colors` is OpenRGB's "Direct" mode: on first use, `PUT
//! /api/v1/<token>/effects` with `{"write": {"command": "display",
//! "animType": "extControl", "extControlVersion": "v1"|"v2"}}`. That turns
//! on the temporary "*Dynamic*" streaming effect; it does not change the
//! saved effects (it is started again by the first `set_colors` after an
//! effect mode was selected). v1 (NL22) answers with the UDP address and port to
//! stream to, v2 (the others) streams to the device's port 60222. Each
//! update is one UDP datagram:
//!
//! - v1: `nPanels` (1 byte), then per panel `panelId` (1), `nFrames` (1,
//!   always 1), R, G, B, W (0), `transitionTime` (1, 0);
//! - v2: `nPanels` (2, big endian), then per panel `panelId` (2, big
//!   endian), R, G, B, W (0), `transitionTime` (2, 0).
//!
//! # Modes
//!
//! As in OpenRGB's `RGBController_Nanoleaf`: "Direct" (the colours above)
//! and one mode per entry of the device's `effects.effectsList`, read by the
//! detection GET (no further I/O), each with a brightness of 0 to 100
//! (initial 100) and no colours. `set_mode` for an effect is
//! `DeviceUpdateMode()`: `PUT /api/v1/<token>/effects` with `{"select":
//! "<effect>"}`, then `PUT /api/v1/<token>/state` with `{"brightness":
//! {"value": <n>}}`. Selecting an effect makes it the panels' current
//! effect, as in OpenRGB's mode switch; it adds, edits or stores nothing.
//! The device list can hold a name twice or one that equals "Direct"; later
//! clashes get an ` (effect)` suffix (and a number, if needed) so that mode
//! names stay unique, while the real name is what is selected.

use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DEFAULT_PORT: u16 = 16021;
const EXTERNAL_CONTROL_V2_PORT: u16 = 60222;
const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
const IO_TIMEOUT: Duration = Duration::from_secs(3);
/// Larger answers are not the Open API.
const MAX_RESPONSE_LEN: usize = 1 << 20;

const MODEL_LIGHT_PANELS: &str = "NL22";
const MODEL_CANVAS: &str = "NL29";
const MODEL_SHAPES: &str = "NL42";
const MODEL_LINES: &str = "NL59";
const MODEL_4D_SCREEN_MIRROR: &str = "NL69";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Nanoleaf)]
}

// ---------------------------------------------------------------------------
// Endpoints
// ---------------------------------------------------------------------------

/// Where a Nanoleaf device listens and how to authorise.
#[derive(Clone, PartialEq, Eq)]
pub struct Endpoint {
    pub ip: String,
    pub port: u16,
    auth_token: String,
}

impl std::fmt::Debug for Endpoint {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Endpoint")
            .field("ip", &self.ip)
            .field("port", &self.port)
            .field("auth_token", &"<hidden>")
            .finish()
    }
}

impl Endpoint {
    /// `None` when the address or token could not be put into a request
    /// line safely.
    pub fn new(ip: &str, port: u16, auth_token: &str) -> Option<Endpoint> {
        let host_ok = !ip.is_empty()
            && ip
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || b".-:[]%_".contains(&byte));
        let token_ok =
            !auth_token.is_empty() && auth_token.bytes().all(|b| b.is_ascii_alphanumeric());

        (host_ok && token_ok && port != 0).then(|| Endpoint {
            ip: ip.to_string(),
            port,
            auth_token: auth_token.to_string(),
        })
    }

    /// `ip:port`, OpenRGB's location string.
    pub fn location(&self) -> String {
        format!("{}:{}", self.ip, self.port)
    }

    fn stable_id(&self, serial: &str) -> String {
        if serial.is_empty() {
            format!("nanoleaf:{}", self.location())
        } else {
            format!("nanoleaf:{serial}")
        }
    }

    fn socket_addr(&self, port: u16) -> io::Result<SocketAddr> {
        (self.ip.as_str(), port)
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "address does not resolve"))
    }
}

/// The entries of an `endpoints.nanoleaf` array; entries without `ip` or
/// `auth_token` (or with an unusable value) are skipped.
pub fn endpoints_from_json(list: &Value) -> Vec<Endpoint> {
    let Some(items) = list.as_array() else {
        return Vec::new();
    };

    items
        .iter()
        .filter_map(|item| {
            let ip = item.get("ip")?.as_str()?;
            let token = item.get("auth_token")?.as_str()?;
            let port = match item.get("port") {
                None => DEFAULT_PORT,
                Some(value) => {
                    let number = value.as_f64()?;
                    if !(1.0..=65535.0).contains(&number) || number.fract() != 0.0 {
                        return None;
                    }
                    number as u16
                }
            };

            Endpoint::new(ip, port, token)
        })
        .collect()
}

/// The configured endpoints: `endpoints.nanoleaf` of the system
/// configuration, else of the user's.
pub fn configured_endpoints() -> Vec<Endpoint> {
    let mut paths = vec![config::system_config_path()];
    paths.extend(config::user_config_path());

    for path in paths {
        let Ok(text) = std::fs::read_to_string(&path) else {
            continue;
        };
        let Ok(root) = json::parse(&text) else {
            continue;
        };
        let endpoints = root
            .get("endpoints")
            .and_then(|endpoints| endpoints.get("nanoleaf"))
            .map(endpoints_from_json)
            .unwrap_or_default();

        if !endpoints.is_empty() {
            return endpoints;
        }
    }

    Vec::new()
}

// ---------------------------------------------------------------------------
// HTTP
// ---------------------------------------------------------------------------

/// A minimal HTTP/1.1 request; `Connection: close` ends the answer.
fn build_http_request(
    host: &str,
    port: u16,
    method: &str,
    path: &str,
    body: Option<&str>,
) -> Vec<u8> {
    let mut request = format!(
        "{method} {path} HTTP/1.1\r\nHost: {host}:{port}\r\nAccept: application/json\r\nConnection: close\r\n"
    );

    match body {
        Some(body) => {
            request.push_str(&format!(
                "Content-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                body.len()
            ));
        }
        None => request.push_str("Content-Length: 0\r\n\r\n"),
    }

    request.into_bytes()
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}

fn decode_chunked(mut data: &[u8]) -> Option<Vec<u8>> {
    let mut body = Vec::new();

    loop {
        let line_end = find_subslice(data, b"\r\n")?;
        let size_text = std::str::from_utf8(&data[..line_end]).ok()?;
        let size = usize::from_str_radix(size_text.split(';').next()?.trim(), 16).ok()?;
        data = &data[line_end + 2..];

        if size == 0 {
            return Some(body);
        }

        if data.len() < size + 2 {
            return None;
        }

        body.extend_from_slice(&data[..size]);
        data = &data[size + 2..];
    }
}

/// Status code and body of a complete HTTP response.
fn parse_http_response(raw: &[u8]) -> Result<(u16, String), Error> {
    let head_end = find_subslice(raw, b"\r\n\r\n")
        .ok_or_else(|| Error::protocol("incomplete HTTP response"))?;
    let head = String::from_utf8_lossy(&raw[..head_end]).into_owned();
    let mut lines = head.lines();

    let status = lines
        .next()
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|code| code.parse::<u16>().ok())
        .ok_or_else(|| Error::protocol("malformed HTTP status line"))?;

    let chunked = lines.any(|line| {
        let line = line.to_ascii_lowercase();
        line.starts_with("transfer-encoding:") && line.contains("chunked")
    });

    let payload = &raw[head_end + 4..];
    let body = if chunked {
        decode_chunked(payload).ok_or_else(|| Error::protocol("malformed chunked HTTP body"))?
    } else {
        payload.to_vec()
    };

    Ok((status, String::from_utf8_lossy(&body).into_owned()))
}

/// OpenRGB `APIRequest()`: one request, one answer.
fn api_request(
    endpoint: &Endpoint,
    method: &str,
    path: &str,
    body: Option<&Value>,
) -> Result<(u16, String), Error> {
    let io_error = |err| Error::io(format!("Nanoleaf {}", endpoint.location()), err);

    let addr = endpoint.socket_addr(endpoint.port).map_err(io_error)?;
    let mut stream = TcpStream::connect_timeout(&addr, CONNECT_TIMEOUT).map_err(io_error)?;
    stream
        .set_read_timeout(Some(IO_TIMEOUT))
        .map_err(io_error)?;
    stream
        .set_write_timeout(Some(IO_TIMEOUT))
        .map_err(io_error)?;

    let text = body.map(Value::to_json);
    let request = build_http_request(&endpoint.ip, endpoint.port, method, path, text.as_deref());
    stream.write_all(&request).map_err(io_error)?;

    let mut raw = Vec::new();
    stream
        .take(MAX_RESPONSE_LEN as u64)
        .read_to_end(&mut raw)
        .map_err(io_error)?;

    parse_http_response(&raw)
}

fn require_success(status: u16, what: &str) -> Result<(), Error> {
    if status / 100 == 2 {
        Ok(())
    } else {
        Err(Error::protocol(format!("{what}: HTTP {status}")))
    }
}

/// OpenRGB `NanoleafController::Pair()`: asks the device for a new
/// authorisation token. The device only answers within about thirty seconds
/// after its power button was held down for five to seven seconds.
pub fn pair(ip: &str, port: u16) -> Result<String, Error> {
    // Any token passes the syntax check; none is sent for this request.
    let endpoint =
        Endpoint::new(ip, port, "x").ok_or_else(|| Error::config("invalid Nanoleaf address"))?;
    let (status, body) = api_request(&endpoint, "POST", "/api/v1/new", None)?;

    if status != 200 {
        return Err(Error::protocol(format!("pairing: HTTP {status}")));
    }

    json::parse(&body)
        .ok()
        .and_then(|answer| answer.get("auth_token")?.as_str().map(str::to_string))
        .ok_or_else(|| Error::protocol("pairing: no auth_token in the answer"))
}

// ---------------------------------------------------------------------------
// Device description
// ---------------------------------------------------------------------------

/// Which streaming protocol a model speaks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    V1,
    V2,
}

fn protocol_for(model: &str) -> Option<Protocol> {
    match model {
        MODEL_LIGHT_PANELS => Some(Protocol::V1),
        MODEL_CANVAS | MODEL_SHAPES | MODEL_LINES | MODEL_4D_SCREEN_MIRROR => Some(Protocol::V2),
        _ => None,
    }
}

/// What `GET /api/v1/<token>` tells.
#[derive(Debug, PartialEq, Eq)]
struct PanelInfo {
    name: String,
    serial: String,
    manufacturer: String,
    model: String,
    panel_ids: Vec<u16>,
    /// `effects.effectsList`, in the device's order.
    effects: Vec<String>,
}

fn parse_panel_info(body: &str) -> Result<PanelInfo, Error> {
    let data = json::parse(body).map_err(|err| Error::protocol(format!("invalid JSON: {err}")))?;
    let text = |key: &str| {
        data.get(key)
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string()
    };

    let panel_ids = data
        .get("panelLayout")
        .and_then(|layout| layout.get("layout"))
        .and_then(|layout| layout.get("positionData"))
        .and_then(Value::as_array)
        .unwrap_or_default()
        .iter()
        .filter_map(|panel| {
            let id = panel.get("panelId")?.as_f64()?;
            (0.0..=65535.0).contains(&id).then_some(id as u16)
        })
        .collect();

    let effects = data
        .get("effects")
        .and_then(|effects| effects.get("effectsList"))
        .and_then(Value::as_array)
        .unwrap_or_default()
        .iter()
        .filter_map(|effect| effect.as_str().map(str::to_string))
        .collect();

    Ok(PanelInfo {
        name: text("name"),
        serial: text("serialNo"),
        manufacturer: text("manufacturer"),
        model: text("model"),
        panel_ids,
        effects,
    })
}

/// OpenRGB `RGBController_Nanoleaf` constructor: "Direct", then one mode
/// per device effect with brightness 0 to 100.
fn build_modes(effects: &[String]) -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Direct", 0).with_per_led_colors()];

    for effect in effects {
        let mut name = effect.clone();
        let mut attempt = 1;

        while modes
            .iter()
            .any(|mode| mode.name.eq_ignore_ascii_case(&name))
        {
            attempt += 1;
            name = if attempt == 2 {
                format!("{effect} (effect)")
            } else {
                format!("{effect} (effect {})", attempt - 1)
            };
        }

        modes.push(ModeInfo::new(name, 0).with_brightness(0, 100, 100));
    }

    modes
}

fn select_effect_request(effect: &str) -> Value {
    Value::Object(vec![(
        "select".to_string(),
        Value::String(effect.to_string()),
    )])
}

fn brightness_request(brightness: u32) -> Value {
    Value::Object(vec![(
        "brightness".to_string(),
        Value::Object(vec![(
            "value".to_string(),
            Value::Number(f64::from(brightness)),
        )]),
    )])
}

/// OpenRGB `UpdateLEDs()` for protocol v1.
fn stream_packet_v1(panel_ids: &[u16], colors: &[Rgb]) -> Vec<u8> {
    let mut message = Vec::with_capacity(1 + 7 * panel_ids.len());
    message.push(panel_ids.len() as u8);

    for (id, color) in panel_ids.iter().zip(colors) {
        message.extend_from_slice(&[*id as u8, 1, color.r, color.g, color.b, 0, 0]);
    }

    message
}

/// OpenRGB `UpdateLEDs()` for protocol v2.
fn stream_packet_v2(panel_ids: &[u16], colors: &[Rgb]) -> Vec<u8> {
    let mut message = Vec::with_capacity(2 + 8 * panel_ids.len());
    message.extend_from_slice(&(panel_ids.len() as u16).to_be_bytes());

    for (id, color) in panel_ids.iter().zip(colors) {
        message.extend_from_slice(&id.to_be_bytes());
        message.extend_from_slice(&[color.r, color.g, color.b, 0, 0, 0]);
    }

    message
}

fn external_control_request(protocol: Protocol) -> Value {
    let version = match protocol {
        Protocol::V1 => "v1",
        Protocol::V2 => "v2",
    };
    let text = |value: &str| Value::String(value.to_string());

    Value::Object(vec![(
        "write".to_string(),
        Value::Object(vec![
            ("command".to_string(), text("display")),
            ("animType".to_string(), text("extControl")),
            ("extControlVersion".to_string(), text(version)),
        ]),
    )])
}

/// The UDP target of a v1 `extControl` answer.
fn parse_stream_target(body: &str) -> Option<(String, u16)> {
    let answer = json::parse(body).ok()?;
    let ip = answer.get("streamControlIpAddr")?.as_str()?.to_string();
    let port = answer.get("streamControlPort")?.as_f64()?;

    (1.0..=65535.0).contains(&port).then_some((ip, port as u16))
}

// ---------------------------------------------------------------------------
// Driver and device
// ---------------------------------------------------------------------------

struct Nanoleaf;

impl Driver for Nanoleaf {
    fn name(&self) -> &'static str {
        "nanoleaf"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for endpoint in configured_endpoints() {
            let location = endpoint.location();

            if !ctx.claim(format!("nanoleaf:{location}")) {
                continue;
            }

            match open_device(&endpoint, self.name()) {
                Ok(device) => devices.push(Box::new(device)),
                Err(err) => ctx.log(format!("{location}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller)
    }
}

/// OpenRGB's `NanoleafController` constructor: one read-only GET.
fn open_device(endpoint: &Endpoint, driver: &str) -> Result<NanoleafDevice, Error> {
    let (status, body) = api_request(
        endpoint,
        "GET",
        &format!("/api/v1/{}", endpoint.auth_token),
        None,
    )?;
    require_success(status, "device info")?;
    let panels = parse_panel_info(&body)?;

    let info = DeviceInfo {
        id: endpoint.stable_id(&panels.serial),
        name: if panels.name.is_empty() {
            "Nanoleaf".to_string()
        } else {
            panels.name.clone()
        },
        vendor: if panels.manufacturer.is_empty() {
            "Nanoleaf".to_string()
        } else {
            panels.manufacturer.clone()
        },
        kind: DeviceKind::Other,
        location: endpoint.location(),
        driver: driver.to_string(),
        zones: vec![ZoneInfo::fixed("Nanoleaf Layout", panels.panel_ids.len())],
    };

    Ok(NanoleafDevice {
        info,
        endpoint: endpoint.clone(),
        protocol: protocol_for(&panels.model),
        model: panels.model,
        panel_ids: panels.panel_ids,
        modes: build_modes(&panels.effects),
        effects: panels.effects,
        socket: None,
    })
}

fn import_with(controller: &OpenRgbController) -> Option<DeviceConfig> {
    protocol_for(&controller.description)?;

    let id = if controller.serial.is_empty() {
        format!("nanoleaf:{}", controller.location)
    } else {
        format!("nanoleaf:{}", controller.serial)
    };
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(id, controller.name.as_str(), colors))
}

struct NanoleafDevice {
    info: DeviceInfo,
    endpoint: Endpoint,
    model: String,
    protocol: Option<Protocol>,
    panel_ids: Vec<u16>,
    /// "Direct" and one mode per effect, from detection.
    modes: Vec<ModeInfo>,
    /// The device's effect names; effect `i` is `modes[i + 1]`.
    effects: Vec<String>,
    /// Connected to the streaming address once external control started.
    socket: Option<UdpSocket>,
}

impl NanoleafDevice {
    /// OpenRGB `StartExternalControl()`.
    fn start_external_control(&mut self, protocol: Protocol) -> Result<(), Error> {
        let path = format!("/api/v1/{}/effects", self.endpoint.auth_token);
        let (status, body) = api_request(
            &self.endpoint,
            "PUT",
            &path,
            Some(&external_control_request(protocol)),
        )?;
        require_success(status, "start external control")?;

        let target = match protocol {
            // v1 names the address to stream to.
            Protocol::V1 => {
                let (ip, port) = parse_stream_target(&body)
                    .ok_or_else(|| Error::protocol("no streaming address in the answer"))?;
                (ip.as_str(), port)
                    .to_socket_addrs()
                    .map_err(|err| Error::io("Nanoleaf streaming address", err))?
                    .next()
            }
            // v2 streams to the device itself.
            Protocol::V2 => self.endpoint.socket_addr(EXTERNAL_CONTROL_V2_PORT).ok(),
        }
        .ok_or_else(|| Error::protocol("streaming address does not resolve"))?;

        let bind: SocketAddr = if target.is_ipv4() {
            ([0, 0, 0, 0], 0).into()
        } else {
            ([0u16; 8], 0).into()
        };
        let socket = UdpSocket::bind(bind).map_err(|err| Error::io("Nanoleaf UDP socket", err))?;
        socket
            .connect(target)
            .map_err(|err| Error::io("Nanoleaf UDP socket", err))?;
        self.socket = Some(socket);
        Ok(())
    }
}

impl Device for NanoleafDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let protocol = self.protocol.ok_or_else(|| {
            Error::unsupported(format!(
                "Nanoleaf model {} has no direct mode here",
                self.model
            ))
        })?;

        if colors.len() != self.panel_ids.len() {
            return Err(Error::protocol(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                self.panel_ids.len(),
                colors.len()
            )));
        }

        if colors.is_empty() {
            return Ok(());
        }

        if self.socket.is_none() {
            self.start_external_control(protocol)?;
        }

        let message = match protocol {
            Protocol::V1 => stream_packet_v1(&self.panel_ids, colors),
            Protocol::V2 => stream_packet_v2(&self.panel_ids, colors),
        };

        let socket = self
            .socket
            .as_ref()
            .ok_or_else(|| Error::protocol("external control is not running"))?;
        socket
            .send(&message)
            .map_err(|err| Error::io("Nanoleaf UDP stream", err))?;
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.modes.clone()
    }

    /// OpenRGB `DeviceUpdateMode()`: Direct starts external control and
    /// streams the colours; an effect is selected, then the brightness set.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index == 0 && !self.modes.is_empty() {
            return self.set_colors(colors);
        }

        let effect = index
            .checked_sub(1)
            .and_then(|effect| self.effects.get(effect))
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        let token = &self.endpoint.auth_token;

        // The effect replaces the streaming one; the next `set_colors` has
        // to start external control again.
        self.socket = None;

        let (status, _) = api_request(
            &self.endpoint,
            "PUT",
            &format!("/api/v1/{token}/effects"),
            Some(&select_effect_request(effect)),
        )?;
        let selected = require_success(status, "select effect");

        let (status, _) = api_request(
            &self.endpoint,
            "PUT",
            &format!("/api/v1/{token}/state"),
            Some(&brightness_request(settings.brightness)),
        )?;
        selected.and(require_success(status, "set brightness"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::net::TcpListener;
    use std::sync::mpsc;
    use std::thread;

    const SAMPLE: &str = r#"{
        "name": "Shapes 1A2B", "serialNo": "S123", "manufacturer": "Nanoleaf",
        "firmwareVersion": "9.0.1", "model": "NL42",
        "state": {"brightness": {"value": 80}},
        "effects": {"select": "Sunset", "effectsList": ["Sunset", "Forest"]},
        "panelLayout": {"layout": {"numPanels": 3, "positionData": [
            {"panelId": 12, "x": 0, "y": 0, "o": 0, "shapeType": 9},
            {"panelId": 300, "x": 1, "y": 1, "o": 0, "shapeType": 9},
            {"panelId": 7, "x": 2, "y": 2, "o": 0, "shapeType": 12}
        ]}}
    }"#;

    #[test]
    fn parses_the_device_description() {
        let panels = parse_panel_info(SAMPLE).unwrap();
        assert_eq!(panels.name, "Shapes 1A2B");
        assert_eq!(panels.serial, "S123");
        assert_eq!(panels.model, "NL42");
        assert_eq!(panels.panel_ids, [12, 300, 7]);
        assert_eq!(panels.effects, ["Sunset", "Forest"]);
        assert!(parse_panel_info("not json").is_err());
        assert!(parse_panel_info("{}").unwrap().panel_ids.is_empty());
        assert!(parse_panel_info("{}").unwrap().effects.is_empty());
    }

    #[test]
    fn modes_are_direct_plus_the_device_effects() {
        let effects = ["Sunset".to_string(), "Forest".to_string()];
        let modes = build_modes(&effects);
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Direct", "Sunset", "Forest"]);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].has_brightness());
        assert!(modes[1].has_brightness());
        assert_eq!(modes[1].flags, ModeFlags::BRIGHTNESS);
        assert_eq!((modes[1].brightness_min, modes[1].brightness_max), (0, 100));
        assert_eq!(modes[1].defaults.brightness, 100);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::None);

        // No effects: Direct only.
        assert_eq!(build_modes(&[]).len(), 1);

        // Clashes keep the mode names unique.
        let clashing: Vec<String> = ["direct", "Sunset", "sunset", "Sunset"]
            .iter()
            .map(|name| name.to_string())
            .collect();
        let modes = build_modes(&clashing);
        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "direct (effect)",
                "Sunset",
                "sunset (effect)",
                "Sunset (effect 2)"
            ]
        );
    }

    #[test]
    fn mode_requests_match_openrgb() {
        assert_eq!(
            select_effect_request("Sunset \"2\"").to_json(),
            r#"{"select":"Sunset \"2\""}"#
        );
        assert_eq!(
            brightness_request(75).to_json(),
            r#"{"brightness":{"value":75}}"#
        );
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(protocol_for("NL22"), Some(Protocol::V1));
        for model in ["NL29", "NL42", "NL59", "NL69"] {
            assert_eq!(protocol_for(model), Some(Protocol::V2), "{model}");
        }
        assert_eq!(protocol_for("NL52"), None);
    }

    #[test]
    fn v1_packet_layout() {
        let message = stream_packet_v1(&[5, 6], &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(message, [2, 5, 1, 1, 2, 3, 0, 0, 6, 1, 4, 5, 6, 0, 0]);
    }

    #[test]
    fn v2_packet_layout() {
        let message = stream_packet_v2(&[5, 300], &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(
            message,
            [0, 2, 0, 5, 1, 2, 3, 0, 0, 0, 0x01, 0x2C, 4, 5, 6, 0, 0, 0]
        );
    }

    #[test]
    fn external_control_body() {
        assert_eq!(
            external_control_request(Protocol::V2).to_json(),
            r#"{"write":{"command":"display","animType":"extControl","extControlVersion":"v2"}}"#
        );
        assert!(external_control_request(Protocol::V1)
            .to_json()
            .contains(r#""extControlVersion":"v1""#));
    }

    #[test]
    fn stream_target_of_v1() {
        assert_eq!(
            parse_stream_target(
                r#"{"streamControlIpAddr":"10.0.0.7","streamControlPort":60221,"streamControlProtocol":"udp"}"#
            ),
            Some(("10.0.0.7".to_string(), 60221))
        );
        assert_eq!(parse_stream_target("{}"), None);
    }

    #[test]
    fn endpoint_validation_and_json() {
        assert!(Endpoint::new("192.168.1.50", 16021, "AbC123").is_some());
        assert!(Endpoint::new("host.local", 16021, "AbC123").is_some());
        assert!(Endpoint::new("fe80::1%eth0", 16021, "AbC123").is_some());
        assert!(Endpoint::new("1.2.3.4\r\nX: y", 16021, "AbC123").is_none());
        assert!(Endpoint::new("1.2.3.4", 16021, "ab/../c").is_none());
        assert!(Endpoint::new("1.2.3.4", 16021, "").is_none());
        assert!(Endpoint::new("1.2.3.4", 0, "abc").is_none());

        let list = json::parse(
            r#"[
                {"ip": "10.0.0.2", "port": 16021, "auth_token": "AAA"},
                {"ip": "10.0.0.3", "auth_token": "BBB"},
                {"ip": "10.0.0.4"},
                {"ip": "10.0.0.5", "port": 99999, "auth_token": "CCC"},
                {"ip": "bad ip", "auth_token": "DDD"}
            ]"#,
        )
        .unwrap();
        let endpoints = endpoints_from_json(&list);

        assert_eq!(endpoints.len(), 2);
        assert_eq!(endpoints[0].location(), "10.0.0.2:16021");
        assert_eq!(endpoints[1].port, DEFAULT_PORT);
        assert_eq!(endpoints[1].stable_id(""), "nanoleaf:10.0.0.3:16021");
        assert_eq!(endpoints[1].stable_id("S9"), "nanoleaf:S9");
        assert!(endpoints_from_json(&Value::Null).is_empty());

        // The token never shows up in debug output.
        assert!(!format!("{:?}", endpoints[0]).contains("AAA"));
    }

    #[test]
    fn http_request_and_response_parsing() {
        let request = build_http_request("10.0.0.2", 16021, "PUT", "/api/v1/T/effects", Some("{}"));
        assert_eq!(
            String::from_utf8(request).unwrap(),
            "PUT /api/v1/T/effects HTTP/1.1\r\nHost: 10.0.0.2:16021\r\nAccept: application/json\r\nConnection: close\r\nContent-Type: application/json\r\nContent-Length: 2\r\n\r\n{}"
        );
        let get = String::from_utf8(build_http_request("h", 1, "GET", "/x", None)).unwrap();
        assert!(get.ends_with("Content-Length: 0\r\n\r\n"));

        let plain = b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\r\n{\"a\":1}";
        assert_eq!(
            parse_http_response(plain).unwrap(),
            (200, "{\"a\":1}".to_string())
        );

        let no_content = b"HTTP/1.1 204 No Content\r\nServer: x\r\n\r\n";
        assert_eq!(
            parse_http_response(no_content).unwrap(),
            (204, String::new())
        );

        let chunked = b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n4\r\nWiki\r\n5;ext\r\npedia\r\n0\r\n\r\n";
        assert_eq!(
            parse_http_response(chunked).unwrap(),
            (200, "Wikipedia".to_string())
        );

        assert!(parse_http_response(b"HTTP/1.1 200 OK\r\n").is_err());
        assert!(parse_http_response(b"garbage\r\n\r\n").is_err());
    }

    /// A one-shot HTTP server on the loopback interface: answers each
    /// connection with the next canned response and reports the requests.
    fn serve(responses: Vec<String>) -> (u16, mpsc::Receiver<String>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let (sender, receiver) = mpsc::channel();

        thread::spawn(move || {
            for response in responses {
                let Ok((mut stream, _)) = listener.accept() else {
                    return;
                };
                stream
                    .set_read_timeout(Some(Duration::from_secs(2)))
                    .unwrap();

                let mut request = Vec::new();
                let mut buffer = [0u8; 1024];

                loop {
                    let len = stream.read(&mut buffer).unwrap_or(0);
                    request.extend_from_slice(&buffer[..len]);

                    // Head plus the announced body.
                    if let Some(end) = find_subslice(&request, b"\r\n\r\n") {
                        let head = String::from_utf8_lossy(&request[..end]).to_ascii_lowercase();
                        let wanted = head
                            .lines()
                            .find_map(|line| line.strip_prefix("content-length: "))
                            .and_then(|value| value.trim().parse::<usize>().ok())
                            .unwrap_or(0);

                        if request.len() >= end + 4 + wanted {
                            break;
                        }
                    }

                    if len == 0 {
                        break;
                    }
                }

                let _ = sender.send(String::from_utf8_lossy(&request).into_owned());
                let _ = stream.write_all(response.as_bytes());
            }
        });

        (port, receiver)
    }

    fn ok(body: &str) -> String {
        format!(
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        )
    }

    #[test]
    fn detects_and_streams_to_a_fake_device() {
        let (port, requests) = serve(vec![ok(SAMPLE)]);
        let endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();

        let mut device = open_device(&endpoint, "nanoleaf").unwrap();
        let first = requests.recv().unwrap();
        assert!(
            first.starts_with("GET /api/v1/TOKEN123 HTTP/1.1\r\n"),
            "{first}"
        );

        assert_eq!(device.info().id, "nanoleaf:S123");
        assert_eq!(device.info().name, "Shapes 1A2B");
        assert_eq!(device.info().zones[0].led_count, 3);

        // v2 streams to port 60222 of the device; point the test at a
        // loopback socket by starting external control on v1 semantics
        // instead: v1 answers with an address.
        device.protocol = Some(Protocol::V1);
        device.model = "NL22".to_string();
        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let stream_port = receiver.local_addr().unwrap().port();

        let (port, requests) = serve(vec![ok(&format!(
            r#"{{"streamControlIpAddr":"127.0.0.1","streamControlPort":{stream_port}}}"#
        ))]);
        device.endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();

        device
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)])
            .unwrap();

        let put = requests.recv().unwrap();
        assert!(
            put.starts_with("PUT /api/v1/TOKEN123/effects HTTP/1.1\r\n"),
            "{put}"
        );
        assert!(put.ends_with(
            r#"{"write":{"command":"display","animType":"extControl","extControlVersion":"v1"}}"#
        ));

        let mut datagram = [0u8; 64];
        let len = receiver.recv(&mut datagram).unwrap();
        assert_eq!(
            &datagram[..len],
            &[3, 12, 1, 1, 2, 3, 0, 0, 44, 1, 4, 5, 6, 0, 0, 7, 1, 7, 8, 9, 0, 0]
        );

        // External control is started once; the next frame is just UDP.
        device
            .set_colors(&[Rgb::BLACK, Rgb::BLACK, Rgb::BLACK])
            .unwrap();
        assert_eq!(receiver.recv(&mut datagram).unwrap(), 22);
    }

    #[test]
    fn effect_modes_select_the_effect_then_set_the_brightness() {
        let (port, requests) = serve(vec![ok(SAMPLE)]);
        let endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();
        let mut device = open_device(&endpoint, "nanoleaf").unwrap();
        requests.recv().unwrap();

        let modes = device.modes();
        assert_eq!(modes.len(), 3);
        assert_eq!(modes[2].name, "Forest");

        let (port, requests) = serve(vec![
            "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n".to_string(),
            "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n".to_string(),
        ]);
        device.endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();

        let settings = modes[2].settings(&ModeChoice {
            name: "Forest".into(),
            brightness: Some(40),
            ..ModeChoice::default()
        });
        device.set_mode(2, &settings, &[Rgb::BLACK; 3]).unwrap();

        let select = requests.recv().unwrap();
        assert!(
            select.starts_with("PUT /api/v1/TOKEN123/effects HTTP/1.1\r\n"),
            "{select}"
        );
        assert!(select.ends_with(r#"{"select":"Forest"}"#));

        let brightness = requests.recv().unwrap();
        assert!(
            brightness.starts_with("PUT /api/v1/TOKEN123/state HTTP/1.1\r\n"),
            "{brightness}"
        );
        assert!(brightness.ends_with(r#"{"brightness":{"value":40}}"#));

        assert!(matches!(
            device.set_mode(3, &settings, &[Rgb::BLACK; 3]),
            Err(Error::Unsupported(_))
        ));
    }

    #[test]
    fn set_colors_after_mode_starts_external_control_again() {
        let (port, requests) = serve(vec![ok(SAMPLE)]);
        let endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();
        let mut device = open_device(&endpoint, "nanoleaf").unwrap();
        requests.recv().unwrap();

        // v1 names the streaming address, so the test can listen on it
        device.protocol = Some(Protocol::V1);
        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let stream_port = receiver.local_addr().unwrap().port();
        let external_control = ok(&format!(
            r#"{{"streamControlIpAddr":"127.0.0.1","streamControlPort":{stream_port}}}"#
        ));
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let mut datagram = [0u8; 64];

        // Streaming is running ...
        let (port, requests) = serve(vec![external_control.clone()]);
        device.endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();
        device.set_colors(&colors).unwrap();
        assert!(requests.recv().unwrap().contains("extControl"));
        receiver.recv(&mut datagram).unwrap();

        // ... until an effect is selected
        let (port, requests) = serve(vec![
            "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n".to_string(),
            "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n".to_string(),
        ]);
        device.endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();
        let modes = device.modes();
        let settings = modes[1].settings(&ModeChoice::new("Sunset"));
        device.set_mode(1, &settings, &colors).unwrap();
        assert!(requests.recv().unwrap().ends_with(r#"{"select":"Sunset"}"#));
        requests.recv().unwrap();

        // The colours start external control again, which ends the effect,
        // and then stream
        let (port, requests) = serve(vec![external_control]);
        device.endpoint = Endpoint::new("127.0.0.1", port, "TOKEN123").unwrap();
        device.set_colors(&colors).unwrap();
        let put = requests.recv().unwrap();
        assert!(
            put.starts_with("PUT /api/v1/TOKEN123/effects HTTP/1.1\r\n"),
            "{put}"
        );
        assert!(put.contains(r#""animType":"extControl""#), "{put}");
        assert_eq!(receiver.recv(&mut datagram).unwrap(), 22);
    }

    #[test]
    fn unsupported_models_and_wrong_counts_are_errors() {
        let endpoint = Endpoint::new("127.0.0.1", 1, "T").unwrap();
        let mut device = NanoleafDevice {
            info: DeviceInfo {
                id: "nanoleaf:x".into(),
                name: "x".into(),
                vendor: "Nanoleaf".into(),
                kind: DeviceKind::Other,
                location: endpoint.location(),
                driver: "nanoleaf".into(),
                zones: vec![ZoneInfo::fixed("Nanoleaf Layout", 2)],
            },
            endpoint,
            model: "NL52".into(),
            protocol: None,
            panel_ids: vec![1, 2],
            modes: build_modes(&[]),
            effects: Vec::new(),
            socket: None,
        };

        assert!(matches!(
            device.set_colors(&[Rgb::BLACK; 2]),
            Err(Error::Unsupported(_))
        ));

        device.protocol = Some(Protocol::V2);
        assert!(matches!(
            device.set_colors(&[Rgb::BLACK]),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn imports_known_models_by_serial() {
        let controller = OpenRgbController {
            name: "Shapes 1A2B".into(),
            vendor: "Nanoleaf".into(),
            description: "NL42".into(),
            serial: "S123".into(),
            location: "10.0.0.2:16021".into(),
            colors: vec![Rgb::WHITE; 3],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller).unwrap();
        assert_eq!(config.id, "nanoleaf:S123");
        assert_eq!(config.colors.len(), 3);

        let other = OpenRgbController {
            description: "Some Light".into(),
            ..controller
        };
        assert_eq!(import_with(&other), None);
    }
}
