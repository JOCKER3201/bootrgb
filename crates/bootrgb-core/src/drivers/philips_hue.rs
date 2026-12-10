// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Philips Hue lights through the bridge's REST API (API v1 over HTTP).
//!
//! Ported from OpenRGB 1.1 `Controllers/PhilipsHueController` and the
//! bundled hueplusplus 1.2.0 (LGPL-3.0-or-later, https://github.com/enwi/
//! hueplusplus) that implements the light part of the protocol:
//! `PhilipsHueControllerDetect.cpp` (bridge from the settings, list of
//! lights, only lights with colour control), `PhilipsHueController.cpp`
//! (one single-LED zone "RGB Light" per light, black turns the light off),
//! hueplusplus `Light::setColorRGB` (sRGB to CIE xy with Hue's wide-gamut
//! matrix, gamut correction, brightness 0..254, transition time 0).
//!
//! # Configuration
//!
//! The bridges come from `philips_hue.json` next to the bootrgb
//! configuration: `/etc/bootrgb/philips_hue.json` first (readable by the
//! boot service), then `$XDG_CONFIG_HOME/bootrgb/philips_hue.json` (or
//! `~/.config/bootrgb/philips_hue.json`). The first readable file wins.
//! The layout is OpenRGB's `PhilipsHueDevices` settings section, so that
//! section can be copied over as it is, with or without the surrounding
//! `PhilipsHueDevices` key:
//!
//! ```json
//! {
//!   "bridges": [
//!     { "ip": "192.168.1.20", "mac": "001788aabbcc", "username": "aBcD..." }
//!   ]
//! }
//! ```
//!
//! An optional `"port"` number (default 80) selects another HTTP port.
//! `username` is the API key the bridge handed out when OpenRGB (or any
//! other Hue application) was paired with it. Pairing needs the link
//! button and creates a new API user on the bridge; bootrgb never does
//! that, so a bridge without a `username` is skipped with a message.
//! Unlike OpenRGB, every listed bridge is used, not only the first.
//!
//! A separate file, not the main configuration, keeps the API key out of
//! the file the GUI rewrites; the core `Config` does not preserve unknown
//! keys. See the integration notes for the preferred core-level hook.
//!
//! Ids are `hue:<light unique id>` (the Zigbee address, stable across
//! bridges and boots), or `hue:<bridge ip>:<light number>` for lights that
//! report none.
//!
//! # Detection
//!
//! `GET /api/<username>/lights` only. No state is changed. Lights of type
//! "Color light" or "Extended color light" are taken (hueplusplus gives
//! exactly these a colour strategy); everything else is skipped. A bridge
//! that cannot be reached or answers with an API error is logged and
//! skipped.
//!
//! # Colours
//!
//! `PUT /api/<username>/lights/<id>/state` with
//! `{"on":true,"bri":<1..254>,"xy":[x,y],"transitiontime":0}`, or
//! `{"on":false,"transitiontime":0}` for black (OpenRGB sends black once
//! and does not repeat it). hueplusplus leaves out "on" when the cached
//! light state is already on and skips unchanged fields; bootrgb has no
//! cached state and always sends the full command, which also switches a
//! light that is off back on.
//!
//! # Modes
//!
//! `RGBController_PhilipsHue` has the single mode "Direct" (value 0,
//! per-LED colours) and an empty `DeviceUpdateMode()`, so `set_mode` sends
//! the colour as `set_colors` does. The Entertainment device's second mode
//! "Disconnected" (and its mode switch that connects or disconnects the
//! DTLS stream) is not ported together with the Entertainment controller.
//!
//! # Not ported
//!
//! - Entertainment mode (`PhilipsHueEntertainmentController`,
//!   `RGBController_PhilipsHueEntertainment`, hueplusplus
//!   `EntertainmentMode`): it needs a DTLS 1.2 session with a pre-shared
//!   key (`TLS_PSK_WITH_AES_128_GCM_SHA256`) on UDP port 2100 plus the
//!   `clientkey`, and bootrgb has no TLS and no crypto code (the core has
//!   no dependencies). It is a streaming mode for effects; the REST path
//!   above sets static colours on the same lights.
//! - Bridge discovery (`BridgeFinder`, UPnP/N-UPnP): OpenRGB's detector
//!   has it commented out and only uses the configured bridge.
//! - Pairing and saving the username back to the settings.

use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::path::PathBuf;
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

/// Name of the settings file next to `config.json`.
pub const SETTINGS_FILE: &str = "philips_hue.json";

const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
const IO_TIMEOUT: Duration = Duration::from_secs(5);
const MAX_RESPONSE: usize = 4 * 1024 * 1024;

/// One bridge of the settings file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Bridge {
    pub ip: String,
    pub port: u16,
    pub mac: String,
    pub username: String,
}

fn bridge_from_value(value: &Value) -> Option<Bridge> {
    let text = |key: &str| {
        value
            .get(key)
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .to_string()
    };
    let port = value
        .get("port")
        .and_then(Value::as_f64)
        .filter(|port| *port >= 1.0 && *port <= 65_535.0 && port.fract() == 0.0)
        .map_or(80, |port| port as u16);

    Some(Bridge {
        ip: text("ip"),
        port,
        mac: text("mac"),
        username: text("username"),
    })
}

/// Reads the bridges of a settings file. Accepts the section itself
/// (`{"bridges": [...]}`) or OpenRGB's whole `OpenRGB.json` (the section
/// under `PhilipsHueDevices`).
pub fn parse_settings(text: &str) -> Result<Vec<Bridge>, Error> {
    let root = json::parse(text).map_err(Error::Config)?;
    let section = root.get("PhilipsHueDevices").unwrap_or(&root);

    let Some(list) = section.get("bridges") else {
        return Ok(Vec::new());
    };
    let list = list
        .as_array()
        .ok_or_else(|| Error::config("`bridges` must be a list"))?;

    Ok(list.iter().filter_map(bridge_from_value).collect())
}

/// The places the settings are read from, in order.
fn settings_paths() -> Vec<PathBuf> {
    let mut paths = vec![config::system_config_path().with_file_name(SETTINGS_FILE)];

    if let Some(user) = config::user_config_path() {
        paths.push(user.with_file_name(SETTINGS_FILE));
    }

    paths
}

/// Loads the bridges from the first settings file that can be read.
fn load_bridges(ctx: &mut DetectContext, paths: &[PathBuf]) -> Vec<Bridge> {
    for path in paths {
        match std::fs::read_to_string(path) {
            Ok(text) => {
                return match parse_settings(&text) {
                    Ok(bridges) => bridges,
                    Err(err) => {
                        ctx.log(format!("{}: {err}", path.display()));
                        Vec::new()
                    }
                };
            }
            Err(err) if err.kind() == io::ErrorKind::NotFound => {}
            Err(err) => ctx.log(format!("cannot read {}: {err}", path.display())),
        }
    }

    Vec::new()
}

/// True for strings that are safe in a URL path segment or a Host header.
fn is_token(text: &str, extra: &[char]) -> bool {
    !text.is_empty()
        && text
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_' || extra.contains(&c))
}

// ---------------------------------------------------------------- HTTP

/// A minimal HTTP/1.1 client for one bridge, one request per connection.
trait Http: Send {
    /// Sends a request to `path` and returns the body of a 2xx answer.
    fn request(&mut self, method: &str, path: &str, body: Option<&str>) -> Result<String, Error>;
}

struct TcpHttp {
    host: String,
    port: u16,
}

impl TcpHttp {
    fn new(bridge: &Bridge) -> Result<TcpHttp, Error> {
        if !is_token(&bridge.ip, &['.', ':', '[', ']']) {
            return Err(Error::config(format!(
                "`{}` is not a usable bridge address",
                bridge.ip
            )));
        }

        Ok(TcpHttp {
            host: bridge.ip.clone(),
            port: bridge.port,
        })
    }

    fn connect(&self) -> io::Result<TcpStream> {
        let host = self.host.trim_start_matches('[').trim_end_matches(']');
        let mut last = io::Error::new(io::ErrorKind::NotFound, "no address");

        for address in (host, self.port).to_socket_addrs()? {
            match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
                Ok(stream) => return Ok(stream),
                Err(err) => last = err,
            }
        }

        Err(last)
    }
}

impl Http for TcpHttp {
    fn request(&mut self, method: &str, path: &str, body: Option<&str>) -> Result<String, Error> {
        let context = format!("Hue bridge {}", self.host);
        let message = build_request(method, &self.host, self.port, path, body);

        let mut stream = self.connect().map_err(|err| Error::io(&context, err))?;
        stream.set_read_timeout(Some(IO_TIMEOUT))?;
        stream.set_write_timeout(Some(IO_TIMEOUT))?;
        stream
            .write_all(message.as_bytes())
            .map_err(|err| Error::io(&context, err))?;

        let mut raw = Vec::new();
        let mut limited = stream.take(MAX_RESPONSE as u64);
        limited
            .read_to_end(&mut raw)
            .map_err(|err| Error::io(&context, err))?;

        let (status, body) = parse_response(&raw)?;

        if !(200..300).contains(&status) {
            return Err(Error::protocol(format!("{context}: HTTP status {status}")));
        }

        String::from_utf8(body)
            .map_err(|_| Error::protocol(format!("{context}: answer is not UTF-8")))
    }
}

fn build_request(method: &str, host: &str, port: u16, path: &str, body: Option<&str>) -> String {
    let host_header = if port == 80 {
        host.to_string()
    } else {
        format!("{host}:{port}")
    };
    let mut message = format!(
        "{method} {path} HTTP/1.1\r\nHost: {host_header}\r\nAccept: application/json\r\nConnection: close\r\n"
    );

    if let Some(body) = body {
        message.push_str(&format!(
            "Content-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        ));
    } else {
        message.push_str("\r\n");
    }

    message
}

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}

/// Splits an HTTP response into its status code and (de-chunked) body.
fn parse_response(raw: &[u8]) -> Result<(u16, Vec<u8>), Error> {
    let bad = |what: &str| Error::protocol(format!("Hue bridge answer: {what}"));
    let split = find(raw, b"\r\n\r\n").ok_or_else(|| bad("no header end"))?;
    let head = String::from_utf8_lossy(&raw[..split]).into_owned();
    let body = &raw[split + 4..];

    let mut lines = head.split("\r\n");
    let status = lines
        .next()
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|code| code.parse::<u16>().ok())
        .ok_or_else(|| bad("no status line"))?;

    let mut chunked = false;
    let mut length = None;

    for line in lines {
        let Some((name, value)) = line.split_once(':') else {
            continue;
        };
        let value = value.trim();

        if name.eq_ignore_ascii_case("transfer-encoding") && value.eq_ignore_ascii_case("chunked") {
            chunked = true;
        } else if name.eq_ignore_ascii_case("content-length") {
            length = value.parse::<usize>().ok();
        }
    }

    if chunked {
        return Ok((status, dechunk(body).ok_or_else(|| bad("bad chunking"))?));
    }

    let body = match length {
        Some(length) if length <= body.len() => &body[..length],
        _ => body,
    };
    Ok((status, body.to_vec()))
}

fn dechunk(mut body: &[u8]) -> Option<Vec<u8>> {
    let mut out = Vec::new();

    loop {
        let line_end = find(body, b"\r\n")?;
        let size_text = String::from_utf8_lossy(&body[..line_end]);
        let size = usize::from_str_radix(size_text.split(';').next()?.trim(), 16).ok()?;
        body = &body[line_end + 2..];

        if size == 0 {
            return Some(out);
        }

        if body.len() < size + 2 {
            return None;
        }

        out.extend_from_slice(&body[..size]);
        body = &body[size + 2..];
    }
}

// --------------------------------------------------------------- colour

/// The corners of a light's colour gamut, CIE xy.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Gamut {
    red: (f32, f32),
    green: (f32, f32),
    blue: (f32, f32),
}

const GAMUT_A: Gamut = Gamut {
    red: (0.704, 0.296),
    green: (0.2151, 0.7106),
    blue: (0.138, 0.08),
};
const GAMUT_B: Gamut = Gamut {
    red: (0.675, 0.322),
    green: (0.409, 0.518),
    blue: (0.167, 0.04),
};
const GAMUT_C: Gamut = Gamut {
    red: (0.692, 0.308),
    green: (0.17, 0.7),
    blue: (0.153, 0.048),
};
/// hueplusplus `gamut::maxGamut`, used when the gamut is unknown.
const GAMUT_MAX: Gamut = Gamut {
    red: (1.0, 0.0),
    green: (0.0, 1.0),
    blue: (0.0, 0.0),
};

/// hueplusplus `LightFactory` model lists for bridges without
/// `capabilities`.
const GAMUT_A_MODELS: [&str; 9] = [
    "LST001", "LLC005", "LLC006", "LLC007", "LLC010", "LLC011", "LLC012", "LLC013", "LLC014",
];
const GAMUT_B_MODELS: [&str; 5] = ["LCT001", "LCT002", "LCT003", "LCT007", "LLM001"];
const GAMUT_C_MODELS: [&str; 10] = [
    "LCT010", "LCT011", "LCT012", "LCT014", "LCT015", "LCT016", "LLC020", "LST002", "LCA003",
    "LCB001",
];

/// `Light::getColorGamut` for a light object of the bridge.
fn gamut_of(light: &Value) -> Gamut {
    let control = light
        .get("capabilities")
        .and_then(|capabilities| capabilities.get("control"));

    if let Some(kind) = control
        .and_then(|control| control.get("colorgamuttype"))
        .and_then(Value::as_str)
    {
        return match kind {
            "A" => GAMUT_A,
            "B" => GAMUT_B,
            "C" => GAMUT_C,
            _ => control
                .and_then(|control| control.get("colorgamut"))
                .and_then(custom_gamut)
                .unwrap_or(GAMUT_MAX),
        };
    }

    let model = light.get("modelid").and_then(Value::as_str).unwrap_or("");

    if GAMUT_A_MODELS.contains(&model) {
        GAMUT_A
    } else if GAMUT_B_MODELS.contains(&model) {
        GAMUT_B
    } else if GAMUT_C_MODELS.contains(&model) {
        GAMUT_C
    } else {
        GAMUT_MAX
    }
}

fn custom_gamut(value: &Value) -> Option<Gamut> {
    let corners = value.as_array()?;

    if corners.len() != 3 {
        return None;
    }

    let point = |value: &Value| -> Option<(f32, f32)> {
        let pair = value.as_array()?;
        Some((
            pair.first()?.as_f64()? as f32,
            pair.get(1)?.as_f64()? as f32,
        ))
    };

    Some(Gamut {
        red: point(&corners[0])?,
        green: point(&corners[1])?,
        blue: point(&corners[2])?,
    })
}

type Xy = (f32, f32);

fn sign(p0: Xy, p1: Xy, p2: Xy) -> f32 {
    (p0.0 - p2.0) * (p1.1 - p2.1) - (p1.0 - p2.0) * (p0.1 - p2.1)
}

fn is_right_of(xy: Xy, p1: Xy, p2: Xy) -> bool {
    sign(xy, p1, p2) < 0.0
}

fn project_onto_line(xy: Xy, p1: Xy, p2: Xy) -> Xy {
    let ab_x = p2.0 - p1.0;
    let ab_y = p2.1 - p1.1;
    let len_squared = ab_x * ab_x + ab_y * ab_y;
    let dot = (xy.0 - p1.0) * ab_x + (xy.1 - p1.1) * ab_y;

    (
        p1.0 + ab_x * dot / len_squared,
        p1.1 + ab_y * dot / len_squared,
    )
}

impl Gamut {
    fn contains(&self, xy: Xy) -> bool {
        !is_right_of(xy, self.red, self.green)
            && !is_right_of(xy, self.green, self.blue)
            && !is_right_of(xy, self.blue, self.red)
    }

    /// The nearest point of the gamut (`ColorGamut::corrected`).
    fn corrected(&self, xy: Xy) -> Xy {
        if is_right_of(xy, self.red, self.green) {
            if is_right_of(xy, self.green, self.blue) {
                self.green
            } else if is_right_of(xy, self.blue, self.red) {
                self.red
            } else {
                project_onto_line(xy, self.red, self.green)
            }
        } else if is_right_of(xy, self.green, self.blue) {
            if is_right_of(xy, self.blue, self.red) {
                self.blue
            } else {
                project_onto_line(xy, self.green, self.blue)
            }
        } else if is_right_of(xy, self.blue, self.red) {
            project_onto_line(xy, self.blue, self.red)
        } else {
            xy
        }
    }
}

/// `RGB::toXY(gamut)`: the xy chromaticity and the brightness (the largest
/// channel, 0..1) of an sRGB colour.
fn rgb_to_xy(color: Rgb, gamut: &Gamut) -> (Xy, f32) {
    if color == Rgb::BLACK {
        return ((0.322_726_73, 0.329_022_9), 0.0);
    }

    let red = f32::from(color.r) / 255.0;
    let green = f32::from(color.g) / 255.0;
    let blue = f32::from(color.b) / 255.0;
    let linear = |value: f32| {
        if value > 0.04045 {
            ((value + 0.055) / 1.055).powf(2.4)
        } else {
            value / 12.92
        }
    };
    let (r, g, b) = (linear(red), linear(green), linear(blue));

    let x = r * 0.664_511 + g * 0.154_324 + b * 0.162_028;
    let y = r * 0.283_881 + g * 0.668_433 + b * 0.047_685;
    let z = r * 0.000_088 + g * 0.072_310 + b * 0.986_039;
    let sum = x + y + z;
    let mut xy = (x / sum, y / sum);

    if !gamut.contains(xy) {
        xy = gamut.corrected(xy);
    }

    (xy, red.max(green).max(blue))
}

/// The JSON body of the state command for `color`.
fn state_body(color: Rgb, gamut: &Gamut) -> String {
    let (xy, brightness) = rgb_to_xy(color, gamut);
    let bri = (brightness * 254.0).round().clamp(0.0, 254.0) as u32;

    if bri == 0 {
        return r#"{"on":false,"transitiontime":0}"#.to_string();
    }

    format!(
        r#"{{"on":true,"bri":{bri},"xy":[{:.4},{:.4}],"transitiontime":0}}"#,
        xy.0.clamp(0.0, 1.0),
        xy.1.clamp(0.0, 1.0)
    )
}

// ------------------------------------------------------------ Hue API

/// A colour light as the bridge describes it.
#[derive(Clone, Debug, PartialEq)]
struct Light {
    /// The bridge's light number (key in `/lights`).
    number: String,
    manufacturer: String,
    model_id: String,
    unique_id: String,
    gamut: Gamut,
}

/// An API error of the bridge, if `value` is the `[{"error": ...}]` reply.
fn api_error(value: &Value) -> Option<String> {
    let items = value.as_array()?;

    for item in items {
        if let Some(error) = item.get("error") {
            let description = error
                .get("description")
                .and_then(Value::as_str)
                .unwrap_or("unknown error");
            return Some(description.to_string());
        }
    }

    None
}

/// Whether a bridge light type has colour control (hueplusplus gives the
/// "color light" and "extended color light" types a colour strategy).
fn has_colour_control(kind: &str) -> bool {
    let kind = kind.to_ascii_lowercase();
    kind == "color light" || kind == "extended color light"
}

fn parse_lights(body: &str) -> Result<Vec<Light>, Error> {
    let root = json::parse(body).map_err(|err| Error::protocol(format!("Hue lights: {err}")))?;

    if let Some(description) = api_error(&root) {
        return Err(Error::protocol(format!("Hue bridge: {description}")));
    }

    let members = root
        .as_object()
        .ok_or_else(|| Error::protocol("Hue lights: not an object"))?;
    let mut lights = Vec::new();

    for (number, light) in members {
        let text = |key: &str| {
            light
                .get(key)
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string()
        };

        if !has_colour_control(&text("type")) || !is_token(number, &[]) {
            continue;
        }

        lights.push(Light {
            number: number.clone(),
            manufacturer: text("manufacturername"),
            model_id: text("modelid"),
            unique_id: text("uniqueid"),
            gamut: gamut_of(light),
        });
    }

    Ok(lights)
}

fn fetch_lights(http: &mut dyn Http, username: &str) -> Result<Vec<Light>, Error> {
    parse_lights(&http.request("GET", &format!("/api/{username}/lights"), None)?)
}

fn check_put_reply(body: &str) -> Result<(), Error> {
    let reply = json::parse(body).map_err(|err| Error::protocol(format!("Hue reply: {err}")))?;

    match api_error(&reply) {
        Some(description) => Err(Error::protocol(format!("Hue bridge: {description}"))),
        None => Ok(()),
    }
}

struct HueLight<H: Http> {
    info: DeviceInfo,
    http: H,
    username: String,
    number: String,
    gamut: Gamut,
}

impl<H: Http> Device for HueLight<H> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{}: expected 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let path = format!("/api/{}/lights/{}/state", self.username, self.number);
        let body = state_body(*color, &self.gamut);
        check_put_reply(&self.http.request("PUT", &path, Some(&body))?)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            ))),
        }
    }
}

fn build_info(bridge: &Bridge, light: &Light) -> DeviceInfo {
    let id = if light.unique_id.is_empty() {
        format!("hue:{}:{}", bridge.ip, light.number)
    } else {
        format!("hue:{}", light.unique_id)
    };
    let vendor = if light.manufacturer.is_empty() {
        "Philips".to_string()
    } else {
        light.manufacturer.clone()
    };

    DeviceInfo {
        id,
        name: format!("{} {}", light.manufacturer, light.model_id)
            .trim()
            .to_string(),
        vendor,
        kind: DeviceKind::Other,
        location: format!("IP: {}", bridge.ip),
        driver: "philips_hue".to_string(),
        zones: vec![ZoneInfo::fixed("RGB Light", 1)],
    }
}

struct PhilipsHueDriver {
    /// Settings files to try; empty means the standard places.
    paths: Vec<PathBuf>,
}

impl Driver for PhilipsHueDriver {
    fn name(&self) -> &'static str {
        "philips_hue"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let paths = if self.paths.is_empty() {
            settings_paths()
        } else {
            self.paths.clone()
        };
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for bridge in load_bridges(ctx, &paths) {
            if bridge.ip.is_empty() {
                ctx.log("a bridge has no `ip`, skipped");
                continue;
            }

            if !is_token(&bridge.username, &[]) {
                ctx.log(format!(
                    "bridge {}: no usable `username` (pair it with OpenRGB first), skipped",
                    bridge.ip
                ));
                continue;
            }

            let mut http = match TcpHttp::new(&bridge) {
                Ok(http) => http,
                Err(err) => {
                    ctx.log(err.to_string());
                    continue;
                }
            };

            let lights = match fetch_lights(&mut http, &bridge.username) {
                Ok(lights) => lights,
                Err(err) => {
                    ctx.log(format!("bridge {}: {err}", bridge.ip));
                    continue;
                }
            };

            for light in lights {
                let info = build_info(&bridge, &light);

                if !ctx.claim(format!("hue-bridge:{}:{}", bridge.ip, light.number)) {
                    continue;
                }

                ctx.log(format!("bridge {}: {} ({})", bridge.ip, info.name, info.id));

                let http = match TcpHttp::new(&bridge) {
                    Ok(http) => http,
                    Err(err) => {
                        ctx.log(err.to_string());
                        break;
                    }
                };

                devices.push(Box::new(HueLight {
                    info,
                    http,
                    username: bridge.username.clone(),
                    number: light.number,
                    gamut: light.gamut,
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != "Philips Hue Device" || controller.serial.is_empty() {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("hue:{}", controller.serial),
            controller.name.trim(),
            colors.into_iter().take(1).collect(),
        ))
    }
}

/// The drivers of this module.
pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PhilipsHueDriver { paths: Vec::new() })]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::collections::VecDeque;
    use std::net::TcpListener;
    use std::sync::{Arc, Mutex};
    use std::thread;

    type Request = (String, String, Option<String>);

    #[derive(Clone, Default)]
    struct Fake {
        requests: Arc<Mutex<Vec<Request>>>,
        replies: Arc<Mutex<VecDeque<Result<String, String>>>>,
    }

    impl Http for Fake {
        fn request(
            &mut self,
            method: &str,
            path: &str,
            body: Option<&str>,
        ) -> Result<String, Error> {
            self.requests.lock().unwrap().push((
                method.to_string(),
                path.to_string(),
                body.map(str::to_string),
            ));
            self.replies
                .lock()
                .unwrap()
                .pop_front()
                .unwrap_or(Ok("[{\"success\":{}}]".to_string()))
                .map_err(Error::protocol)
        }
    }

    const LIGHTS: &str = r#"{
        "1": {"type": "Extended color light", "modelid": "LCT015",
              "manufacturername": "Signify Netherlands B.V.", "uniqueid": "00:17:88:01:00:bd:c4:1b-0b",
              "swversion": "1.46", "capabilities": {"control": {"colorgamuttype": "C"}}},
        "2": {"type": "Dimmable light", "modelid": "LWB010", "manufacturername": "Philips",
              "uniqueid": "00:17:88:01:00:aa:aa:aa-0b"},
        "3": {"type": "Color light", "modelid": "LST001", "manufacturername": "Philips",
              "uniqueid": ""},
        "4": {"type": "Extended color light", "modelid": "ODD", "manufacturername": "Acme",
              "uniqueid": "aa:bb-01",
              "capabilities": {"control": {"colorgamuttype": "Other",
                  "colorgamut": [[0.7, 0.3], [0.2, 0.7], [0.15, 0.05]]}}},
        "5": {"type": "Color temperature light", "modelid": "LTW001"}
    }"#;

    fn bridge() -> Bridge {
        Bridge {
            ip: "192.168.1.20".to_string(),
            port: 80,
            mac: String::new(),
            username: "user123".to_string(),
        }
    }

    #[test]
    fn settings_formats() {
        let own = r#"{"bridges":[{"ip":"10.0.0.2","mac":"aa","username":"k","clientkey":"c"}]}"#;
        let bridges = parse_settings(own).unwrap();
        assert_eq!(bridges.len(), 1);
        assert_eq!(bridges[0].ip, "10.0.0.2");
        assert_eq!(bridges[0].port, 80);
        assert_eq!(bridges[0].username, "k");

        let openrgb =
            r#"{"Plugins":{},"PhilipsHueDevices":{"bridges":[{"ip":"10.0.0.3","port":8080}]}}"#;
        let bridges = parse_settings(openrgb).unwrap();
        assert_eq!(bridges[0].port, 8080);
        assert_eq!(bridges[0].username, "");

        assert!(parse_settings("{}").unwrap().is_empty());
        assert!(parse_settings(r#"{"bridges": 3}"#).is_err());
        assert!(parse_settings("nonsense").is_err());
    }

    #[test]
    fn token_checks() {
        assert!(is_token("aBc-1_2", &[]));
        assert!(!is_token("a/b", &[]));
        assert!(!is_token("", &[]));
        assert!(!is_token("a b", &[]));
        assert!(is_token("192.168.1.2", &['.', ':']));
        assert!(!is_token("1.2\r\nX: y", &['.', ':']));
    }

    #[test]
    fn parses_the_light_list() {
        let lights = parse_lights(LIGHTS).unwrap();
        let numbers: Vec<&str> = lights.iter().map(|light| light.number.as_str()).collect();
        assert_eq!(numbers, ["1", "3", "4"]);
        assert_eq!(lights[0].gamut, GAMUT_C);
        assert_eq!(lights[0].model_id, "LCT015");
        // No capabilities: the model list decides
        assert_eq!(lights[1].gamut, GAMUT_A);
        assert_eq!(
            lights[2].gamut,
            Gamut {
                red: (0.7, 0.3),
                green: (0.2, 0.7),
                blue: (0.15, 0.05)
            }
        );

        let error = r#"[{"error":{"type":1,"address":"/","description":"unauthorized user"}}]"#;
        let err = parse_lights(error).unwrap_err().to_string();
        assert!(err.contains("unauthorized user"), "{err}");
        assert!(parse_lights("[]").is_err());
    }

    #[test]
    fn gamut_fallbacks() {
        let value = json::parse(r#"{"modelid":"LCT001"}"#).unwrap();
        assert_eq!(gamut_of(&value), GAMUT_B);
        let value = json::parse(r#"{"modelid":"UNKNOWN"}"#).unwrap();
        assert_eq!(gamut_of(&value), GAMUT_MAX);
        let value =
            json::parse(r#"{"capabilities":{"control":{"colorgamuttype":"Other"}}}"#).unwrap();
        assert_eq!(gamut_of(&value), GAMUT_MAX);
    }

    #[test]
    fn colour_conversion() {
        // White is inside every gamut; brightness 1.0
        let (xy, brightness) = rgb_to_xy(Rgb::WHITE, &GAMUT_C);
        assert!((xy.0 - 0.3227).abs() < 0.001, "{xy:?}");
        assert!((xy.1 - 0.3290).abs() < 0.001, "{xy:?}");
        assert_eq!(brightness, 1.0);

        // Red is clipped to the red corner of the gamut
        let (xy, _) = rgb_to_xy(Rgb::new(255, 0, 0), &GAMUT_C);
        assert!(
            (xy.0 - 0.692).abs() < 0.01 && (xy.1 - 0.308).abs() < 0.01,
            "{xy:?}"
        );

        // Brightness is the largest channel, not the average
        let (_, brightness) = rgb_to_xy(Rgb::new(0, 128, 0), &GAMUT_C);
        assert!((brightness - 128.0 / 255.0).abs() < 1e-6);

        assert_eq!(rgb_to_xy(Rgb::BLACK, &GAMUT_C).1, 0.0);
        assert!(GAMUT_C.contains((0.3, 0.3)));
        assert!(!GAMUT_C.contains((0.9, 0.05)));
    }

    #[test]
    fn gamut_correction_matches_hueplusplus() {
        // Inside stays untouched
        assert_eq!(GAMUT_B.corrected((0.4, 0.4)), (0.4, 0.4));
        // Far outside next to a corner: the corner
        assert_eq!(GAMUT_B.corrected((0.0, 1.0)), GAMUT_B.green);
        // Outside one edge only: projected onto the (infinite) edge line,
        // which is what hueplusplus does too
        let point = (0.0, 0.0);
        assert_eq!(
            GAMUT_B.corrected(point),
            project_onto_line(point, GAMUT_B.green, GAMUT_B.blue)
        );
        let point = (0.5, 0.65);
        assert!(!GAMUT_C.contains(point));
        assert_eq!(
            GAMUT_C.corrected(point),
            project_onto_line(point, GAMUT_C.red, GAMUT_C.green)
        );
    }

    #[test]
    fn state_bodies() {
        assert_eq!(
            state_body(Rgb::BLACK, &GAMUT_C),
            r#"{"on":false,"transitiontime":0}"#
        );
        let body = state_body(Rgb::WHITE, &GAMUT_C);
        assert_eq!(
            body,
            r#"{"on":true,"bri":254,"xy":[0.3227,0.3290],"transitiontime":0}"#
        );
        let value = json::parse(&state_body(Rgb::new(10, 0, 0), &GAMUT_C)).unwrap();
        assert_eq!(value.get("on").and_then(Value::as_bool), Some(true));
        assert_eq!(value.get("bri").and_then(Value::as_f64), Some(10.0));
        // The faintest colour is not black
        let value = json::parse(&state_body(Rgb::new(0, 0, 1), &GAMUT_C)).unwrap();
        assert_eq!(value.get("bri").and_then(Value::as_f64), Some(1.0));
    }

    #[test]
    fn device_info_and_commands() {
        let lights = parse_lights(LIGHTS).unwrap();
        let info = build_info(&bridge(), &lights[0]);
        assert_eq!(info.id, "hue:00:17:88:01:00:bd:c4:1b-0b");
        assert_eq!(info.name, "Signify Netherlands B.V. LCT015");
        assert_eq!(info.location, "IP: 192.168.1.20");
        assert_eq!(info.led_count(), 1);
        let no_unique = build_info(&bridge(), &lights[1]);
        assert_eq!(no_unique.id, "hue:192.168.1.20:3");

        let fake = Fake::default();
        let mut light = HueLight {
            info,
            http: fake.clone(),
            username: "user123".to_string(),
            number: "1".to_string(),
            gamut: GAMUT_C,
        };
        assert!(light.set_colors(&[]).is_err());
        light.set_colors(&[Rgb::WHITE]).unwrap();
        light.set_colors(&[Rgb::BLACK]).unwrap();

        let requests = fake.requests.lock().unwrap();
        assert_eq!(requests.len(), 2);
        assert_eq!(requests[0].0, "PUT");
        assert_eq!(requests[0].1, "/api/user123/lights/1/state");
        assert!(requests[0].2.as_deref().unwrap().contains("\"bri\":254"));
        assert_eq!(
            requests[1].2.as_deref(),
            Some(r#"{"on":false,"transitiontime":0}"#)
        );
        drop(requests);

        fake.replies.lock().unwrap().push_back(Ok(
            r#"[{"error":{"type":201,"description":"parameter not modifiable"}}]"#.into(),
        ));
        let err = light.set_colors(&[Rgb::WHITE]).unwrap_err().to_string();
        assert!(err.contains("parameter not modifiable"), "{err}");
    }

    #[test]
    fn direct_is_the_only_mode() {
        let lights = parse_lights(LIGHTS).unwrap();
        let fake = Fake::default();
        let mut light = HueLight {
            info: build_info(&bridge(), &lights[0]),
            http: fake.clone(),
            username: "user123".to_string(),
            number: "1".to_string(),
            gamut: GAMUT_C,
        };

        let modes = light.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);

        let settings = modes[0].defaults.clone();
        light.set_mode(0, &settings, &[Rgb::WHITE]).unwrap();
        light.set_colors(&[Rgb::WHITE]).unwrap();
        assert!(light.set_mode(1, &settings, &[Rgb::WHITE]).is_err());

        let requests = fake.requests.lock().unwrap();
        assert_eq!(requests.len(), 2);
        assert_eq!(requests[0], requests[1]);
    }

    #[test]
    fn fetches_lights_with_the_username_in_the_path() {
        let mut fake = Fake::default();
        fake.replies
            .lock()
            .unwrap()
            .push_back(Ok(LIGHTS.to_string()));
        let lights = fetch_lights(&mut fake, "user123").unwrap();
        assert_eq!(lights.len(), 3);
        let requests = fake.requests.lock().unwrap();
        assert_eq!(requests[0].0, "GET");
        assert_eq!(requests[0].1, "/api/user123/lights");
        assert!(requests[0].2.is_none());
    }

    #[test]
    fn http_messages() {
        let get = build_request("GET", "10.0.0.2", 80, "/api/x/lights", None);
        assert_eq!(
            get,
            "GET /api/x/lights HTTP/1.1\r\nHost: 10.0.0.2\r\nAccept: application/json\r\nConnection: close\r\n\r\n"
        );
        let put = build_request("PUT", "10.0.0.2", 8080, "/p", Some("{}"));
        assert!(put.contains("Host: 10.0.0.2:8080\r\n"));
        assert!(put.ends_with("Content-Length: 2\r\n\r\n{}"));

        let plain = b"HTTP/1.1 200 OK\r\nContent-Length: 4\r\n\r\nbodyEXTRA";
        assert_eq!(parse_response(plain).unwrap(), (200, b"body".to_vec()));
        let chunked =
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n4\r\nbody\r\n3;x=y\r\nabc\r\n0\r\n\r\n";
        assert_eq!(parse_response(chunked).unwrap(), (200, b"bodyabc".to_vec()));
        let missing = b"HTTP/1.0 404 Not Found\r\n\r\nno";
        assert_eq!(parse_response(missing).unwrap().0, 404);
        assert!(parse_response(b"garbage").is_err());
        assert!(
            parse_response(b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nzz\r\n").is_err()
        );
    }

    #[test]
    fn tcp_client_talks_to_a_local_server() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();

        let server = thread::spawn(move || {
            let mut seen = String::new();

            for answer in [
                "HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n[]",
                "HTTP/1.1 503 X\r\n\r\n",
            ] {
                let (mut stream, _) = listener.accept().unwrap();
                let mut buffer = [0u8; 2048];
                let length = stream.read(&mut buffer).unwrap();
                seen.push_str(&String::from_utf8_lossy(&buffer[..length]));
                stream.write_all(answer.as_bytes()).unwrap();
            }

            seen
        });

        let mut http = TcpHttp::new(&Bridge {
            ip: "127.0.0.1".to_string(),
            port,
            mac: String::new(),
            username: "u".to_string(),
        })
        .unwrap();
        assert_eq!(http.request("GET", "/api/u/lights", None).unwrap(), "[]");
        assert!(http.request("GET", "/api/u/lights", None).is_err());

        let seen = server.join().unwrap();
        assert!(seen.starts_with("GET /api/u/lights HTTP/1.1\r\n"));

        assert!(TcpHttp::new(&Bridge {
            ip: "bad host".to_string(),
            port: 80,
            mac: String::new(),
            username: "u".to_string()
        })
        .is_err());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let driver = PhilipsHueDriver { paths: Vec::new() };
        let controller = OpenRgbController {
            name: "Signify Netherlands B.V. LCT015".to_string(),
            vendor: String::new(),
            description: "Philips Hue Device".to_string(),
            serial: "00:17:88:01:00:bd:c4:1b-0b".to_string(),
            location: "IP: 192.168.1.20".to_string(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = driver.import_openrgb(&controller).unwrap();
        assert_eq!(config.id, "hue:00:17:88:01:00:bd:c4:1b-0b");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);

        let mut other = controller.clone();
        other.description = "Philips Hue Entertainment Mode Device".to_string();
        assert!(driver.import_openrgb(&other).is_none());
    }

    #[test]
    fn detection_without_settings_finds_nothing() {
        let mut ctx =
            DetectContext::with_parts(Vec::new(), Vec::new(), crate::dmi::DmiInfo::default(), true);
        let driver = PhilipsHueDriver {
            paths: vec![PathBuf::from("/nonexistent/bootrgb/philips_hue.json")],
        };
        assert!(driver.detect(&mut ctx).is_empty());
        assert!(ctx.messages().is_empty());
    }
}
