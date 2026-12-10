// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Elgato Key Light over the network.
//!
//! Ported from OpenRGB's `ElgatoKeyLightController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! colour-to-light mapping and the `PUT /elgato/lights` request on TCP port
//! 9123.
//!
//! The lights are not discoverable; OpenRGB reads them from its
//! `ElgatoKeyLightDevices` setting. bootrgb reads them from the `endpoints`
//! object of its configuration file (see [`parse_endpoints`]):
//!
//! ```json
//! { "version": 1,
//!   "endpoints": { "elgato_keylight": [ { "ip": "192.168.1.20" },
//!                                       { "ip": "keylight.lan", "port": 9123 } ] } }
//! ```
//!
//! Detection performs no network I/O (like OpenRGB, which connects only when
//! a colour is set): every configured endpoint becomes a device with the id
//! `net:elgato_keylight:<host>:<port>`. The core does not carry `endpoints`
//! yet (proposed: `Config` keeps the object when saving and
//! `DetectContext` hands a driver its list), so the driver reads the files
//! itself. The system configuration
//! (`/etc/bootrgb/config.json`) is read first, the user configuration when
//! the system one lists no Key Light.
//!
//! The light has one colour. As in OpenRGB the hue picks a colour
//! temperature (0-60 degrees 2900 K, 61-120 4000 K, 121-180 5000 K, 181-240
//! 6000 K, anything else and grey 7000 K) and the HSV value the brightness.
//! Two deliberate differences, because the light's API takes mireds
//! (143-344) and percent (3-100): the Kelvin value is sent as
//! `1 000 000 / K`, the brightness is scaled from 0-255 to percent, and
//! black switches the light off (`"on": 0`). The request is exactly
//! `Content-Length` bytes long, with a `Host` header (OpenRGB appends
//! padding bytes and omits it). The response status must be 2xx.
//!
//! Lighting modes: OpenRGB's controller has the single mode "Static" (value
//! 0) and an empty `DeviceUpdateMode()`, so [`Device::modes`] lists just
//! that one and selecting it sends the colour like [`Device::set_colors`].
//! OpenRGB flags the mode `MODE_FLAG_HAS_MODE_SPECIFIC_COLOR` but starts it
//! in `MODE_COLORS_PER_LED` with `colors_min = colors_max = 0`; the mode
//! has no colours of its own and takes the light's colour, so it is listed
//! with the per-LED colour flag instead (consistent, nothing to edit).

use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DEFAULT_PORT: u16 = 9123;
const NAME: &str = "Elgato KeyLight";
const TIMEOUT: Duration = Duration::from_secs(3);

/// Brightness limits of the light's API, percent.
const BRIGHTNESS_MIN: u32 = 3;
const BRIGHTNESS_MAX: u32 = 100;

/// A configured light.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Endpoint {
    pub host: String,
    pub port: u16,
}

impl Endpoint {
    fn id(&self) -> String {
        format!("net:elgato_keylight:{}:{}", self.host, self.port)
    }
}

/// Reads the Key Light endpoints from a parsed configuration:
/// `endpoints.elgato_keylight` is a list of objects with `ip` (or `host`)
/// and an optional `port`; a plain string is a host with the default port.
/// Malformed entries are skipped, repeated ones counted once.
pub fn parse_endpoints(root: &Value) -> Vec<Endpoint> {
    let Some(list) = root
        .get("endpoints")
        .and_then(|endpoints| endpoints.get("elgato_keylight"))
        .and_then(Value::as_array)
    else {
        return Vec::new();
    };

    let mut found: Vec<Endpoint> = Vec::new();

    for item in list {
        let endpoint = match item {
            Value::String(host) => Some((host.as_str(), None)),
            Value::Object(_) => item
                .get("ip")
                .or_else(|| item.get("host"))
                .and_then(Value::as_str)
                .map(|host| (host, item.get("port").and_then(Value::as_f64))),
            _ => None,
        };

        let Some((host, port)) = endpoint else {
            continue;
        };

        let port = match port {
            None => DEFAULT_PORT,
            Some(port) if (1.0..=65_535.0).contains(&port) && port.fract() == 0.0 => port as u16,
            Some(_) => continue,
        };

        let host = host.trim();

        if host.is_empty() || host.contains(char::is_whitespace) || host.contains('/') {
            continue;
        }

        let endpoint = Endpoint {
            host: host.to_string(),
            port,
        };

        if !found.contains(&endpoint) {
            found.push(endpoint);
        }
    }

    found
}

/// The Key Light endpoints of the system configuration, else those of the
/// user configuration, and a message for a file that could not be used.
/// Until the core hands the endpoints to drivers (see the module header)
/// this is the only place that reads them.
fn configured_endpoints() -> (Vec<Endpoint>, Vec<String>) {
    let paths = [
        Some(config::system_config_path()),
        config::user_config_path(),
    ];
    let mut problems = Vec::new();

    for path in paths.into_iter().flatten() {
        let text = match std::fs::read_to_string(&path) {
            Ok(text) => text,
            Err(err) if err.kind() == io::ErrorKind::NotFound => continue,
            Err(err) => {
                problems.push(format!("{}: {err}", path.display()));
                continue;
            }
        };

        match json::parse(&text) {
            Ok(root) => {
                let endpoints = parse_endpoints(&root);

                if !endpoints.is_empty() {
                    return (endpoints, problems);
                }
            }
            Err(err) => problems.push(format!("{}: {err}", path.display())),
        }
    }

    (Vec::new(), problems)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ElgatoKeyLight)]
}

/// OpenRGB `rgb2hsv`: hue in degrees (`None` for greys, OpenRGB stores -1
/// in an unsigned field) and the value (the largest component).
fn hue_and_value(color: Rgb) -> (Option<u32>, u8) {
    let (r, g, b) = (i32::from(color.r), i32::from(color.g), i32::from(color.b));
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let delta = max - min;

    if delta == 0 {
        return (None, max as u8);
    }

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

    (Some(hue as u32), max as u8)
}

/// OpenRGB `HSVToK`: the colour temperature in Kelvin for a hue.
fn kelvin_for_hue(hue: Option<u32>) -> u32 {
    match hue {
        Some(0..=60) => 2900,
        Some(61..=120) => 4000,
        Some(121..=180) => 5000,
        Some(181..=240) => 6000,
        _ => 7000,
    }
}

/// What to tell the light.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Setting {
    Off,
    On { mireds: u32, brightness: u32 },
}

fn setting_for(color: Rgb) -> Setting {
    let (hue, value) = hue_and_value(color);

    if value == 0 {
        return Setting::Off;
    }

    let brightness = (u32::from(value) * 100 + 127) / 255;

    Setting::On {
        mireds: 1_000_000 / kelvin_for_hue(hue),
        brightness: brightness.clamp(BRIGHTNESS_MIN, BRIGHTNESS_MAX),
    }
}

fn request_body(setting: Setting) -> String {
    match setting {
        Setting::Off => r#"{"numberOfLights":1,"lights":[{"on":0}]}"#.to_string(),
        Setting::On { mireds, brightness } => format!(
            r#"{{"numberOfLights":1,"lights":[{{"on":1,"temperature":{mireds},"brightness":{brightness}}}]}}"#
        ),
    }
}

fn request(endpoint: &Endpoint, body: &str) -> String {
    format!(
        "PUT /elgato/lights HTTP/1.1\r\nHost: {}:{}\r\nContent-Type: application/json\r\n\
         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        endpoint.host,
        endpoint.port,
        body.len()
    )
}

/// The status code of an HTTP response head.
fn parse_status(response: &[u8]) -> Option<u16> {
    let line = response.split(|&byte| byte == b'\n').next()?;
    let line = std::str::from_utf8(line).ok()?;
    let mut parts = line.split_whitespace();

    if !parts.next()?.starts_with("HTTP/") {
        return None;
    }

    parts.next()?.parse().ok()
}

fn send(endpoint: &Endpoint, body: &str) -> Result<(), Error> {
    let context = format!(
        "talking to the Key Light at {}:{}",
        endpoint.host, endpoint.port
    );
    let addresses = (endpoint.host.as_str(), endpoint.port)
        .to_socket_addrs()
        .map_err(|err| Error::io(context.clone(), err))?;

    let mut last = io::Error::new(io::ErrorKind::NotFound, "no address");
    let mut stream = None;

    for address in addresses {
        match TcpStream::connect_timeout(&address, TIMEOUT) {
            Ok(connected) => {
                stream = Some(connected);
                break;
            }
            Err(err) => last = err,
        }
    }

    let mut stream = stream.ok_or_else(|| Error::io(context.clone(), last))?;
    let io_error = |err| Error::io(context.clone(), err);

    stream.set_read_timeout(Some(TIMEOUT)).map_err(io_error)?;
    stream.set_write_timeout(Some(TIMEOUT)).map_err(io_error)?;
    stream
        .write_all(request(endpoint, body).as_bytes())
        .map_err(io_error)?;

    let mut response = Vec::new();

    // The light closes the connection after the response
    match (&stream).take(4096).read_to_end(&mut response) {
        Ok(_) => {}
        Err(err)
            if matches!(
                err.kind(),
                io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
            ) && !response.is_empty() => {}
        Err(err) => return Err(io_error(err)),
    }

    match parse_status(&response) {
        Some(200..=299) => Ok(()),
        Some(status) => Err(Error::protocol(format!(
            "the Key Light at {}:{} answered HTTP {status}",
            endpoint.host, endpoint.port
        ))),
        None => Err(Error::protocol(format!(
            "the Key Light at {}:{} sent no valid HTTP response",
            endpoint.host, endpoint.port
        ))),
    }
}

struct ElgatoKeyLight;

impl Driver for ElgatoKeyLight {
    fn name(&self) -> &'static str {
        "elgato_keylight"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let (endpoints, problems) = configured_endpoints();

        for problem in problems {
            ctx.log(format!("cannot read the endpoints: {problem}"));
        }

        endpoints
            .into_iter()
            .filter(|endpoint| ctx.claim(format!("net:{}:{}", endpoint.host, endpoint.port)))
            .map(|endpoint| {
                let info = DeviceInfo {
                    id: endpoint.id(),
                    name: NAME.to_string(),
                    vendor: "Elgato".to_string(),
                    kind: DeviceKind::Other,
                    location: format!("IP: {}", endpoint.host),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Keylight", 1)],
                };

                Box::new(KeyLight { info, endpoint }) as Box<dyn Device>
            })
            .collect()
    }

    /// OpenRGB's location is `IP: <host>`; the port is the default one.
    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let host = controller.location.strip_prefix("IP: ")?.trim();
        let colors = controller.effective_colors();

        if host.is_empty() || colors.is_empty() {
            return None;
        }

        let endpoint = Endpoint {
            host: host.to_string(),
            port: DEFAULT_PORT,
        };

        Some(DeviceConfig::new(endpoint.id(), NAME, colors))
    }
}

struct KeyLight {
    info: DeviceInfo,
    endpoint: Endpoint,
}

impl Device for KeyLight {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes one colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        send(&self.endpoint, &request_body(setting_for(*color)))
    }

    /// OpenRGB: "Static" only.
    fn modes(&self) -> Vec<ModeInfo> {
        static_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match static_modes().get(index) {
            Some(_) => self.set_colors(colors),
            None => Err(Error::unsupported("no such mode")),
        }
    }
}

fn static_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Static", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::net::TcpListener;
    use std::thread;

    #[test]
    fn hue_follows_openrgb_rgb2hsv() {
        assert_eq!(hue_and_value(Rgb::new(255, 0, 0)), (Some(0), 255));
        assert_eq!(hue_and_value(Rgb::new(255, 255, 0)), (Some(60), 255));
        assert_eq!(hue_and_value(Rgb::new(0, 255, 0)), (Some(120), 255));
        assert_eq!(hue_and_value(Rgb::new(0, 255, 255)), (Some(180), 255));
        assert_eq!(hue_and_value(Rgb::new(0, 0, 255)), (Some(240), 255));
        assert_eq!(hue_and_value(Rgb::new(255, 0, 255)), (Some(300), 255));
        // Red with a little blue wraps below zero
        assert_eq!(hue_and_value(Rgb::new(255, 0, 51)), (Some(348), 255));
        assert_eq!(hue_and_value(Rgb::new(80, 80, 80)), (None, 80));
        assert_eq!(hue_and_value(Rgb::BLACK), (None, 0));
    }

    #[test]
    fn temperature_table() {
        assert_eq!(kelvin_for_hue(Some(0)), 2900);
        assert_eq!(kelvin_for_hue(Some(60)), 2900);
        assert_eq!(kelvin_for_hue(Some(61)), 4000);
        assert_eq!(kelvin_for_hue(Some(120)), 4000);
        assert_eq!(kelvin_for_hue(Some(121)), 5000);
        assert_eq!(kelvin_for_hue(Some(180)), 5000);
        assert_eq!(kelvin_for_hue(Some(181)), 6000);
        assert_eq!(kelvin_for_hue(Some(240)), 6000);
        assert_eq!(kelvin_for_hue(Some(241)), 7000);
        assert_eq!(kelvin_for_hue(None), 7000);
    }

    #[test]
    fn settings() {
        assert_eq!(setting_for(Rgb::BLACK), Setting::Off);
        assert_eq!(
            setting_for(Rgb::new(255, 0, 0)),
            Setting::On {
                mireds: 344,
                brightness: 100
            }
        );
        assert_eq!(
            setting_for(Rgb::WHITE),
            Setting::On {
                mireds: 142,
                brightness: 100
            }
        );
        // Dim colours stay inside the light's 3-100 range
        assert_eq!(
            setting_for(Rgb::new(0, 0, 1)),
            Setting::On {
                mireds: 166,
                brightness: 3
            }
        );
        assert_eq!(
            setting_for(Rgb::new(0, 128, 0)),
            Setting::On {
                mireds: 250,
                brightness: 50
            }
        );
    }

    #[test]
    fn request_format() {
        let endpoint = Endpoint {
            host: "192.168.1.20".into(),
            port: 9123,
        };
        let body = request_body(Setting::On {
            mireds: 250,
            brightness: 50,
        });
        assert_eq!(
            body,
            r#"{"numberOfLights":1,"lights":[{"on":1,"temperature":250,"brightness":50}]}"#
        );
        assert!(json::parse(&body).is_ok());
        assert!(json::parse(&request_body(Setting::Off)).is_ok());

        let text = request(&endpoint, &body);
        assert!(text.starts_with("PUT /elgato/lights HTTP/1.1\r\nHost: 192.168.1.20:9123\r\n"));
        assert!(text.contains(&format!("Content-Length: {}\r\n", body.len())));
        assert!(text.ends_with(&format!("\r\n\r\n{body}")));
    }

    #[test]
    fn parses_endpoints() {
        let root = json::parse(
            r#"{"version": 1, "endpoints": {"elgato_keylight": [
                {"ip": "192.168.1.20"}, "keylight.lan", {"ip": "10.0.0.5", "port": 9999},
                {"host": "192.168.1.20", "port": 9123}, {"ip": "x", "port": 70000},
                {"ip": ""}, {"ip": "a b"}, {"port": 1}, 5, {"ip": "10.0.0.6", "port": 1.5}
            ], "other": [{"ip": "1.1.1.1"}]}}"#,
        )
        .unwrap();

        let endpoints = parse_endpoints(&root);
        let hosts: Vec<(&str, u16)> = endpoints
            .iter()
            .map(|endpoint| (endpoint.host.as_str(), endpoint.port))
            .collect();
        assert_eq!(
            hosts,
            [
                ("192.168.1.20", 9123),
                ("keylight.lan", 9123),
                ("10.0.0.5", 9999)
            ]
        );
        assert_eq!(endpoints[2].id(), "net:elgato_keylight:10.0.0.5:9999");

        assert!(parse_endpoints(&json::parse(r#"{"version": 1}"#).unwrap()).is_empty());
        assert!(parse_endpoints(&json::parse(r#"{"endpoints": []}"#).unwrap()).is_empty());
    }

    #[test]
    fn status_lines() {
        assert_eq!(parse_status(b"HTTP/1.1 200 OK\r\nX: y\r\n\r\n"), Some(200));
        assert_eq!(parse_status(b"HTTP/1.0 400 Bad Request\r\n"), Some(400));
        assert_eq!(parse_status(b""), None);
        assert_eq!(parse_status(b"SSH-2.0 OpenSSH\r\n"), None);
    }

    /// Serves one request on a loopback socket and returns it.
    fn serve(response: &'static str) -> (Endpoint, thread::JoinHandle<String>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let handle = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut received = Vec::new();
            let mut chunk = [0u8; 512];

            // Read until the body announced by Content-Length is complete
            loop {
                let count = stream.read(&mut chunk).unwrap();
                received.extend_from_slice(&chunk[..count]);
                let text = String::from_utf8_lossy(&received).to_string();

                if let Some((head, body)) = text.split_once("\r\n\r\n") {
                    let length: usize = head
                        .lines()
                        .find_map(|line| line.strip_prefix("Content-Length: "))
                        .unwrap()
                        .parse()
                        .unwrap();

                    if body.len() >= length {
                        break;
                    }
                }

                assert!(count > 0, "the client closed early");
            }

            stream.write_all(response.as_bytes()).unwrap();
            String::from_utf8(received).unwrap()
        });

        (
            Endpoint {
                host: "127.0.0.1".into(),
                port,
            },
            handle,
        )
    }

    #[test]
    fn static_mode_sends_the_colour() {
        let (endpoint, handle) = serve("HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n");
        let mut light = KeyLight {
            info: DeviceInfo {
                id: endpoint.id(),
                name: NAME.into(),
                vendor: "Elgato".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "elgato_keylight".into(),
                zones: vec![ZoneInfo::fixed("Keylight", 1)],
            },
            endpoint,
        };
        let modes = light.modes();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Static");
        assert_eq!(modes[0].value, 0);
        assert!(light.zone_modes(0).is_empty());
        assert!(light
            .set_mode(1, &modes[0].defaults, &[Rgb::WHITE])
            .is_err());

        light
            .set_mode(0, &modes[0].defaults, &[Rgb::new(0, 0, 255)])
            .unwrap();

        let received = handle.join().unwrap();
        assert!(received.ends_with(
            r#"{"numberOfLights":1,"lights":[{"on":1,"temperature":166,"brightness":100}]}"#
        ));
    }

    #[test]
    fn sends_the_request_and_checks_the_status() {
        let (endpoint, handle) = serve("HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n");
        let mut light = KeyLight {
            info: DeviceInfo {
                id: endpoint.id(),
                name: NAME.into(),
                vendor: "Elgato".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "elgato_keylight".into(),
                zones: vec![ZoneInfo::fixed("Keylight", 1)],
            },
            endpoint: endpoint.clone(),
        };

        assert!(light
            .set_colors(&[Rgb::new(0, 0, 255), Rgb::BLACK])
            .is_err());
        light.set_colors(&[Rgb::new(0, 0, 255)]).unwrap();

        let received = handle.join().unwrap();
        assert!(received.starts_with("PUT /elgato/lights HTTP/1.1\r\n"));
        assert!(received.ends_with(
            r#"{"numberOfLights":1,"lights":[{"on":1,"temperature":166,"brightness":100}]}"#
        ));

        let (endpoint, handle) = serve("HTTP/1.1 400 Bad Request\r\n\r\n");
        let err = send(&endpoint, &request_body(Setting::Off)).unwrap_err();
        handle.join().unwrap();
        assert!(err.to_string().contains("HTTP 400"), "{err}");
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Elgato KeyLight", "location": "IP: 192.168.1.20", "colors": [255]},
            {"name": "Elgato LightStrip", "location": "IP: 192.168.1.21", "colors": [255]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "net:elgato_keylight:192.168.1.20:9123");
        assert_eq!(devices[0].colors, vec![Rgb::new(255, 0, 0)]);
        assert_eq!(result.skipped.len(), 1);
    }
}
