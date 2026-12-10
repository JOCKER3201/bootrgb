// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Espurna firmware RGB lights (ESP8266 bulbs and controllers) over their
//! HTTP API.
//!
//! Ported from OpenRGB's `EspurnaController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the request that sets the
//! colour. OpenRGB takes the lights from its `EspurnaDevices` setting;
//! bootrgb takes them from the `network_devices` section of the
//! configuration (see below). There is no hardware to probe: every
//! configured light becomes a device and nothing is sent during detection,
//! not even a connection.
//!
//! Configuration schema (top level of `config.json`, ignored by older
//! readers):
//!
//! ```json
//! "network_devices": {
//!   "espurna": [ { "ip": "192.168.1.50", "port": 80, "apikey": "0123456789ABCDEF" } ]
//! }
//! ```
//!
//! `ip` may also be a host name (`host` is accepted as a synonym), `port`
//! is a number or a string and defaults to 80. Both the system
//! configuration (`/etc/bootrgb/config.json`) and the user configuration
//! are read; a light listed in both is used once. Until the core carries
//! the section through its own configuration type, `bootrgb sync` has to
//! copy the file as it is for the section to survive.
//!
//! Device ids are `net:espurna:<ip>:<port>`.
//!
//! [`Device::set_colors`] opens a new TCP connection for every update, like
//! OpenRGB, and sends
//! `GET /api/rgb?apikey=<key>&value=%23RRGGBB HTTP/1.1`. Differences from
//! OpenRGB: the request carries `Connection: close`, the API key is
//! percent-encoded, connect/write/read all time out after a few seconds and
//! a non-2xx status line is reported as an error (OpenRGB ignores the
//! answer).
//!
//! Modes: OpenRGB offers only "Direct" (value 0, per-LED colours); its `DeviceUpdateMode()` does nothing, so
//! [`Device::set_mode`] only sends the colours like [`Device::set_colors`].

use std::fmt::Write as _;
use std::fs;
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

/// Top-level key of the configuration section.
const SECTION: &str = "network_devices";
/// Key of the Espurna list inside the section.
const LIST: &str = "espurna";
const DEFAULT_PORT: u16 = 80;

const NAME: &str = "Espurna";

const CONNECT_TIMEOUT: Duration = Duration::from_secs(2);
const IO_TIMEOUT: Duration = Duration::from_secs(2);

/// One configured light.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Endpoint {
    host: String,
    port: u16,
    api_key: String,
}

impl Endpoint {
    fn device_id(&self) -> String {
        format!("net:espurna:{}:{}", self.host, self.port)
    }

    /// `TCP: <host>:<port>`, OpenRGB's location string.
    fn location(&self) -> String {
        format!("TCP: {}:{}", self.host, self.port)
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Espurna)]
}

fn port_of(value: &Value) -> Option<u16> {
    match value {
        Value::String(text) => text.trim().parse().ok(),
        Value::Number(number) if (1.0..=65535.0).contains(number) && number.fract() == 0.0 => {
            Some(*number as u16)
        }
        _ => None,
    }
}

/// The Espurna lights of one parsed configuration document; entries that
/// cannot be used are described in the second result.
fn endpoints_from(document: &Value) -> (Vec<Endpoint>, Vec<String>) {
    let mut endpoints = Vec::new();
    let mut problems = Vec::new();
    let Some(list) = document
        .get(SECTION)
        .and_then(|section| section.get(LIST))
        .and_then(Value::as_array)
    else {
        return (endpoints, problems);
    };

    for (index, entry) in list.iter().enumerate() {
        let host = entry
            .get("ip")
            .or_else(|| entry.get("host"))
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|host| !host.is_empty());
        let Some(host) = host else {
            problems.push(format!("entry {index} has no `ip`"));
            continue;
        };

        let port = match entry.get("port") {
            None => DEFAULT_PORT,
            Some(value) => match port_of(value) {
                Some(port) => port,
                None => {
                    problems.push(format!("entry {index} has an invalid `port`"));
                    continue;
                }
            },
        };

        endpoints.push(Endpoint {
            host: host.to_string(),
            port,
            api_key: entry
                .get("apikey")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
        });
    }

    (endpoints, problems)
}

fn read_document(path: &std::path::Path) -> Option<Result<Value, String>> {
    let text = fs::read_to_string(path).ok()?;

    Some(json::parse(&text).map_err(|err| format!("{}: {err}", path.display())))
}

/// Percent-encodes everything but the RFC 3986 unreserved characters.
fn encode_component(text: &str) -> String {
    let mut out = String::with_capacity(text.len());

    for byte in text.bytes() {
        if byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'.' | b'_' | b'~') {
            out.push(char::from(byte));
        } else {
            let _ = write!(out, "%{byte:02X}");
        }
    }

    out
}

/// OpenRGB's `SetLEDs` request, with `Connection: close`.
fn build_request(endpoint: &Endpoint, color: Rgb) -> String {
    format!(
        "GET /api/rgb?apikey={}&value=%23{:02X}{:02X}{:02X} HTTP/1.1\r\nHost: {}\r\nConnection: close\r\n\r\n",
        encode_component(&endpoint.api_key),
        color.r,
        color.g,
        color.b,
        endpoint.host
    )
}

/// The status code of an HTTP status line.
fn parse_status(line: &str) -> Option<u16> {
    let mut parts = line.split_whitespace();

    if !parts.next()?.starts_with("HTTP/") {
        return None;
    }

    parts.next()?.parse().ok()
}

/// Sends one request and checks the status line of the answer.
fn send(endpoint: &Endpoint, request: &str) -> Result<(), Error> {
    let context = |what: &str| format!("{what} {}:{}", endpoint.host, endpoint.port);
    let addresses = (endpoint.host.as_str(), endpoint.port)
        .to_socket_addrs()
        .map_err(|err| Error::io(context("resolving"), err))?;
    let mut last_error = None;
    let mut stream = None;

    for address in addresses {
        match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
            Ok(connected) => {
                stream = Some(connected);
                break;
            }
            Err(err) => last_error = Some(err),
        }
    }

    let mut stream = stream.ok_or_else(|| {
        Error::io(
            context("connecting to"),
            last_error.unwrap_or_else(|| io::Error::other("no address")),
        )
    })?;

    stream
        .set_write_timeout(Some(IO_TIMEOUT))
        .and_then(|()| stream.set_read_timeout(Some(IO_TIMEOUT)))
        .map_err(|err| Error::io(context("configuring"), err))?;
    stream
        .write_all(request.as_bytes())
        .map_err(|err| Error::io(context("writing to"), err))?;

    // Only the status line matters; a silent light is not an error
    let mut answer = [0u8; 64];
    let length = stream.read(&mut answer).unwrap_or(0);
    let text = String::from_utf8_lossy(&answer[..length]);

    match text.lines().next().and_then(parse_status) {
        Some(status) if !(200..300).contains(&status) => Err(Error::protocol(format!(
            "{}:{} answered HTTP {status}",
            endpoint.host, endpoint.port
        ))),
        _ => Ok(()),
    }
}

struct Espurna;

impl Driver for Espurna {
    fn name(&self) -> &'static str {
        "espurna"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut paths = vec![config::system_config_path()];
        paths.extend(config::user_config_path());

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for path in paths {
            let document = match read_document(&path) {
                None => continue,
                Some(Ok(document)) => document,
                Some(Err(message)) => {
                    ctx.log(message);
                    continue;
                }
            };
            let (endpoints, problems) = endpoints_from(&document);

            for problem in problems {
                ctx.log(format!("{}: {problem}", path.display()));
            }

            for endpoint in endpoints {
                let id = endpoint.device_id();

                // The same light in the system and the user configuration
                if !ctx.claim(id.clone()) {
                    continue;
                }

                let info = DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: "Espurna".to_string(),
                    kind: DeviceKind::LedStrip,
                    location: endpoint.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("RGB Light", 1)],
                };

                devices.push(Box::new(Light { info, endpoint }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let (host, port) = controller
            .location
            .trim()
            .strip_prefix("TCP: ")?
            .rsplit_once(':')?;
        let port: u16 = port.trim().parse().ok()?;
        let colors = controller.effective_colors();

        if host.is_empty() || colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("net:espurna:{host}:{port}"),
            NAME,
            colors,
        ))
    }
}

/// OpenRGB's only mode for this controller, `Direct` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

struct Light {
    info: DeviceInfo,
    endpoint: Endpoint,
}

impl Device for Light {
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

        send(&self.endpoint, &build_request(&self.endpoint, *color))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // OpenRGB's DeviceUpdateMode() sends the LED colours, like set_colors
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::io::BufRead;
    use std::net::TcpListener;
    use std::thread;

    fn endpoint() -> Endpoint {
        Endpoint {
            host: "192.168.1.50".into(),
            port: 80,
            api_key: "ABCDEF0123456789".into(),
        }
    }

    fn parse(text: &str) -> (Vec<Endpoint>, Vec<String>) {
        endpoints_from(&json::parse(text).unwrap())
    }

    #[test]
    fn request_matches_openrgb() {
        assert_eq!(
            build_request(&endpoint(), Rgb::new(0x0A, 0xFF, 0x00)),
            "GET /api/rgb?apikey=ABCDEF0123456789&value=%230AFF00 HTTP/1.1\r\n\
             Host: 192.168.1.50\r\nConnection: close\r\n\r\n"
        );
    }

    #[test]
    fn api_keys_are_encoded() {
        assert_eq!(encode_component("a-b_c.d~E9"), "a-b_c.d~E9");
        assert_eq!(encode_component("a b&c=d#"), "a%20b%26c%3Dd%23");
    }

    #[test]
    fn reads_the_configuration_section() {
        let (endpoints, problems) = parse(
            r#"{ "version": 1, "devices": [],
                 "network_devices": { "espurna": [
                   { "ip": "10.0.0.5", "port": 8080, "apikey": "k1" },
                   { "host": "lamp.local", "port": "81", "apikey": "k2" },
                   { "ip": "10.0.0.6" },
                   { "port": 80 },
                   { "ip": "10.0.0.7", "port": 70000 }
                 ] } }"#,
        );

        assert_eq!(
            endpoints,
            vec![
                Endpoint {
                    host: "10.0.0.5".into(),
                    port: 8080,
                    api_key: "k1".into()
                },
                Endpoint {
                    host: "lamp.local".into(),
                    port: 81,
                    api_key: "k2".into()
                },
                Endpoint {
                    host: "10.0.0.6".into(),
                    port: 80,
                    api_key: String::new()
                },
            ]
        );
        assert_eq!(problems.len(), 2);
        assert!(problems[0].contains("entry 3"));
        assert!(problems[1].contains("entry 4"));
    }

    #[test]
    fn missing_section_means_no_lights() {
        assert_eq!(parse(r#"{ "version": 1 }"#), (Vec::new(), Vec::new()));
        assert_eq!(
            parse(r#"{ "network_devices": { "hue": [] } }"#),
            (Vec::new(), Vec::new())
        );
    }

    #[test]
    fn ids_and_locations() {
        assert_eq!(endpoint().device_id(), "net:espurna:192.168.1.50:80");
        assert_eq!(endpoint().location(), "TCP: 192.168.1.50:80");
    }

    #[test]
    fn status_lines() {
        assert_eq!(parse_status("HTTP/1.1 200 OK"), Some(200));
        assert_eq!(parse_status("HTTP/1.0 401 Unauthorized"), Some(401));
        assert_eq!(parse_status("garbage"), None);
        assert_eq!(parse_status(""), None);
    }

    #[test]
    fn imports_by_location() {
        let mut controller = OpenRgbController {
            name: NAME.into(),
            location: "TCP: 192.168.1.50:80".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };

        let config = Espurna.import_openrgb(&controller).unwrap();
        assert_eq!(config.id, "net:espurna:192.168.1.50:80");

        controller.location = "TCP: bad".into();
        assert!(Espurna.import_openrgb(&controller).is_none());
    }

    /// Serves one request on the loopback interface and returns the request
    /// head and the endpoint to talk to.
    fn serve(status_line: &'static str) -> (Endpoint, thread::JoinHandle<String>) {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let handle = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut reader = io::BufReader::new(stream.try_clone().unwrap());
            let mut head = String::new();

            loop {
                let mut line = String::new();
                reader.read_line(&mut line).unwrap();
                head.push_str(&line);

                if line == "\r\n" || line.is_empty() {
                    break;
                }
            }

            stream.write_all(status_line.as_bytes()).unwrap();
            head
        });

        (
            Endpoint {
                host: "127.0.0.1".into(),
                port,
                api_key: "KEY".into(),
            },
            handle,
        )
    }

    #[test]
    fn sends_the_request_over_tcp() {
        let (endpoint, server) = serve("HTTP/1.1 200 OK\r\n\r\n");
        let mut light = Light {
            info: DeviceInfo {
                id: endpoint.device_id(),
                name: NAME.into(),
                vendor: "Espurna".into(),
                kind: DeviceKind::LedStrip,
                location: endpoint.location(),
                driver: "espurna".into(),
                zones: vec![ZoneInfo::fixed("RGB Light", 1)],
            },
            endpoint,
        };

        light.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        let head = server.join().unwrap();
        assert!(head.starts_with("GET /api/rgb?apikey=KEY&value=%23010203 HTTP/1.1\r\n"));
        assert!(head.contains("Host: 127.0.0.1\r\n"));
        assert!(light.set_colors(&[]).is_err());
    }

    #[test]
    fn an_error_status_is_reported() {
        let (endpoint, server) = serve("HTTP/1.1 401 Unauthorized\r\n\r\n");
        let err = send(&endpoint, &build_request(&endpoint, Rgb::BLACK)).unwrap_err();

        server.join().unwrap();
        assert!(err.to_string().contains("401"), "{err}");
    }

    #[test]
    fn an_unreachable_light_is_an_error() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();

        drop(listener);

        let endpoint = Endpoint {
            host: "127.0.0.1".into(),
            port,
            api_key: String::new(),
        };

        assert!(send(&endpoint, "GET / HTTP/1.1\r\n\r\n").is_err());
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
    }

    #[test]
    fn direct_mode_sends_the_colour_request() {
        let (endpoint, server) = serve("HTTP/1.1 200 OK\r\n\r\n");
        let mut light = Light {
            info: DeviceInfo {
                id: endpoint.device_id(),
                name: NAME.into(),
                vendor: "Espurna".into(),
                kind: DeviceKind::LedStrip,
                location: endpoint.location(),
                driver: "espurna".into(),
                zones: vec![ZoneInfo::fixed("RGB Light", 1)],
            },
            endpoint,
        };
        let modes = light.modes();

        assert!(light
            .set_mode(1, &modes[0].defaults, &[Rgb::BLACK])
            .is_err());
        light
            .set_mode(0, &modes[0].defaults, &[Rgb::new(1, 2, 3)])
            .unwrap();

        let head = server.join().unwrap();
        assert!(head.starts_with("GET /api/rgb?apikey=KEY&value=%23010203 HTTP/1.1\r\n"));
    }
}
