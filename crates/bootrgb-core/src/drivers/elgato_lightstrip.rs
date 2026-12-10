// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Elgato Light Strip, controlled over its HTTP API on the network.
//!
//! Ported from OpenRGB 1.1 `Controllers/ElgatoLightStripController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ElgatoLightStripControllerDetect.cpp`, `ElgatoLightStripController` and
//! `RGBController_ElgatoLightStrip`.
//!
//! The strip is not discovered, exactly as in OpenRGB: its address comes
//! from configuration. OpenRGB reads the settings key
//! `ElgatoLightStripDevices`; bootrgb reads the key `elgato_lightstrip` of
//! its configuration file (the system file `/etc/bootrgb/config.json`
//! first, then the user's `~/.config/bootrgb/config.json`; the first one
//! that lists devices wins; the OpenRGB spelling is accepted too), with the
//! same member name:
//!
//! ```json
//! {
//!   "elgato_lightstrip": {
//!     "devices": [ { "ip": "192.168.1.40" } ]
//!   }
//! }
//! ```
//!
//! `ip` must be an IP address (no host names, so detection never waits for
//! DNS); an entry without a valid one is ignored. The port is 9123.
//!
//! Protocol (plain HTTP/1.1 over TCP, port 9123):
//! - detection: `GET /elgato/accessory-info` (read-only), the JSON answer
//!   gives `displayName`, `serialNumber` and `firmwareVersion`;
//! - colours: `PUT /elgato/lights` with
//!   `{"numberOfLights":1,"lights":[{"on":1,"hue":<0-360>,
//!   "saturation":<0-100>,"brightness":<0-100>}]}`, sent 150 ms after the
//!   previous traffic like OpenRGB does ("to prevent it from getting stuck
//!   on effects").
//!
//! The strip is one LED (zone "Lightstrip"). Differences from OpenRGB:
//! - OpenRGB converts the colour with an integer HSV routine that returns
//!   saturation 0-255 and then clamps it to 100, which makes every colour
//!   with more than 39 % saturation fully saturated, and it takes the
//!   brightness from a slider, ignoring the colour's value. bootrgb scales
//!   saturation to 0-100 and uses the value of the colour as the
//!   brightness, so a dim colour is a dim strip. Black switches the strip
//!   off (`"on":0`).
//! - The detector creates a device even when the strip does not answer;
//!   bootrgb needs the accessory-info answer, so an unreachable strip is
//!   simply not detected (the `-w` wait of `bootrgb apply` only covers
//!   local buses and hidraw nodes, it does not wait for the network).
//! - The request has the exact `Content-Length` and no trailing NUL or
//!   blank lines (OpenRGB sends the string including its NUL terminator).
//!
//! Modes: OpenRGB offers "Direct" only (per-LED colours, brightness 0-100,
//! initially 100), and its `DeviceUpdateMode` is `DeviceUpdateLEDs`: the
//! colour request. `set_mode` sends the same request as `set_colors`, with
//! the colour's value scaled by the brightness setting (100 = as
//! `set_colors`; 0 switches the strip off). OpenRGB's request carries the
//! brightness of the previous update; here it carries the new one, which is
//! the state OpenRGB reaches with its next colour request.
//!
//! Core change wanted: `Config` should keep unknown top-level members when
//! the GUI saves, and `DetectContext` should hand drivers their settings,
//! so this module needs no file reading of its own; `wait_for_devices`
//! could also wait for the network to come up for `net:` ids.

use std::fs;
use std::io::{self, ErrorKind, Read, Write};
use std::net::{IpAddr, SocketAddr, TcpStream};
use std::thread;
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

/// OpenRGB's value of the only mode, "Direct".
const MODE_DIRECT: u32 = 0;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 100;

const DRIVER_NAME: &str = "elgato_lightstrip";
const SETTINGS_KEYS: [&str; 2] = ["elgato_lightstrip", "ElgatoLightStripDevices"];
const OPENRGB_DESCRIPTION: &str = "Elgato LightStrip Device";
const PORT: u16 = 9123;

const IO_TIMEOUT: Duration = Duration::from_secs(2);
/// OpenRGB's pause before each colour request.
const COLOR_DELAY: Duration = Duration::from_millis(150);
const MAX_RESPONSE: u64 = 16 * 1024;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ElgatoLightStrip)]
}

/// The LED zone's name.
const ZONE_NAME: &str = "Lightstrip";

fn device_id(ip: IpAddr) -> String {
    format!("net:elgato-lightstrip:{ip}")
}

/// The addresses of one settings object (`{"devices": [{"ip": ...}]}`);
/// problems are returned as messages.
fn parse_endpoints(settings: &Value) -> (Vec<IpAddr>, Vec<String>) {
    let mut endpoints = Vec::new();
    let mut problems = Vec::new();
    let entries = settings
        .get("devices")
        .and_then(Value::as_array)
        .unwrap_or(&[]);

    for (index, entry) in entries.iter().enumerate() {
        let Some(text) = entry.get("ip").and_then(Value::as_str) else {
            continue;
        };

        match text.trim().parse::<IpAddr>() {
            Ok(ip) if !endpoints.contains(&ip) => endpoints.push(ip),
            Ok(_) => {}
            Err(_) => problems.push(format!(
                "entry {}: `{text}` is not an IP address",
                index + 1
            )),
        }
    }

    (endpoints, problems)
}

/// The endpoints of the first configuration file that lists some, system
/// file before the user's. Problems go to `problems`.
fn load_endpoints(problems: &mut Vec<String>) -> Vec<IpAddr> {
    let paths = [config::system_config_path()]
        .into_iter()
        .chain(config::user_config_path());

    for path in paths {
        let text = match fs::read_to_string(&path) {
            Ok(text) => text,
            Err(err) if err.kind() == ErrorKind::NotFound => continue,
            Err(err) => {
                problems.push(format!("cannot read {}: {err}", path.display()));
                continue;
            }
        };

        let root = match json::parse(&text) {
            Ok(root) => root,
            Err(err) => {
                problems.push(format!("{}: {err}", path.display()));
                continue;
            }
        };

        if let Some(settings) = SETTINGS_KEYS.iter().find_map(|key| root.get(key)) {
            let (endpoints, found) = parse_endpoints(settings);
            problems.extend(
                found
                    .into_iter()
                    .map(|line| format!("{}: {line}", path.display())),
            );

            if !endpoints.is_empty() {
                return endpoints;
            }
        }
    }

    Vec::new()
}

/// The identity the strip reports.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct AccessoryInfo {
    display_name: String,
    serial_number: String,
    firmware_version: String,
}

fn info_request() -> String {
    format!(
        "GET /elgato/accessory-info HTTP/1.1\r\nHost: strip:{PORT}\r\n\
         Content-Type: application/json\r\nConnection: close\r\n\r\n"
    )
}

fn color_request(body: &str) -> String {
    format!(
        "PUT /elgato/lights HTTP/1.1\r\nHost: strip:{PORT}\r\nContent-Type: application/json\r\n\
         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
}

/// Splits an HTTP response into its status code and body.
fn split_response(response: &str) -> Option<(u16, &str)> {
    let (head, body) = response.split_once("\r\n\r\n")?;
    let status = head
        .lines()
        .next()?
        .split_whitespace()
        .nth(1)?
        .parse()
        .ok()?;

    Some((status, body))
}

fn parse_accessory_info(response: &str) -> Option<AccessoryInfo> {
    let (status, body) = split_response(response)?;

    if status != 200 {
        return None;
    }

    let value = json::parse(body.trim()).ok()?;
    let text = |key: &str| {
        value
            .get(key)
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string()
    };

    Some(AccessoryInfo {
        display_name: text("displayName"),
        serial_number: text("serialNumber"),
        firmware_version: text("firmwareVersion"),
    })
}

/// Hue 0-360, saturation 0-100 and value 0-100 of a colour.
fn to_hsv(color: Rgb) -> (u16, u8, u8) {
    let r = f32::from(color.r);
    let g = f32::from(color.g);
    let b = f32::from(color.b);
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let delta = max - min;

    let hue = if delta == 0.0 {
        0.0
    } else if max == r {
        60.0 * (((g - b) / delta).rem_euclid(6.0))
    } else if max == g {
        60.0 * ((b - r) / delta + 2.0)
    } else {
        60.0 * ((r - g) / delta + 4.0)
    };
    let saturation = if max == 0.0 { 0.0 } else { delta / max * 100.0 };
    let value = max / 255.0 * 100.0;

    (
        (hue.round() as u16).min(360),
        saturation.round() as u8,
        value.round() as u8,
    )
}

/// The JSON body of the colour request.
fn color_body(color: Rgb) -> String {
    scaled_color_body(color, BRIGHTNESS_MAX)
}

/// The colour request with the colour's value scaled by `brightness`
/// (0-100 per cent); black or brightness 0 switches the strip off.
fn scaled_color_body(color: Rgb, brightness: u32) -> String {
    let (hue, saturation, value) = to_hsv(color);

    if color == Rgb::BLACK || brightness == 0 {
        return r#"{"numberOfLights":1,"lights":[{"on":0}]}"#.to_string();
    }

    let scaled = (u32::from(value) * brightness.min(BRIGHTNESS_MAX) + 50) / BRIGHTNESS_MAX;

    format!(
        r#"{{"numberOfLights":1,"lights":[{{"on":1,"hue":{hue},"saturation":{saturation},"brightness":{}}}]}}"#,
        scaled.max(1)
    )
}

/// One HTTP exchange with the strip.
trait Transport: Send {
    /// Sends `request` and returns the whole response text.
    fn exchange(&mut self, request: &str) -> io::Result<String>;
}

struct Tcp {
    address: SocketAddr,
}

impl Transport for Tcp {
    fn exchange(&mut self, request: &str) -> io::Result<String> {
        let mut stream = TcpStream::connect_timeout(&self.address, IO_TIMEOUT)?;

        stream.set_read_timeout(Some(IO_TIMEOUT))?;
        stream.set_write_timeout(Some(IO_TIMEOUT))?;
        stream.write_all(request.as_bytes())?;

        // `Connection: close`: the answer ends with the connection
        let mut response = Vec::new();

        match stream.take(MAX_RESPONSE).read_to_end(&mut response) {
            Ok(_) => {}
            Err(err) if !response.is_empty() && is_timeout(&err) => {}
            Err(err) => return Err(err),
        }

        Ok(String::from_utf8_lossy(&response).into_owned())
    }
}

fn is_timeout(err: &io::Error) -> bool {
    matches!(err.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut)
}

struct ElgatoLightStrip;

impl Driver for ElgatoLightStrip {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut problems = Vec::new();
        let endpoints = load_endpoints(&mut problems);

        for problem in problems {
            ctx.log(problem);
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for ip in endpoints {
            if !ctx.claim(format!("tcp:{ip}:{PORT}")) {
                continue;
            }

            let mut transport = Tcp {
                address: SocketAddr::new(ip, PORT),
            };
            let info = match transport.exchange(&info_request()) {
                Ok(response) => match parse_accessory_info(&response) {
                    Some(info) => info,
                    None => {
                        ctx.log(format!("{ip}: not an Elgato accessory-info answer"));
                        continue;
                    }
                },
                Err(err) => {
                    ctx.log(format!("{ip}: no answer from port {PORT}: {err}"));
                    continue;
                }
            };

            devices.push(Box::new(LightStrip::new(ip, &info, transport, COLOR_DELAY)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != OPENRGB_DESCRIPTION {
            return None;
        }

        let ip: IpAddr = controller
            .location
            .strip_prefix("IP: ")?
            .trim()
            .parse()
            .ok()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            device_id(ip),
            controller.name.clone(),
            colors,
        ))
    }
}

struct LightStrip<T: Transport> {
    info: DeviceInfo,
    transport: T,
    delay: Duration,
}

impl<T: Transport> LightStrip<T> {
    fn new(ip: IpAddr, accessory: &AccessoryInfo, transport: T, delay: Duration) -> LightStrip<T> {
        let name = if accessory.display_name.is_empty() {
            "Elgato Light Strip".to_string()
        } else {
            accessory.display_name.clone()
        };
        let mut location = format!("IP: {ip}");

        if !accessory.serial_number.is_empty() {
            location.push_str(&format!(", serial {}", accessory.serial_number));
        }

        if !accessory.firmware_version.is_empty() {
            location.push_str(&format!(", firmware {}", accessory.firmware_version));
        }

        LightStrip {
            info: DeviceInfo {
                id: device_id(ip),
                name,
                vendor: "Elgato".to_string(),
                kind: DeviceKind::LedStrip,
                location,
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed(ZONE_NAME, 1)],
            },
            transport,
            delay,
        }
    }
}

impl<T: Transport> Device for LightStrip<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol(format!("{} takes one colour", self.info.name)))?;

        self.send_body(&color_body(color))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != 0 {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        }

        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol(format!("{} takes one colour", self.info.name)))?;

        self.send_body(&scaled_color_body(color, settings.brightness))
    }
}

impl<T: Transport> LightStrip<T> {
    /// Sends one colour request and checks the HTTP status.
    fn send_body(&mut self, body: &str) -> Result<(), Error> {
        thread::sleep(self.delay);

        let response = self
            .transport
            .exchange(&color_request(body))
            .map_err(|err| Error::io(format!("sending the colour to {}", self.info.name), err))?;

        match split_response(&response) {
            Some((status, _)) if (200..300).contains(&status) => Ok(()),
            Some((status, _)) => Err(Error::protocol(format!(
                "{} answered HTTP {status}",
                self.info.name
            ))),
            None => Err(Error::protocol(format!(
                "{} sent no HTTP answer",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ACCESSORY: &str = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\
        Content-Length: 150\r\nConnection: close\r\n\r\n\
        {\"productName\":\"Elgato Light Strip\",\"hardwareBoardType\":53,\"firmwareBuildNumber\":218,\
        \"firmwareVersion\":\"1.0.3\",\"serialNumber\":\"BW12L1A00001\",\"displayName\":\"Desk strip\"}";

    #[derive(Default)]
    struct Fake {
        requests: Vec<String>,
        answer: String,
    }

    impl Transport for Fake {
        fn exchange(&mut self, request: &str) -> io::Result<String> {
            self.requests.push(request.to_string());
            Ok(self.answer.clone())
        }
    }

    #[test]
    fn parses_endpoints_from_both_spellings() {
        let root = json::parse(
            r#"{ "ElgatoLightStripDevices": { "devices": [
                { "ip": "192.168.1.40" }, { "ip": "192.168.1.40" },
                { "ip": "strip.local" }, { "name": "no ip" }, { "ip": "fe80::1" }
            ] } }"#,
        )
        .unwrap();
        let settings = SETTINGS_KEYS.iter().find_map(|key| root.get(key)).unwrap();
        let (endpoints, problems) = parse_endpoints(settings);

        assert_eq!(
            endpoints,
            [
                "192.168.1.40".parse::<IpAddr>().unwrap(),
                "fe80::1".parse().unwrap()
            ]
        );
        assert_eq!(problems.len(), 1);
        assert!(problems[0].contains("strip.local"));
    }

    #[test]
    fn parses_accessory_info() {
        let info = parse_accessory_info(ACCESSORY).unwrap();

        assert_eq!(info.display_name, "Desk strip");
        assert_eq!(info.serial_number, "BW12L1A00001");
        assert_eq!(info.firmware_version, "1.0.3");
        assert!(parse_accessory_info("HTTP/1.1 404 Not Found\r\n\r\n").is_none());
        assert!(parse_accessory_info("garbage").is_none());
    }

    #[test]
    fn hsv_conversion() {
        assert_eq!(to_hsv(Rgb::new(255, 0, 0)), (0, 100, 100));
        assert_eq!(to_hsv(Rgb::new(0, 255, 0)), (120, 100, 100));
        assert_eq!(to_hsv(Rgb::new(0, 0, 255)), (240, 100, 100));
        assert_eq!(to_hsv(Rgb::new(255, 0, 128)), (330, 100, 100));
        assert_eq!(to_hsv(Rgb::WHITE), (0, 0, 100));
        assert_eq!(to_hsv(Rgb::new(128, 64, 64)), (0, 50, 50));
        assert_eq!(to_hsv(Rgb::BLACK), (0, 0, 0));
    }

    #[test]
    fn bodies_and_requests() {
        assert_eq!(
            color_body(Rgb::new(0, 255, 0)),
            r#"{"numberOfLights":1,"lights":[{"on":1,"hue":120,"saturation":100,"brightness":100}]}"#
        );
        assert_eq!(
            color_body(Rgb::new(1, 0, 0)),
            r#"{"numberOfLights":1,"lights":[{"on":1,"hue":0,"saturation":100,"brightness":1}]}"#
        );
        assert_eq!(
            color_body(Rgb::BLACK),
            r#"{"numberOfLights":1,"lights":[{"on":0}]}"#
        );

        let body = color_body(Rgb::WHITE);
        let request = color_request(&body);

        assert!(request.starts_with("PUT /elgato/lights HTTP/1.1\r\n"));
        assert!(request.contains(&format!("Content-Length: {}\r\n", body.len())));
        assert!(request.ends_with(&format!("\r\n\r\n{body}")));
        assert!(info_request().starts_with("GET /elgato/accessory-info HTTP/1.1\r\n"));
    }

    #[test]
    fn device_sends_one_put() {
        let accessory = parse_accessory_info(ACCESSORY).unwrap();
        let ip: IpAddr = "192.168.1.40".parse().unwrap();
        let fake = Fake {
            answer: "HTTP/1.1 200 OK\r\n\r\n".into(),
            ..Fake::default()
        };
        let mut strip = LightStrip::new(ip, &accessory, fake, Duration::ZERO);

        assert_eq!(strip.info().id, "net:elgato-lightstrip:192.168.1.40");
        assert_eq!(strip.info().name, "Desk strip");
        assert!(strip.info().location.contains("firmware 1.0.3"));
        assert_eq!(strip.info().led_count(), 1);

        strip.set_colors(&[Rgb::new(255, 0, 0)]).unwrap();
        assert_eq!(strip.transport.requests.len(), 1);
        assert!(strip.transport.requests[0].contains("\"hue\":0"));

        strip.transport.answer = "HTTP/1.1 400 Bad Request\r\n\r\n".into();
        assert!(strip.set_colors(&[Rgb::WHITE]).is_err());
        assert!(strip.set_colors(&[]).is_err());
    }

    #[test]
    fn direct_mode_scales_the_brightness() {
        let accessory = parse_accessory_info(ACCESSORY).unwrap();
        let ip: IpAddr = "192.168.1.40".parse().unwrap();
        let fake = Fake {
            answer: "HTTP/1.1 200 OK\r\n\r\n".into(),
            ..Fake::default()
        };
        let mut strip = LightStrip::new(ip, &accessory, fake, Duration::ZERO);
        let modes = strip.modes();
        let mut settings = modes[0].defaults.clone();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(settings.brightness, 100);

        strip
            .set_mode(0, &settings, &[Rgb::new(0, 255, 0)])
            .unwrap();
        settings.brightness = 40;
        strip
            .set_mode(0, &settings, &[Rgb::new(0, 255, 0)])
            .unwrap();
        settings.brightness = 0;
        strip
            .set_mode(0, &settings, &[Rgb::new(0, 255, 0)])
            .unwrap();
        strip.set_colors(&[Rgb::new(0, 255, 0)]).unwrap();

        let requests = &strip.transport.requests;
        assert_eq!(requests[0], requests[3]);
        assert!(requests[0].contains(r#""hue":120,"saturation":100,"brightness":100"#));
        assert!(requests[1].contains(r#""hue":120,"saturation":100,"brightness":40"#));
        assert!(requests[2].contains(r#"{"on":0}"#));
        assert!(strip.set_mode(1, &settings, &[Rgb::WHITE]).is_err());
    }

    #[test]
    fn imports_by_ip_location() {
        let controller = OpenRgbController {
            name: "Desk strip".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "IP: 192.168.1.40".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = ElgatoLightStrip.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "net:elgato-lightstrip:192.168.1.40");
        assert_eq!(config.name, "Desk strip");
    }
}
