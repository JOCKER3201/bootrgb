// SPDX-License-Identifier: GPL-2.0-or-later
//
//! TP-Link Kasa Smart colour bulbs and light strips (KL1xx, KL4xx, ...),
//! controlled over the local network.
//!
//! Ported from OpenRGB 1.1 `Controllers/KasaSmartController` (Devin Wendt,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB), with
//! OpenRGB's RGB to HSV conversion (`qt/hsv.cpp`, (c) 2013 Martin Mitas, MIT
//! licence: permission is granted to use, copy, modify and distribute it
//! provided the copyright notice and the permission notice are kept, and it
//! comes without any warranty).
//!
//! # Endpoints
//!
//! Kasa devices are not discoverable on a bus; OpenRGB reads their addresses
//! from its settings (`KasaSmartDevices.devices[].{ip,name}`). This driver
//! reads the same information from the bootrgb configuration file. The
//! system configuration (`/etc/bootrgb/config.json`) is tried first, then
//! the user configuration; the first file that has the key wins:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "network": {
//!     "kasa_smart": [
//!       { "ip": "192.168.1.50", "name": "Desk lamp" },
//!       { "ip": "kasa-strip.lan", "port": 9999, "name": "Shelf strip" }
//!     ]
//!   }
//! }
//! ```
//!
//! `ip` is an IP address or host name, `name` defaults to `ip` and `port` to
//! 9999. Device ids are `net:kasa_smart:<deviceId>` (the `deviceId` of the
//! bulb's system information, which OpenRGB shows as the serial), so they
//! stay valid when the address changes.
//!
//! # Protocol
//!
//! TCP port 9999, one request per connection: a 4 byte big-endian length
//! followed by the JSON request "encrypted" with the autokey XOR cipher
//! (initial key 0xAB); the answer has the same framing. Detection sends
//! `{"system": {"get_sysinfo": {}}}` (read only) and accepts devices whose
//! `type` (or `mic_type`) contains "smartbulb", that do not say `is_color`
//! != 1, and that report a `model`; models containing `KL4` are light
//! strips (OpenRGB treats KL420 as a strip as well), everything else is a
//! light.
//!
//! `set_colors` sends one light state command with hue (degrees),
//! saturation and brightness in percent (colour temperature 0, no
//! transition); black is "emulated" with the off command, as in OpenRGB.
//!
//! # Modes
//!
//! As in OpenRGB: "Direct" (value 0, per-LED colours; `set_mode` does what
//! `set_colors` does), "Rainbow" (value 2, per-LED colours flag, KL420 light
//! strips only: models containing `KL420`) and "Off" (value 1, the off
//! command of the device's kind). "Rainbow" sends OpenRGB's
//! `set_lighting_effect` request verbatim, including its extra closing
//! brace, which the devices tolerate; it sends no colour (OpenRGB's
//! `DeviceUpdateLEDs()` returns unless the mode is "Direct"). The Rainbow
//! effect runs on the strip's own firmware; its light-state is replaced
//! again by the next `set_colors`. Nothing here saves anything: the Kasa
//! commands are live state changes.
//!
//! Differences from OpenRGB: sockets have timeouts (1 s to connect, 2 s per
//! read or write), a response must fit 4096 bytes and is read with the
//! announced length instead of until the buffer is full.

use std::fs;
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "kasa_smart";
const VENDOR: &str = "Kasa Smart";
const DEFAULT_PORT: u16 = 9999;
const INITIALIZATION_VECTOR: u8 = 0xAB;
const MAX_RESPONSE: usize = 4096;
const MAX_CONNECTION_ATTEMPTS: usize = 3;
const CONNECT_TIMEOUT: Duration = Duration::from_millis(1000);
const IO_TIMEOUT: Duration = Duration::from_millis(2000);

const SYSTEM_INFO_QUERY: &str = r#"{"system": {"get_sysinfo": {}}}"#;

/// OpenRGB's `KASA_SMART_MODE_*`.
const MODE_DIRECT: u32 = 0x00;
const MODE_OFF: u32 = 0x01;
const MODE_RAINBOW: u32 = 0x02;

/// OpenRGB's `KASA_SMART_EFFECT_RAINBOW_COMMAND`, byte for byte (the extra
/// closing brace is OpenRGB's).
const RAINBOW_EFFECT_COMMAND: &str = r#"{"smartlife.iot.lighting_effect":{"set_lighting_effect":{"custom":0,"direction":1,"duration":0,"enable":1,"expansion_strategy":1,"name":"Rainbow","repeat_times":0,"segments":[0],"sequence":[[0,100,100],[100,100,100],[200,100,100],[300,100,100]],"spread":12,"transition":1500,"type":"sequence"}}}}"#;

/// Where one Kasa device can be reached.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KasaEndpoint {
    /// IP address or host name.
    pub host: String,
    pub port: u16,
    pub name: String,
}

/// OpenRGB's `KASA_SMART_TYPE_*`, reduced to what decides the command set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shape {
    Light,
    Strip,
}

/// The parts of `system.get_sysinfo` the driver uses.
#[derive(Clone, Debug, PartialEq, Eq)]
struct SystemInfo {
    shape: Shape,
    /// `KASA_SMART_TYPE_KL420`: the strip with the built-in Rainbow effect.
    rainbow: bool,
    model: String,
    firmware: String,
    device_id: String,
}

/// "Encrypts" a request: length prefix, then the autokey XOR cipher.
fn encrypt(request: &[u8]) -> Vec<u8> {
    let mut payload = Vec::with_capacity(request.len() + 4);
    payload.extend_from_slice(&(request.len() as u32).to_be_bytes());

    let mut key = INITIALIZATION_VECTOR;

    for &byte in request {
        key ^= byte;
        payload.push(key);
    }

    payload
}

/// Reverses the cipher of [`encrypt`] for the payload behind the length.
fn decrypt(payload: &[u8]) -> Vec<u8> {
    let mut key = INITIALIZATION_VECTOR;

    payload
        .iter()
        .map(|&byte| {
            let plain = key ^ byte;
            key = byte;
            plain
        })
        .collect()
}

/// `(hue in degrees or None when achromatic, saturation 0-255, value 0-255)`
/// as OpenRGB's integer `rgb2hsv`.
fn rgb_to_hsv(color: Rgb) -> (Option<u32>, u32, u32) {
    let (r, g, b) = (i32::from(color.r), i32::from(color.g), i32::from(color.b));
    let min = r.min(g).min(b);
    let max = r.max(g).max(b);
    let delta = max - min;

    if delta == 0 {
        return (None, 0, max as u32);
    }

    let mut hue = if r == max {
        ((g - b) * 60) / delta
    } else if g == max {
        ((b - r) * 60) / delta + 120
    } else {
        ((r - g) * 60) / delta + 240
    };

    if hue < 0 {
        hue += 360;
    }

    let saturation = (256 * delta - 8) / max;
    (Some(hue as u32), saturation as u32, max as u32)
}

/// The command that turns a device of `shape` off.
fn off_command(shape: Shape) -> &'static str {
    match shape {
        Shape::Light => {
            r#"{"smartlife.iot.smartbulb.lightingservice": {"transition_light_state": {"transition_period": 0, "on_off":0, "mode":"normal"}}}"#
        }
        Shape::Strip => {
            r#"{"smartlife.iot.lightStrip": {"set_light_state": {"transition": 0, "on_off":0, "mode":"normal"}}}"#
        }
    }
}

/// The command that shows `color`, or the off command for black ("Hack to
/// handle/emulate black" in OpenRGB).
fn light_state_command(shape: Shape, color: Rgb) -> String {
    let (hue, saturation, value) = rgb_to_hsv(color);
    let hue = hue.unwrap_or(0);
    let saturation = saturation * 100 / 255;
    let value = value * 100 / 255;

    if saturation == 0 && value == 0 {
        return off_command(shape).to_string();
    }

    match shape {
        Shape::Light => format!(
            r#"{{"smartlife.iot.smartbulb.lightingservice": {{"transition_light_state": {{"transition_period": 0, "on_off":1, "mode":"normal", "hue": {hue}, "saturation": {saturation}, "brightness": {value}, "color_temp": 0}}}}}}"#
        ),
        Shape::Strip => format!(
            r#"{{"smartlife.iot.lightStrip": {{"set_light_state": {{"transition": 0, "on_off":1, "mode":"normal", "hue": {hue}, "saturation": {saturation}, "brightness": {value}, "color_temp": 0}}}}}}"#
        ),
    }
}

/// Validates the answer to the system information query like OpenRGB's
/// `Initialize`.
fn parse_system_info(text: &str) -> Result<SystemInfo, String> {
    let root = json::parse(text)?;
    let info = root
        .get("system")
        .and_then(|system| system.get("get_sysinfo"))
        .ok_or("no system information")?;

    let device_type = info
        .get("type")
        .or_else(|| info.get("mic_type"))
        .and_then(Value::as_str)
        .ok_or("no device type")?;

    if !device_type.to_lowercase().contains("smartbulb") {
        return Err(format!("not a smart bulb ({device_type})"));
    }

    if let Some(is_color) = info.get("is_color") {
        if is_color.as_f64() != Some(1.0) {
            return Err("the bulb has no colour support".to_string());
        }
    }

    let model = info
        .get("model")
        .and_then(Value::as_str)
        .ok_or("no device model")?;
    let device_id = info
        .get("deviceId")
        .and_then(Value::as_str)
        .ok_or("no device id")?;
    let firmware = info.get("sw_ver").and_then(Value::as_str).unwrap_or("");

    let shape = if model.contains("KL4") {
        Shape::Strip
    } else {
        Shape::Light
    };

    Ok(SystemInfo {
        shape,
        rainbow: model.contains("KL420"),
        model: model.to_string(),
        firmware: firmware.to_string(),
        device_id: device_id.to_string(),
    })
}

/// The `network.kasa_smart` list of a configuration document. Entries
/// without a usable `ip` are skipped.
pub fn endpoints_from_config(root: &Value) -> Option<Vec<KasaEndpoint>> {
    let list = root.get("network")?.get("kasa_smart")?.as_array()?;

    Some(
        list.iter()
            .filter_map(|entry| {
                let host = entry.get("ip")?.as_str()?.trim().to_string();

                if host.is_empty() {
                    return None;
                }

                let port = entry
                    .get("port")
                    .and_then(Value::as_f64)
                    .filter(|port| (1.0..=65535.0).contains(port))
                    .map_or(DEFAULT_PORT, |port| port as u16);
                let name = entry
                    .get("name")
                    .and_then(Value::as_str)
                    .filter(|name| !name.is_empty())
                    .unwrap_or(&host)
                    .to_string();

                Some(KasaEndpoint { host, port, name })
            })
            .collect(),
    )
}

/// One request/answer exchange with a device.
trait Link: Send {
    fn exchange(&mut self, request: &str) -> Result<String, Error>;
}

/// A fresh TCP connection per exchange, like OpenRGB.
struct TcpLink {
    host: String,
    port: u16,
}

impl TcpLink {
    fn connect(&self) -> Result<TcpStream, Error> {
        let mut last = Error::protocol(format!("{}: no address", self.host));

        for _ in 0..MAX_CONNECTION_ATTEMPTS {
            let addresses = (self.host.as_str(), self.port)
                .to_socket_addrs()
                .map_err(|err| Error::io(format!("resolving {}", self.host), err))?;

            for address in addresses {
                match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
                    Ok(stream) => return Ok(stream),
                    Err(err) => last = Error::io(format!("connecting to {address}"), err),
                }
            }
        }

        Err(last)
    }
}

impl Link for TcpLink {
    fn exchange(&mut self, request: &str) -> Result<String, Error> {
        let mut stream = self.connect()?;
        let context = format!("{}:{}", self.host, self.port);
        let io_error = |err| Error::io(context.clone(), err);

        stream
            .set_read_timeout(Some(IO_TIMEOUT))
            .and_then(|()| stream.set_write_timeout(Some(IO_TIMEOUT)))
            .map_err(io_error)?;
        stream
            .write_all(&encrypt(request.as_bytes()))
            .map_err(io_error)?;

        let mut length = [0u8; 4];
        stream.read_exact(&mut length).map_err(|err| {
            if err.kind() == ErrorKind::UnexpectedEof {
                Error::protocol(format!("{context}: empty answer"))
            } else {
                io_error(err)
            }
        })?;

        let length = u32::from_be_bytes(length) as usize;

        if length == 0 || length > MAX_RESPONSE {
            return Err(Error::protocol(format!(
                "{context}: unexpected answer length {length}"
            )));
        }

        let mut payload = vec![0u8; length];
        stream.read_exact(&mut payload).map_err(io_error)?;

        String::from_utf8(decrypt(&payload))
            .map_err(|_| Error::protocol(format!("{context}: the answer is not text")))
    }
}

struct KasaDevice<L: Link> {
    info: DeviceInfo,
    shape: Shape,
    rainbow: bool,
    link: L,
}

impl<L: Link> Device for KasaDevice<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        // The answer only echoes an error code, OpenRGB ignores it as well.
        self.link
            .exchange(&light_state_command(self.shape, color))
            .map(|_| ())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let mut modes = vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()];

        if self.rainbow {
            modes.push(ModeInfo::new("Rainbow", MODE_RAINBOW).with_per_led_colors());
        }

        modes.push(ModeInfo::new("Off", MODE_OFF));
        modes
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        // The answers only echo an error code, OpenRGB ignores them too.
        match mode.value {
            MODE_DIRECT => self.set_colors(colors),
            MODE_OFF => self.link.exchange(off_command(self.shape)).map(|_| ()),
            _ => self.link.exchange(RAINBOW_EFFECT_COMMAND).map(|_| ()),
        }
    }
}

/// Asks a device for its system information and builds the device.
fn probe<L: Link>(endpoint: &KasaEndpoint, mut link: L) -> Result<KasaDevice<L>, Error> {
    let answer = link.exchange(SYSTEM_INFO_QUERY)?;
    let system = parse_system_info(&answer).map_err(Error::protocol)?;

    Ok(KasaDevice {
        info: DeviceInfo {
            id: format!("net:{DRIVER_NAME}:{}", system.device_id),
            name: format!("{VENDOR} {}", endpoint.name),
            vendor: VENDOR.to_string(),
            kind: match system.shape {
                Shape::Light => DeviceKind::Other,
                Shape::Strip => DeviceKind::LedStrip,
            },
            location: format!(
                "IP: {}, {} {}",
                endpoint.host, system.model, system.firmware
            ),
            driver: DRIVER_NAME.to_string(),
            zones: vec![ZoneInfo::fixed("RGB Light", 1)],
        },
        shape: system.shape,
        rainbow: system.rainbow,
        link,
    })
}

/// The Kasa driver. Without explicit endpoints it reads them from the
/// configuration files when detection runs.
struct KasaSmartDriver {
    endpoints: Option<Vec<KasaEndpoint>>,
}

/// The endpoints of the first configuration file that lists some, system
/// configuration before the user's. Problems go to `problems`.
fn load_endpoints(problems: &mut Vec<String>) -> Vec<KasaEndpoint> {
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

        match json::parse(&text) {
            Ok(root) => {
                if let Some(endpoints) = endpoints_from_config(&root) {
                    return endpoints;
                }
            }
            Err(err) => problems.push(format!("{}: {err}", path.display())),
        }
    }

    Vec::new()
}

impl Driver for KasaSmartDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let endpoints = match &self.endpoints {
            Some(endpoints) => endpoints.clone(),
            None => {
                let mut problems = Vec::new();
                let endpoints = load_endpoints(&mut problems);

                for problem in problems {
                    ctx.log(problem);
                }

                endpoints
            }
        };
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for endpoint in &endpoints {
            if !ctx.claim(format!("tcp:{}:{}", endpoint.host, endpoint.port)) {
                continue;
            }

            let link = TcpLink {
                host: endpoint.host.clone(),
                port: endpoint.port,
            };

            match probe(endpoint, link) {
                Ok(device) => devices.push(Box::new(device)),
                Err(err) => ctx.log(format!("{} ({}): {err}", endpoint.name, endpoint.host)),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || !controller.location.starts_with("IP: ") {
            return None;
        }

        // OpenRGB's serial is the device id.
        if controller.serial.is_empty() {
            return None;
        }

        let color = *controller.effective_colors().first()?;
        let name = controller
            .name
            .strip_prefix("Kasa Smart ")
            .unwrap_or(&controller.name);

        Some(DeviceConfig::new(
            format!("net:{DRIVER_NAME}:{}", controller.serial),
            name,
            vec![color],
        ))
    }
}

/// A driver with a fixed endpoint list, for front ends that manage the
/// endpoints themselves.
pub fn driver_with_endpoints(endpoints: Vec<KasaEndpoint>) -> Box<dyn Driver> {
    Box::new(KasaSmartDriver {
        endpoints: Some(endpoints),
    })
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(KasaSmartDriver { endpoints: None })]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    use std::thread;

    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};

    struct MockLink {
        requests: Vec<String>,
        answers: Vec<String>,
    }

    impl Link for MockLink {
        fn exchange(&mut self, request: &str) -> Result<String, Error> {
            self.requests.push(request.to_string());

            if self.answers.is_empty() {
                return Err(Error::protocol("no answer"));
            }

            Ok(self.answers.remove(0))
        }
    }

    fn sysinfo(model: &str, extra: &str) -> String {
        format!(
            r#"{{"system":{{"get_sysinfo":{{"sw_ver":"1.1.0","model":"{model}","type":"IOT.SMARTBULB","deviceId":"8012AB","is_color":1{extra}}}}}}}"#
        )
    }

    fn endpoint() -> KasaEndpoint {
        KasaEndpoint {
            host: "192.168.1.50".into(),
            port: 9999,
            name: "Desk".into(),
        }
    }

    #[test]
    fn cipher_matches_the_protocol() {
        let encrypted = encrypt(br#"{"system":{"get_sysinfo":{}}}"#);

        assert_eq!(encrypted[..4], [0, 0, 0, 29]);
        // 0xAB ^ '{', then each byte is the key for the next one.
        assert_eq!(encrypted[4..7], [0xD0, 0xF2, 0x81]);
        assert_eq!(
            decrypt(&encrypted[4..]),
            br#"{"system":{"get_sysinfo":{}}}"#
        );
    }

    #[test]
    fn integer_hsv_matches_openrgb() {
        assert_eq!(rgb_to_hsv(Rgb::new(255, 0, 0)), (Some(0), 255, 255));
        assert_eq!(rgb_to_hsv(Rgb::new(0, 255, 0)), (Some(120), 255, 255));
        assert_eq!(rgb_to_hsv(Rgb::new(0, 0, 255)), (Some(240), 255, 255));
        assert_eq!(rgb_to_hsv(Rgb::new(255, 0, 255)), (Some(300), 255, 255));
        assert_eq!(rgb_to_hsv(Rgb::new(128, 128, 128)), (None, 0, 128));
        assert_eq!(rgb_to_hsv(Rgb::BLACK), (None, 0, 0));
        assert_eq!(rgb_to_hsv(Rgb::new(255, 0, 10)), (Some(358), 255, 255));
    }

    #[test]
    fn builds_light_state_commands() {
        assert_eq!(
            light_state_command(Shape::Light, Rgb::new(0, 255, 0)),
            r#"{"smartlife.iot.smartbulb.lightingservice": {"transition_light_state": {"transition_period": 0, "on_off":1, "mode":"normal", "hue": 120, "saturation": 100, "brightness": 100, "color_temp": 0}}}"#
        );
        assert_eq!(
            light_state_command(Shape::Strip, Rgb::new(128, 128, 128)),
            r#"{"smartlife.iot.lightStrip": {"set_light_state": {"transition": 0, "on_off":1, "mode":"normal", "hue": 0, "saturation": 0, "brightness": 50, "color_temp": 0}}}"#
        );
        // Black is emulated with the off command.
        assert!(light_state_command(Shape::Light, Rgb::BLACK).contains(r#""on_off":0"#));
        assert!(light_state_command(Shape::Strip, Rgb::new(2, 2, 2)).contains(r#""on_off":0"#));
        for command in [
            light_state_command(Shape::Light, Rgb::new(12, 200, 99)),
            light_state_command(Shape::Strip, Rgb::BLACK),
        ] {
            assert!(json::parse(&command).is_ok(), "{command}");
        }
    }

    #[test]
    fn accepts_colour_bulbs_and_strips() {
        let light = parse_system_info(&sysinfo("KL125(EU)", "")).unwrap();
        assert_eq!(light.shape, Shape::Light);
        assert_eq!(light.device_id, "8012AB");
        assert_eq!(light.firmware, "1.1.0");

        assert_eq!(
            parse_system_info(&sysinfo("KL420L5(US)", ""))
                .unwrap()
                .shape,
            Shape::Strip
        );
        assert_eq!(
            parse_system_info(&sysinfo("KL430(US)", "")).unwrap().shape,
            Shape::Strip
        );

        let mic = r#"{"system":{"get_sysinfo":{"sw_ver":"1","model":"LB130","mic_type":"IOT.SMARTBULB","deviceId":"1"}}}"#;
        assert_eq!(parse_system_info(mic).unwrap().shape, Shape::Light);
    }

    #[test]
    fn rejects_other_devices() {
        let plug = r#"{"system":{"get_sysinfo":{"model":"HS100","type":"IOT.SMARTPLUGSWITCH","deviceId":"1"}}}"#;
        assert!(parse_system_info(plug).is_err());

        let white = r#"{"system":{"get_sysinfo":{"model":"KL110","type":"IOT.SMARTBULB","is_color":0,"deviceId":"1"}}}"#;
        assert!(parse_system_info(white).is_err());

        assert!(
            parse_system_info(r#"{"system":{"get_sysinfo":{"type":"IOT.SMARTBULB"}}}"#).is_err()
        );
        assert!(parse_system_info("{}").is_err());
        assert!(parse_system_info("nonsense").is_err());
    }

    #[test]
    fn probe_builds_a_device_and_sets_colours() {
        let link = MockLink {
            requests: Vec::new(),
            answers: vec![sysinfo("KL430(US)", ""), "{}".into()],
        };
        let mut device = probe(&endpoint(), link).unwrap();

        assert_eq!(device.info().id, "net:kasa_smart:8012AB");
        assert_eq!(device.info().name, "Kasa Smart Desk");
        assert_eq!(device.info().kind, DeviceKind::LedStrip);
        assert_eq!(device.info().zones, [ZoneInfo::fixed("RGB Light", 1)]);
        assert_eq!(device.info().location, "IP: 192.168.1.50, KL430(US) 1.1.0");

        device.set_colors(&[Rgb::new(0, 0, 255)]).unwrap();

        assert_eq!(device.link.requests[0], SYSTEM_INFO_QUERY);
        assert!(device.link.requests[1].contains(r#""hue": 240"#));
        assert!(device.link.requests[1].contains("smartlife.iot.lightStrip"));
    }

    fn probed(model: &str) -> KasaDevice<MockLink> {
        let link = MockLink {
            requests: Vec::new(),
            answers: vec![sysinfo(model, ""), "{}".into(), "{}".into(), "{}".into()],
        };

        probe(&endpoint(), link).unwrap()
    }

    #[test]
    fn only_the_kl420_has_the_rainbow_mode() {
        for (model, names) in [
            ("KL125(EU)", vec!["Direct", "Off"]),
            ("KL430(US)", vec!["Direct", "Off"]),
            ("KL420L5(US)", vec!["Direct", "Rainbow", "Off"]),
        ] {
            let modes = probed(model).modes();

            assert!(check_modes(&modes).is_empty(), "{model}");
            assert_eq!(
                modes
                    .iter()
                    .map(|mode| mode.name.as_str())
                    .collect::<Vec<_>>(),
                names,
                "{model}"
            );
        }

        let modes = probed("KL420L5(US)").modes();
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 2, 1]
        );
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[2].flags, ModeFlags::NONE);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);
    }

    #[test]
    fn modes_send_the_openrgb_commands() {
        let mut strip = probed("KL420L5(US)");
        let modes = strip.modes();
        let settings = |index: usize| modes[index].settings(&ModeChoice::new(&modes[index].name));
        let colors = [Rgb::new(0, 255, 0)];

        strip.set_mode(0, &settings(0), &colors).unwrap();
        strip.set_mode(1, &settings(1), &colors).unwrap();
        strip.set_mode(2, &settings(2), &colors).unwrap();
        assert!(strip.set_mode(3, &settings(2), &colors).is_err());

        let requests = &strip.link.requests;
        assert_eq!(requests.len(), 4);
        assert_eq!(requests[1], light_state_command(Shape::Strip, colors[0]));
        assert_eq!(requests[2], RAINBOW_EFFECT_COMMAND);
        assert_eq!(requests[3], off_command(Shape::Strip));
        assert!(requests[2].starts_with(r#"{"smartlife.iot.lighting_effect":{"set_lighting_effect":{"custom":0,"direction":1,"duration":0,"enable":1,"#));
        assert!(requests[2].ends_with(r#""spread":12,"transition":1500,"type":"sequence"}}}}"#));
        assert!(requests[3].contains(r#""on_off":0"#));

        let mut light = probed("KL125(EU)");
        let modes = light.modes();
        light
            .set_mode(1, &modes[1].settings(&ModeChoice::new("Off")), &colors)
            .unwrap();
        assert_eq!(light.link.requests[1], off_command(Shape::Light));
        assert!(light.link.requests[1].contains("smartbulb.lightingservice"));
        assert!(light.set_mode(2, &modes[1].defaults, &colors).is_err());
    }

    #[test]
    fn probe_fails_without_answer() {
        let link = MockLink {
            requests: Vec::new(),
            answers: Vec::new(),
        };

        assert!(probe(&endpoint(), link).is_err());
    }

    #[test]
    fn reads_endpoints_from_the_configuration() {
        let root = json::parse(
            r#"{"version": 1, "devices": [], "network": {"kasa_smart": [
                {"ip": "192.168.1.50", "name": "Desk"},
                {"ip": "strip.lan", "port": 1234},
                {"name": "no address"},
                {"ip": ""}
            ]}}"#,
        )
        .unwrap();

        assert_eq!(
            endpoints_from_config(&root),
            Some(vec![
                KasaEndpoint {
                    host: "192.168.1.50".into(),
                    port: 9999,
                    name: "Desk".into()
                },
                KasaEndpoint {
                    host: "strip.lan".into(),
                    port: 1234,
                    name: "strip.lan".into()
                },
            ])
        );
        assert_eq!(endpoints_from_config(&json::parse("{}").unwrap()), None);
    }

    #[test]
    fn talks_to_a_local_listener() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = thread::spawn(move || {
            let mut seen = Vec::new();

            for answer in [sysinfo("KL125", ""), r#"{"ok":1}"#.to_string()] {
                let (mut stream, _) = listener.accept().unwrap();
                let mut length = [0u8; 4];
                stream.read_exact(&mut length).unwrap();
                let mut request = vec![0u8; u32::from_be_bytes(length) as usize];
                stream.read_exact(&mut request).unwrap();
                seen.push(String::from_utf8(decrypt(&request)).unwrap());
                stream.write_all(&encrypt(answer.as_bytes())).unwrap();
            }

            seen
        });

        let endpoint = KasaEndpoint {
            host: "127.0.0.1".into(),
            port,
            name: "Local".into(),
        };
        let link = TcpLink {
            host: endpoint.host.clone(),
            port,
        };
        let mut device = probe(&endpoint, link).unwrap();
        device.set_colors(&[Rgb::new(255, 0, 0)]).unwrap();

        let seen = server.join().unwrap();
        assert_eq!(seen[0], SYSTEM_INFO_QUERY);
        assert!(seen[1].contains(r#""hue": 0"#));
        assert!(seen[1].contains("smartbulb.lightingservice"));
    }

    #[test]
    fn imports_by_serial() {
        let controller = OpenRgbController {
            name: "Kasa Smart Desk".into(),
            vendor: "Kasa Smart".into(),
            serial: "8012AB".into(),
            location: "IP: 192.168.1.50".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let driver = KasaSmartDriver { endpoints: None };
        let config = driver.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "net:kasa_smart:8012AB");
        assert_eq!(config.name, "Desk");
        assert_eq!(config.colors, [Rgb::new(1, 2, 3)]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(0, 255, 0)];
        let mut fresh = probed("KL420L5(US)");
        fresh.set_colors(&colors).unwrap();
        let expected = fresh.link.requests[1].clone();

        let mut strip = probed("KL420L5(US)");
        strip.link.answers.extend(vec!["{}".to_string(); 4]);
        let modes = strip.modes();

        for index in [1, 2] {
            let settings = modes[index].settings(&ModeChoice::new(&modes[index].name));
            strip.set_mode(index, &settings, &colors).unwrap();
            strip.link.requests.clear();
            strip.set_colors(&colors).unwrap();

            // A plain light-state command, which replaces the running
            // effect and switches the device back on after Off.
            assert_eq!(
                strip.link.requests,
                std::slice::from_ref(&expected),
                "mode {index}"
            );
            assert!(expected.contains(r#""on_off":1"#));
        }
    }
}
