// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Philips Wiz smart bulbs, controlled over the local network (UDP).
//!
//! Ported from OpenRGB 1.1 `Controllers/PhilipsWizController` (Adam Honse,
//! GPL-2.0-or-later).
//!
//! # Endpoints
//!
//! Wiz bulbs are not discoverable on a bus; OpenRGB reads their addresses from
//! its `PhilipsWizDevices` settings. This driver reads the same information
//! from the bootrgb configuration file. The system configuration
//! (`/etc/bootrgb/config.json`) is tried first, then the user configuration;
//! the first file that has the key wins:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "network": {
//!     "philips_wiz": [
//!       { "ip": "192.168.1.60" },
//!       {
//!         "ip": "192.168.1.61",
//!         "use_cool_white": true,
//!         "use_warm_white": false,
//!         "selected_white_strategy": "Minimum",
//!         "brightness": 80,
//!         "scene": "Ocean"
//!       }
//!     ]
//!   }
//! }
//! ```
//!
//! `ip` is an address or host name. The key names of `use_cool_white`,
//! `use_warm_white` and `selected_white_strategy` (`Average`, `Minimum` or
//! anything else for "no white", default `Average`) are OpenRGB's.
//! `port` (default 38899), `brightness` (10-100, default 100) and `scene`
//! are bootrgb additions: OpenRGB offers the bulb's built-in scenes as
//! modes; here a configured `scene` (a name such as `Ocean` or `Warm white`,
//! or the Wiz scene number 1-32) replaces the colour. Device ids are
//! `net:philips_wiz:<ip>`.
//!
//! # Protocol
//!
//! JSON over UDP to port 38899, each datagram NUL terminated (OpenRGB sends
//! the terminator, so do we). Detection sends `{"method":"getSystemConfig"}`
//! (read only) and waits up to one second for the module name, firmware
//! version and MAC address; like OpenRGB the device is created even when it
//! does not answer, because UDP is fire and forget. Colours use `setPilot`
//! with `r`, `g`, `b`, the cool and warm white channels `c` and `w`,
//! `dimming` and `state` (off when every channel is zero, because the bulb
//! ignores 0, 0, 0). With the `Average` strategy the white level is
//! `(r + g + b) / 3`; with `Minimum` it is the smallest channel, which is
//! subtracted from the colours when a white channel is enabled; otherwise it
//! is 0.

use std::fs;
use std::io::ErrorKind;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "philips_wiz";
const DEVICE_NAME: &str = "Philips Wiz";
const VENDOR: &str = "Philips";
const DEFAULT_PORT: u16 = 38899;
const BRIGHTNESS_MIN: u8 = 10;
const BRIGHTNESS_MAX: u8 = 100;
const ANSWER_TIMEOUT: Duration = Duration::from_millis(1000);

/// OpenRGB's mode list: Wiz scene id and mode name.
const SCENES: [(u32, &str); 32] = [
    (1, "Ocean"),
    (2, "Romance"),
    (3, "Sunset"),
    (4, "Party"),
    (5, "Fireplace"),
    (6, "Cozy"),
    (7, "Forest"),
    (8, "Pastel Colors"),
    (9, "Wake up"),
    (10, "Bedtime"),
    (11, "Warm White"),
    (12, "Daylight"),
    (13, "Cool White"),
    (14, "Night light"),
    (15, "Focus"),
    (16, "Relax"),
    (17, "True colors"),
    (18, "TV time"),
    (19, "Plantgrowth"),
    (20, "Spring"),
    (21, "Summer"),
    (22, "Fall"),
    (23, "Deepdive"),
    (24, "Jungle"),
    (25, "Mojito"),
    (26, "Club"),
    (27, "Christmas"),
    (28, "Halloween"),
    (29, "Candlelight"),
    (30, "Golden white"),
    (31, "Pulse"),
    (32, "Steampunk"),
];

/// How the white channels are derived from a colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WhiteStrategy {
    Average,
    Minimum,
    /// Anything else: no white.
    None,
}

impl WhiteStrategy {
    fn parse(text: &str) -> WhiteStrategy {
        match text {
            "Average" => WhiteStrategy::Average,
            "Minimum" => WhiteStrategy::Minimum,
            _ => WhiteStrategy::None,
        }
    }
}

/// One configured bulb.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WizEndpoint {
    /// IP address or host name.
    pub host: String,
    pub port: u16,
    pub use_cool_white: bool,
    pub use_warm_white: bool,
    pub white_strategy: WhiteStrategy,
    pub brightness: u8,
    /// Wiz scene id; when set it is sent instead of the colour.
    pub scene: Option<u32>,
}

impl WizEndpoint {
    fn id(&self) -> String {
        if self.port == DEFAULT_PORT {
            format!("net:{DRIVER_NAME}:{}", self.host)
        } else {
            format!("net:{DRIVER_NAME}:{}:{}", self.host, self.port)
        }
    }
}

/// The wiz scene id for a configured name or number.
pub fn scene_from_value(value: &Value) -> Option<u32> {
    if let Some(number) = value.as_f64() {
        let id = number as u32;
        return SCENES.iter().any(|(scene, _)| *scene == id).then_some(id);
    }

    let wanted = normalise(value.as_str()?);

    SCENES
        .iter()
        .find(|(_, name)| normalise(name) == wanted)
        .map(|(id, _)| *id)
}

fn normalise(name: &str) -> String {
    name.chars()
        .filter(|c| c.is_alphanumeric())
        .flat_map(char::to_lowercase)
        .collect()
}

/// The `network.philips_wiz` list of a configuration document. Entries
/// without a usable `ip` are skipped.
pub fn endpoints_from_config(root: &Value) -> Option<Vec<WizEndpoint>> {
    let list = root.get("network")?.get("philips_wiz")?.as_array()?;

    Some(
        list.iter()
            .filter_map(|entry| {
                let host = entry.get("ip")?.as_str()?.trim().to_string();

                if host.is_empty() {
                    return None;
                }

                let flag = |key: &str| entry.get(key).and_then(Value::as_bool).unwrap_or(false);
                let port = entry
                    .get("port")
                    .and_then(Value::as_f64)
                    .filter(|port| (1.0..=65535.0).contains(port))
                    .map_or(DEFAULT_PORT, |port| port as u16);
                let brightness = entry
                    .get("brightness")
                    .and_then(Value::as_f64)
                    .map_or(BRIGHTNESS_MAX, |value| {
                        value.clamp(f64::from(BRIGHTNESS_MIN), f64::from(BRIGHTNESS_MAX)) as u8
                    });

                Some(WizEndpoint {
                    host,
                    port,
                    use_cool_white: flag("use_cool_white"),
                    use_warm_white: flag("use_warm_white"),
                    white_strategy: entry
                        .get("selected_white_strategy")
                        .and_then(Value::as_str)
                        .map_or(WhiteStrategy::Average, WhiteStrategy::parse),
                    brightness,
                    scene: entry.get("scene").and_then(scene_from_value),
                })
            })
            .collect(),
    )
}

/// What the bulb reports about itself (`getSystemConfig`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SystemConfig {
    pub firmware: String,
    pub module_name: String,
    pub mac: String,
}

/// Parses a `getSystemConfig` answer; `None` for other messages.
pub fn parse_system_config(text: &str) -> Option<SystemConfig> {
    let text = text.trim_end_matches('\0');
    let root = json::parse(text).ok()?;

    if root.get("method")?.as_str()? != "getSystemConfig" {
        return None;
    }

    let result = root.get("result")?;
    let field = |key: &str| {
        result
            .get(key)
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string()
    };

    Some(SystemConfig {
        firmware: field("fwVersion"),
        module_name: field("moduleName"),
        mac: field("mac"),
    })
}

/// The channel values of one `setPilot` colour command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Pilot {
    r: u8,
    g: u8,
    b: u8,
    c: u8,
    w: u8,
    state: bool,
}

/// OpenRGB `SetColor`: derive the white channels, and decide on/off.
fn pilot_for(endpoint: &WizEndpoint, color: Rgb) -> Pilot {
    let (mut r, mut g, mut b) = (color.r, color.g, color.b);
    let white = match endpoint.white_strategy {
        WhiteStrategy::Average => ((u16::from(r) + u16::from(g) + u16::from(b)) / 3) as u8,
        WhiteStrategy::Minimum => {
            let white = r.min(g).min(b);

            if endpoint.use_cool_white || endpoint.use_warm_white {
                r -= white;
                g -= white;
                b -= white;
            }

            white
        }
        WhiteStrategy::None => 0,
    };

    Pilot {
        r,
        g,
        b,
        c: if endpoint.use_cool_white { white } else { 0 },
        w: if endpoint.use_warm_white { white } else { 0 },
        state: !(r == 0 && g == 0 && b == 0 && white == 0),
    }
}

/// The datagram of a colour, with OpenRGB's (sorted) key order.
fn color_command(endpoint: &WizEndpoint, color: Rgb) -> String {
    let pilot = pilot_for(endpoint, color);

    format!(
        "{{\"method\":\"setPilot\",\"params\":{{\"b\":{},\"c\":{},\"dimming\":{},\"g\":{},\"r\":{},\"state\":{},\"w\":{}}}}}",
        pilot.b, pilot.c, endpoint.brightness, pilot.g, pilot.r, pilot.state, pilot.w
    )
}

/// The datagram of a scene.
fn scene_command(scene: u32, brightness: u8) -> String {
    format!(
        "{{\"method\":\"setPilot\",\"params\":{{\"dimming\":{brightness},\"sceneId\":{scene}}}}}"
    )
}

const SYSTEM_CONFIG_REQUEST: &str = "{\"method\":\"getSystemConfig\"}";

/// A UDP conversation with one bulb.
trait Link: Send {
    fn send(&mut self, message: &str) -> Result<(), Error>;
    /// The next datagram within `timeout`, if any.
    fn receive(&mut self, timeout: Duration) -> Option<String>;
}

struct UdpLink {
    socket: UdpSocket,
}

impl UdpLink {
    fn open(host: &str, port: u16) -> Result<UdpLink, Error> {
        let address: SocketAddr = (host, port)
            .to_socket_addrs()
            .map_err(|err| Error::io(format!("resolving {host}"), err))?
            .next()
            .ok_or_else(|| Error::protocol(format!("{host} has no address")))?;
        let local = if address.is_ipv4() {
            "0.0.0.0:0"
        } else {
            "[::]:0"
        };
        let socket =
            UdpSocket::bind(local).map_err(|err| Error::io("opening a UDP socket", err))?;

        socket
            .connect(address)
            .map_err(|err| Error::io(format!("connecting to {address}"), err))?;
        socket
            .set_write_timeout(Some(Duration::from_secs(1)))
            .map_err(|err| Error::io("setting the write timeout", err))?;

        Ok(UdpLink { socket })
    }
}

impl Link for UdpLink {
    fn send(&mut self, message: &str) -> Result<(), Error> {
        // OpenRGB sends the terminating NUL as well
        let mut datagram = message.as_bytes().to_vec();
        datagram.push(0);

        self.socket
            .send(&datagram)
            .map(|_| ())
            .map_err(|err| Error::io("sending a datagram", err))
    }

    fn receive(&mut self, timeout: Duration) -> Option<String> {
        self.socket
            .set_read_timeout(Some(timeout.max(Duration::from_millis(1))))
            .ok()?;

        let mut buffer = [0u8; 1024];

        match self.socket.recv(&mut buffer) {
            Ok(length) => Some(String::from_utf8_lossy(&buffer[..length]).into_owned()),
            Err(err) if matches!(err.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => None,
            Err(_) => None,
        }
    }
}

/// Asks the bulb about itself; waits at most `timeout`.
fn request_system_config(
    link: &mut dyn Link,
    timeout: Duration,
) -> Result<Option<SystemConfig>, Error> {
    link.send(SYSTEM_CONFIG_REQUEST)?;

    let deadline = Instant::now() + timeout;

    loop {
        let left = deadline.saturating_duration_since(Instant::now());

        if left.is_zero() {
            return Ok(None);
        }

        match link.receive(left) {
            Some(text) => {
                if let Some(config) = parse_system_config(&text) {
                    return Ok(Some(config));
                }
            }
            None => return Ok(None),
        }
    }
}

struct PhilipsWiz {
    info: DeviceInfo,
    endpoint: WizEndpoint,
    link: Box<dyn Link>,
}

impl Device for PhilipsWiz {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Some(color) = colors.first() else {
            return Err(Error::protocol("the Wiz light needs one colour"));
        };

        let command = match self.endpoint.scene {
            Some(scene) => scene_command(scene, self.endpoint.brightness),
            None => color_command(&self.endpoint, *color),
        };

        self.link.send(&command)
    }
}

fn build_info(endpoint: &WizEndpoint) -> DeviceInfo {
    DeviceInfo {
        id: endpoint.id(),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: format!("IP: {}", endpoint.host),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("RGB Light", 1)],
    }
}

fn connect(endpoint: &WizEndpoint, link: Box<dyn Link>) -> PhilipsWiz {
    PhilipsWiz {
        info: build_info(endpoint),
        endpoint: endpoint.clone(),
        link,
    }
}

/// The endpoints of the first configuration file that lists some, system
/// configuration before the user's. Problems go to `problems`.
fn load_endpoints(problems: &mut Vec<String>) -> Vec<WizEndpoint> {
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

/// The Wiz driver. Without explicit endpoints it reads them from the
/// configuration files when detection runs.
struct PhilipsWizDriver {
    endpoints: Option<Vec<WizEndpoint>>,
}

impl Driver for PhilipsWizDriver {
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
            if !ctx.claim(format!("udp:{}:{}", endpoint.host, endpoint.port)) {
                continue;
            }

            let mut link = match UdpLink::open(&endpoint.host, endpoint.port) {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("{}: {err}", endpoint.host));
                    continue;
                }
            };

            match request_system_config(&mut link, ANSWER_TIMEOUT) {
                Ok(Some(config)) => ctx.log(format!(
                    "{}: {} firmware {} ({})",
                    endpoint.host, config.module_name, config.firmware, config.mac
                )),
                Ok(None) => ctx.log(format!("{}: no answer to getSystemConfig", endpoint.host)),
                Err(err) => {
                    ctx.log(format!("{}: {err}", endpoint.host));
                    continue;
                }
            }

            devices.push(Box::new(connect(endpoint, Box::new(link))));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
            return None;
        }

        let host = controller.location.strip_prefix("IP: ")?.trim();

        if host.is_empty() {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.len() != 1 {
            return None;
        }

        let endpoint = WizEndpoint {
            host: host.to_string(),
            port: DEFAULT_PORT,
            use_cool_white: false,
            use_warm_white: false,
            white_strategy: WhiteStrategy::Average,
            brightness: BRIGHTNESS_MAX,
            scene: None,
        };

        Some(DeviceConfig::new(endpoint.id(), DEVICE_NAME, colors))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PhilipsWizDriver { endpoints: None })]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Script {
        sent: Vec<String>,
        answers: VecDeque<String>,
    }

    struct FakeLink(Arc<Mutex<Script>>);

    impl Link for FakeLink {
        fn send(&mut self, message: &str) -> Result<(), Error> {
            self.0.lock().unwrap().sent.push(message.to_string());
            Ok(())
        }

        fn receive(&mut self, _timeout: Duration) -> Option<String> {
            self.0.lock().unwrap().answers.pop_front()
        }
    }

    fn endpoint() -> WizEndpoint {
        WizEndpoint {
            host: "192.168.1.60".into(),
            port: DEFAULT_PORT,
            use_cool_white: false,
            use_warm_white: false,
            white_strategy: WhiteStrategy::Average,
            brightness: 100,
            scene: None,
        }
    }

    #[test]
    fn reads_endpoints_with_openrgb_key_names() {
        let root = json::parse(
            r#"{"network":{"philips_wiz":[
                {"ip":"10.0.0.2"},
                {"ip":"bulb.lan","port":1234,"use_cool_white":true,"use_warm_white":true,
                 "selected_white_strategy":"Minimum","brightness":3,"scene":"warm white"},
                {"name":"no address"},
                {"ip":" "}
            ]}}"#,
        )
        .unwrap();
        let endpoints = endpoints_from_config(&root).unwrap();

        assert_eq!(endpoints.len(), 2);
        assert_eq!(endpoints[0], endpoint_with_host("10.0.0.2"));
        assert_eq!(endpoints[1].port, 1234);
        assert!(endpoints[1].use_cool_white && endpoints[1].use_warm_white);
        assert_eq!(endpoints[1].white_strategy, WhiteStrategy::Minimum);
        assert_eq!(endpoints[1].brightness, BRIGHTNESS_MIN);
        assert_eq!(endpoints[1].scene, Some(11));
        assert_eq!(endpoints_from_config(&json::parse("{}").unwrap()), None);
    }

    fn endpoint_with_host(host: &str) -> WizEndpoint {
        WizEndpoint {
            host: host.into(),
            ..endpoint()
        }
    }

    #[test]
    fn scene_names_and_numbers() {
        let by_name = |name: &str| scene_from_value(&Value::String(name.into()));

        assert_eq!(by_name("Ocean"), Some(1));
        assert_eq!(by_name("tv-time"), Some(18));
        assert_eq!(by_name("Golden White"), Some(30));
        assert_eq!(by_name("Steampunk"), Some(32));
        assert_eq!(by_name("Direct"), None);
        assert_eq!(scene_from_value(&Value::Number(17.0)), Some(17));
        assert_eq!(scene_from_value(&Value::Number(0.0)), None);
        assert_eq!(scene_from_value(&Value::Number(33.0)), None);
    }

    #[test]
    fn average_white_strategy() {
        let pilot = pilot_for(&endpoint(), Rgb::new(30, 60, 90));

        // Average white is 60, but neither white channel is enabled
        assert_eq!(
            pilot,
            Pilot {
                r: 30,
                g: 60,
                b: 90,
                c: 0,
                w: 0,
                state: true
            }
        );

        let mut warm = endpoint();
        warm.use_warm_white = true;
        let pilot = pilot_for(&warm, Rgb::new(30, 60, 90));
        assert_eq!((pilot.c, pilot.w), (0, 60));
    }

    #[test]
    fn minimum_white_strategy_subtracts_only_with_a_white_channel() {
        let mut minimum = endpoint();
        minimum.white_strategy = WhiteStrategy::Minimum;

        let pilot = pilot_for(&minimum, Rgb::new(30, 60, 90));
        assert_eq!((pilot.r, pilot.g, pilot.b), (30, 60, 90));

        minimum.use_cool_white = true;
        let pilot = pilot_for(&minimum, Rgb::new(30, 60, 90));
        assert_eq!(
            (pilot.r, pilot.g, pilot.b, pilot.c, pilot.w),
            (0, 30, 60, 30, 0)
        );
    }

    #[test]
    fn black_turns_the_bulb_off_but_white_does_not() {
        let pilot = pilot_for(&endpoint(), Rgb::BLACK);
        assert!(!pilot.state);

        // Minimum strategy with white channels: grey is all white
        let mut minimum = endpoint();
        minimum.white_strategy = WhiteStrategy::Minimum;
        minimum.use_warm_white = true;
        let pilot = pilot_for(&minimum, Rgb::new(50, 50, 50));
        assert_eq!((pilot.r, pilot.g, pilot.b, pilot.w), (0, 0, 0, 50));
        assert!(pilot.state);

        let mut none = endpoint();
        none.white_strategy = WhiteStrategy::None;
        assert_eq!(pilot_for(&none, Rgb::new(10, 20, 30)).c, 0);
    }

    #[test]
    fn colour_command_uses_openrgb_key_order() {
        let mut bulb = endpoint();
        bulb.brightness = 80;

        assert_eq!(
            color_command(&bulb, Rgb::new(255, 128, 0)),
            r#"{"method":"setPilot","params":{"b":0,"c":0,"dimming":80,"g":128,"r":255,"state":true,"w":0}}"#
        );
        assert_eq!(
            color_command(&bulb, Rgb::BLACK),
            r#"{"method":"setPilot","params":{"b":0,"c":0,"dimming":80,"g":0,"r":0,"state":false,"w":0}}"#
        );
        assert_eq!(
            scene_command(4, 100),
            r#"{"method":"setPilot","params":{"dimming":100,"sceneId":4}}"#
        );

        // Both commands are valid JSON
        assert!(json::parse(&color_command(&bulb, Rgb::WHITE)).is_ok());
    }

    #[test]
    fn parses_system_config_answers() {
        let text = r#"{"method":"getSystemConfig","env":"pro","result":{"mac":"a8bb50112233","fwVersion":"1.25.0","moduleName":"ESP01_SHRGB_03"}}"#;
        let config = parse_system_config(&format!("{text}\0")).unwrap();

        assert_eq!(config.mac, "a8bb50112233");
        assert_eq!(config.firmware, "1.25.0");
        assert_eq!(config.module_name, "ESP01_SHRGB_03");
        assert_eq!(
            parse_system_config(r#"{"method":"setPilot","result":{}}"#),
            None
        );
        assert_eq!(parse_system_config("garbage"), None);
    }

    #[test]
    fn detection_exchange_skips_unrelated_datagrams() {
        let script = Arc::new(Mutex::new(Script::default()));
        script.lock().unwrap().answers.extend([
            r#"{"method":"syncPilot","params":{}}"#.to_string(),
            r#"{"method":"getSystemConfig","result":{"mac":"aa","fwVersion":"1","moduleName":"M"}}"#
                .to_string(),
        ]);

        let mut link = FakeLink(script.clone());
        let config = request_system_config(&mut link, Duration::from_secs(1)).unwrap();

        assert_eq!(config.unwrap().module_name, "M");
        assert_eq!(script.lock().unwrap().sent, [SYSTEM_CONFIG_REQUEST]);

        // No answer at all: still a result, not an error
        let mut silent = FakeLink(Arc::new(Mutex::new(Script::default())));
        assert_eq!(
            request_system_config(&mut silent, Duration::from_secs(1)).unwrap(),
            None
        );
    }

    #[test]
    fn device_sends_colour_or_scene() {
        let script = Arc::new(Mutex::new(Script::default()));
        let mut device = connect(&endpoint(), Box::new(FakeLink(script.clone())));

        assert_eq!(device.info().id, "net:philips_wiz:192.168.1.60");
        assert_eq!(device.info().led_count(), 1);
        assert!(device.set_colors(&[]).is_err());

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert!(script.lock().unwrap().sent[0].contains("\"r\":1"));

        let mut scene = endpoint();
        scene.scene = Some(1);
        let mut device = connect(&scene, Box::new(FakeLink(script.clone())));
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert!(script.lock().unwrap().sent[1].contains("\"sceneId\":1"));
    }

    #[test]
    fn non_default_ports_are_part_of_the_id() {
        let mut other = endpoint();
        other.port = 1234;
        assert_eq!(other.id(), "net:philips_wiz:192.168.1.60:1234");
    }

    #[test]
    fn imports_openrgb_controllers_by_ip() {
        let driver = PhilipsWizDriver { endpoints: None };
        let controller = OpenRgbController {
            name: "Philips Wiz".into(),
            vendor: "Philips".into(),
            location: "IP: 192.168.1.60".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = driver.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "net:philips_wiz:192.168.1.60");
        assert_eq!(config.colors, [Rgb::new(1, 2, 3)]);

        let other = OpenRgbController {
            name: "Kasa".into(),
            ..controller
        };
        assert!(driver.import_openrgb(&other).is_none());
    }
}
