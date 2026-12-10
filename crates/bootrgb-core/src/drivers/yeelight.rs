// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Yeelight Wi-Fi colour bulbs and strips over the LAN control protocol
//! (JSON over TCP port 55443).
//!
//! Ported from OpenRGB release 1.1 `Controllers/YeelightController`
//! (Adam Honse, GPL-2.0-or-later). OpenRGB takes the bulbs from its
//! settings file (`YeelightDevices`); there is nothing to detect on the
//! network, so bootrgb takes them from its configuration.
//!
//! # Configuration
//!
//! A `network.yeelight` list in `/etc/bootrgb/config.json` (and in the
//! user's `config.json`, merged by IP address):
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [
//!     { "id": "net:yeelight:192.168.1.50", "name": "Yeelight",
//!       "enabled": true, "colors": ["ff8000"], "zone_sizes": [] }
//!   ],
//!   "network": {
//!     "yeelight": [
//!       { "ip": "192.168.1.50", "host_ip": "", "music_mode": false }
//!     ]
//!   }
//! }
//! ```
//!
//! `ip` is the bulb's address or host name (required), `host_ip` this
//! computer's address as the bulb sees it (optional; music mode only,
//! guessed from the route to the bulb when empty), `music_mode` selects
//! OpenRGB's music mode (optional, default false). The device id is
//! `net:yeelight:<ip>`. The bulb's LAN control must be enabled in the
//! Yeelight app.
//!
//! Reading `network.yeelight` needs no core change, but the core
//! configuration writer drops keys it does not know, so a GUI that saves the
//! configuration must preserve the `network` section (see the integration
//! notes).
//!
//! # Detection
//!
//! One device per configured bulb, without any network traffic (OpenRGB
//! connects in the controller constructor and sends `set_power`; here that
//! happens in the first [`Device::set_colors`]). Detection is identical in a
//! dry run.
//!
//! # Writes
//!
//! Each `set_colors` call is a TCP connection with short timeouts:
//!
//! - the first call per run: `set_power ["on","sudden",0,2]` (OpenRGB's
//!   constructor sends it),
//! - `start_cf [1, 1, "50,1,<0xRRGGBB>,<brightness>"]`, a one-frame colour
//!   flow, because plain `set_rgb` loses the brightness. Brightness is the
//!   largest channel scaled to 1-100 (OpenRGB truncates and may send 0,
//!   which the bulb ignores).
//!
//! Black switches the bulb off instead (`set_power ["off","sudden",0]`): the
//! bulb cannot show black, and OpenRGB's black colour flow is ignored.
//! OpenRGB sends a trailing NUL byte after each command; it is left out.
//!
//! Music mode (`music_mode: true`): after `set_power`, a TCP server is
//! opened from port 55444 upwards, the bulb is told to connect to it with
//! `set_music [1, "<host ip>", <port>]`, and colour flows go over that
//! connection, which has no rate limit. The server waits at most 5 s for
//! the bulb. Nothing is saved on the bulb.
//!
//! # Modes
//!
//! One mode with value 0 and per-LED colours, as in OpenRGB's
//! `RGBController_Yeelight`: "Direct" with music mode (which takes fast
//! updates) and "Static" without it (so that effect engines leave the slow
//! interface alone). Its `DeviceUpdateMode()` does nothing; the colour goes
//! out as in `set_colors`. No zone modes, no effects.

use std::io::{self, Read, Write};
use std::net::{IpAddr, SocketAddr, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
use std::thread::sleep;
use std::time::{Duration, Instant};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "yeelight";
const NAME: &str = "Yeelight";
const VENDOR: &str = "Yeelight";

const CONTROL_PORT: u16 = 55443;
const MUSIC_PORT_START: u16 = 55444;
const CONNECT_TIMEOUT: Duration = Duration::from_secs(2);
const IO_TIMEOUT: Duration = Duration::from_secs(2);
const REPLY_TIMEOUT: Duration = Duration::from_secs(1);
const MUSIC_ACCEPT_TIMEOUT: Duration = Duration::from_secs(5);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Yeelight)]
}

/// One configured bulb.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct YeelightEndpoint {
    /// IP address or host name.
    pub ip: String,
    /// This computer's address for the bulb to connect to (music mode);
    /// empty = work it out.
    pub host_ip: String,
    pub music_mode: bool,
}

impl YeelightEndpoint {
    pub fn device_id(&self) -> String {
        format!("net:yeelight:{}", self.ip)
    }
}

/// The bulbs of a configuration document's `network.yeelight` array.
/// Entries without an `ip` are ignored.
pub fn endpoints_from_value(document: &Value) -> Vec<YeelightEndpoint> {
    let Some(list) = document
        .get("network")
        .and_then(|network| network.get("yeelight"))
        .and_then(Value::as_array)
    else {
        return Vec::new();
    };

    list.iter()
        .filter_map(|entry| {
            let ip = entry.get("ip")?.as_str()?.trim();

            (!ip.is_empty()).then(|| YeelightEndpoint {
                ip: ip.to_string(),
                host_ip: entry
                    .get("host_ip")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim()
                    .to_string(),
                music_mode: entry
                    .get("music_mode")
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
            })
        })
        .collect()
}

/// The bulbs of a configuration file's text; empty when it does not parse.
pub fn endpoints_from_text(text: &str) -> Vec<YeelightEndpoint> {
    json::parse(text)
        .map(|document| endpoints_from_value(&document))
        .unwrap_or_default()
}

/// The system configuration's bulbs, then the user's ones, without
/// repeated addresses.
fn load_endpoints() -> Vec<YeelightEndpoint> {
    let mut paths = vec![config::system_config_path()];
    paths.extend(config::user_config_path());

    let mut endpoints: Vec<YeelightEndpoint> = Vec::new();

    for path in paths {
        let Ok(text) = std::fs::read_to_string(path) else {
            continue;
        };

        for endpoint in endpoints_from_text(&text) {
            if !endpoints.iter().any(|known| known.ip == endpoint.ip) {
                endpoints.push(endpoint);
            }
        }
    }

    endpoints
}

fn json_string(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');

    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }

    out.push('"');
    out
}

/// `set_power ["on","sudden",0,2]`, with the CRLF terminator.
pub fn power_on_command() -> String {
    "{\"id\":1,\"method\":\"set_power\",\"params\":[\"on\",\"sudden\",0,2]}\r\n".to_string()
}

/// `set_power ["off","sudden",0]`.
pub fn power_off_command() -> String {
    "{\"id\":1,\"method\":\"set_power\",\"params\":[\"off\",\"sudden\",0]}\r\n".to_string()
}

/// `set_music [1, host, port]`.
pub fn music_command(host_ip: &str, port: u16) -> String {
    format!(
        "{{\"id\":1,\"method\":\"set_music\",\"params\":[1,{},{port}]}}\r\n",
        json_string(host_ip)
    )
}

/// OpenRGB `YeelightController::SetColor`: a one-frame colour flow with
/// the brightness taken from the largest channel (at least 1).
pub fn color_command(color: Rgb) -> String {
    let max = color.r.max(color.g).max(color.b);
    let brightness = ((100.0f32 * (f32::from(max) / 255.0)) as u32).max(1);
    let flow = format!("50,1,{},{brightness}", color.to_u32());

    format!(
        "{{\"id\":1,\"method\":\"start_cf\",\"params\":[1,1,{}]}}\r\n",
        json_string(&flow)
    )
}

struct Yeelight;

impl Driver for Yeelight {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for endpoint in load_endpoints() {
            if !ctx.claim(format!("net:yeelight:{}", endpoint.ip)) {
                continue;
            }

            devices.push(Box::new(YeelightDevice::new(endpoint)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME || controller.vendor != VENDOR {
            return None;
        }

        let ip = controller.location.strip_prefix("IP: ")?.trim();
        let colors = controller.effective_colors();

        if ip.is_empty() || colors.len() != 1 {
            return None;
        }

        let endpoint = YeelightEndpoint {
            ip: ip.to_string(),
            ..Default::default()
        };

        Some(DeviceConfig::new(endpoint.device_id(), NAME, colors))
    }
}

/// The accepted music mode connection; the listener stays open for as long
/// as the bulb is connected.
struct MusicLink {
    stream: TcpStream,
    _listener: TcpListener,
}

struct YeelightDevice {
    info: DeviceInfo,
    endpoint: YeelightEndpoint,
    control_port: u16,
    music_port_start: u16,
    powered: bool,
    music: Option<MusicLink>,
}

impl YeelightDevice {
    fn new(endpoint: YeelightEndpoint) -> YeelightDevice {
        YeelightDevice {
            info: DeviceInfo {
                id: endpoint.device_id(),
                name: NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Other,
                location: format!("IP: {}", endpoint.ip),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("RGB Light", 1)],
            },
            endpoint,
            control_port: CONTROL_PORT,
            music_port_start: MUSIC_PORT_START,
            powered: false,
            music: None,
        }
    }

    fn err(&self, what: &str, source: io::Error) -> Error {
        Error::io(format!("Yeelight {}: {what}", self.endpoint.ip), source)
    }

    fn connect(&self) -> io::Result<TcpStream> {
        let mut last = io::Error::new(io::ErrorKind::NotFound, "the address does not resolve");

        for address in (self.endpoint.ip.as_str(), self.control_port).to_socket_addrs()? {
            match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
                Ok(stream) => {
                    stream.set_write_timeout(Some(IO_TIMEOUT))?;
                    stream.set_nodelay(true)?;
                    return Ok(stream);
                }
                Err(err) => last = err,
            }
        }

        Err(last)
    }

    /// Sends the commands on a fresh connection and reads the replies (the
    /// bulb answers each command with one line), so the connection is not
    /// closed on unread data.
    fn exchange(&self, commands: &[String]) -> Result<(), Error> {
        let mut stream = self.connect().map_err(|err| self.err("connecting", err))?;

        stream
            .write_all(commands.concat().as_bytes())
            .and_then(|()| stream.flush())
            .map_err(|err| self.err("sending", err))?;

        let replies = read_replies(&mut stream, commands.len());

        if let Some(error) = replies.lines().find(|line| line.contains("\"error\"")) {
            return Err(Error::protocol(format!(
                "Yeelight {} refused a command: {}",
                self.endpoint.ip,
                error.trim()
            )));
        }

        Ok(())
    }

    /// Opens the music mode server and tells the bulb to connect to it.
    fn open_music(&mut self) -> Result<(), Error> {
        let host = if self.endpoint.host_ip.is_empty() {
            local_address_for(&self.endpoint.ip, self.control_port)
                .ok_or_else(|| {
                    Error::config(format!(
                        "Yeelight {}: cannot work out this computer's address, set host_ip",
                        self.endpoint.ip
                    ))
                })?
                .to_string()
        } else {
            self.endpoint.host_ip.clone()
        };

        let (listener, port) = bind_music_server(self.music_port_start)
            .ok_or_else(|| Error::config("Yeelight: no free port for music mode"))?;

        self.exchange(&[power_on_command(), music_command(&host, port)])?;
        self.powered = true;

        let stream = accept_within(&listener, MUSIC_ACCEPT_TIMEOUT)
            .map_err(|err| self.err("waiting for the bulb to connect in music mode", err))?;

        self.music = Some(MusicLink {
            stream,
            _listener: listener,
        });
        Ok(())
    }
}

/// Reads until `count` reply lines arrived or the bulb stops talking.
fn read_replies(stream: &mut TcpStream, count: usize) -> String {
    let deadline = Instant::now() + REPLY_TIMEOUT;
    let mut text = String::new();
    let mut chunk = [0u8; 256];

    while text.matches('\n').count() < count {
        let left = deadline.saturating_duration_since(Instant::now());

        if left.is_zero() || stream.set_read_timeout(Some(left)).is_err() {
            break;
        }

        match stream.read(&mut chunk) {
            Ok(0) | Err(_) => break,
            Ok(read) => text.push_str(&String::from_utf8_lossy(&chunk[..read])),
        }
    }

    text
}

/// Binds the first free port from `start`; `start == 0` lets the system
/// choose.
fn bind_music_server(start: u16) -> Option<(TcpListener, u16)> {
    let mut port = u32::from(start);

    while port <= 65535 {
        if let Ok(listener) = TcpListener::bind(("0.0.0.0", port as u16)) {
            let bound = listener.local_addr().ok()?.port();
            return Some((listener, bound));
        }

        port += 1;
    }

    None
}

fn accept_within(listener: &TcpListener, timeout: Duration) -> io::Result<TcpStream> {
    listener.set_nonblocking(true)?;
    let deadline = Instant::now() + timeout;

    loop {
        match listener.accept() {
            Ok((stream, _)) => {
                stream.set_nonblocking(false)?;
                stream.set_write_timeout(Some(IO_TIMEOUT))?;
                stream.set_nodelay(true)?;
                return Ok(stream);
            }
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                if Instant::now() >= deadline {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "timed out"));
                }

                sleep(Duration::from_millis(50));
            }
            Err(err) => return Err(err),
        }
    }
}

/// The local address the system would use to reach `target` (no packet is
/// sent: connecting a UDP socket only selects the route).
fn local_address_for(target: &str, port: u16) -> Option<IpAddr> {
    let address: SocketAddr = (target, port).to_socket_addrs().ok()?.next()?;
    let bind = if address.is_ipv4() {
        "0.0.0.0:0"
    } else {
        "[::]:0"
    };
    let socket = UdpSocket::bind(bind).ok()?;

    socket.connect(address).ok()?;
    Some(socket.local_addr().ok()?.ip())
}

impl Device for YeelightDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{NAME} takes 1 colour, got {}",
                colors.len()
            )));
        };

        if *color == Rgb::BLACK {
            self.powered = false;
            return self.exchange(&[power_off_command()]);
        }

        if self.endpoint.music_mode {
            if self.music.is_none() {
                self.open_music()?;
            }

            let link = self.music.as_mut().expect("opened above");
            let result = link.stream.write_all(color_command(*color).as_bytes());

            return result.map_err(|err| {
                self.music = None;
                self.err("sending in music mode", err)
            });
        }

        let mut commands = Vec::new();

        if !self.powered {
            commands.push(power_on_command());
        }

        commands.push(color_command(*color));
        self.exchange(&commands)?;
        self.powered = true;
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.endpoint.music_mode)
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // Direct or Static: the colour, as set_colors sends it
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported("Yeelight: no such mode")),
        }
    }
}

/// OpenRGB's mode list: one per-LED colour mode with value 0, named
/// "Direct" in music mode and "Static" otherwise.
fn mode_list(music_mode: bool) -> Vec<ModeInfo> {
    let name = if music_mode { "Direct" } else { "Static" };

    vec![ModeInfo::new(name, 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::io::{BufRead, BufReader};
    use std::net::Ipv4Addr;
    use std::sync::mpsc;
    use std::thread;

    #[test]
    fn commands_match_openrgb() {
        assert_eq!(
            power_on_command(),
            "{\"id\":1,\"method\":\"set_power\",\"params\":[\"on\",\"sudden\",0,2]}\r\n"
        );
        assert_eq!(
            color_command(Rgb::new(255, 0, 0)),
            "{\"id\":1,\"method\":\"start_cf\",\"params\":[1,1,\"50,1,16711680,100\"]}\r\n"
        );
        assert_eq!(
            color_command(Rgb::new(0x10, 0x20, 0x80)),
            "{\"id\":1,\"method\":\"start_cf\",\"params\":[1,1,\"50,1,1056896,50\"]}\r\n"
        );
        // Brightness never drops to 0
        assert!(color_command(Rgb::new(1, 0, 0)).contains(",1\"]}"));
        assert_eq!(
            music_command("192.168.1.2", 55444),
            "{\"id\":1,\"method\":\"set_music\",\"params\":[1,\"192.168.1.2\",55444]}\r\n"
        );
        assert!(power_off_command().contains("\"off\""));
    }

    #[test]
    fn parses_endpoints() {
        let text = r#"{
            "version": 1,
            "devices": [],
            "network": {"yeelight": [
                {"ip": "192.168.1.50"},
                {"ip": " 10.0.0.7 ", "host_ip": "10.0.0.2", "music_mode": true},
                {"host_ip": "1.2.3.4"},
                {"ip": ""}
            ]}
        }"#;

        assert_eq!(
            endpoints_from_text(text),
            vec![
                YeelightEndpoint {
                    ip: "192.168.1.50".into(),
                    host_ip: String::new(),
                    music_mode: false
                },
                YeelightEndpoint {
                    ip: "10.0.0.7".into(),
                    host_ip: "10.0.0.2".into(),
                    music_mode: true
                },
            ]
        );
        assert!(endpoints_from_text("{}").is_empty());
        assert!(endpoints_from_text("not json").is_empty());
        assert_eq!(
            YeelightEndpoint {
                ip: "10.0.0.7".into(),
                ..Default::default()
            }
            .device_id(),
            "net:yeelight:10.0.0.7"
        );
    }

    #[test]
    fn mode_name_follows_music_mode() {
        for (music_mode, name) in [(true, "Direct"), (false, "Static")] {
            let device = test_device(1, music_mode);
            let modes = device.modes();

            assert!(check_modes(&modes).is_empty());
            assert_eq!(modes.len(), 1);
            assert_eq!(modes[0].name, name);
            assert_eq!(modes[0].value, 0);
            assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        }
    }

    #[test]
    fn static_mode_sends_the_colour() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let seen = fake_bulb(listener);
        let mut device = test_device(port, false);
        let modes = device.modes();
        let settings = modes[0].settings(&ModeChoice::new("Static"));

        device
            .set_mode(0, &settings, &[Rgb::new(255, 128, 0)])
            .unwrap();
        assert!(device.set_mode(1, &settings, &[Rgb::BLACK]).is_err());

        let lines = seen.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(lines.len(), 2);
        assert!(lines[0].contains("set_power") && lines[0].contains("\"on\""));
        assert!(lines[1].contains("start_cf") && lines[1].contains("50,1,16744448,100"));
    }

    #[test]
    fn imports_openrgb_controller() {
        let controller = OpenRgbController {
            name: "Yeelight".into(),
            vendor: "Yeelight".into(),
            location: "IP: 192.168.1.50".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..Default::default()
        };
        let config = Yeelight.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "net:yeelight:192.168.1.50");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);

        let other = OpenRgbController {
            vendor: "Other".into(),
            ..controller
        };
        assert!(Yeelight.import_openrgb(&other).is_none());
    }

    /// A bulb that answers every command line with `ok` and reports the
    /// lines of each connection.
    fn fake_bulb(listener: TcpListener) -> mpsc::Receiver<Vec<String>> {
        let (sender, receiver) = mpsc::channel();

        thread::spawn(move || {
            while let Ok((stream, _)) = listener.accept() {
                let mut writer = stream.try_clone().unwrap();
                let mut lines = Vec::new();

                for line in BufReader::new(stream).lines().map_while(Result::ok) {
                    writer
                        .write_all(b"{\"id\":1,\"result\":[\"ok\"]}\r\n")
                        .unwrap();
                    lines.push(line);
                }

                if sender.send(lines).is_err() {
                    break;
                }
            }
        });

        receiver
    }

    fn test_device(port: u16, music_mode: bool) -> YeelightDevice {
        let mut device = YeelightDevice::new(YeelightEndpoint {
            ip: "127.0.0.1".into(),
            host_ip: "127.0.0.1".into(),
            music_mode,
        });
        device.control_port = port;
        device.music_port_start = 0;
        device
    }

    #[test]
    fn sends_power_once_then_colour_flows() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let seen = fake_bulb(listener);
        let mut device = test_device(port, false);

        device.set_colors(&[Rgb::new(255, 128, 0)]).unwrap();
        device.set_colors(&[Rgb::new(0, 255, 0)]).unwrap();
        device.set_colors(&[Rgb::BLACK]).unwrap();
        assert!(device.set_colors(&[]).is_err());

        let first = seen.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(first.len(), 2);
        assert!(first[0].contains("set_power") && first[0].contains("\"on\""));
        assert!(first[1].contains("start_cf") && first[1].contains("50,1,16744448,100"));

        let second = seen.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(second.len(), 1);
        assert!(second[0].contains("50,1,65280,100"));

        let third = seen.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(third.len(), 1);
        assert!(third[0].contains("\"off\""));
    }

    #[test]
    fn music_mode_connects_back() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let (sender, receiver) = mpsc::channel();

        // The bulb: answer the control commands, then connect to the
        // announced port and collect what arrives there
        thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            let mut writer = stream.try_clone().unwrap();
            let mut music_port = 0u16;

            for line in BufReader::new(stream).lines().map_while(Result::ok) {
                writer
                    .write_all(b"{\"id\":1,\"result\":[\"ok\"]}\r\n")
                    .unwrap();

                if line.contains("set_music") {
                    let tail = line.rsplit(',').next().unwrap();
                    music_port = tail.trim_end_matches("]}").parse().unwrap();
                    break;
                }
            }

            let music = TcpStream::connect((Ipv4Addr::LOCALHOST, music_port)).unwrap();
            let lines: Vec<String> = BufReader::new(music)
                .lines()
                .map_while(Result::ok)
                .collect();
            sender.send(lines).unwrap();
        });

        let mut device = test_device(port, true);
        device.set_colors(&[Rgb::new(0, 0, 255)]).unwrap();
        device.set_colors(&[Rgb::new(255, 255, 255)]).unwrap();
        drop(device);

        let lines = receiver.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(lines.len(), 2);
        assert!(lines[0].contains("50,1,255,100"));
        assert!(lines[1].contains("50,1,16777215,100"));
    }

    #[test]
    fn detection_without_configuration_finds_nothing_to_connect_to() {
        // Building the device performs no I/O
        let device = YeelightDevice::new(YeelightEndpoint {
            ip: "192.0.2.1".into(),
            ..Default::default()
        });

        assert_eq!(device.info().id, "net:yeelight:192.0.2.1");
        assert_eq!(device.info().location, "IP: 192.0.2.1");
        assert_eq!(device.info().led_count(), 1);
    }
}
