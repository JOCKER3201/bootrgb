// SPDX-License-Identifier: GPL-2.0-or-later
//
//! DDP (Distributed Display Protocol) LED controllers over UDP, for example
//! WLED, xLights or Falcon controllers.
//!
//! Ported from OpenRGB 1.1 `Controllers/DDPController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DDPControllerDetect.cpp`, `DDPController` and `RGBController_DDP`.
//!
//! DDP devices cannot be discovered, exactly as in OpenRGB: the endpoints
//! come from configuration. OpenRGB reads the settings key `DDPDevices`;
//! bootrgb reads the key `ddp` of its configuration file (the user file
//! `~/.config/bootrgb/config.json` first, then `/etc/bootrgb/config.json`;
//! the OpenRGB spelling `DDPDevices` is accepted as well), with the same
//! member names:
//!
//! ```json
//! {
//!   "ddp": {
//!     "keepalive_ms": 1000,
//!     "devices": [
//!       { "name": "Shelf", "ip": "192.168.1.30", "port": 4048, "num_leds": 60 }
//!     ]
//!   }
//! }
//! ```
//!
//! - `ip` (required): address or host name; an entry without it is ignored.
//! - `num_leds` (required, 1-1048576): an entry without it is ignored.
//! - `port` (default 4048).
//! - `name` (default `DDP Device <n>`, n = position in the list from 1).
//! - `keepalive_ms` (optional, default 1000, 0 = off): see below.
//!
//! Entries with the same `ip` and `port` form one device (OpenRGB groups
//! them into one controller with one zone per entry); every other endpoint
//! is its own device. Id: `ddp:<ip>:<port>`. Location: `DDP: <ip>:<port>`.
//! The name is the entry's name, or `DDP Device Group (<ip>)` for a group.
//! Every LED of a zone is part of one linear zone; the LED count is fixed.
//!
//! Protocol, as OpenRGB: UDP datagrams with a 10-byte header (flags 0x41 =
//! version 1 + push, sequence, data type 1, destination id 1, 32-bit data
//! offset and 16-bit data length, big endian) and R, G, B data, at most
//! 1440 data bytes (480 LEDs) per datagram. Nothing is sent during
//! detection; the UDP socket is only created.
//!
//! Differences from OpenRGB:
//! - The data offset of the second and later entries of a group continues
//!   after the previous entry's bytes (OpenRGB sends every entry from offset
//!   0, so entries sharing an endpoint would overwrite one another).
//! - The sequence number counts 1-15 as the DDP specification asks
//!   (OpenRGB counts 0-15, and 0 means "no sequencing").
//! - `set_colors` sends the colours as they are (brightness 100). The
//!   "Direct" mode of `modes()` has OpenRGB's brightness slider (0-100,
//!   initially 100); `set_mode` scales every colour channel by it, as
//!   OpenRGB's `DeviceUpdateLEDs` does.
//!
//! Keepalive: OpenRGB resends the last frame every second from a thread,
//! because controllers such as WLED leave their realtime mode when no data
//! arrives for a few seconds. bootrgb does the same for as long as the
//! device object lives (GUI), stopping when it is dropped. A one-shot
//! `bootrgb apply` exits right after the first frame, so such controllers
//! return to their own effect after their realtime timeout; raise it in the
//! controller (WLED: Sync Interfaces, Realtime, Timeout) to keep the colour.
//!
//! Core change wanted: as for the other network drivers, `Config` should
//! keep unknown top-level members when the GUI saves, and `DetectContext`
//! should hand drivers their settings, so this module needs neither the file
//! reading below nor a side channel.

use std::fs;
use std::io;
use std::net::{ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "ddp";
const VENDOR: &str = "DDP";
const OPENRGB_DESCRIPTION: &str = "Distributed Display Protocol Device";
const LOCATION_PREFIX: &str = "DDP: ";

pub const DEFAULT_PORT: u16 = 4048;
pub const HEADER_LEN: usize = 10;
/// Most data bytes in one datagram.
pub const MAX_DATA_LEN: usize = 1440;
pub const DEFAULT_KEEPALIVE_MS: u64 = 1000;
/// Sanity limit for `num_leds`.
const MAX_LEDS: usize = 1 << 20;
/// How often the keepalive thread looks at the clock.
const KEEPALIVE_POLL: Duration = Duration::from_millis(100);

const FLAG_VERSION_1: u8 = 0x40;
const FLAG_PUSH: u8 = 0x01;
const DATA_TYPE: u8 = 1;
const DESTINATION_ID: u8 = 1;

/// One entry of the `devices` list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DdpDevice {
    pub name: String,
    pub ip: String,
    pub port: u16,
    pub num_leds: usize,
}

/// Reads the `devices` list of the `ddp` settings (OpenRGB
/// `DetectDDPControllers`). Entries without `ip` or `num_leds` are dropped;
/// an invalid `port` or `num_leds` drops the entry with a warning.
pub fn parse_devices(settings: &Value) -> (Vec<DdpDevice>, Vec<String>) {
    let mut devices = Vec::new();
    let mut warnings = Vec::new();
    let Some(entries) = settings.get("devices").and_then(Value::as_array) else {
        return (devices, warnings);
    };

    for (index, entry) in entries.iter().enumerate() {
        let text = |key: &str| {
            entry
                .get(key)
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string()
        };
        let number = |key: &str| entry.get(key).and_then(Value::as_f64);

        let ip = text("ip");
        let mut name = text("name");

        if name.is_empty() {
            name = format!("DDP Device {}", index + 1);
        }

        let port = match number("port") {
            None => DEFAULT_PORT,
            Some(value) if value.fract() == 0.0 && (1.0..=65535.0).contains(&value) => value as u16,
            Some(value) => {
                warnings.push(format!("{name}: invalid port {value}, entry ignored"));
                continue;
            }
        };
        let num_leds = match number("num_leds") {
            None => 0,
            Some(value) if value.fract() == 0.0 && (0.0..=MAX_LEDS as f64).contains(&value) => {
                value as usize
            }
            Some(value) => {
                warnings.push(format!("{name}: invalid num_leds {value}, entry ignored"));
                continue;
            }
        };

        if ip.is_empty() || num_leds == 0 {
            continue;
        }

        devices.push(DdpDevice {
            name,
            ip,
            port,
            num_leds,
        });
    }

    (devices, warnings)
}

/// `keepalive_ms` of the settings.
pub fn parse_keepalive(settings: &Value) -> Duration {
    let millis = settings
        .get("keepalive_ms")
        .and_then(Value::as_f64)
        .filter(|value| *value >= 0.0)
        .map_or(DEFAULT_KEEPALIVE_MS, |value| value as u64);

    Duration::from_millis(millis)
}

/// Groups the entries by endpoint like OpenRGB: an entry joins the first
/// list that holds an entry with the same ip and port.
pub fn group_devices(devices: Vec<DdpDevice>) -> Vec<Vec<DdpDevice>> {
    let mut lists: Vec<Vec<DdpDevice>> = Vec::new();

    for device in devices {
        let list = lists.iter_mut().find(|list| {
            list.iter()
                .any(|other| other.ip == device.ip && other.port == device.port)
        });

        match list {
            Some(list) => list.push(device),
            None => lists.push(vec![device]),
        }
    }

    lists
}

/// One DDP datagram: header and `data`.
pub fn build_packet(sequence: u8, offset: u32, data: &[u8]) -> Vec<u8> {
    let length = data.len().min(MAX_DATA_LEN);
    let mut packet = Vec::with_capacity(HEADER_LEN + length);

    packet.push(FLAG_VERSION_1 | FLAG_PUSH);
    packet.push(sequence & 0x0F);
    packet.push(DATA_TYPE);
    packet.push(DESTINATION_ID);
    packet.extend_from_slice(&offset.to_be_bytes());
    packet.extend_from_slice(&(length as u16).to_be_bytes());
    packet.extend_from_slice(&data[..length]);
    packet
}

/// The datagrams for one frame. `leds_per_entry` are the entries of the
/// group in order; `colors` holds the LEDs of all of them (missing colours
/// are black). Each entry is cut into chunks of [`MAX_DATA_LEN`] bytes.
pub fn frame_packets(sequence: u8, leds_per_entry: &[usize], colors: &[Rgb]) -> Vec<Vec<u8>> {
    let mut packets = Vec::new();
    let mut first_led = 0;

    for &leds in leds_per_entry {
        let mut data = Vec::with_capacity(leds * 3);

        for led in first_led..first_led + leds {
            let color = colors.get(led).copied().unwrap_or(Rgb::BLACK);
            data.extend_from_slice(&[color.r, color.g, color.b]);
        }

        for (index, chunk) in data.chunks(MAX_DATA_LEN).enumerate() {
            let offset = (first_led * 3 + index * MAX_DATA_LEN) as u32;
            packets.push(build_packet(sequence, offset, chunk));
        }

        first_led += leds;
    }

    packets
}

/// The next sequence number: 1 to 15, then back to 1.
fn next_sequence(sequence: u8) -> u8 {
    if sequence >= 15 {
        1
    } else {
        sequence + 1
    }
}

fn parse_settings_text(text: &str) -> Option<Value> {
    let document = json::parse(text).ok()?;

    document
        .get("ddp")
        .or_else(|| document.get("DDPDevices"))
        .cloned()
}

/// The `ddp` member of the user configuration, else of the system one.
fn load_settings() -> Option<Value> {
    let paths = config::user_config_path()
        .into_iter()
        .chain([config::system_config_path()]);

    for path in paths {
        let Ok(text) = fs::read_to_string(&path) else {
            continue;
        };

        if let Some(settings) = parse_settings_text(&text) {
            return Some(settings);
        }
    }

    None
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Ddp)]
}

struct Ddp;

impl Driver for Ddp {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let Some(settings) = load_settings() else {
            return Vec::new();
        };
        let (devices, messages) = devices_from_settings(&settings);

        for message in messages {
            ctx.log(message);
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller)
    }
}

/// Creates the devices of a settings value, with the diagnostics to log.
fn devices_from_settings(settings: &Value) -> (Vec<Box<dyn Device>>, Vec<String>) {
    let (entries, mut messages) = parse_devices(settings);
    let keepalive = parse_keepalive(settings);
    let mut devices: Vec<Box<dyn Device>> = Vec::new();

    for group in group_devices(entries) {
        match DdpGroup::new(group, keepalive) {
            Ok(device) => {
                messages.push(format!("{}: {}", device.info.name, device.info.location));
                devices.push(Box::new(device));
            }
            Err(err) => messages.push(err.to_string()),
        }
    }

    (devices, messages)
}

/// The profile mapping: the controller location `DDP: <ip>:<port>` names
/// the endpoint, which is the device id.
fn import_with(controller: &OpenRgbController) -> Option<DeviceConfig> {
    if controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let endpoint = controller.location.strip_prefix(LOCATION_PREFIX)?.trim();
    let colors = controller.effective_colors();

    if endpoint.is_empty() || colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        format!("ddp:{endpoint}"),
        controller.name.clone(),
        colors,
    ))
}

struct State {
    sequence: u8,
    frame: Vec<Rgb>,
    last_sent: Instant,
}

struct Shared {
    socket: UdpSocket,
    leds_per_entry: Vec<usize>,
    state: Mutex<State>,
    stop: AtomicBool,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// Sends the stored frame and advances the sequence number.
    fn send_locked(&self, state: &mut State) -> io::Result<()> {
        let packets = frame_packets(state.sequence, &self.leds_per_entry, &state.frame);
        state.sequence = next_sequence(state.sequence);
        state.last_sent = Instant::now();

        for packet in packets {
            self.socket.send(&packet)?;
        }

        Ok(())
    }
}

/// All entries that share one endpoint.
struct DdpGroup {
    info: DeviceInfo,
    shared: Arc<Shared>,
    keepalive: Duration,
    thread: Option<JoinHandle<()>>,
}

impl DdpGroup {
    fn new(entries: Vec<DdpDevice>, keepalive: Duration) -> Result<DdpGroup, Error> {
        let first = entries
            .first()
            .ok_or_else(|| Error::config("an empty DDP device group"))?;
        let target = (first.ip.as_str(), first.port)
            .to_socket_addrs()
            .map_err(|err| Error::io(format!("resolving {}", first.ip), err))?
            .next()
            .ok_or_else(|| Error::NotFound(format!("an address for {}", first.ip)))?;
        let bind = if target.is_ipv4() {
            "0.0.0.0:0"
        } else {
            "[::]:0"
        };
        let socket = UdpSocket::bind(bind)
            .and_then(|socket| socket.connect(target).map(|()| socket))
            .map_err(|err| Error::io(format!("opening a UDP socket to {target}"), err))?;

        let name = if entries.len() == 1 {
            first.name.clone()
        } else {
            format!("DDP Device Group ({})", first.ip)
        };
        let info = DeviceInfo {
            id: format!("ddp:{}:{}", first.ip, first.port),
            name,
            vendor: VENDOR.to_string(),
            kind: DeviceKind::LedStrip,
            location: format!("{LOCATION_PREFIX}{}:{}", first.ip, first.port),
            driver: DRIVER_NAME.to_string(),
            zones: entries
                .iter()
                .map(|entry| ZoneInfo::fixed(entry.name.clone(), entry.num_leds))
                .collect(),
        };
        let shared = Arc::new(Shared {
            socket,
            leds_per_entry: entries.iter().map(|entry| entry.num_leds).collect(),
            state: Mutex::new(State {
                sequence: 1,
                frame: Vec::new(),
                last_sent: Instant::now(),
            }),
            stop: AtomicBool::new(false),
        });

        Ok(DdpGroup {
            info,
            shared,
            keepalive,
            thread: None,
        })
    }

    /// Starts the thread that repeats the last frame (OpenRGB
    /// `KeepaliveThreadFunction`), once.
    fn start_keepalive(&mut self) {
        if self.thread.is_some() || self.keepalive.is_zero() {
            return;
        }

        let shared = Arc::clone(&self.shared);
        let keepalive = self.keepalive;

        self.thread = thread::Builder::new()
            .name("ddp-keepalive".into())
            .spawn(move || {
                while !shared.stop.load(Ordering::Relaxed) {
                    thread::sleep(KEEPALIVE_POLL);

                    let mut state = shared.lock();

                    if !state.frame.is_empty() && state.last_sent.elapsed() >= keepalive {
                        // A lost datagram is simply tried again next time
                        let _ = shared.send_locked(&mut state);
                    }
                }
            })
            .ok();
    }
}

impl DdpGroup {
    /// Stores `frame` as the colours to show and sends it.
    fn send_frame(&mut self, frame: Vec<Rgb>) -> Result<(), Error> {
        let result = {
            let mut state = self.shared.lock();
            state.frame = frame;
            self.shared.send_locked(&mut state)
        };

        self.start_keepalive();
        result.map_err(|err| Error::io(format!("sending to {}", self.info.location), err))
    }
}

/// The brightness range of the "Direct" mode (OpenRGB `brightness_min`,
/// `brightness_max`) and its initial value.
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 100;

/// The only mode of OpenRGB's `RGBController_DDP`.
fn ddp_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0)
        .with_per_led_colors()
        .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)]
}

/// OpenRGB `DeviceUpdateLEDs`: every channel times `brightness / 100`
/// (single precision), truncated.
fn scale_brightness(colors: &[Rgb], brightness: u32) -> Vec<Rgb> {
    let scale = brightness as f32 / 100.0;
    let apply = |channel: u8| (f32::from(channel) * scale) as u8;

    colors
        .iter()
        .map(|color| Rgb::new(apply(color.r), apply(color.g), apply(color.b)))
        .collect()
}

impl Device for DdpGroup {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_frame(colors.to_vec())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        ddp_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != 0 {
            return Err(Error::unsupported(format!("no lighting mode {index}")));
        }

        self.send_frame(scale_brightness(colors, settings.brightness))
    }
}

impl Drop for DdpGroup {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);

        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};

    fn settings(text: &str) -> Value {
        json::parse(text).unwrap()
    }

    #[test]
    fn modes_are_consistent() {
        let modes = ddp_modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(
            modes[0].flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(modes[0].defaults.brightness, 100);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (0, 100));
    }

    #[test]
    fn brightness_scales_every_channel_and_truncates() {
        let colors = [Rgb::new(255, 100, 3), Rgb::new(10, 0, 200)];

        assert_eq!(scale_brightness(&colors, 100), colors.to_vec());
        assert_eq!(
            scale_brightness(&colors, 50),
            vec![Rgb::new(127, 50, 1), Rgb::new(5, 0, 100)]
        );
        assert_eq!(scale_brightness(&colors, 0), vec![Rgb::BLACK, Rgb::BLACK]);
    }

    #[test]
    fn brightness_scaled_frame_reaches_the_packet() {
        let frame = scale_brightness(&[Rgb::new(200, 100, 50)], 50);
        let packets = frame_packets(1, &[1], &frame);

        assert_eq!(packets.len(), 1);
        assert_eq!(&packets[0][10..], &[100, 50, 25]);
    }

    #[test]
    fn direct_mode_sends_the_scaled_frame_over_udp() {
        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let entry = DdpDevice {
            name: "Test".into(),
            ip: "127.0.0.1".into(),
            port: receiver.local_addr().unwrap().port(),
            num_leds: 2,
        };
        let mut device = DdpGroup::new(vec![entry], Duration::ZERO).unwrap();
        let direct = device.modes().remove(0);
        let mut chosen = direct.settings(&crate::mode::ModeChoice::new("Direct"));
        chosen.brightness = 50;

        device
            .set_mode(0, &chosen, &[Rgb::new(200, 100, 50), Rgb::new(2, 4, 255)])
            .unwrap();

        let mut buffer = [0u8; 64];
        let length = receiver.recv(&mut buffer).unwrap();

        assert_eq!(length, 10 + 6);
        assert_eq!(&buffer[10..16], &[100, 50, 25, 1, 2, 127]);
        assert!(device.set_mode(1, &chosen, &[]).is_err());
    }

    #[test]
    fn packet_header() {
        let packet = build_packet(0x13, 0x0102_0304, &[9, 8, 7]);

        assert_eq!(
            packet,
            [0x41, 0x03, 0x01, 0x01, 0x01, 0x02, 0x03, 0x04, 0x00, 0x03, 9, 8, 7]
        );
    }

    #[test]
    fn frames_are_chunked_per_entry() {
        // 500 LEDs: 1440 bytes, then 60 bytes at offset 1440
        let colors = vec![Rgb::new(1, 2, 3); 500];
        let packets = frame_packets(2, &[500], &colors);

        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0].len(), HEADER_LEN + 1440);
        assert_eq!(&packets[0][4..8], &0u32.to_be_bytes());
        assert_eq!(&packets[0][8..10], &1440u16.to_be_bytes());
        assert_eq!(&packets[1][4..8], &1440u32.to_be_bytes());
        assert_eq!(&packets[1][8..10], &60u16.to_be_bytes());
        assert_eq!(&packets[1][HEADER_LEN..HEADER_LEN + 3], &[1, 2, 3]);
        assert_eq!(packets[0][1], 2);
    }

    #[test]
    fn group_entries_continue_the_offset() {
        let colors = [
            Rgb::new(1, 1, 1),
            Rgb::new(2, 2, 2),
            Rgb::new(3, 3, 3),
            Rgb::new(4, 4, 4),
        ];
        let packets = frame_packets(1, &[1, 3], &colors);

        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][4..8], &0u32.to_be_bytes());
        assert_eq!(&packets[0][HEADER_LEN..], &[1, 1, 1]);
        assert_eq!(&packets[1][4..8], &3u32.to_be_bytes());
        assert_eq!(&packets[1][HEADER_LEN..], &[2, 2, 2, 3, 3, 3, 4, 4, 4]);

        // Missing colours are black
        let short = frame_packets(1, &[2], &[Rgb::WHITE]);
        assert_eq!(&short[0][HEADER_LEN..], &[255, 255, 255, 0, 0, 0]);
    }

    #[test]
    fn sequence_counts_one_to_fifteen() {
        let mut sequence = 1;
        let mut seen = Vec::new();

        for _ in 0..16 {
            seen.push(sequence);
            sequence = next_sequence(sequence);
        }

        assert_eq!(seen[..3], [1, 2, 3]);
        assert_eq!(seen[14], 15);
        assert_eq!(seen[15], 1);
    }

    #[test]
    fn settings_are_read_like_openrgb() {
        let value = settings(
            r#"{ "devices": [
                { "name": "Shelf", "ip": "10.0.0.5", "port": 5000, "num_leds": 60 },
                { "ip": "10.0.0.6", "num_leds": 10 },
                { "name": "No address", "num_leds": 10 },
                { "name": "No LEDs", "ip": "10.0.0.7" },
                { "name": "Bad port", "ip": "10.0.0.8", "port": 70000, "num_leds": 1 },
                { "ip": "10.0.0.9", "num_leds": 5 }
            ] }"#,
        );
        let (devices, warnings) = parse_devices(&value);

        assert_eq!(devices.len(), 3);
        assert_eq!(devices[0].name, "Shelf");
        assert_eq!(devices[0].port, 5000);
        // The default name counts the position in the list
        assert_eq!(devices[1].name, "DDP Device 2");
        assert_eq!(devices[1].port, DEFAULT_PORT);
        assert_eq!(devices[2].name, "DDP Device 6");
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("Bad port"));

        assert!(parse_devices(&settings("{}")).0.is_empty());
        assert!(parse_devices(&settings(r#"{"devices": 3}"#)).0.is_empty());
    }

    #[test]
    fn keepalive_setting() {
        assert_eq!(parse_keepalive(&settings("{}")), Duration::from_secs(1));
        assert_eq!(
            parse_keepalive(&settings(r#"{"keepalive_ms": 250}"#)),
            Duration::from_millis(250)
        );
        assert!(parse_keepalive(&settings(r#"{"keepalive_ms": 0}"#)).is_zero());
        assert_eq!(
            parse_keepalive(&settings(r#"{"keepalive_ms": -5}"#)),
            Duration::from_secs(1)
        );
    }

    #[test]
    fn both_settings_keys_are_accepted() {
        assert!(parse_settings_text(r#"{"ddp": {"devices": []}}"#).is_some());
        assert!(parse_settings_text(r#"{"DDPDevices": {"devices": []}}"#).is_some());
        assert!(parse_settings_text(r#"{"lifx": {}}"#).is_none());
        assert!(parse_settings_text("not json").is_none());
    }

    fn entry(name: &str, ip: &str, port: u16, num_leds: usize) -> DdpDevice {
        DdpDevice {
            name: name.into(),
            ip: ip.into(),
            port,
            num_leds,
        }
    }

    #[test]
    fn entries_with_one_endpoint_form_a_group() {
        let groups = group_devices(vec![
            entry("a", "10.0.0.1", 4048, 1),
            entry("b", "10.0.0.2", 4048, 2),
            entry("c", "10.0.0.1", 4048, 3),
            entry("d", "10.0.0.1", 5000, 4),
        ]);

        assert_eq!(groups.len(), 3);
        assert_eq!(
            groups[0]
                .iter()
                .map(|d| d.name.as_str())
                .collect::<Vec<_>>(),
            ["a", "c"]
        );
        assert_eq!(groups[1].len(), 1);
        assert_eq!(groups[2][0].name, "d");
    }

    #[test]
    fn imports_openrgb_controllers() {
        let controller = OpenRgbController {
            name: "Shelf".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "DDP: 10.0.0.5:4048".into(),
            colors: vec![Rgb::new(1, 2, 3); 60],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller).unwrap();

        assert_eq!(config.id, "ddp:10.0.0.5:4048");
        assert_eq!(config.colors.len(), 60);

        let other = OpenRgbController {
            description: "Something else".into(),
            ..controller
        };
        assert!(import_with(&other).is_none());
    }

    #[test]
    fn sends_datagrams_to_the_configured_endpoint() {
        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let port = receiver.local_addr().unwrap().port();
        let value = settings(&format!(
            r#"{{ "keepalive_ms": 0, "devices": [
                {{ "name": "Test", "ip": "127.0.0.1", "port": {port}, "num_leds": 2 }}
            ] }}"#
        ));
        let (mut devices, messages) = devices_from_settings(&value);

        assert_eq!(devices.len(), 1, "{messages:?}");

        let info = devices[0].info().clone();
        assert_eq!(info.id, format!("ddp:127.0.0.1:{port}"));
        assert_eq!(info.name, "Test");
        assert_eq!(info.kind, DeviceKind::LedStrip);
        assert_eq!(info.location, format!("DDP: 127.0.0.1:{port}"));
        assert_eq!(info.led_count(), 2);

        devices[0]
            .set_colors(&[Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)])
            .unwrap();

        let mut buffer = [0u8; 2048];
        let length = receiver.recv(&mut buffer).unwrap();

        assert_eq!(
            &buffer[..length],
            &[0x41, 0x01, 0x01, 0x01, 0, 0, 0, 0, 0, 6, 10, 20, 30, 40, 50, 60]
        );

        // The next frame carries the next sequence number
        devices[0].set_colors(&[Rgb::BLACK, Rgb::BLACK]).unwrap();
        let length = receiver.recv(&mut buffer).unwrap();
        assert_eq!(length, HEADER_LEN + 6);
        assert_eq!(buffer[1], 2);
    }

    #[test]
    fn keepalive_repeats_the_last_frame_until_the_device_is_dropped() {
        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        let port = receiver.local_addr().unwrap().port();
        let value = settings(&format!(
            r#"{{ "keepalive_ms": 150, "devices": [
                {{ "ip": "127.0.0.1", "port": {port}, "num_leds": 1 }}
            ] }}"#
        ));
        let (mut devices, _) = devices_from_settings(&value);

        devices[0].set_colors(&[Rgb::new(7, 8, 9)]).unwrap();

        let mut buffer = [0u8; 64];
        let mut sequences = Vec::new();

        for _ in 0..3 {
            let length = receiver.recv(&mut buffer).unwrap();
            assert_eq!(&buffer[HEADER_LEN..length], &[7, 8, 9]);
            sequences.push(buffer[1]);
        }

        assert_eq!(sequences, [1, 2, 3]);

        drop(devices);
        receiver
            .set_read_timeout(Some(Duration::from_millis(400)))
            .unwrap();
        // Drain what was in flight, then expect silence
        while receiver.recv(&mut buffer).is_ok() {}
        assert!(receiver.recv(&mut buffer).is_err());
    }
}
