// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HYTE Nexus devices (THICC Q60 liquid cooler, Nexus Portal NP50) over their
//! USB CDC-ACM serial port.
//!
//! Ported from OpenRGB release 1.1, `Controllers/HYTENexusController` (Adam
//! Honse, GPL-2.0-or-later). The protocol is documented at
//! <https://hackmd.io/3X_ojT77Sr-sLt5Fo2CYMQ> (NP50) and
//! <https://hackmd.io/7qUhUQfIQReQYNhdGLqO6g> (Q60).
//!
//! # Detection
//!
//! OpenRGB `find_usb_serial_port(0x3402, pid)` for the THICC Q60 (0400) and
//! the Nexus Portal NP50 (0901): every `/sys/class/tty/*` entry that sits
//! below a USB device with that vendor and product id is `/dev/<name>`.
//! Device ids are `serial:<vid>:<pid>:<USB serial number, else USB bus
//! path>` (a new scheme; `config` treats unknown schemes as present).
//!
//! The port is opened and every request OpenRGB sends in its constructor is
//! repeated. All of them are status queries, so they are also sent in a dry
//! run:
//!
//! - device info `FF CC 01 00` (14 byte answer, discarded; it also starts
//!   the keepalive clock),
//! - firmware version `FF DD 02 00` (7 bytes, only logged),
//! - per Nexus channel `FF CC 01 <channel + 1>`: the attached devices
//!   (fans, strips, ...) with their LED counts, 12 bytes each.
//!
//! # Serial port handling
//!
//! The core has no serial layer and drivers may not use `unsafe`, so the
//! port is opened as a plain file (`O_NOCTTY`) and put into raw mode by the
//! system's `stty`, handed the open port on its standard input (this works
//! with both GNU and BSD `stty`): `raw -echo -hupcl min 0 time 1`, which is
//! OpenRGB's 8N1 raw setup with a 100 ms read timeout. The baud rate does
//! not matter for CDC-ACM. A core `serial` module would replace this.
//!
//! Differences from OpenRGB: it flushes the receive queue after every write;
//! here pending input is only drained before a query (queries are rare), and
//! streaming writes just write.
//!
//! # LEDs and colours
//!
//! Channels, as OpenRGB `SetupZones()`: the NP50 has three Nexus channels
//! (channel 0 also drives the 6-LED logo); the Q60 has two Nexus channels,
//! the 42-LED LCD ring as channel 2 and the 4-LED logo as channel 3. A
//! channel's LEDs are the logo (first), the LCD ring, then the attached
//! devices in order. Each part is a zone named `Channel <n> <part>`; zones
//! of one channel are consecutive and form the channel's streaming frame.
//! The LCD ring's 9x5 matrix map is not needed.
//!
//! `set_colors` is OpenRGB's "Direct" mode: per channel, one frame `FF EE
//! 01 <channel + 1> <count high> <count low> 00` followed by G, R, B per
//! LED, zero-padded to 90 bytes for the Q60's logo channel and 750 bytes
//! for the NP50's third channel, even when a channel has no LEDs. The
//! device falls back to its own lighting when frames stop, so a background
//! thread repeats OpenRGB's keepalive (a device info query every 2.5 s) once
//! colours were set and until the device is dropped. Nothing is saved.
//!
//! # Modes
//!
//! OpenRGB's `RGBController_HYTENexus` has exactly one mode, "Direct" (value
//! 0, per-LED colours), and `DeviceUpdateMode()` sends the colours, so
//! `set_mode` is `set_colors`. The devices' own lighting effects are not
//! reachable through the protocol OpenRGB implements.

use std::fs;
use std::io::{self, Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, sleep, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const HYTE_VID: u16 = 0x3402;
const THICC_Q60_PID: u16 = 0x0400;
const NEXUS_PORTAL_NP50_PID: u16 = 0x0901;

const MODELS: [(u16, &str); 2] = [
    (THICC_Q60_PID, "HYTE THICC Q60"),
    (NEXUS_PORTAL_NP50_PID, "HYTE Nexus Portal NP50"),
];

/// OpenRGB's description of these controllers.
const OPENRGB_DESCRIPTION: &str = "HYTE Nexus Device";

const RESPONSE_DELAY: Duration = Duration::from_millis(50);
const KEEPALIVE_AFTER: Duration = Duration::from_millis(2500);
const KEEPALIVE_TICK: Duration = Duration::from_millis(100);

/// `O_NOCTTY`, so opening the port never makes it a controlling terminal.
#[cfg(not(any(target_arch = "sparc", target_arch = "sparc64")))]
const O_NOCTTY: i32 = 0o400;
#[cfg(any(target_arch = "sparc", target_arch = "sparc64"))]
const O_NOCTTY: i32 = 0x8000;

const STTY_ARGS: [&str; 8] = [
    "raw", "-echo", "-hupcl", "min", "0", "time", "1", "-crtscts",
];

const MAX_DEVICES_PER_CHANNEL: usize = 19;
const CHANNEL_INFO_LEN: usize = 240;
const DEVICE_INFO_LEN: usize = 14;
const FIRMWARE_LEN: usize = 7;

const LCD_LEDS: usize = 42;
const Q60_LOGO_LEDS: usize = 4;
const NP50_LOGO_LEDS: usize = 6;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyteNexus)]
}

// ---------------------------------------------------------------------------
// Serial port
// ---------------------------------------------------------------------------

/// A byte pipe to the device. `read` returns 0 when nothing arrived within
/// the port's read timeout.
trait Port: Send {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

/// A tty opened as a file and switched to raw mode by `stty`.
struct TtyPort {
    file: fs::File,
}

impl TtyPort {
    fn open(path: &Path) -> io::Result<TtyPort> {
        let file = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(O_NOCTTY)
            .open(path)?;

        let output = Command::new("stty")
            .args(STTY_ARGS)
            .stdin(Stdio::from(file.try_clone()?))
            .output()
            .map_err(|err| io::Error::new(err.kind(), format!("cannot run stty: {err}")))?;

        if !output.status.success() {
            return Err(io::Error::other(format!(
                "stty failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            )));
        }

        Ok(TtyPort { file })
    }
}

impl Port for TtyPort {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        self.file.write_all(data)?;
        self.file.flush()
    }

    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.file.read(buffer)
    }
}

/// Reads until the port is quiet or the buffer is full; returns the number
/// of bytes.
fn read_available(port: &mut dyn Port, buffer: &mut [u8]) -> io::Result<usize> {
    let mut total = 0;

    while total < buffer.len() {
        let len = port.read(&mut buffer[total..])?;

        if len == 0 {
            break;
        }

        total += len;
    }

    Ok(total)
}

/// Throws away whatever the device sent that nobody asked for.
fn drain(port: &mut dyn Port) -> io::Result<()> {
    let mut scratch = [0u8; 256];

    for _ in 0..16 {
        if port.read(&mut scratch)? == 0 {
            break;
        }
    }

    Ok(())
}

/// One query: drain, send, wait 50 ms like OpenRGB, read the answer into
/// `answer` (which stays zero where nothing came).
fn query(port: &mut dyn Port, request: &[u8], answer: &mut [u8]) -> io::Result<usize> {
    drain(port)?;
    port.write_all(request)?;
    sleep(RESPONSE_DELAY);
    read_available(port, answer)
}

// ---------------------------------------------------------------------------
// Protocol
// ---------------------------------------------------------------------------

const REQUEST_DEVICE_INFO: [u8; 4] = [0xFF, 0xCC, 0x01, 0x00];
const REQUEST_FIRMWARE: [u8; 4] = [0xFF, 0xDD, 0x02, 0x00];

/// `FF CC 01 <channel + 1>`.
fn request_channel_info(channel: usize) -> [u8; 4] {
    [0xFF, 0xCC, 0x01, channel as u8 + 1]
}

/// A device attached to a Nexus channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct NexusDevice {
    device_type: u8,
    hardware_version: u8,
    led_count: u8,
}

impl NexusDevice {
    fn name(&self) -> String {
        match self.device_type {
            0x01 => "LS10".to_string(),
            0x02 => "LS30".to_string(),
            0x03 => "FP12".to_string(),
            0x04 => "FP12 Duo".to_string(),
            0x05 => "FP12 Trio".to_string(),
            0x06 => "LN4060".to_string(),
            0x07 => "LN70".to_string(),
            other => format!("Device 0x{other:02x}"),
        }
    }
}

/// The answer to a channel info query: 12 bytes per device, the first
/// device behind the `FF CC` header. A device exists when byte 2 of its
/// entry is non-zero. An answer without the `FF CC` header holds none.
fn parse_channel_info(answer: &[u8]) -> Vec<NexusDevice> {
    if answer.len() < 2 || answer[0] != 0xFF || answer[1] != 0xCC {
        return Vec::new();
    }

    (0..MAX_DEVICES_PER_CHANNEL)
        .filter_map(|device| {
            let entry = answer.get(12 * device..12 * device + 6)?;

            (entry[2] > 0).then_some(NexusDevice {
                device_type: entry[3],
                hardware_version: entry[4],
                led_count: entry[5],
            })
        })
        .collect()
}

/// `FW: <large>.<mid>.<small>, HW: <hardware>` from a firmware answer.
fn parse_firmware(answer: &[u8]) -> Option<String> {
    if answer.len() < FIRMWARE_LEN || answer[..3] != [0xFF, 0xDD, 0x02] {
        return None;
    }

    Some(format!(
        "FW: {}.{}.{}, HW: {}",
        answer[3], answer[4], answer[5], answer[6]
    ))
}

/// Static description of one channel of a model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ChannelSpec {
    nexus: bool,
    logo_leds: usize,
    lcd_leds: usize,
}

const fn spec(nexus: bool, logo_leds: usize, lcd_leds: usize) -> ChannelSpec {
    ChannelSpec {
        nexus,
        logo_leds,
        lcd_leds,
    }
}

fn channel_specs(pid: u16) -> &'static [ChannelSpec] {
    const NP50: [ChannelSpec; 3] = [
        spec(true, NP50_LOGO_LEDS, 0),
        spec(true, 0, 0),
        spec(true, 0, 0),
    ];
    const Q60: [ChannelSpec; 4] = [
        spec(true, 0, 0),
        spec(true, 0, 0),
        spec(false, 0, LCD_LEDS),
        spec(false, Q60_LOGO_LEDS, 0),
    ];

    match pid {
        NEXUS_PORTAL_NP50_PID => &NP50,
        THICC_Q60_PID => &Q60,
        _ => &[],
    }
}

/// Minimum frame length of a channel (OpenRGB `LEDStreaming()`): the Q60
/// wants 90 bytes on its logo channel, the NP50 750 on its third channel.
fn minimum_frame_len(pid: u16, channel: usize) -> usize {
    match (pid, channel) {
        (THICC_Q60_PID, 3) => 90,
        (NEXUS_PORTAL_NP50_PID, 2) => 750,
        _ => 0,
    }
}

/// The LED streaming frame of one channel.
fn stream_frame(pid: u16, channel: usize, colors: &[Rgb]) -> Vec<u8> {
    let len = (7 + 3 * colors.len()).max(minimum_frame_len(pid, channel));
    let mut frame = vec![0u8; len];

    frame[0] = 0xFF;
    frame[1] = 0xEE;
    frame[2] = 0x01;
    frame[3] = channel as u8 + 1;
    frame[4] = (colors.len() >> 8) as u8;
    frame[5] = (colors.len() & 0xFF) as u8;

    for (index, color) in colors.iter().enumerate() {
        let offset = 7 + 3 * index;
        frame[offset] = color.g;
        frame[offset + 1] = color.r;
        frame[offset + 2] = color.b;
    }

    frame
}

/// A channel as found on the device.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Channel {
    spec: ChannelSpec,
    devices: Vec<NexusDevice>,
}

impl Channel {
    fn led_count(&self) -> usize {
        self.spec.logo_leds
            + self.spec.lcd_leds
            + self
                .devices
                .iter()
                .map(|device| usize::from(device.led_count))
                .sum::<usize>()
    }
}

/// The zones of a model's channels and, per channel, the number of LEDs.
fn build_zones(channels: &[Channel]) -> Vec<ZoneInfo> {
    let mut zones = Vec::new();

    for (index, channel) in channels.iter().enumerate() {
        if channel.spec.logo_leds > 0 {
            zones.push(ZoneInfo::fixed(
                format!("Channel {index} Logo"),
                channel.spec.logo_leds,
            ));
        }

        if channel.spec.lcd_leds > 0 {
            zones.push(ZoneInfo::fixed(
                format!("Channel {index} LCD"),
                channel.spec.lcd_leds,
            ));
        }

        for (number, device) in channel.devices.iter().enumerate() {
            if device.led_count > 0 {
                zones.push(ZoneInfo::fixed(
                    format!("Channel {index} {} {}", device.name(), number + 1),
                    usize::from(device.led_count),
                ));
            }
        }
    }

    zones
}

// ---------------------------------------------------------------------------
// USB serial port discovery
// ---------------------------------------------------------------------------

/// A tty that belongs to a USB device.
#[derive(Clone, Debug, PartialEq, Eq)]
struct UsbSerial {
    /// `/dev/<name>`.
    dev_path: PathBuf,
    vendor_id: u16,
    product_id: u16,
    /// Name of the USB device directory (`1-3`, `1-3.2`), stable per port.
    bus_path: String,
    serial: String,
}

impl UsbSerial {
    fn stable_id(&self) -> String {
        let suffix = if self.serial.is_empty() {
            self.bus_path.as_str()
        } else {
            self.serial.as_str()
        };

        format!(
            "serial:{:04x}:{:04x}:{suffix}",
            self.vendor_id, self.product_id
        )
    }
}

fn read_trimmed(path: &Path) -> Option<String> {
    Some(fs::read_to_string(path).ok()?.trim().to_string())
}

fn read_hex(path: &Path) -> Option<u16> {
    u16::from_str_radix(&read_trimmed(path)?, 16).ok()
}

/// OpenRGB `find_usb_serial_port` without the vendor filter: every entry of
/// `<sysfs>/class/tty` below a USB device, sorted by name.
fn usb_serial_ports(sysfs: &Path) -> Vec<UsbSerial> {
    let Ok(entries) = fs::read_dir(sysfs.join("class/tty")) else {
        return Vec::new();
    };

    let mut ports: Vec<UsbSerial> = entries
        .filter_map(Result::ok)
        .filter_map(|entry| {
            let name = entry.file_name().into_string().ok()?;
            let real = fs::canonicalize(entry.path()).ok()?;
            let usb_device = real
                .ancestors()
                .find(|dir| dir.join("idVendor").is_file())?;

            Some(UsbSerial {
                dev_path: Path::new("/dev").join(name),
                vendor_id: read_hex(&usb_device.join("idVendor"))?,
                product_id: read_hex(&usb_device.join("idProduct"))?,
                bus_path: usb_device.file_name()?.to_string_lossy().into_owned(),
                serial: read_trimmed(&usb_device.join("serial")).unwrap_or_default(),
            })
        })
        .collect();

    ports.sort_by(|a, b| a.dev_path.cmp(&b.dev_path));
    ports
}

fn model_name(product_id: u16) -> Option<&'static str> {
    MODELS
        .iter()
        .find(|(pid, _)| *pid == product_id)
        .map(|(_, name)| *name)
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

struct HyteNexus;

impl Driver for HyteNexus {
    fn name(&self) -> &'static str {
        "hyte_nexus"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        // OpenRGB walks the model list in its own order: Q60, then NP50.
        for (pid, model) in MODELS {
            for port in usb_serial_ports(Path::new("/sys")) {
                if port.vendor_id != HYTE_VID || port.product_id != pid {
                    continue;
                }

                if !ctx.claim(port.dev_path.display().to_string()) {
                    continue;
                }

                let mut tty = match TtyPort::open(&port.dev_path) {
                    Ok(tty) => tty,
                    Err(err) => {
                        ctx.log(format!("cannot open {}: {err}", port.dev_path.display()));
                        continue;
                    }
                };

                let (channels, firmware) = match probe(&mut tty, pid) {
                    Ok(found) => found,
                    Err(err) => {
                        ctx.log(format!("{}: {err}", port.dev_path.display()));
                        continue;
                    }
                };

                ctx.log(format!(
                    "{}: {model}, {}",
                    port.dev_path.display(),
                    firmware.as_deref().unwrap_or("no firmware answer")
                ));

                devices.push(Box::new(HyteDevice::new(
                    DeviceInfo {
                        id: port.stable_id(),
                        name: model.to_string(),
                        vendor: "HYTE".to_string(),
                        kind: DeviceKind::LedStrip,
                        location: port.dev_path.display().to_string(),
                        driver: self.name().to_string(),
                        zones: build_zones(&channels),
                    },
                    pid,
                    channels,
                    Box::new(tty),
                )));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &usb_serial_ports(Path::new("/sys")))
    }
}

/// OpenRGB's constructor sequence: device info, firmware, channel info.
fn probe(port: &mut dyn Port, pid: u16) -> io::Result<(Vec<Channel>, Option<String>)> {
    let mut info = [0u8; DEVICE_INFO_LEN];
    query(port, &REQUEST_DEVICE_INFO, &mut info)?;

    let mut firmware = [0u8; FIRMWARE_LEN];
    let len = query(port, &REQUEST_FIRMWARE, &mut firmware)?;
    let firmware = parse_firmware(&firmware[..len]);

    let mut channels = Vec::new();

    for (index, spec) in channel_specs(pid).iter().enumerate() {
        let mut devices = Vec::new();

        if spec.nexus {
            let mut answer = [0u8; CHANNEL_INFO_LEN];
            let len = query(port, &request_channel_info(index), &mut answer)?;
            devices = parse_channel_info(&answer[..len]);
        }

        channels.push(Channel {
            spec: *spec,
            devices,
        });
    }

    Ok((channels, firmware))
}

fn import_with(controller: &OpenRgbController, ports: &[UsbSerial]) -> Option<DeviceConfig> {
    if controller.vendor != "HYTE" || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let port = ports.iter().find(|port| {
        port.dev_path.as_os_str() == controller.location.as_str()
            && port.vendor_id == HYTE_VID
            && model_name(port.product_id).is_some()
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        port.stable_id(),
        controller.name.as_str(),
        colors,
    ))
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// What the keepalive thread shares with the device.
struct Link {
    port: Mutex<Box<dyn Port>>,
    stop: AtomicBool,
}

struct HyteDevice {
    info: DeviceInfo,
    pid: u16,
    /// LED count of every channel, in channel order.
    channel_leds: Vec<usize>,
    link: Arc<Link>,
    keepalive: Option<JoinHandle<()>>,
}

impl HyteDevice {
    fn new(info: DeviceInfo, pid: u16, channels: Vec<Channel>, port: Box<dyn Port>) -> HyteDevice {
        HyteDevice {
            info,
            pid,
            channel_leds: channels.iter().map(Channel::led_count).collect(),
            link: Arc::new(Link {
                port: Mutex::new(port),
                stop: AtomicBool::new(false),
            }),
            keepalive: None,
        }
    }

    /// OpenRGB's keepalive thread: a device info query whenever the last
    /// one is more than 2.5 s old, checked every second.
    fn start_keepalive(&mut self) {
        if self.keepalive.is_some() {
            return;
        }

        let link = Arc::clone(&self.link);

        self.keepalive = Some(thread::spawn(move || {
            let mut last_query = Instant::now();
            let mut waited = Duration::ZERO;

            while !link.stop.load(Ordering::Relaxed) {
                sleep(KEEPALIVE_TICK);
                waited += KEEPALIVE_TICK;

                if waited < Duration::from_secs(1) {
                    continue;
                }

                waited = Duration::ZERO;

                if last_query.elapsed() > KEEPALIVE_AFTER {
                    let mut port = link.port.lock().unwrap_or_else(|err| err.into_inner());
                    let mut answer = [0u8; DEVICE_INFO_LEN];
                    let _ = query(port.as_mut(), &REQUEST_DEVICE_INFO, &mut answer);
                    last_query = Instant::now();
                }
            }
        }));
    }
}

impl Drop for HyteDevice {
    fn drop(&mut self) {
        self.link.stop.store(true, Ordering::Relaxed);

        if let Some(handle) = self.keepalive.take() {
            let _ = handle.join();
        }
    }
}

impl Device for HyteDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let mut start = 0;

        {
            let mut port = self.link.port.lock().unwrap_or_else(|err| err.into_inner());

            for (channel, &leds) in self.channel_leds.iter().enumerate() {
                let frame = stream_frame(self.pid, channel, &colors[start..start + leds]);
                start += leds;

                port.write_all(&frame)
                    .map_err(|err| Error::io(format!("HYTE channel {channel}"), err))?;
            }
        }

        self.start_keepalive();
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        direct_modes()
    }

    /// OpenRGB `DeviceUpdateMode()`: the only mode streams the colours.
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

/// OpenRGB `RGBController_HYTENexus` constructor: "Direct" only.
fn direct_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeChoice};
    use std::collections::VecDeque;

    /// A port that answers queries from a script and records writes.
    struct ScriptedPort {
        replies: VecDeque<Vec<u8>>,
        written: Arc<Mutex<Vec<Vec<u8>>>>,
        pending: VecDeque<u8>,
    }

    impl Port for ScriptedPort {
        fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
            self.written.lock().unwrap().push(data.to_vec());

            if let Some(reply) = self.replies.pop_front() {
                self.pending.extend(reply);
            }

            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            let mut len = 0;

            while len < buffer.len() {
                match self.pending.pop_front() {
                    Some(byte) => {
                        buffer[len] = byte;
                        len += 1;
                    }
                    None => break,
                }
            }

            Ok(len)
        }
    }

    fn channel_answer(devices: &[(u8, u8, u8)]) -> Vec<u8> {
        let mut answer = vec![0u8; 12 * devices.len().max(1)];

        for (index, &(kind, hardware, leds)) in devices.iter().enumerate() {
            let entry = &mut answer[12 * index..12 * index + 12];

            if index == 0 {
                entry[0] = 0xFF;
                entry[1] = 0xCC;
            }

            entry[2] = devices.len() as u8;
            entry[3] = kind;
            entry[4] = hardware;
            entry[5] = leds;
        }

        if devices.is_empty() {
            answer[0] = 0xFF;
            answer[1] = 0xCC;
        }

        answer
    }

    #[test]
    fn requests_match_openrgb() {
        assert_eq!(REQUEST_DEVICE_INFO, [0xFF, 0xCC, 0x01, 0x00]);
        assert_eq!(REQUEST_FIRMWARE, [0xFF, 0xDD, 0x02, 0x00]);
        assert_eq!(request_channel_info(0), [0xFF, 0xCC, 0x01, 0x01]);
        assert_eq!(request_channel_info(2), [0xFF, 0xCC, 0x01, 0x03]);
    }

    #[test]
    fn parses_channel_info() {
        let answer = channel_answer(&[(0x03, 2, 12), (0x01, 1, 10)]);
        let devices = parse_channel_info(&answer);

        assert_eq!(devices.len(), 2);
        assert_eq!(devices[0].device_type, 0x03);
        assert_eq!(devices[0].hardware_version, 2);
        assert_eq!(devices[0].led_count, 12);
        assert_eq!(devices[0].name(), "FP12");
        assert_eq!(devices[1].name(), "LS10");

        assert!(parse_channel_info(&channel_answer(&[])).is_empty());
        assert!(parse_channel_info(&[0u8; 240]).is_empty());
        assert_eq!(
            NexusDevice {
                device_type: 9,
                hardware_version: 0,
                led_count: 1
            }
            .name(),
            "Device 0x09"
        );
    }

    #[test]
    fn parses_firmware() {
        assert_eq!(
            parse_firmware(&[0xFF, 0xDD, 0x02, 1, 2, 3, 4]).as_deref(),
            Some("FW: 1.2.3, HW: 4")
        );
        assert_eq!(parse_firmware(&[0xFF, 0xDD, 0x02, 1]), None);
        assert_eq!(parse_firmware(&[0u8; 7]), None);
    }

    #[test]
    fn stream_frames_use_grb_and_the_minimum_length() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        let frame = stream_frame(NEXUS_PORTAL_NP50_PID, 0, &colors);
        assert_eq!(frame.len(), 13);
        assert_eq!(&frame[..7], &[0xFF, 0xEE, 0x01, 0x01, 0x00, 0x02, 0x00]);
        assert_eq!(&frame[7..], &[2, 1, 3, 5, 4, 6]);

        assert_eq!(stream_frame(NEXUS_PORTAL_NP50_PID, 2, &colors).len(), 750);
        assert_eq!(stream_frame(NEXUS_PORTAL_NP50_PID, 1, &colors).len(), 13);
        assert_eq!(stream_frame(THICC_Q60_PID, 3, &colors).len(), 90);
        assert_eq!(stream_frame(THICC_Q60_PID, 2, &colors).len(), 13);

        // An empty channel still gets its header.
        let empty = stream_frame(NEXUS_PORTAL_NP50_PID, 1, &[]);
        assert_eq!(empty, [0xFF, 0xEE, 0x01, 0x02, 0x00, 0x00, 0x00]);

        // 300 LEDs: the count is a 16-bit big-endian number.
        let long = stream_frame(THICC_Q60_PID, 0, &vec![Rgb::BLACK; 300]);
        assert_eq!(&long[4..6], &[0x01, 0x2C]);
        assert_eq!(long.len(), 7 + 900);
    }

    #[test]
    fn channel_layouts_follow_the_models() {
        assert_eq!(channel_specs(NEXUS_PORTAL_NP50_PID).len(), 3);
        assert_eq!(channel_specs(THICC_Q60_PID).len(), 4);
        assert!(channel_specs(0x1234).is_empty());

        let q60 = channel_specs(THICC_Q60_PID);
        assert!(q60[0].nexus && q60[1].nexus && !q60[2].nexus && !q60[3].nexus);
        assert_eq!(q60[2].lcd_leds, 42);
        assert_eq!(q60[3].logo_leds, 4);
        assert_eq!(channel_specs(NEXUS_PORTAL_NP50_PID)[0].logo_leds, 6);
    }

    #[test]
    fn zones_list_logo_lcd_and_devices_in_order() {
        let channels = vec![
            Channel {
                spec: spec(true, 6, 0),
                devices: vec![
                    NexusDevice {
                        device_type: 3,
                        hardware_version: 0,
                        led_count: 12,
                    },
                    NexusDevice {
                        device_type: 3,
                        hardware_version: 0,
                        led_count: 12,
                    },
                    NexusDevice {
                        device_type: 1,
                        hardware_version: 0,
                        led_count: 0,
                    },
                ],
            },
            Channel {
                spec: spec(false, 0, 42),
                devices: Vec::new(),
            },
            Channel {
                spec: spec(true, 0, 0),
                devices: Vec::new(),
            },
        ];

        let zones = build_zones(&channels);
        let described: Vec<(&str, usize)> = zones
            .iter()
            .map(|zone| (zone.name.as_str(), zone.led_count))
            .collect();

        assert_eq!(
            described,
            [
                ("Channel 0 Logo", 6),
                ("Channel 0 FP12 1", 12),
                ("Channel 0 FP12 2", 12),
                ("Channel 1 LCD", 42),
            ]
        );
        assert_eq!(channels[0].led_count(), 30);
        assert_eq!(channels[1].led_count(), 42);
        assert_eq!(channels[2].led_count(), 0);
    }

    #[test]
    fn probe_runs_openrgb_queries_in_order() {
        let written = Arc::new(Mutex::new(Vec::new()));
        let mut port = ScriptedPort {
            replies: VecDeque::from(vec![
                vec![0xFF, 0xCC, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                vec![0xFF, 0xDD, 0x02, 1, 2, 3, 4],
                channel_answer(&[(0x03, 1, 12)]),
                channel_answer(&[]),
            ]),
            written: Arc::clone(&written),
            pending: VecDeque::new(),
        };

        let (channels, firmware) = probe(&mut port, THICC_Q60_PID).unwrap();

        assert_eq!(firmware.as_deref(), Some("FW: 1.2.3, HW: 4"));
        assert_eq!(channels.len(), 4);
        assert_eq!(channels[0].devices.len(), 1);
        assert!(channels[1].devices.is_empty());
        assert_eq!(channels[2].led_count(), 42);
        assert_eq!(channels[3].led_count(), 4);

        let sent = written.lock().unwrap();
        assert_eq!(
            *sent,
            vec![
                REQUEST_DEVICE_INFO.to_vec(),
                REQUEST_FIRMWARE.to_vec(),
                request_channel_info(0).to_vec(),
                request_channel_info(1).to_vec(),
            ]
        );
    }

    #[test]
    fn device_streams_every_channel() {
        let written = Arc::new(Mutex::new(Vec::new()));
        let port = ScriptedPort {
            replies: VecDeque::new(),
            written: Arc::clone(&written),
            pending: VecDeque::new(),
        };
        let channels = vec![
            Channel {
                spec: spec(true, 6, 0),
                devices: Vec::new(),
            },
            Channel {
                spec: spec(true, 0, 0),
                devices: Vec::new(),
            },
            Channel {
                spec: spec(true, 0, 0),
                devices: Vec::new(),
            },
        ];
        let zones = build_zones(&channels);
        let mut device = HyteDevice::new(
            DeviceInfo {
                id: "serial:3402:0901:test".into(),
                name: "HYTE Nexus Portal NP50".into(),
                vendor: "HYTE".into(),
                kind: DeviceKind::LedStrip,
                location: "/dev/ttyACM0".into(),
                driver: "hyte_nexus".into(),
                zones,
            },
            NEXUS_PORTAL_NP50_PID,
            channels,
            Box::new(port),
        );

        assert_eq!(device.info().led_count(), 6);
        assert!(device.set_colors(&[Rgb::WHITE; 5]).is_err());
        device.set_colors(&[Rgb::new(9, 8, 7); 6]).unwrap();
        // Direct mode streams the same frames again.
        let modes = device.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        device
            .set_mode(0, &settings, &[Rgb::new(9, 8, 7); 6])
            .unwrap();
        assert!(device.set_mode(1, &settings, &[Rgb::WHITE; 6]).is_err());

        let sent = written.lock().unwrap();
        assert_eq!(sent.len(), 6);
        assert_eq!(sent[3..], sent[..3]);
        assert_eq!(sent[0].len(), 7 + 18);
        assert_eq!(&sent[0][7..10], &[8, 9, 7]);
        assert_eq!(sent[1].len(), 7);
        assert_eq!(sent[2].len(), 750);
        assert_eq!(sent[2][3], 3);
        drop(sent);

        // Dropping the device stops the keepalive thread.
        drop(device);
    }

    #[test]
    fn finds_usb_serial_ports_in_sysfs() {
        use std::os::unix::fs::symlink;

        let root = std::env::temp_dir().join(format!("bootrgb-hyte-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);

        let usb = root.join("devices/pci0000:00/0000:00:14.0/usb1/1-3");
        let tty = usb.join("1-3:1.0/tty/ttyACM0");
        fs::create_dir_all(&tty).unwrap();
        fs::write(usb.join("idVendor"), "3402\n").unwrap();
        fs::write(usb.join("idProduct"), "0400\n").unwrap();

        // A tty that is not USB.
        let platform = root.join("devices/platform/serial8250/tty/ttyS0");
        fs::create_dir_all(&platform).unwrap();

        fs::create_dir_all(root.join("class/tty")).unwrap();
        symlink(&tty, root.join("class/tty/ttyACM0")).unwrap();
        symlink(&platform, root.join("class/tty/ttyS0")).unwrap();

        let ports = usb_serial_ports(&root);
        assert_eq!(ports.len(), 1);
        assert_eq!(ports[0].dev_path, Path::new("/dev/ttyACM0"));
        assert_eq!(ports[0].vendor_id, 0x3402);
        assert_eq!(ports[0].product_id, 0x0400);
        assert_eq!(ports[0].bus_path, "1-3");
        assert_eq!(ports[0].stable_id(), "serial:3402:0400:1-3");

        fs::write(usb.join("serial"), "ABC123\n").unwrap();
        assert_eq!(
            usb_serial_ports(&root)[0].stable_id(),
            "serial:3402:0400:ABC123"
        );

        let _ = fs::remove_dir_all(&root);
        assert!(usb_serial_ports(&root).is_empty());
    }

    #[test]
    fn imports_by_port_path() {
        let port = UsbSerial {
            dev_path: PathBuf::from("/dev/ttyACM1"),
            vendor_id: HYTE_VID,
            product_id: NEXUS_PORTAL_NP50_PID,
            bus_path: "1-4".into(),
            serial: String::new(),
        };
        let controller = OpenRgbController {
            name: "HYTE Nexus Portal NP50".into(),
            vendor: "HYTE".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "/dev/ttyACM1".into(),
            colors: vec![Rgb::WHITE; 6],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, std::slice::from_ref(&port)).unwrap();
        assert_eq!(config.id, "serial:3402:0901:1-4");
        assert_eq!(config.colors.len(), 6);

        let elsewhere = OpenRgbController {
            location: "/dev/ttyACM7".into(),
            ..controller
        };
        assert_eq!(import_with(&elsewhere, &[port]), None);
    }
}
