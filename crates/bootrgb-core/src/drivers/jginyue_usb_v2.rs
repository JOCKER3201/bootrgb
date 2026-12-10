// SPDX-License-Identifier: GPL-2.0-or-later
//
//! JGINYUE motherboards with the "Internal USB Controller V2": up to eight
//! ARGB headers (two strip headers, five fan headers) driven over USB.
//!
//! Ported from OpenRGB release 1.1
//! `Controllers/JGINYUEInternalUSBV2Controller` (Tong R, Liu ShiMeng,
//! Dongguan Yonghang Electronic Technology Co., Ltd, GPL-2.0-or-later) and
//! `find_usb_serial_port_linux.cpp`.
//!
//! # Detection
//!
//! OpenRGB registers `REGISTER_HID_DETECTOR_IPU(1A86:E30B, interface 0,
//! usage page 0xFF00, usage 1)` on Linux (the Windows-only
//! `REGISTER_HID_DETECTOR` without interface and usage is not ported) and
//! additionally requires the DMI board vendor to contain `JGINYUE` (case
//! insensitive). Both are required here as well.
//!
//! The node is queried with two read-only requests, as OpenRGB's
//! constructor does (64-byte output reports with report id 1):
//!
//! 1. `01 0F`: MCU status. The answer (`xx 0F ..`) has a bit mask of the
//!    installed headers at byte 4 and the maximum LED count of header `n`
//!    at byte `5 + n`.
//! 2. `01 11 <header>` per header: its stored ARGB setting. Only the LED
//!    count the board is configured for (byte 4) is used, as the initial
//!    size of the zone; OpenRGB starts every zone at 0 LEDs and relies on
//!    its size configuration. A header whose setting cannot be read starts
//!    at 0 LEDs.
//!
//! A node that does not answer the status request is not a device
//! (OpenRGB would list a controller without zones). Detection is identical
//! in a dry run: only these two reads are sent, and the serial port is not
//! opened until the first [`Device::set_colors`].
//!
//! # Zones
//!
//! One resizable zone (0 to the header's maximum LEDs) per installed header:
//! `ARGB Strip Header 1`/`2` (areas 0x01, 0x02) and `ARGB Fan Header 1` to
//! `5` (0x04, 0x08, 0x10, 0x20, 0x40); other areas are `Unknown Device`.
//! [`Device::resize_zone`] only changes the LED count used for later
//! writes; nothing is sent to the board for it (OpenRGB re-sends the zone's
//! mode, which would change the board's stored setting).
//!
//! # Writing colours
//!
//! OpenRGB's Direct mode goes through the board's USB CDC serial port
//! (`/dev/ttyACM*`, found like `find_usb_serial_port`: the tty whose USB
//! device is 1A86:E30B, preferring the one on the same USB device as the
//! HID node), 115200 baud, raw. Per header with LEDs, one frame
//! `10 01 <area> 20 <leds> 00 00 00` followed by `R G B` per LED, padded
//! with two zero bytes (`10 + 3 * leds` bytes in total; two more when that
//! is a multiple of 64, so the USB transfer is not a zero-length packet
//! end).
//!
//! When the port cannot be opened (for example `cdc_acm` is not loaded yet,
//! OpenRGB's "Direct mode will be unavailable") each header falls back to
//! OpenRGB's `Static` mode over HID: `01 01 <area> 11 <leds> 01 00 FF R G B`
//! with the colour of the header's first LED. That is the board's regular
//! settings download; OpenRGB does not mark it as a save, but the board may
//! keep it across power cycles, so it is only a fallback.
//!
//! Never sent by `set_colors`: any other mode, speed, brightness or
//! direction setting, the global (sync) zone commands (`0x02`, `0x23`,
//! `0x24`).
//!
//! The driver keeps no state between calls, so `set_colors` after a mode (in
//! the same process or a later one) sends exactly what a fresh instance
//! sends. Like OpenRGB's Direct mode, the serial frame comes without a HID
//! mode switch in front of it: whether the board's firmware drops an effect
//! that was downloaded earlier when it receives such a frame is not
//! documented and has not been checked on hardware. Adding the Static
//! download in front would store a setting the board may keep across power
//! cycles, so it is deliberately not done. Without a serial port the Static
//! download is the colour path and does replace the effect.
//!
//! # Modes
//!
//! The 17 modes of OpenRGB's `RGBController_JGINYUEInternalUSBV2` (its
//! commented-out `Spring` and `Hourglass` are not listed either). `Direct`
//! does what [`Device::set_colors`] does. Every other mode is the same HID
//! settings download as the Static fallback above (`01 01 <area> <mode>
//! <leds> <colours | direction << 4> <speed> <brightness> R G B ...`, up
//! to eight colours), sent for every header in zone order, 10 ms apart,
//! with the header's current LED count (OpenRGB's `WriteZoneMode`, also for
//! headers at 0 LEDs). The board may keep a downloaded setting across power
//! cycles, like the Static fallback; OpenRGB does not flag these modes and
//! neither does this port.
//!
//! OpenRGB gives `Meteor` and `Raining` eight initial mode colours although
//! they take one; the initial list here has one. (Modes with eight colours
//! start with eight black ones, like OpenRGB.) The initial directions are
//! those of OpenRGB's numeric values (`JGINYUE_DIRECTION_RIGHT` is 0, which
//! is `MODE_DIRECTION_LEFT`): left for `Cycling`, right for the rest.

use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::serial::SerialPort;
use crate::sysfs;

const DRIVER_NAME: &str = "jginyue_usb_v2";

const VENDOR_ID: u16 = 0x1A86;
const PRODUCT_ID: u16 = 0xE30B;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x0001;

const REPORT_LEN: usize = 64;
const HID_HEADER: u8 = 0x01;
const CMD_DOWNLOAD_ARGB_SETTING: u8 = 0x01;
const CMD_STATUS: u8 = 0x0F;
const CMD_REQUEST_ARGB_SETTING: u8 = 0x11;

const MODE_OFF: u8 = 0x10;
const MODE_STATIC: u8 = 0x11;
const MODE_BREATHING: u8 = 0x12;
const MODE_CYCLING: u8 = 0x14;
const MODE_RANDOM: u8 = 0x15;
const MODE_WAVE: u8 = 0x17;
const MODE_WATER: u8 = 0x19;
const MODE_RAINBOW: u8 = 0x1A;
const MODE_MULTICOLOR_CYCLING: u8 = 0x1C;
const MODE_SUNRISE: u8 = 0x1D;
const MODE_ROTATE_STAR: u8 = 0x1E;
const MODE_METEOR: u8 = 0x1F;
const MODE_DIRECT: u8 = 0x20;
const MODE_CYCLING_BREATHING: u8 = 0x21;
const MODE_CYCLING_RAINING: u8 = 0x22;
const MODE_MULTICOLOR_WATER_2: u8 = 0x23;
const MODE_MULTICOLOR_WATER_1: u8 = 0x24;

const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0xFF;
const SPEED_DEFAULT: u32 = 0x80;
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u8 = 0xFF;
/// Colours a settings download can carry.
const MAX_MODE_COLORS: usize = 8;

const CDC_HEADER: u8 = 0x10;
const CDC_FUNCTION_ARGB: u8 = 0x01;
const CDC_BAUD: u32 = 115_200;

/// OpenRGB waits 20 ms between a request and reading its answer, and 1 s
/// for the answer.
const REPLY_DELAY: Duration = Duration::from_millis(20);
const REPLY_TIMEOUT: Duration = Duration::from_millis(1000);
/// Reports skipped while waiting for the answer to one request.
const MAX_FOREIGN_REPORTS: usize = 16;
/// Pause after a settings download (OpenRGB `WriteZoneMode`).
const DOWNLOAD_PAUSE: Duration = Duration::from_millis(10);

const AREA_STRIP_1: u8 = 0x01;
const AREA_STRIP_2: u8 = 0x02;
const AREA_FAN_1: u8 = 0x04;
const AREA_FAN_2: u8 = 0x08;
const AREA_FAN_3: u8 = 0x10;
const AREA_FAN_4: u8 = 0x20;
const AREA_FAN_5: u8 = 0x40;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(JginyueUsbV2)]
}

fn zone_name(area: u8) -> &'static str {
    match area {
        AREA_STRIP_1 => "ARGB Strip Header 1",
        AREA_STRIP_2 => "ARGB Strip Header 2",
        AREA_FAN_1 => "ARGB Fan Header 1",
        AREA_FAN_2 => "ARGB Fan Header 2",
        AREA_FAN_3 => "ARGB Fan Header 3",
        AREA_FAN_4 => "ARGB Fan Header 4",
        AREA_FAN_5 => "ARGB Fan Header 5",
        _ => "Unknown Device",
    }
}

/// One installed header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Area {
    /// Single-bit area id (0x01, 0x02, 0x04, ...).
    id: u8,
    max_leds: u8,
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

fn request(command: u8, parameter: u8) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];
    report[0] = HID_HEADER;
    report[1] = command;
    report[2] = parameter;
    report
}

/// The installed headers from the answer to the status request:
/// `[id, 0x0F, _, _, mask, max leds of header 0 .. 7]`.
fn parse_status(report: &[u8]) -> Option<Vec<Area>> {
    if report.len() < 13 || report[1] != CMD_STATUS {
        return None;
    }

    Some(
        (0..8)
            .filter(|bit| report[4] & (1 << bit) != 0)
            .map(|bit| Area {
                id: 1 << bit,
                max_leds: report[5 + bit],
            })
            .collect(),
    )
}

/// The configured LED count from the answer to an ARGB setting request:
/// `[id, 0x11, area, mode, leds, ...]`.
fn parse_setting(report: &[u8], area: u8) -> Option<u8> {
    if report.len() < 5 || report[1] != CMD_REQUEST_ARGB_SETTING || report[2] != area {
        return None;
    }

    Some(report[4])
}

/// The CDC frame of OpenRGB `DirectLEDControl`.
fn direct_frame(area: u8, colors: &[Rgb]) -> Vec<u8> {
    let leds = colors.len().min(usize::from(u8::MAX));
    let mut length = 10 + 3 * leds;

    if length % 64 == 0 {
        length += 2;
    }

    let mut frame = vec![0u8; length];
    frame[0] = CDC_HEADER;
    frame[1] = CDC_FUNCTION_ARGB;
    frame[2] = area;
    frame[3] = MODE_DIRECT;
    frame[4] = leds as u8;

    for (index, color) in colors[..leds].iter().enumerate() {
        frame[8 + 3 * index] = color.r;
        frame[9 + 3 * index] = color.g;
        frame[10 + 3 * index] = color.b;
    }

    frame
}

/// The HID settings download of OpenRGB `WriteZoneMode`: `colors` (at most
/// eight) and the direction bit share byte 5.
fn mode_report(
    area: u8,
    mode: u8,
    leds: u8,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> [u8; REPORT_LEN] {
    let colors = &colors[..colors.len().min(MAX_MODE_COLORS)];
    let direction = (settings.direction.openrgb_value() & 0x01) as u8;
    let mut report = [0u8; REPORT_LEN];
    report[0] = HID_HEADER;
    report[1] = CMD_DOWNLOAD_ARGB_SETTING;
    report[2] = area;
    report[3] = mode;
    report[4] = leds;
    report[5] = (colors.len() as u8 & 0x0F) | (direction << 4);
    report[6] = settings.speed as u8;
    report[7] = settings.brightness as u8;

    for (index, color) in colors.iter().enumerate() {
        report[8 + 3 * index] = color.r;
        report[9 + 3 * index] = color.g;
        report[10 + 3 * index] = color.b;
    }

    report
}

/// The Static mode with one colour, no speed, full brightness, direction
/// left (the fallback of `set_colors`).
fn static_report(area: u8, leds: u8, color: Rgb) -> [u8; REPORT_LEN] {
    let settings = ModeSettings {
        brightness: u32::from(BRIGHTNESS_MAX),
        ..ModeSettings::default()
    };
    mode_report(area, MODE_STATIC, leds, &settings, &[color])
}

/// The modes of OpenRGB's `RGBController_JGINYUEInternalUSBV2`, in its
/// order.
fn mode_list() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value))
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_brightness(
                BRIGHTNESS_MIN,
                u32::from(BRIGHTNESS_MAX),
                u32::from(BRIGHTNESS_MAX),
            )
    };
    // OpenRGB starts a mode with `max` black colours
    let colored = |mode: ModeInfo, min: usize, max: usize| {
        mode.with_mode_colors(min, max, &vec![Rgb::BLACK; max])
    };
    let moving = |mode: ModeInfo, direction: Direction| {
        mode.with_directions(ModeFlags::DIRECTION_LR, direction)
    };

    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
        ModeInfo::new("Off", u32::from(MODE_OFF)),
        colored(
            ModeInfo::new("Static", u32::from(MODE_STATIC)).with_brightness(
                BRIGHTNESS_MIN,
                u32::from(BRIGHTNESS_MAX),
                u32::from(BRIGHTNESS_MAX),
            ),
            1,
            1,
        ),
        colored(effect("Breathing", MODE_BREATHING), 1, 1),
        moving(effect("Cycling", MODE_CYCLING), Direction::Left),
        effect("Random", MODE_RANDOM),
        moving(colored(effect("Wave", MODE_WAVE), 1, 1), Direction::Right),
        moving(colored(effect("Water", MODE_WATER), 1, 1), Direction::Right),
        moving(effect("Rainbow", MODE_RAINBOW), Direction::Right),
        moving(
            colored(effect("Multicolor CYCLING", MODE_MULTICOLOR_CYCLING), 1, 8),
            Direction::Right,
        ),
        moving(
            colored(effect("Sunrise", MODE_SUNRISE), 1, 8),
            Direction::Right,
        ),
        moving(
            colored(effect("Rotate Star", MODE_ROTATE_STAR), 1, 8),
            Direction::Right,
        ),
        moving(
            colored(effect("Meteor", MODE_METEOR), 1, 1),
            Direction::Right,
        ),
        moving(
            colored(effect("Cycling Breathing", MODE_CYCLING_BREATHING), 1, 8),
            Direction::Right,
        ),
        moving(
            colored(effect("Raining", MODE_CYCLING_RAINING), 1, 1),
            Direction::Right,
        ),
        moving(
            colored(effect("Multicolor Water 1", MODE_MULTICOLOR_WATER_1), 1, 8),
            Direction::Right,
        ),
        moving(
            colored(effect("Multicolor Water 2", MODE_MULTICOLOR_WATER_2), 1, 8),
            Direction::Right,
        ),
    ]
}

// ---------------------------------------------------------------------------
// HID access
// ---------------------------------------------------------------------------

/// The HID node, a trait so tests can script the board.
trait Hid: Send {
    fn write_report(&mut self, data: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Hid for HidDevice {
    fn write_report(&mut self, data: &[u8]) -> io::Result<usize> {
        self.write(data)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// Sends `request` and returns the first report for which `accept` is true.
fn query<H: Hid>(
    hid: &mut H,
    request: &[u8; REPORT_LEN],
    accept: impl Fn(&[u8]) -> bool,
) -> Result<Vec<u8>, String> {
    let mut buffer = [0u8; REPORT_LEN];

    // Reports queued from earlier traffic must not be taken for the answer
    for _ in 0..MAX_FOREIGN_REPORTS {
        match hid.read_report(&mut buffer, Duration::ZERO) {
            Ok(count) if count > 0 => continue,
            _ => break,
        }
    }

    hid.write_report(request)
        .map_err(|err| format!("write failed: {err}"))?;
    thread::sleep(REPLY_DELAY);

    let deadline = Instant::now() + REPLY_TIMEOUT;

    for _ in 0..MAX_FOREIGN_REPORTS {
        let remaining = deadline.saturating_duration_since(Instant::now());

        if remaining.is_zero() {
            break;
        }

        let count = hid
            .read_report(&mut buffer, remaining)
            .map_err(|err| format!("read failed: {err}"))?;

        if count == 0 {
            break;
        }

        if accept(&buffer[..count]) {
            return Ok(buffer[..count].to_vec());
        }
    }

    Err("no answer".to_string())
}

/// The headers of the board with their initial LED counts.
fn discover<H: Hid>(hid: &mut H) -> Result<Vec<(Area, u8)>, String> {
    let status = query(hid, &request(CMD_STATUS, 0), |report| {
        parse_status(report).is_some()
    })
    .map_err(|err| format!("status request: {err}"))?;
    let areas = parse_status(&status).unwrap_or_default();

    Ok(areas
        .into_iter()
        .map(|area| {
            let configured = query(hid, &request(CMD_REQUEST_ARGB_SETTING, area.id), |report| {
                parse_setting(report, area.id).is_some()
            })
            .ok()
            .and_then(|report| parse_setting(&report, area.id))
            .unwrap_or(0);

            (area, configured.min(area.max_leds))
        })
        .collect())
}

// ---------------------------------------------------------------------------
// Serial port discovery
// ---------------------------------------------------------------------------

/// A tty that belongs to a USB device.
#[derive(Clone, Debug, PartialEq, Eq)]
struct UsbTty {
    path: PathBuf,
    usb_device: PathBuf,
    vendor_id: u16,
    product_id: u16,
}

/// The ancestor of `path` that is a USB device (has `idVendor`).
fn usb_device_dir(path: &Path) -> Option<PathBuf> {
    path.ancestors()
        .find(|dir| dir.join("idVendor").is_file() && dir.join("idProduct").is_file())
        .map(Path::to_path_buf)
}

/// Lists the ttys on USB devices (`/sys/class/tty/*` with `usb` in the
/// link target), sorted by name.
fn usb_ttys() -> Vec<UsbTty> {
    let Ok(entries) = std::fs::read_dir("/sys/class/tty") else {
        return Vec::new();
    };
    let mut ttys: Vec<UsbTty> = entries
        .flatten()
        .filter_map(|entry| {
            let name = entry.file_name().into_string().ok()?;
            let target = std::fs::canonicalize(entry.path()).ok()?;

            if !target.to_string_lossy().contains("/usb") {
                return None;
            }

            let usb_device = usb_device_dir(&target)?;

            Some(UsbTty {
                path: Path::new("/dev").join(name),
                vendor_id: sysfs::read_hex_u16(usb_device.join("idVendor"))?,
                product_id: sysfs::read_hex_u16(usb_device.join("idProduct"))?,
                usb_device,
            })
        })
        .collect();

    ttys.sort_by(|a, b| a.path.cmp(&b.path));
    ttys
}

/// OpenRGB takes the first tty of the board's USB ids; with several
/// boards the one on the HID node's own USB device wins.
fn pick_port(ttys: &[UsbTty], hid_usb_device: Option<&Path>) -> Option<PathBuf> {
    let mut matching = ttys
        .iter()
        .filter(|tty| tty.vendor_id == VENDOR_ID && tty.product_id == PRODUCT_ID);

    let first = matching.clone().next()?;
    let same_device = hid_usb_device
        .and_then(|device| matching.find(|tty| tty.usb_device == device))
        .unwrap_or(first);

    Some(same_device.path.clone())
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

type PortOpener = fn(&Path) -> io::Result<Box<dyn Write + Send>>;

fn open_serial_port(path: &Path) -> io::Result<Box<dyn Write + Send>> {
    Ok(Box::new(SerialPort::open(path, CDC_BAUD)?))
}

struct JginyueDevice<H: Hid> {
    info: DeviceInfo,
    hid: H,
    areas: Vec<Area>,
    port_path: Option<PathBuf>,
    open_port: PortOpener,
    port: Option<Box<dyn Write + Send>>,
}

impl<H: Hid> JginyueDevice<H> {
    /// Opens the CDC port on first use; `false` when it is not available.
    fn ensure_port(&mut self) -> bool {
        if self.port.is_none() {
            if let Some(path) = &self.port_path {
                self.port = (self.open_port)(path).ok();
            }
        }

        self.port.is_some()
    }
}

impl<H: Hid> Device for JginyueDevice<H> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let use_port = self.ensure_port();
        let mut first_error = None;

        for (index, area) in self.areas.clone().into_iter().enumerate() {
            let leds = self.info.zones[index].led_count;

            if leds == 0 {
                continue;
            }

            let offset = self.info.zone_offset(index);
            let zone_colors = &colors[offset..offset + leds];

            let result = match (&mut self.port, use_port) {
                (Some(port), true) => {
                    port.write_all(&direct_frame(area.id, zone_colors))
                        .map_err(|err| {
                            Error::io(
                                format!("writing to the serial port of {}", self.info.name),
                                err,
                            )
                        })
                }
                _ => {
                    let report = static_report(area.id, leds as u8, zone_colors[0]);
                    let written = self.hid.write_report(&report).map(|_| ());
                    thread::sleep(DOWNLOAD_PAUSE);
                    written.map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
                }
            };

            if let Err(err) = result {
                first_error.get_or_insert(err);
            }
        }

        first_error.map_or(Ok(()), Err)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        let mode_colors: &[Rgb] = if settings.color_mode == ColorMode::ModeSpecific {
            &settings.colors
        } else {
            &[]
        };
        let mut first_error = None;

        // OpenRGB's DeviceUpdateMode: every header, also those at 0 LEDs
        for (zone, area) in self.areas.iter().enumerate() {
            let leds = self.info.zones[zone].led_count as u8;
            let report = mode_report(area.id, mode.value as u8, leds, settings, mode_colors);
            let written = self.hid.write_report(&report).map(|_| ());
            thread::sleep(DOWNLOAD_PAUSE);

            if let Err(err) = written {
                first_error.get_or_insert(Error::io(format!("writing to {}", self.info.name), err));
            }
        }

        first_error.map_or(Ok(()), Err)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(area) = self.areas.get(zone) else {
            return Err(Error::NotFound(format!(
                "zone {zone} of {}",
                self.info.name
            )));
        };

        if leds > usize::from(area.max_leds) {
            return Err(Error::config(format!(
                "{} supports at most {} LEDs, got {leds}",
                self.info.zones[zone].name, area.max_leds
            )));
        }

        self.info.zones[zone].led_count = leds;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(0)
        && node.has_usage(USAGE_PAGE, USAGE)
}

fn board_is_jginyue(vendor: &str) -> bool {
    vendor.to_uppercase().contains("JGINYUE")
}

fn build_info(node: &HidDeviceInfo, board_name: &str, areas: &[(Area, u8)]) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: format!("JGINYUE {board_name} Internal USB Controller V2"),
        vendor: "JGINYUE".to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: areas
            .iter()
            .map(|&(area, leds)| {
                ZoneInfo::resizable(
                    zone_name(area.id),
                    usize::from(leds),
                    0,
                    usize::from(area.max_leds),
                )
            })
            .collect(),
    }
}

struct JginyueUsbV2;

impl Driver for JginyueUsbV2 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();

        if nodes.is_empty() {
            return Vec::new();
        }

        let board_vendor = ctx.dmi().board_vendor.clone();

        if !board_is_jginyue(&board_vendor) {
            ctx.log(format!(
                "found 1A86:E30B but the board vendor `{board_vendor}` is not JGINYUE"
            ));
            return Vec::new();
        }

        let board_name = ctx.dmi().board_name.clone();
        let ttys = usb_ttys();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut hid = match node.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let areas = match discover(&mut hid) {
                Ok(areas) if !areas.is_empty() => areas,
                Ok(_) => {
                    ctx.log(format!("{path}: the board reports no ARGB headers"));
                    continue;
                }
                Err(err) => {
                    ctx.log(format!("{path}: {err}"));
                    continue;
                }
            };

            let port_path = pick_port(&ttys, usb_device_dir(&node.sysfs_path).as_deref());

            match &port_path {
                Some(port) => ctx.log(format!("{path}: direct mode through {}", port.display())),
                None => ctx.log(format!(
                    "{path}: no serial port, falling back to static colours"
                )),
            }

            let info = build_info(&node, &board_name, &areas);
            devices.push(Box::new(JginyueDevice {
                info,
                hid,
                areas: areas.iter().map(|&(area, _)| area).collect(),
                port_path,
                open_port: open_serial_port,
                port: None,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB JGINYUE controller to the id of the node its location
/// names on the running system, keeping its zone sizes.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "JGINYUE" || controller.description != "JGINYUE USB ARGB Device" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let mut config = DeviceConfig::new(node.stable_id(), controller.name.clone(), colors);
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode};
    use crate::openrgb;
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    fn node(path: &str, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A scripted board: answers requests from a handler.
    struct FakeBoard {
        handler: fn(&[u8]) -> Option<Vec<u8>>,
        written: Written,
        queue: VecDeque<Vec<u8>>,
    }

    impl FakeBoard {
        fn new(handler: fn(&[u8]) -> Option<Vec<u8>>) -> (FakeBoard, Written) {
            let written = Written::default();
            (
                FakeBoard {
                    handler,
                    written: written.clone(),
                    queue: VecDeque::new(),
                },
                written,
            )
        }
    }

    impl Hid for FakeBoard {
        fn write_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(data.to_vec());

            // An unrelated report first
            self.queue.push_back(vec![0x01, 0x77, 0, 0]);

            if let Some(reply) = (self.handler)(data) {
                self.queue.push_back(reply);
            }

            Ok(data.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.queue.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }
    }

    /// Strip header 2 (max 60 LEDs, configured 30) and fan header 3 (max
    /// 120, configured 200: above the maximum).
    fn board(request: &[u8]) -> Option<Vec<u8>> {
        let mut reply = vec![0u8; 64];
        reply[0] = 0x01;

        match request[1] {
            CMD_STATUS => {
                reply[1] = CMD_STATUS;
                reply[4] = AREA_STRIP_2 | AREA_FAN_3;
                reply[5 + 1] = 60;
                reply[5 + 4] = 120;
                Some(reply)
            }
            CMD_REQUEST_ARGB_SETTING => {
                reply[1] = CMD_REQUEST_ARGB_SETTING;
                reply[2] = request[2];
                reply[4] = if request[2] == AREA_STRIP_2 { 30 } else { 200 };
                Some(reply)
            }
            _ => None,
        }
    }

    const RED: Rgb = Rgb::new(0xFF, 0, 0);
    const GREEN: Rgb = Rgb::new(0, 0xFF, 0);

    #[test]
    fn matches_the_linux_registration() {
        assert!(is_candidate(&node("/dev/hidraw1", Some(0), &[(0xFF00, 1)])));
        assert!(!is_candidate(&node(
            "/dev/hidraw1",
            Some(1),
            &[(0xFF00, 1)]
        )));
        assert!(!is_candidate(&node(
            "/dev/hidraw1",
            Some(0),
            &[(0xFF00, 2)]
        )));
        assert!(!is_candidate(&node(
            "/dev/hidraw1",
            Some(0),
            &[(0x0001, 1)]
        )));

        let mut other = node("/dev/hidraw1", Some(0), &[(0xFF00, 1)]);
        other.product_id = 0xE30C;
        assert!(!is_candidate(&other));
    }

    #[test]
    fn board_vendor_check_is_case_insensitive() {
        assert!(board_is_jginyue("JGINYUE"));
        assert!(board_is_jginyue("Jginyue Technology Co."));
        assert!(!board_is_jginyue("Gigabyte Technology Co., Ltd."));
        assert!(!board_is_jginyue(""));
    }

    #[test]
    fn requests_are_read_only_queries() {
        assert_eq!(&request(CMD_STATUS, 0)[..3], [0x01, 0x0F, 0x00]);
        assert_eq!(
            &request(CMD_REQUEST_ARGB_SETTING, 0x08)[..3],
            [0x01, 0x11, 0x08]
        );
        assert_eq!(request(CMD_STATUS, 0).len(), 64);
    }

    #[test]
    fn parses_the_status_answer() {
        let mut report = vec![0u8; 64];
        report[1] = 0x0F;
        report[4] = 0b1000_0101;
        report[5] = 100;
        report[7] = 60;
        report[12] = 33;

        assert_eq!(
            parse_status(&report),
            Some(vec![
                Area {
                    id: 0x01,
                    max_leds: 100
                },
                Area {
                    id: 0x04,
                    max_leds: 60
                },
                Area {
                    id: 0x80,
                    max_leds: 33
                },
            ])
        );

        report[1] = 0x10;
        assert_eq!(parse_status(&report), None);
        assert_eq!(parse_status(&[0x01, 0x0F, 0, 0, 1]), None);
    }

    #[test]
    fn parses_the_setting_answer() {
        let mut report = vec![0u8; 64];
        report[1] = 0x11;
        report[2] = 0x04;
        report[4] = 42;

        assert_eq!(parse_setting(&report, 0x04), Some(42));
        assert_eq!(parse_setting(&report, 0x08), None);
        report[1] = 0x0F;
        assert_eq!(parse_setting(&report, 0x04), None);
    }

    #[test]
    fn discovers_headers_through_two_kinds_of_request() {
        let (mut hid, written) = FakeBoard::new(board);
        let areas = discover(&mut hid).unwrap();

        assert_eq!(
            areas,
            vec![
                (
                    Area {
                        id: AREA_STRIP_2,
                        max_leds: 60
                    },
                    30
                ),
                // Configured 200 is clamped to the 120 maximum
                (
                    Area {
                        id: AREA_FAN_3,
                        max_leds: 120
                    },
                    120
                ),
            ]
        );

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 3);
        assert_eq!(&written[0][..2], [0x01, 0x0F]);
        assert_eq!(&written[1][..3], [0x01, 0x11, AREA_STRIP_2]);
        assert_eq!(&written[2][..3], [0x01, 0x11, AREA_FAN_3]);
        assert!(written.iter().all(|report| report.len() == 64));
    }

    #[test]
    fn a_silent_board_is_not_a_device() {
        let (mut hid, _) = FakeBoard::new(|_| None);
        assert!(discover(&mut hid).is_err());
    }

    #[test]
    fn unreadable_settings_start_at_zero_leds() {
        fn status_only(request: &[u8]) -> Option<Vec<u8>> {
            (request[1] == CMD_STATUS).then(|| board(request)).flatten()
        }

        let (mut hid, _) = FakeBoard::new(status_only);
        let areas = discover(&mut hid).unwrap();
        assert_eq!(areas.len(), 2);
        assert!(areas.iter().all(|&(_, leds)| leds == 0));
    }

    #[test]
    fn direct_frame_layout() {
        let frame = direct_frame(AREA_FAN_1, &[RED, GREEN, Rgb::new(1, 2, 3)]);

        assert_eq!(frame.len(), 10 + 9);
        assert_eq!(&frame[..8], [0x10, 0x01, 0x04, 0x20, 3, 0, 0, 0]);
        assert_eq!(&frame[8..17], [0xFF, 0, 0, 0, 0xFF, 0, 1, 2, 3]);
        assert_eq!(&frame[17..], [0, 0]);
    }

    #[test]
    fn direct_frame_avoids_multiples_of_64() {
        // 18 LEDs: 10 + 54 = 64
        let frame = direct_frame(AREA_STRIP_1, &[RED; 18]);
        assert_eq!(frame.len(), 66);
        assert_eq!(frame[4], 18);

        // 0 LEDs and 100 LEDs (310 bytes)
        assert_eq!(direct_frame(AREA_STRIP_1, &[]).len(), 10);
        assert_eq!(direct_frame(AREA_STRIP_1, &[RED; 100]).len(), 310);
        // More than a u8 can count is cut at 255 LEDs
        assert_eq!(direct_frame(AREA_STRIP_1, &[RED; 300])[4], 255);
    }

    #[test]
    fn static_report_layout() {
        let report = static_report(AREA_FAN_2, 24, Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(report.len(), 64);
        assert_eq!(
            &report[..11],
            [0x01, 0x01, 0x08, 0x11, 24, 0x01, 0x00, 0xFF, 0x11, 0x22, 0x33]
        );
        assert!(report[11..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn zone_names() {
        assert_eq!(zone_name(0x01), "ARGB Strip Header 1");
        assert_eq!(zone_name(0x02), "ARGB Strip Header 2");
        assert_eq!(zone_name(0x04), "ARGB Fan Header 1");
        assert_eq!(zone_name(0x08), "ARGB Fan Header 2");
        assert_eq!(zone_name(0x10), "ARGB Fan Header 3");
        assert_eq!(zone_name(0x20), "ARGB Fan Header 4");
        assert_eq!(zone_name(0x40), "ARGB Fan Header 5");
        assert_eq!(zone_name(0x80), "Unknown Device");
    }

    #[test]
    fn picks_the_serial_port_of_the_board() {
        let tty = |name: &str, device: &str, vendor_id: u16, product_id: u16| UsbTty {
            path: PathBuf::from(name),
            usb_device: PathBuf::from(device),
            vendor_id,
            product_id,
        };
        let ttys = [
            tty("/dev/ttyACM0", "/sys/usb/1-1", 0x2341, 0x0043),
            tty("/dev/ttyACM1", "/sys/usb/1-2", VENDOR_ID, PRODUCT_ID),
            tty("/dev/ttyACM2", "/sys/usb/1-3", VENDOR_ID, PRODUCT_ID),
        ];

        // No hint: the first match, like OpenRGB
        assert_eq!(pick_port(&ttys, None), Some(PathBuf::from("/dev/ttyACM1")));
        // The hint selects the tty of the same USB device
        assert_eq!(
            pick_port(&ttys, Some(Path::new("/sys/usb/1-3"))),
            Some(PathBuf::from("/dev/ttyACM2"))
        );
        // A hint that matches nothing falls back to the first
        assert_eq!(
            pick_port(&ttys, Some(Path::new("/sys/usb/9-9"))),
            Some(PathBuf::from("/dev/ttyACM1"))
        );
        assert_eq!(pick_port(&ttys[..1], None), None);
        assert_eq!(pick_port(&[], None), None);
    }

    type PortWrites = Arc<Mutex<Vec<u8>>>;

    struct FakePort(PortWrites);

    impl Write for FakePort {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(data);
            Ok(data.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn device(port: Option<PortWrites>) -> (JginyueDevice<FakeBoard>, Written) {
        let (mut hid, written) = FakeBoard::new(board);
        let areas = discover(&mut hid).unwrap();
        written.lock().unwrap().clear();

        let info = build_info(
            &node("/dev/hidraw1", Some(0), &[(0xFF00, 1)]),
            "TEST BOARD",
            &areas,
        );

        fn fail(_: &Path) -> io::Result<Box<dyn Write + Send>> {
            Err(io::Error::from(io::ErrorKind::NotFound))
        }

        let device = JginyueDevice {
            info,
            hid,
            areas: areas.iter().map(|&(area, _)| area).collect(),
            port_path: Some(PathBuf::from("/dev/ttyACM9")),
            open_port: fail,
            port: port.map(|writes| Box::new(FakePort(writes)) as Box<dyn Write + Send>),
        };

        (device, written)
    }

    #[test]
    fn info_describes_resizable_zones() {
        let (device, _) = device(None);
        let info = device.info();

        assert_eq!(info.id, "hid:1a86:e30b:usb-0000:0d:00.0-6");
        assert_eq!(info.name, "JGINYUE TEST BOARD Internal USB Controller V2");
        assert_eq!(info.vendor, "JGINYUE");
        assert_eq!(info.kind, DeviceKind::Motherboard);
        assert_eq!(info.driver, "jginyue_usb_v2");
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[0].name, "ARGB Strip Header 2");
        assert_eq!(info.zones[0].led_count, 30);
        assert_eq!(info.zones[0].resizable, Some((0, 60)));
        assert_eq!(info.zones[1].name, "ARGB Fan Header 3");
        assert_eq!(info.zones[1].resizable, Some((0, 120)));
        assert_eq!(info.led_count(), 150);
    }

    #[test]
    fn writes_direct_frames_to_the_serial_port() {
        let writes = PortWrites::default();
        let (mut device, hid_writes) = device(Some(writes.clone()));
        device.resize_zone(0, 2).unwrap();
        device.resize_zone(1, 1).unwrap();
        device.set_colors(&[RED, GREEN, Rgb::new(1, 2, 3)]).unwrap();

        let mut expected = direct_frame(AREA_STRIP_2, &[RED, GREEN]);
        expected.extend(direct_frame(AREA_FAN_3, &[Rgb::new(1, 2, 3)]));
        assert_eq!(*writes.lock().unwrap(), expected);
        assert!(
            hid_writes.lock().unwrap().is_empty(),
            "nothing goes over HID"
        );
    }

    #[test]
    fn skips_zones_without_leds() {
        let writes = PortWrites::default();
        let (mut device, _) = device(Some(writes.clone()));
        device.resize_zone(0, 0).unwrap();
        device.resize_zone(1, 1).unwrap();
        device.set_colors(&[RED]).unwrap();

        assert_eq!(*writes.lock().unwrap(), direct_frame(AREA_FAN_3, &[RED]));
    }

    #[test]
    fn falls_back_to_static_mode_without_a_port() {
        let (mut device, hid_writes) = device(None);
        device.resize_zone(0, 2).unwrap();
        device.resize_zone(1, 3).unwrap();
        device
            .set_colors(&[RED, GREEN, GREEN, GREEN, GREEN])
            .unwrap();

        let hid_writes = hid_writes.lock().unwrap();
        assert_eq!(hid_writes.len(), 2);
        assert_eq!(hid_writes[0], static_report(AREA_STRIP_2, 2, RED).to_vec());
        assert_eq!(hid_writes[1], static_report(AREA_FAN_3, 3, GREEN).to_vec());
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Off",
                "Static",
                "Breathing",
                "Cycling",
                "Random",
                "Wave",
                "Water",
                "Rainbow",
                "Multicolor CYCLING",
                "Sunrise",
                "Rotate Star",
                "Meteor",
                "Cycling Breathing",
                "Raining",
                "Multicolor Water 1",
                "Multicolor Water 2",
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [
                0x20, 0x10, 0x11, 0x12, 0x14, 0x15, 0x17, 0x19, 0x1A, 0x1C, 0x1D, 0x1E, 0x1F, 0x21,
                0x22, 0x24, 0x23
            ]
        );

        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[1].flags, ModeFlags::NONE);
        assert_eq!(
            modes[2].flags,
            ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(
            modes[4].flags,
            ModeFlags::SPEED | ModeFlags::BRIGHTNESS | ModeFlags::DIRECTION_LR
        );
        assert_eq!(modes[4].defaults.direction, Direction::Left);
        assert_eq!(modes[5].flags, ModeFlags::SPEED | ModeFlags::BRIGHTNESS);
        assert_eq!(modes[6].defaults.direction, Direction::Right);
        assert_eq!((modes[3].speed_min, modes[3].speed_max), (0, 0xFF));
        assert_eq!(modes[3].defaults.speed, 0x80);
        assert_eq!(modes[3].defaults.brightness, 0xFF);
        assert_eq!((modes[9].colors_min, modes[9].colors_max), (1, 8));
        assert_eq!(modes[9].defaults.colors.len(), 8);
        assert_eq!((modes[12].colors_min, modes[12].colors_max), (1, 1));
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn mode_report_layout() {
        let modes = mode_list();
        let find = |name: &str| find_mode(&modes, name).unwrap();

        // Breathing: one colour, speed, brightness, direction bit clear
        let (mut device, written) = device(None);
        device.resize_zone(0, 5).unwrap();
        device.resize_zone(1, 7).unwrap();
        let mut settings = modes[find("Breathing")].defaults.clone();
        settings.speed = 0x20;
        settings.brightness = 0x40;
        settings.colors = vec![Rgb::new(1, 2, 3)];
        device
            .set_mode(find("Breathing"), &settings, &[RED; 12])
            .unwrap();
        {
            let written = written.lock().unwrap();
            assert_eq!(written.len(), 2);
            assert_eq!(
                &written[0][..11],
                [0x01, 0x01, AREA_STRIP_2, 0x12, 5, 0x01, 0x20, 0x40, 1, 2, 3]
            );
            assert_eq!(
                &written[1][..11],
                [0x01, 0x01, AREA_FAN_3, 0x12, 7, 0x01, 0x20, 0x40, 1, 2, 3]
            );
            assert!(written[0][11..].iter().all(|&byte| byte == 0));
            assert!(written.iter().all(|report| report.len() == 64));
        }

        // Multicolor Water 1: three colours, direction right (bit 4)
        written.lock().unwrap().clear();
        let mut settings = modes[find("Multicolor Water 1")].defaults.clone();
        settings.direction = Direction::Right;
        settings.colors = vec![RED, GREEN, Rgb::new(9, 8, 7)];
        device
            .set_mode(find("Multicolor Water 1"), &settings, &[])
            .unwrap();
        let first = written.lock().unwrap()[0].clone();
        assert_eq!(
            &first[..17],
            [
                0x01,
                0x01,
                AREA_STRIP_2,
                0x24,
                5,
                0x13,
                0x80,
                0xFF,
                0xFF,
                0,
                0,
                0,
                0xFF,
                0,
                9,
                8,
                7
            ]
        );

        // Cycling: direction left, no colours
        written.lock().unwrap().clear();
        let settings = modes[find("Cycling")].defaults.clone();
        device.set_mode(find("Cycling"), &settings, &[]).unwrap();
        let first = written.lock().unwrap()[0].clone();
        assert_eq!(
            &first[..9],
            [0x01, 0x01, AREA_STRIP_2, 0x14, 5, 0x00, 0x80, 0xFF, 0]
        );

        // Off: no speed, no brightness
        written.lock().unwrap().clear();
        let settings = modes[find("Off")].defaults.clone();
        device.set_mode(find("Off"), &settings, &[]).unwrap();
        let first = written.lock().unwrap()[0].clone();
        assert_eq!(
            &first[..9],
            [0x01, 0x01, AREA_STRIP_2, 0x10, 5, 0x00, 0x00, 0x00, 0]
        );
    }

    #[test]
    fn mode_colours_are_capped_at_eight() {
        let settings = ModeSettings::default();
        let report = mode_report(AREA_FAN_1, 0x1C, 3, &settings, &[RED; 12]);
        assert_eq!(report[5] & 0x0F, 8);
        assert_eq!(&report[8 + 21..8 + 24], [0xFF, 0, 0]);
        assert_eq!(report[8 + 24], 0);
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let writes = PortWrites::default();
        let (mut device, hid_writes) = device(Some(writes.clone()));
        device.resize_zone(0, 1).unwrap();
        device.resize_zone(1, 1).unwrap();
        let direct = mode_list()[0].defaults.clone();
        device.set_mode(0, &direct, &[RED, GREEN]).unwrap();

        let mut expected = direct_frame(AREA_STRIP_2, &[RED]);
        expected.extend(direct_frame(AREA_FAN_3, &[GREEN]));
        assert_eq!(*writes.lock().unwrap(), expected);
        assert!(hid_writes.lock().unwrap().is_empty());
        assert!(device.set_mode(99, &direct, &[RED, GREEN]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The effects are HID settings downloads; set_colors then sends what
        // a fresh instance sends (serial direct frames, or the static
        // download when the port is missing), whatever mode ran before
        let modes = mode_list();
        let colors = [RED, GREEN, Rgb::new(1, 2, 3)];

        let fresh_port = PortWrites::default();
        let (mut fresh, fresh_hid) = device(Some(fresh_port.clone()));
        fresh.resize_zone(0, 2).unwrap();
        fresh.resize_zone(1, 1).unwrap();
        fresh.set_colors(&colors).unwrap();
        let expected_port = fresh_port.lock().unwrap().clone();

        let (mut fresh_static, fresh_static_hid) = device(None);
        fresh_static.resize_zone(0, 2).unwrap();
        fresh_static.resize_zone(1, 1).unwrap();
        fresh_static.set_colors(&colors).unwrap();
        let expected_static = fresh_static_hid.lock().unwrap().clone();

        assert!(fresh_hid.lock().unwrap().is_empty());
        assert_eq!(expected_static.len(), 2);

        for (index, mode) in modes.iter().enumerate().skip(1) {
            let settings = mode.defaults.clone();

            // With the serial port
            let port = PortWrites::default();
            let (mut with_port, hid) = device(Some(port.clone()));
            with_port.resize_zone(0, 2).unwrap();
            with_port.resize_zone(1, 1).unwrap();
            with_port.set_mode(index, &settings, &colors).unwrap();
            assert!(port.lock().unwrap().is_empty(), "{}", mode.name);
            assert_eq!(hid.lock().unwrap().len(), 2, "{}", mode.name);
            hid.lock().unwrap().clear();
            with_port.set_colors(&colors).unwrap();
            assert_eq!(*port.lock().unwrap(), expected_port, "{}", mode.name);
            assert!(hid.lock().unwrap().is_empty(), "{}", mode.name);

            // Without it
            let (mut without_port, hid) = device(None);
            without_port.resize_zone(0, 2).unwrap();
            without_port.resize_zone(1, 1).unwrap();
            without_port.set_mode(index, &settings, &colors).unwrap();
            hid.lock().unwrap().clear();
            without_port.set_colors(&colors).unwrap();
            assert_eq!(*hid.lock().unwrap(), expected_static, "{}", mode.name);
        }
    }

    #[test]
    fn resize_stays_within_the_header_limits() {
        let (mut device, hid_writes) = device(None);

        assert!(device.resize_zone(0, 60).is_ok());
        assert_eq!(device.info().zones[0].led_count, 60);
        assert!(device.resize_zone(0, 61).is_err());
        assert!(device.resize_zone(5, 1).is_err());
        assert_eq!(device.info().zones[0].led_count, 60);
        assert!(
            hid_writes.lock().unwrap().is_empty(),
            "resizing sends nothing"
        );
    }

    #[test]
    fn rejects_wrong_colour_counts() {
        let (mut device, _) = device(Some(PortWrites::default()));
        assert!(device.set_colors(&[RED]).is_err());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "JGINYUE B650M Internal USB Controller V2", "vendor": "JGINYUE",
            "description": "JGINYUE USB ARGB Device", "location": "HID: /dev/hidraw9",
            "active_mode": 0, "modes": [{"name": "Direct"}, {"name": "Off"}],
            "zones": [{"name": "ARGB Strip Header 1", "leds_count": 2, "leds_min": 0, "leds_max": 60},
                      {"name": "ARGB Fan Header 1", "leds_count": 1, "leds_min": 0, "leds_max": 60}],
            "colors": [255, 65280, 16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node("/dev/hidraw9", Some(0), &[(0xFF00, 1)])];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:1a86:e30b:usb-0000:0d:00.0-6");
        assert_eq!(config.zone_sizes, vec![2, 1]);
        assert_eq!(config.colors.len(), 3);
        assert_eq!(config.colors[0], RED);

        assert!(import_with(&controllers[0], &[]).is_none());

        let mut other = controllers[0].clone();
        other.vendor = "HyperX".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }

    #[test]
    fn driver_name_is_registered_form() {
        let drivers = drivers();
        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "jginyue_usb_v2");
    }
}
