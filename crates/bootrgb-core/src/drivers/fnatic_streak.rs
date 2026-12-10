// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Fnatic Streak, miniStreak and Streak65 keyboards over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/FnaticStreakController`
//! (GPL-2.0-or-later), which in turn follows the `leddy` project. The LED
//! names and key matrices are in `fnatic_streak/layout.rs`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_I` for vendor 0x2F0E, interface 1 (any
//! usage), three products:
//!
//! | Product id | Name | Type | LEDs |
//! |---|---|---|---|
//! | 0x0101 | Fnatic Streak | full size | 124 |
//! | 0x0102 | Fnatic miniStreak | TKL | 106 |
//! | 0x0105 | Fnatic Streak65 | 65% | 124 |
//!
//! The node is opened (shared, plain `open`) and nothing is written. The
//! firmware version OpenRGB shows is the USB `bcdDevice`, read from sysfs
//! and put into the location text.
//!
//! # What `set_colors` writes (OpenRGB "Direct" mode)
//!
//! The keyboard is one zone `Keyboard`; the LED at index `i` (the names in
//! [`layout`]) takes bytes `3*i..3*i+3` (red, green, blue) of the colour
//! buffer. OpenRGB's brightness slider is fixed at 100 %, which needs no
//! scaling.
//!
//! * Streak and miniStreak: one transfer of command 0x0F, built like
//!   OpenRGB's `SendRequest()`. The payload is `0F 03` followed by the
//!   colour buffer (372 or 318 bytes); it is cut into 57-byte pieces and
//!   each goes out as a 65-byte report `00 <cmd> <total length u24 LE>
//!   <offset u24 LE> <57 data bytes>`.
//! * Streak65: a single 64-byte report with report id 0x0F: `0F 15 00 00 00
//!   00 00 0F 03`, sixteen `FF`, and the colour of LED 0. OpenRGB's code
//!   sends this one colour only (it still lists 124 LEDs), and so does this
//!   driver.
//!
//! The keyboard falls back to its stored profile effect unless it keeps
//! receiving packets, so OpenRGB's controller sends a keepalive (`SendRequest`
//! with the payload `07`) every 100 ms once the last update is older than
//! 500 ms. This driver does the same from a background thread that starts
//! with the first [`Device::set_colors`] and stops when the device is
//! dropped. A one-shot `bootrgb apply` that exits right after setting the
//! colours therefore only shows them until the keyboard times out; that
//! cannot be avoided without writing the profile (see below).
//!
//! Never sent: everything that writes a profile. OpenRGB's effect modes
//! (Pulse, Wave, Reactive, Reactive Ripple, Rain, Gradient, Fade) use
//! command 0x05, which `SendRequest()` follows with `13` (save) and
//! `04 <profile>` (profile refresh); `SetProfile()`/`RefreshProfile()` (`04
//! <profile>`) are not used either. The effect modes are skipped because
//! bootrgb only shows static colours.

pub mod layout;

use std::collections::HashSet;
use std::io;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;
use crate::sysfs;

const DRIVER_NAME: &str = "fnatic_streak";
const VENDOR: &str = "Fnatic";

/// `FNATIC_VID`.
const VENDOR_ID: u16 = 0x2F0E;
/// All three keyboards are registered with interface 1.
const INTERFACE: u8 = 1;

/// Bytes of an output report including the report id.
const REPORT_SIZE: usize = 65;
/// Data bytes per report (`SendRequest()`).
const PAYLOAD_SIZE: usize = 57;
const HEADER_SIZE: usize = 8;

const CMD_KEEPALIVE: u8 = 0x07;
const CMD_DIRECT: u8 = 0x0F;
const SUBCMD_DIRECT_COLORS: u8 = 0x03;

/// `FnaticStreakType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Full,
    Mini,
    Streak65,
}

impl Kind {
    /// `GetLEDCount()` (the Streak65 counts like the full size).
    fn led_count(self) -> usize {
        match self {
            Kind::Mini => 106,
            Kind::Full | Kind::Streak65 => 124,
        }
    }

    fn led_names(self) -> &'static [&'static str] {
        match self {
            Kind::Mini => &layout::LED_NAMES_MINI,
            Kind::Full | Kind::Streak65 => &layout::LED_NAMES_FULL,
        }
    }
}

/// The LED names of a keyboard, by USB product id (0x0101 Streak, 0x0102
/// miniStreak, 0x0105 Streak65), in LED index order.
pub fn led_names(product_id: u16) -> Option<&'static [&'static str]> {
    MODELS
        .iter()
        .find(|model| model.product_id == product_id)
        .map(|model| model.kind.led_names())
}

/// One `REGISTER_HID_DETECTOR_I` entry.
struct Model {
    name: &'static str,
    product_id: u16,
    kind: Kind,
}

const MODELS: [Model; 3] = [
    Model {
        name: "Fnatic Streak",
        product_id: 0x0101,
        kind: Kind::Full,
    },
    Model {
        name: "Fnatic miniStreak",
        product_id: 0x0102,
        kind: Kind::Mini,
    },
    Model {
        name: "Fnatic Streak65",
        product_id: 0x0105,
        kind: Kind::Streak65,
    },
];

impl Model {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(VENDOR_ID, self.product_id) && node.interface_number == Some(INTERFACE)
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(FnaticStreak)]
}

/// `SendRequest()`: the reports of one transfer. `payload` is the prefix
/// bytes followed by the data; the command is its first byte.
fn request_reports(payload: &[u8]) -> Vec<[u8; REPORT_SIZE]> {
    let total = payload.len();
    let command = payload.first().copied().unwrap_or(0);
    let mut reports = Vec::new();
    let mut offset = 0;

    while offset < total {
        let mut report = [0u8; REPORT_SIZE];

        report[1] = command;
        report[2..5].copy_from_slice(&(total as u32).to_le_bytes()[..3]);
        report[5..8].copy_from_slice(&(offset as u32).to_le_bytes()[..3]);

        let chunk = &payload[offset..total.min(offset + PAYLOAD_SIZE)];
        report[HEADER_SIZE..HEADER_SIZE + chunk.len()].copy_from_slice(chunk);

        reports.push(report);
        offset += PAYLOAD_SIZE;
    }

    reports
}

/// The colour buffer `SetLEDsDirect()` builds at full brightness: three
/// bytes per LED in LED index order; missing colours stay black.
fn color_buffer(kind: Kind, colors: &[Rgb]) -> Vec<u8> {
    let mut buffer = vec![0u8; kind.led_count() * 3];

    let (slots, _) = buffer.as_chunks_mut::<3>();

    for (slot, color) in slots.iter_mut().zip(colors) {
        *slot = [color.r, color.g, color.b];
    }

    buffer
}

/// The output reports that show `colors`, as `SendRGBToDevice()` builds
/// them.
fn frame_reports(kind: Kind, colors: &[Rgb]) -> Vec<Vec<u8>> {
    let buffer = color_buffer(kind, colors);

    if kind == Kind::Streak65 {
        let mut report = vec![0u8; 64];

        report[0] = CMD_DIRECT;
        report[1] = 0x15;
        report[7] = CMD_DIRECT;
        report[8] = SUBCMD_DIRECT_COLORS;
        report[9..25].fill(0xFF);
        report[25..28].copy_from_slice(&buffer[..3]);

        return vec![report];
    }

    let mut payload = vec![CMD_DIRECT, SUBCMD_DIRECT_COLORS];
    payload.extend_from_slice(&buffer);

    request_reports(&payload)
        .into_iter()
        .map(|report| report.to_vec())
        .collect()
}

/// `SendKeepalive()`.
fn keepalive_reports() -> Vec<[u8; REPORT_SIZE]> {
    request_reports(&[CMD_KEEPALIVE])
}

/// OpenRGB's keepalive thread: wake every 100 ms, send once the last
/// update is older than 500 ms.
const KEEPALIVE_POLL: Duration = Duration::from_millis(100);
const KEEPALIVE_IDLE: Duration = Duration::from_millis(500);

/// Where output reports go: the hidraw node, or a recorder in tests.
trait Transport: Send + 'static {
    fn send(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send(&mut self, report: &[u8]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The background thread that keeps the keyboard in direct mode.
struct Keepalive {
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl Keepalive {
    fn start<T: Transport>(
        io: Arc<Mutex<T>>,
        last_update: Arc<Mutex<Instant>>,
        poll: Duration,
        idle: Duration,
    ) -> Keepalive {
        let stop = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&stop);

        let handle = thread::spawn(move || {
            while !flag.load(Ordering::Acquire) {
                thread::park_timeout(poll);

                if flag.load(Ordering::Acquire) {
                    break;
                }

                let idle_for = lock(&last_update).elapsed();

                if idle_for > idle {
                    let mut io = lock(&io);

                    for report in keepalive_reports() {
                        // OpenRGB ignores errors here as well
                        let _ = io.send(&report);
                    }
                }
            }
        });

        Keepalive {
            stop,
            handle: Some(handle),
        }
    }
}

impl Drop for Keepalive {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);

        if let Some(handle) = self.handle.take() {
            handle.thread().unpark();
            let _ = handle.join();
        }
    }
}

struct FnaticStreak;

/// `bcdDevice` of the USB device above a hidraw node, as OpenRGB's
/// `"%.2X.%.2X"` of hidapi's `release_number`.
fn release_number(node: &HidDeviceInfo) -> Option<String> {
    node.sysfs_path.ancestors().take(6).find_map(read_release)
}

fn read_release(dir: &Path) -> Option<String> {
    let value = sysfs::parse_hex_u16(&sysfs::read_string(dir.join("bcdDevice"))?)?;

    Some(format_release(value))
}

fn format_release(value: u16) -> String {
    format!("{:02X}.{:02X}", value >> 8, value & 0xFF)
}

impl FnaticStreak {
    fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
        let firmware = release_number(node)
            .map(|version| format!(", firmware {version}"))
            .unwrap_or_default();

        DeviceInfo {
            id: node.stable_id(),
            name: model.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: format!("{}{firmware}", node.location()),
            driver: DRIVER_NAME.to_string(),
            zones: vec![ZoneInfo::fixed("Keyboard", model.kind.led_count())],
        }
    }
}

impl Driver for FnaticStreak {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for model in &MODELS {
            for node in nodes.iter().filter(|node| model.matches(node)) {
                let id = node.stable_id();
                let path = node.path.display().to_string();

                if found_ids.contains(&id) || !ctx.claim(path.clone()) {
                    continue;
                }

                match node.open() {
                    Ok(io) => {
                        found_ids.insert(id);
                        devices.push(Box::new(StreakKeyboard::new(
                            FnaticStreak::build_info(node, model),
                            model.kind,
                            io,
                        )));
                    }
                    Err(err) => ctx.log(format!("cannot open {path}: {err}")),
                }
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB Fnatic Streak controller to the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let model = MODELS.iter().find(|model| model.name == controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && model.matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

/// A detected keyboard.
struct StreakKeyboard<T: Transport> {
    info: DeviceInfo,
    kind: Kind,
    io: Arc<Mutex<T>>,
    last_update: Arc<Mutex<Instant>>,
    keepalive: Option<Keepalive>,
    poll: Duration,
    idle: Duration,
}

impl<T: Transport> StreakKeyboard<T> {
    fn new(info: DeviceInfo, kind: Kind, io: T) -> StreakKeyboard<T> {
        StreakKeyboard {
            info,
            kind,
            io: Arc::new(Mutex::new(io)),
            last_update: Arc::new(Mutex::new(Instant::now())),
            keepalive: None,
            poll: KEEPALIVE_POLL,
            idle: KEEPALIVE_IDLE,
        }
    }
}

impl<T: Transport> Device for StreakKeyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        *lock(&self.last_update) = Instant::now();

        {
            // One frame goes out without a keepalive in between
            let mut io = lock(&self.io);

            for report in frame_reports(self.kind, colors) {
                io.send(&report).map_err(|err| {
                    Error::io(format!("writing the colours to {}", self.info.name), err)
                })?;
            }
        }

        if self.keepalive.is_none() {
            self.keepalive = Some(Keepalive::start(
                Arc::clone(&self.io),
                Arc::clone(&self.last_update),
                self.poll,
                self.idle,
            ));
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[derive(Clone, Default)]
    struct Recorder {
        reports: Arc<Mutex<Vec<Vec<u8>>>>,
        fail: bool,
    }

    impl Transport for Recorder {
        fn send(&mut self, report: &[u8]) -> io::Result<()> {
            if self.fail {
                return Err(io::Error::other("write failed"));
            }

            lock(&self.reports).push(report.to_vec());
            Ok(())
        }
    }

    fn node(path: &str, product_id: u16, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::from("/nonexistent"),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: "Fnatic Streak".to_string(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-2/input1".to_string(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let streak = node("/dev/hidraw3", 0x0101, Some(1));

        assert!(MODELS[0].matches(&streak));
        assert!(!MODELS[1].matches(&streak));
        assert!(!MODELS[0].matches(&node("/dev/hidraw3", 0x0101, Some(0))));
        assert!(!MODELS[0].matches(&node("/dev/hidraw3", 0x0101, None)));
        assert!(MODELS[1].matches(&node("/dev/hidraw4", 0x0102, Some(1))));
        assert!(MODELS[2].matches(&node("/dev/hidraw5", 0x0105, Some(1))));
        assert_eq!(MODELS.len(), 3);
    }

    #[test]
    fn layout_tables_are_consistent() {
        assert_eq!(layout::LED_NAMES_FULL.len(), 124);
        assert_eq!(layout::LED_NAMES_MINI.len(), 106);
        assert_eq!(Kind::Full.led_names().len(), Kind::Full.led_count());
        assert_eq!(Kind::Mini.led_names().len(), Kind::Mini.led_count());
        assert_eq!(Kind::Streak65.led_names().len(), 124);
        assert_eq!(led_names(0x0102).map(<[&str]>::len), Some(106));
        assert_eq!(led_names(0x0101).map(<[&str]>::len), Some(124));
        assert_eq!(led_names(0x0105).map(<[&str]>::len), Some(124));
        assert!(led_names(0x0103).is_none());

        // Every matrix cell points at an LED that exists, once
        for (matrix, count) in [
            (
                layout::MATRIX_FULL
                    .iter()
                    .flatten()
                    .copied()
                    .collect::<Vec<u8>>(),
                124,
            ),
            (
                layout::MATRIX_MINI
                    .iter()
                    .flatten()
                    .copied()
                    .collect::<Vec<u8>>(),
                106,
            ),
        ] {
            let mut seen = HashSet::new();

            for index in matrix.into_iter().filter(|index| *index != layout::NA) {
                assert!(usize::from(index) < count);
                assert!(seen.insert(index), "LED {index} appears twice");
            }
        }

        assert_eq!(layout::LED_NAMES_FULL[1], "Key: Escape");
        assert_eq!(layout::LED_NAMES_FULL[11], "Key: \\ (ISO)");
        assert_eq!(layout::LED_NAMES_FULL[120], "Key: Signature Plate");
        assert_eq!(layout::LED_NAMES_MINI[103], "Key: Signature Plate");
        assert_eq!(layout::MATRIX_FULL[0][10], 120);
        assert_eq!(layout::MATRIX_MINI[0][10], 103);
    }

    #[test]
    fn a_short_request_is_one_report() {
        let reports = request_reports(&[0x07]);

        assert_eq!(reports.len(), 1);
        assert_eq!(reports[0][..10], [0x00, 0x07, 1, 0, 0, 0, 0, 0, 0x07, 0x00]);
        assert!(reports[0][9..].iter().all(|b| *b == 0));
        assert_eq!(keepalive_reports(), reports);
    }

    #[test]
    fn a_long_request_is_split_into_57_byte_pieces() {
        let payload: Vec<u8> = (0..130u32).map(|n| n as u8).collect();
        let reports = request_reports(&payload);

        assert_eq!(reports.len(), 3);

        // command (the first payload byte), total length 130 = 0x000082
        // and the running offset
        assert_eq!(reports[0][1..8], [0, 0x82, 0x00, 0x00, 0, 0, 0]);
        assert_eq!(reports[1][1..8], [0, 0x82, 0x00, 0x00, 57, 0, 0]);
        assert_eq!(reports[2][1..8], [0, 0x82, 0x00, 0x00, 114, 0, 0]);

        assert_eq!(reports[0][8..65], payload[0..57]);
        assert_eq!(reports[1][8..65], payload[57..114]);
        assert_eq!(reports[2][8..24], payload[114..130]);
        assert!(reports[2][24..].iter().all(|b| *b == 0));
    }

    #[test]
    fn the_command_byte_is_the_first_payload_byte() {
        let reports = request_reports(&[0x0F, 0x03, 1, 2, 3]);

        assert_eq!(reports[0][1], 0x0F);
        assert_eq!(reports[0][8..13], [0x0F, 0x03, 1, 2, 3]);
        // The report id stays 0 on every report
        assert!(reports.iter().all(|report| report[0] == 0));
    }

    #[test]
    fn colour_buffer_is_in_led_index_order() {
        let mut colors = vec![Rgb::BLACK; 124];
        colors[0] = Rgb::new(1, 2, 3);
        colors[123] = Rgb::new(9, 8, 7);

        let buffer = color_buffer(Kind::Full, &colors);

        assert_eq!(buffer.len(), 372);
        assert_eq!(buffer[..3], [1, 2, 3]);
        assert_eq!(buffer[369..], [9, 8, 7]);
        assert_eq!(color_buffer(Kind::Mini, &colors).len(), 318);
    }

    #[test]
    fn full_frames_are_seven_reports_with_the_direct_prefix() {
        let colors = vec![Rgb::new(0xFF, 0x00, 0x80); 124];
        let reports = frame_reports(Kind::Full, &colors);

        // 2 prefix bytes + 372 colour bytes = 374 = 6 * 57 + 32
        assert_eq!(reports.len(), 7);
        assert!(reports.iter().all(|report| report.len() == 65));
        assert_eq!(reports[0][..8], [0x00, 0x0F, 0x76, 0x01, 0x00, 0, 0, 0]);
        assert_eq!(reports[0][8..14], [0x0F, 0x03, 0xFF, 0x00, 0x80, 0xFF]);
        // the last report starts at offset 6 * 57 = 342 = 0x156
        assert_eq!(reports[6][5..8], [0x56, 0x01, 0x00]);

        let mini = frame_reports(Kind::Mini, &vec![Rgb::WHITE; 106]);
        // 2 + 318 = 320 = 5 * 57 + 35
        assert_eq!(mini.len(), 6);
        assert_eq!(mini[0][2..5], [0x40, 0x01, 0x00]);
    }

    #[test]
    fn streak65_frames_carry_led_zero_only() {
        let mut colors = vec![Rgb::BLACK; 124];
        colors[0] = Rgb::new(0x10, 0x20, 0x30);
        colors[1] = Rgb::new(0xAA, 0xAA, 0xAA);

        let reports = frame_reports(Kind::Streak65, &colors);

        assert_eq!(reports.len(), 1);

        let report = &reports[0];

        assert_eq!(report.len(), 64);
        assert_eq!(report[..9], [0x0F, 0x15, 0, 0, 0, 0, 0, 0x0F, 0x03]);
        assert!(report[9..25].iter().all(|b| *b == 0xFF));
        assert_eq!(report[25..28], [0x10, 0x20, 0x30]);
        assert!(report[28..].iter().all(|b| *b == 0));
    }

    #[test]
    fn no_profile_or_save_commands_are_ever_framed() {
        for kind in [Kind::Full, Kind::Mini, Kind::Streak65] {
            for report in frame_reports(kind, &vec![Rgb::WHITE; kind.led_count()]) {
                let command = if kind == Kind::Streak65 {
                    report[0]
                } else {
                    report[1]
                };

                assert_eq!(command, CMD_DIRECT);
            }
        }
    }

    fn keyboard(recorder: &Recorder, kind: Kind) -> StreakKeyboard<Recorder> {
        let info = DeviceInfo {
            id: "hid:2f0e:0101:test".to_string(),
            name: "Fnatic Streak".to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: DRIVER_NAME.to_string(),
            zones: vec![ZoneInfo::fixed("Keyboard", kind.led_count())],
        };

        let mut keyboard = StreakKeyboard::new(info, kind, recorder.clone());

        keyboard.poll = Duration::from_millis(2);
        keyboard.idle = Duration::from_millis(10);
        keyboard
    }

    #[test]
    fn set_colors_sends_a_frame_and_then_keepalives() {
        let recorder = Recorder::default();
        let mut keyboard = keyboard(&recorder, Kind::Full);

        keyboard.set_colors(&vec![Rgb::WHITE; 124]).unwrap();
        assert_eq!(lock(&recorder.reports).len(), 7);

        thread::sleep(Duration::from_millis(250));

        let keepalives = lock(&recorder.reports)
            .iter()
            .skip(7)
            .filter(|report| report[1] == CMD_KEEPALIVE)
            .count();

        assert!(keepalives >= 2, "got {keepalives} keepalives");

        drop(keyboard);

        let sent = lock(&recorder.reports).len();
        thread::sleep(Duration::from_millis(60));
        assert_eq!(
            lock(&recorder.reports).len(),
            sent,
            "thread must stop on drop"
        );
    }

    #[test]
    fn nothing_is_sent_before_the_first_set_colors() {
        let recorder = Recorder::default();
        let keyboard = keyboard(&recorder, Kind::Mini);

        thread::sleep(Duration::from_millis(40));
        drop(keyboard);

        assert!(lock(&recorder.reports).is_empty());
    }

    #[test]
    fn set_colors_checks_the_colour_count_and_reports_write_errors() {
        let recorder = Recorder::default();
        let mut keyboard = keyboard(&recorder, Kind::Full);

        assert!(keyboard.set_colors(&[Rgb::WHITE]).is_err());
        assert!(lock(&recorder.reports).is_empty());

        let failing = Recorder {
            fail: true,
            ..Recorder::default()
        };
        let mut keyboard = self::keyboard(&failing, Kind::Full);

        assert!(keyboard.set_colors(&vec![Rgb::WHITE; 124]).is_err());
    }

    #[test]
    fn firmware_is_formatted_like_openrgb() {
        assert_eq!(format_release(0x0102), "01.02");
        assert_eq!(format_release(0x1A0F), "1A.0F");
    }

    #[test]
    fn imports_a_keyboard_by_its_hid_path() {
        let nodes = vec![
            node("/dev/hidraw2", 0x0101, Some(0)),
            node("/dev/hidraw3", 0x0101, Some(1)),
        ];
        let controller = OpenRgbController {
            name: "Fnatic Streak".to_string(),
            vendor: "Fnatic".to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            colors: vec![Rgb::new(1, 2, 3); 124],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, nodes[1].stable_id());
        assert_eq!(config.name, "Fnatic Streak");
        assert_eq!(config.colors.len(), 124);

        let wrong_node = OpenRgbController {
            location: "HID: /dev/hidraw2".to_string(),
            ..controller.clone()
        };
        assert!(import_with(&wrong_node, &nodes).is_none());

        let wrong_model = OpenRgbController {
            name: "Fnatic miniStreak".to_string(),
            ..controller
        };
        assert!(import_with(&wrong_model, &nodes).is_none());
    }
}
