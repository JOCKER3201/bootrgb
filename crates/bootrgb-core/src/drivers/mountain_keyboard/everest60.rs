// SPDX-License-Identifier: GPL-2.0-only
//
//! Mountain Everest 60 (ANSI and ISO).
//!
//! Ported from OpenRGB's `Mountain60KeyboardController` and
//! `RGBController_Mountain60Keyboard` (both GPL-2.0-only, so this file is
//! GPL-2.0-only too).
//!
//! All 147 LEDs (the 60 % keys, the numpad keys and the edge LEDs of the
//! keyboard and of the numpad, in OpenRGB's `KeyboardLayoutManager` order)
//! are one zone. Colours go out as OpenRGB's `Direct` mode does it: a
//! "start direct" report (0x34, brightness 100 %), the `(key id, r, g, b)`
//! records in 56-byte chunks (0x35) and an "end direct" report (0x36). All
//! reports are feature reports and each one is followed by reading the
//! answer, as OpenRGB does.
//!
//! OpenRGB's controller constructor sends a "reset" report (0x03) when the
//! keyboard is detected. Detection here does not write: the reset is sent
//! together with the select-mode report (0x16, mode 7 = custom) right
//! before the first colours, the same packets OpenRGB sends, only later.
//!
//! OpenRGB keeps the colours alive with a thread that sends the
//! "check numpad" report (0x08) every 500 ms. The device does the same for
//! as long as it exists, starting with the first colours. Whether the
//! colours stay lit after the process ends cannot be said without
//! hardware.
//!
//! Lighting modes (OpenRGB's list, in its order): Direct, Off, Static,
//! Rainbow Wave, ColorWave, Tornado, Breathing, Reactive, Matrix and Yeti.
//! Selecting a mode sends the reset (once) and the select-mode report (0x16)
//! when the keyboard is not already in a mode with that value, then the
//! mode report (0x17) with speed, brightness, colour mode, direction and
//! colours. OpenRGB follows every mode report with the save report (0x1A)
//! and flags all modes `MANUAL_SAVE`: the save report is never sent here and
//! the flag is dropped. Whether the keyboard keeps showing a mode that was
//! not saved can not be said without hardware. "Direct" is what `set_colors`
//! does, with the mode's own brightness.
//!
//! OpenRGB's "Off" mode reads the colour-mode byte of its report out of an
//! empty list (undefined behaviour in the C++ code); it is sent as 0 here.

use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use super::modes::{direction_code, Ranges};
use super::port::{Port, REPORT_LEN};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};

const MAGIC: [u8; 3] = [0x46, 0x23, 0xEA];

const CMD_RESET: u8 = 0x03;
const CMD_CHECK_NUMPAD: u8 = 0x08;
const CMD_SELECT_MODE: u8 = 0x16;
const CMD_SEND_MODE: u8 = 0x17;
const CMD_START_DIRECT: u8 = 0x34;
const CMD_MAP_DIRECT: u8 = 0x35;
const CMD_END_DIRECT: u8 = 0x36;

// Mode values (`MOUNTAIN60_KEYBOARD_MODE_*`)
const MODE_STATIC: u32 = 0x01;
const MODE_COLOR_WAVE: u32 = 0x02;
const MODE_TORNADO: u32 = 0x03;
const MODE_BREATHING: u32 = 0x04;
const MODE_REACTIVE: u32 = 0x05;
const MODE_MATRIX: u32 = 0x06;
/// The mode behind "Direct".
const MODE_CUSTOM: u32 = 0x07;
const MODE_YETI: u32 = 0x08;
const MODE_OFF: u32 = 0x09;

/// Brightness byte of the start report: OpenRGB's maximum level 4 * 25.
const BRIGHTNESS: u8 = 100;
/// Wire units per brightness and speed step.
const STEP: u8 = 25;

/// Colour-mode byte of the mode report.
const COLOR_MODE_RAINBOW: u8 = 0x02;
const COLOR_MODE_SINGLE: u8 = 0x00;
const COLOR_MODE_DUAL: u8 = 0x10;

/// Speed byte of "Static", which has no speed setting.
const STATIC_SPEED: u8 = 0x32;

/// Speed and brightness limits of the mode list.
const RANGES: Ranges = Ranges {
    brightness_max: 4,
    speed_default: 2,
};

/// Wait after the mode report (OpenRGB's 10 ms before its save report).
const MODE_DELAY: Duration = Duration::from_millis(10);

const HEADER_LEN: usize = 9;
const PAYLOAD_LEN: usize = REPORT_LEN - HEADER_LEN;

/// More chunks follow.
const STREAM_MORE: u8 = 0x0E;
/// Last chunk.
const STREAM_LAST: u8 = 0x0A;

const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(500);

pub(super) const ZONE_NAME: &str = "Mountain Everest 60";

/// OpenRGB LED order: the name and the key id sent to the keyboard.
const LEDS: [(&str, u8); 147] = [
    ("Edge 44", 169),
    ("Edge 1", 126),
    ("Edge 2", 127),
    ("Edge 3", 128),
    ("Edge 4", 129),
    ("Edge 5", 130),
    ("Edge 6", 131),
    ("Edge 7", 132),
    ("Edge 8", 133),
    ("Edge 9", 134),
    ("Edge 10", 135),
    ("Edge 11", 136),
    ("Edge 12", 137),
    ("Edge 13", 138),
    ("Edge 14", 139),
    ("Edge 15", 140),
    ("Edge 16", 141),
    ("Numpad Edge 22", 191),
    ("Numpad Edge 1", 170),
    ("Numpad Edge 2", 171),
    ("Numpad Edge 3", 172),
    ("Numpad Edge 4", 173),
    ("Numpad Edge 5", 174),
    ("Edge 43", 168),
    ("Escape", 0),
    ("1", 22),
    ("2", 23),
    ("3", 24),
    ("4", 25),
    ("5", 26),
    ("6", 27),
    ("7", 28),
    ("8", 29),
    ("9", 30),
    ("0", 31),
    ("-", 32),
    ("=", 33),
    ("Backspace", 34),
    ("Edge 17", 142),
    ("Num Lock", 38),
    ("Number Pad /", 39),
    ("Number Pad *", 40),
    ("Number Pad -", 41),
    ("Numpad Edge 21", 190),
    ("Numpad Edge 6", 175),
    ("Edge 42", 167),
    ("Tab", 42),
    ("Q", 43),
    ("W", 44),
    ("E", 45),
    ("R", 46),
    ("T", 47),
    ("Y", 48),
    ("U", 49),
    ("I", 50),
    ("O", 51),
    ("P", 52),
    ("[", 53),
    ("]", 54),
    ("\\ (ANSI)", 55),
    ("Edge 18", 143),
    ("Number Pad 7", 59),
    ("Number Pad 8", 60),
    ("Number Pad 9", 61),
    ("Number Pad +", 62),
    ("Numpad Edge 20", 189),
    ("Numpad Edge 7", 176),
    ("Edge 41", 166),
    ("Caps Lock", 63),
    ("A", 64),
    ("S", 65),
    ("D", 66),
    ("F", 67),
    ("G", 68),
    ("H", 69),
    ("J", 70),
    ("K", 71),
    ("L", 72),
    (";", 73),
    ("'", 74),
    ("Enter", 76),
    ("Edge 19", 144),
    ("Number Pad 4", 80),
    ("Number Pad 5", 81),
    ("Number Pad 6", 82),
    ("Numpad Edge 19", 188),
    ("Numpad Edge 8", 177),
    ("Edge 40", 165),
    ("Left Shift", 84),
    ("Z", 85),
    ("X", 86),
    ("C", 87),
    ("B", 88),
    ("V", 89),
    ("N", 90),
    ("M", 91),
    (",", 92),
    (".", 93),
    ("Right Shift", 97),
    ("/", 99),
    ("Delete", 56),
    ("Up Arrow", 99),
    ("Edge 20", 145),
    ("Number Pad 1", 101),
    ("Number Pad 2", 102),
    ("Number Pad 3", 103),
    ("Numpad Edge 18", 187),
    ("Numpad Edge 9", 178),
    ("Edge 39", 164),
    ("Left Control", 105),
    ("Left Windows", 106),
    ("Left Alt", 107),
    ("Space", 110),
    ("Right Alt", 113),
    ("Right Fn", 115),
    ("Left Arrow", 119),
    ("Down Arrow", 120),
    ("Right Arrow", 121),
    ("Edge 21", 146),
    ("Number Pad 0", 122),
    ("Number Pad .", 124),
    ("Number Pad Enter", 125),
    ("Numpad Edge 17", 186),
    ("Numpad Edge 10", 179),
    ("Edge 38", 163),
    ("Edge 37", 162),
    ("Edge 36", 161),
    ("Edge 35", 160),
    ("Edge 34", 159),
    ("Edge 33", 158),
    ("Edge 32", 157),
    ("Edge 31", 156),
    ("Edge 30", 155),
    ("Edge 29", 154),
    ("Edge 28", 153),
    ("Edge 27", 152),
    ("Edge 26", 151),
    ("Edge 25", 150),
    ("Edge 24", 149),
    ("Edge 23", 148),
    ("Edge 22", 147),
    ("Numpad Edge 12", 185),
    ("Numpad Edge 13", 184),
    ("Numpad Edge 14", 183),
    ("Numpad Edge 15", 182),
    ("Numpad Edge 16", 181),
    ("Numpad Edge 11", 180),
];

pub(super) const LED_COUNT: usize = LEDS.len();

/// The LED names, in colour order.
pub fn led_names() -> Vec<&'static str> {
    LEDS.iter().map(|&(name, _)| name).collect()
}

fn feature_report(command: u8) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];
    report[1] = command;
    report[2..5].copy_from_slice(&MAGIC);
    report
}

fn select_mode_report(mode: u8) -> [u8; REPORT_LEN] {
    let mut report = feature_report(CMD_SELECT_MODE);
    report[5] = 0x01;
    report[9] = mode;
    report
}

/// The report that sets a mode's parameters (`SendModeDetails`, without
/// the save report that follows it in OpenRGB).
fn mode_report(value: u32, settings: &ModeSettings) -> [u8; REPORT_LEN] {
    let mut report = feature_report(CMD_SEND_MODE);
    report[5] = value as u8;
    report[7] = if value == MODE_STATIC {
        STATIC_SPEED
    } else {
        settings.speed as u8 * STEP
    };
    report[8] = settings.brightness as u8 * STEP;
    report[9] = if settings.color_mode == ColorMode::Random {
        COLOR_MODE_RAINBOW
    } else if settings.colors.len() >= 2 {
        COLOR_MODE_DUAL
    } else {
        COLOR_MODE_SINGLE
    };
    report[10] = direction_code(settings.direction, value == MODE_TORNADO);

    for (index, color) in settings.colors.iter().enumerate() {
        let at = 12 + index * 3;
        if at + 3 > REPORT_LEN {
            break;
        }
        report[at..at + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    report
}

fn start_report(brightness: u8) -> [u8; REPORT_LEN] {
    let mut report = feature_report(CMD_START_DIRECT);
    report[5] = brightness;
    report[6] = 0xC0;
    report
}

fn map_report(stream: u8, payload: &[u8]) -> [u8; REPORT_LEN] {
    let mut report = feature_report(CMD_MAP_DIRECT);
    report[5] = stream;
    report[HEADER_LEN..].fill(0xFF);
    report[HEADER_LEN..HEADER_LEN + payload.len()].copy_from_slice(payload);
    report
}

/// The `(key id, r, g, b)` records of all LEDs.
fn records(colors: &[Rgb]) -> Vec<u8> {
    LEDS.iter()
        .zip(colors)
        .flat_map(|(&(_, key), color)| [key, color.r, color.g, color.b])
        .collect()
}

/// Every report that shows `colors` at `brightness` (the wire value), in
/// OpenRGB's `SendDirect` order.
fn frame(colors: &[Rgb], brightness: u8) -> Vec<[u8; REPORT_LEN]> {
    let data = records(colors);
    let mut reports = vec![start_report(brightness)];
    let mut rest = data.as_slice();

    while !rest.is_empty() {
        if rest.len() >= PAYLOAD_LEN {
            reports.push(map_report(STREAM_MORE, &rest[..PAYLOAD_LEN]));
            rest = &rest[PAYLOAD_LEN..];
        } else {
            reports.push(map_report(STREAM_LAST, rest));
            break;
        }
    }

    reports.push(feature_report(CMD_END_DIRECT));
    reports
}

/// Sends a feature report and reads the answer, which OpenRGB ignores.
fn transact<P: Port>(port: &mut P, report: &[u8; REPORT_LEN]) -> std::io::Result<()> {
    port.send_feature(report)?;

    let mut answer = [0u8; REPORT_LEN];
    // A missing answer is not an error for OpenRGB either
    let _ = port.get_feature(&mut answer);
    Ok(())
}

fn lock<P>(port: &Mutex<P>) -> MutexGuard<'_, P> {
    port.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The thread that keeps the keyboard updating its LEDs; it ends when the
/// device is dropped.
struct Keepalive {
    stop: Option<Sender<()>>,
    handle: Option<JoinHandle<()>>,
}

impl Keepalive {
    fn start<P: Port>(port: Arc<Mutex<P>>, interval: Duration) -> Keepalive {
        let (stop, signal) = mpsc::channel::<()>();
        let handle = thread::spawn(move || {
            while let Err(RecvTimeoutError::Timeout) = signal.recv_timeout(interval) {
                let mut port = lock(&port);
                let _ = transact(&mut *port, &feature_report(CMD_CHECK_NUMPAD));
            }
        });

        Keepalive {
            stop: Some(stop),
            handle: Some(handle),
        }
    }
}

impl Drop for Keepalive {
    fn drop(&mut self) {
        // Closing the channel wakes the thread at once
        self.stop.take();

        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

pub(super) struct Everest60<P: Port> {
    info: DeviceInfo,
    port: Arc<Mutex<P>>,
    interval: Duration,
    /// Whether the reset report went out (OpenRGB sends it on detection).
    reset_sent: bool,
    /// The value of the mode the keyboard was last switched to.
    selected: Option<u32>,
    keepalive: Option<Keepalive>,
}

impl<P: Port> Everest60<P> {
    pub(super) fn new(info: DeviceInfo, port: P) -> Everest60<P> {
        Everest60::with_keepalive(info, port, KEEPALIVE_INTERVAL)
    }

    fn with_keepalive(info: DeviceInfo, port: P, interval: Duration) -> Everest60<P> {
        Everest60 {
            info,
            port: Arc::new(Mutex::new(port)),
            interval,
            reset_sent: false,
            selected: None,
            keepalive: None,
        }
    }

    fn io_error(&self, err: std::io::Error) -> Error {
        Error::io(format!("writing to {}", self.info.name), err)
    }

    /// Runs `send` with the port once the keyboard is reset and switched
    /// to `mode` (the reset and the select-mode report only go out when
    /// they are needed), then makes sure the keepalive runs.
    fn in_mode(
        &mut self,
        mode: u32,
        send: impl FnOnce(&mut P) -> std::io::Result<()>,
    ) -> Result<(), Error> {
        {
            let mut port = lock(&self.port);

            if !self.reset_sent {
                transact(&mut *port, &feature_report(CMD_RESET)).map_err(|e| self.io_error(e))?;
                self.reset_sent = true;
            }

            if self.selected != Some(mode) {
                transact(&mut *port, &select_mode_report(mode as u8))
                    .map_err(|e| self.io_error(e))?;
                self.selected = Some(mode);
            }

            send(&mut *port).map_err(|e| self.io_error(e))?;
        }

        if self.keepalive.is_none() {
            self.keepalive = Some(Keepalive::start(self.port.clone(), self.interval));
        }

        Ok(())
    }

    /// One complete upload of the per-LED colours.
    fn show(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.in_mode(MODE_CUSTOM, |port| {
            for report in frame(colors, brightness) {
                transact(port, &report)?;
            }
            Ok(())
        })
    }
}

/// OpenRGB's mode list of the Everest 60, in its order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", MODE_CUSTOM)
            .with_brightness(0, 4, 4)
            .with_per_led_colors(),
        RANGES.off(MODE_OFF),
        RANGES.static_mode(MODE_STATIC),
        RANGES.rainbow_wave(MODE_COLOR_WAVE),
        RANGES.color_wave(MODE_COLOR_WAVE),
        RANGES.tornado(MODE_TORNADO),
        RANGES.breathing(MODE_BREATHING),
        RANGES.reactive(MODE_REACTIVE),
        RANGES.matrix(MODE_MATRIX),
        RANGES
            .effect("Yeti", MODE_YETI)
            .with_mode_colors(1, 2, &[Rgb::BLACK; 2]),
    ]
}

impl<P: Port> Device for Everest60<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.show(colors, BRIGHTNESS)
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
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if mode.name == "Direct" {
            return self.show(colors, settings.brightness as u8 * STEP);
        }

        let report = mode_report(mode.value, settings);

        self.in_mode(mode.value, |port| {
            transact(port, &report)?;
            port.pause(MODE_DELAY);
            Ok(())
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::port::fake::{FakePort, Kind};
    use super::*;
    use crate::device::{DeviceKind, ZoneInfo};

    fn info() -> DeviceInfo {
        DeviceInfo {
            id: "hid:3282:0005:test".to_string(),
            name: "Everest 60".to_string(),
            vendor: "Mountain".to_string(),
            kind: DeviceKind::Keyboard,
            location: "HID: /dev/hidraw0".to_string(),
            driver: "mountain_keyboard".to_string(),
            zones: vec![ZoneInfo::fixed(ZONE_NAME, LED_COUNT)],
        }
    }

    fn commands(log: &super::super::port::fake::Log) -> Vec<(Kind, u8)> {
        log.lock()
            .unwrap()
            .iter()
            .map(|(kind, data)| (*kind, data[1]))
            .collect()
    }

    #[test]
    fn led_table_matches_openrgb() {
        assert_eq!(LED_COUNT, 147);
        assert_eq!(led_names().len(), 147);
        assert_eq!(LEDS[0], ("Edge 44", 169));
        assert_eq!(LEDS[24], ("Escape", 0));
        assert_eq!(LEDS[25], ("1", 22));
        assert_eq!(LEDS[146], ("Numpad Edge 11", 180));
    }

    #[test]
    fn select_mode_and_reset_packets() {
        let reset = feature_report(CMD_RESET);
        assert_eq!(&reset[..6], &[0, 0x03, 0x46, 0x23, 0xEA, 0]);

        let select = select_mode_report(MODE_CUSTOM as u8);
        assert_eq!(&select[..10], &[0, 0x16, 0x46, 0x23, 0xEA, 1, 0, 0, 0, 7]);
    }

    #[test]
    fn start_packet() {
        let report = start_report(BRIGHTNESS);
        assert_eq!(&report[..8], &[0, 0x34, 0x46, 0x23, 0xEA, 100, 0xC0, 0]);
    }

    #[test]
    fn record_layout() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[24] = Rgb::new(1, 2, 3); // Escape, key id 0
        colors[25] = Rgb::new(4, 5, 6); // "1", key id 22

        let data = records(&colors);
        assert_eq!(data.len(), 588);
        assert_eq!(&data[96..104], &[0, 1, 2, 3, 22, 4, 5, 6]);
    }

    #[test]
    fn frame_chunking_and_padding() {
        let reports = frame(&vec![Rgb::BLACK; LED_COUNT], BRIGHTNESS);

        // start + ceil(588 / 56) = 11 chunks + end
        assert_eq!(reports.len(), 13);
        assert_eq!(reports[0][1], 0x34);
        assert_eq!(reports[12][1], 0x36);

        assert!(reports[1..11].iter().all(|r| r[1] == 0x35 && r[5] == 0x0E));
        let last = &reports[11];
        assert_eq!((last[1], last[5]), (0x35, 0x0A));
        // 588 = 10 * 56 + 28: the rest of the last chunk is 0xFF
        assert!(last[9 + 28..].iter().all(|&byte| byte == 0xFF));
        assert!(last[6..9].iter().all(|&byte| byte == 0));
        assert!(reports.iter().all(|r| r[0] == 0));
    }

    #[test]
    fn first_use_resets_selects_and_sends() {
        let (port, log) = FakePort::new();
        let mut device = Everest60::with_keepalive(info(), port, Duration::from_secs(60));

        device.set_colors(&vec![Rgb::WHITE; LED_COUNT]).unwrap();

        let sent = commands(&log);
        // Every feature report is followed by a read of the answer
        assert_eq!(sent[0], (Kind::Feature, 0x03));
        assert_eq!(sent[1].0, Kind::FeatureRead);
        assert_eq!(sent[2], (Kind::Feature, 0x16));
        assert_eq!(sent[4], (Kind::Feature, 0x34));

        let features = sent
            .iter()
            .filter(|(kind, _)| *kind == Kind::Feature)
            .count();
        let reads = sent
            .iter()
            .filter(|(kind, _)| *kind == Kind::FeatureRead)
            .count();
        assert_eq!(features, 2 + 13);
        assert_eq!(features, reads);

        let before = sent.len();
        device.set_colors(&vec![Rgb::BLACK; LED_COUNT]).unwrap();
        // The second call neither resets nor selects the mode again
        assert_eq!(commands(&log).len() - before, 13 * 2);
    }

    #[test]
    fn never_sends_save_or_mode_commands() {
        let (port, log) = FakePort::new();
        let mut device = Everest60::with_keepalive(info(), port, Duration::from_secs(60));
        device.set_colors(&vec![Rgb::WHITE; LED_COUNT]).unwrap();

        assert!(commands(&log)
            .iter()
            .filter(|(kind, _)| *kind == Kind::Feature)
            .all(|(_, command)| ![0x17, 0x1A].contains(command)));
    }

    #[test]
    fn rejects_wrong_colour_count() {
        let (port, log) = FakePort::new();
        let mut device = Everest60::new(info(), port);

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }

    #[test]
    fn write_errors_are_reported() {
        let (mut port, _log) = FakePort::new();
        port.fail = true;
        let mut device = Everest60::new(info(), port);

        assert!(device.set_colors(&vec![Rgb::WHITE; LED_COUNT]).is_err());
    }

    #[test]
    fn keepalive_runs_and_stops_with_the_device() {
        let (port, log) = FakePort::new();
        let mut device = Everest60::with_keepalive(info(), port, Duration::from_millis(5));
        device.set_colors(&vec![Rgb::WHITE; LED_COUNT]).unwrap();

        let started = std::time::Instant::now();
        while !commands(&log).contains(&(Kind::Feature, 0x08)) {
            assert!(started.elapsed() < Duration::from_secs(5), "no keepalive");
            thread::sleep(Duration::from_millis(5));
        }

        drop(device);
        let count = log.lock().unwrap().len();
        thread::sleep(Duration::from_millis(30));
        assert_eq!(log.lock().unwrap().len(), count);
    }

    // Lighting modes

    use crate::mode::{check_modes, find_mode, Direction, ModeChoice};

    fn device() -> (Everest60<FakePort>, super::super::port::fake::Log) {
        let (port, log) = FakePort::new();
        (
            Everest60::with_keepalive(info(), port, Duration::from_secs(60)),
            log,
        )
    }

    /// The feature reports sent by `set_mode(name)`, each with its first
    /// bytes.
    fn run_mode(name: &str, choice: impl FnOnce(ModeChoice) -> ModeChoice) -> Vec<Vec<u8>> {
        let (mut device, log) = device();
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice(ModeChoice::new(name)));

        device
            .set_mode(index, &settings, &vec![Rgb::BLACK; LED_COUNT])
            .unwrap();

        let entries = log.lock().unwrap();
        entries
            .iter()
            .filter(|(kind, _)| *kind == Kind::Feature)
            .map(|(_, report)| report.clone())
            .collect()
    }

    const RED: Rgb = Rgb::new(0xAA, 0x11, 0x22);
    const BLUE: Rgb = Rgb::new(0x33, 0x44, 0xBB);

    #[test]
    fn mode_list_matches_openrgb() {
        let (device, _log) = device();
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Off",
                "Static",
                "Rainbow Wave",
                "ColorWave",
                "Tornado",
                "Breathing",
                "Reactive",
                "Matrix",
                "Yeti"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [7, 9, 1, 2, 2, 3, 4, 5, 6, 8]);

        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        // Brightness has four steps, the speed starts at 2
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (0, 4));
        assert_eq!(modes[0].defaults.brightness, 4);
        assert_eq!(modes[3].defaults.speed, 2);
        assert_eq!(modes[9].colors_max, 2);
        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn static_resets_selects_and_sends_the_mode_report() {
        let sent = run_mode("Static", |choice| ModeChoice {
            brightness: Some(3),
            colors: Some(vec![RED]),
            ..choice
        });

        // Reset, select-mode, mode report: no save report
        assert_eq!(sent.len(), 3);
        assert_eq!(&sent[0][..5], &[0, 0x03, 0x46, 0x23, 0xEA]);
        assert_eq!(&sent[1][..10], &[0, 0x16, 0x46, 0x23, 0xEA, 1, 0, 0, 0, 1]);
        assert_eq!(
            &sent[2][..15],
            &[0, 0x17, 0x46, 0x23, 0xEA, 1, 0, 0x32, 75, 0x00, 0x04, 0, 0xAA, 0x11, 0x22]
        );
        assert!(sent[2][15..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn color_wave_with_two_colours() {
        let sent = run_mode("ColorWave", |choice| ModeChoice {
            speed: Some(4),
            brightness: Some(2),
            direction: Some(Direction::Down),
            colors: Some(vec![RED, BLUE]),
            ..choice
        });

        assert_eq!(sent[1][9], 2);
        assert_eq!(
            &sent[2][..18],
            &[
                0, 0x17, 0x46, 0x23, 0xEA, 2, 0, 100, 50, 0x10, 0x02, 0, 0xAA, 0x11, 0x22, 0x33,
                0x44, 0xBB
            ]
        );
    }

    #[test]
    fn rainbow_wave_has_no_colours() {
        let sent = run_mode("Rainbow Wave", |choice| ModeChoice {
            direction: Some(Direction::Right),
            ..choice
        });

        assert_eq!(
            &sent[2][..14],
            &[0, 0x17, 0x46, 0x23, 0xEA, 2, 0, 50, 100, 0x02, 0x00, 0, 0, 0]
        );
    }

    #[test]
    fn tornado_rotation_and_random_colours() {
        let sent = run_mode("Tornado", |choice| ModeChoice {
            speed: Some(1),
            direction: Some(Direction::Left),
            colors: Some(vec![BLUE]),
            ..choice
        });
        assert_eq!(
            &sent[2][..15],
            &[0, 0x17, 0x46, 0x23, 0xEA, 3, 0, 25, 100, 0x00, 0x0A, 0, 0x33, 0x44, 0xBB]
        );

        let random = run_mode("Tornado", |choice| ModeChoice {
            direction: Some(Direction::Right),
            color_mode: Some(ColorMode::Random),
            ..choice
        });
        // The colour-mode byte says rainbow, the single colour is still sent
        assert_eq!(&random[2][9..11], &[0x02, 0x09]);
    }

    #[test]
    fn breathing_reactive_matrix_and_yeti() {
        let breathing = run_mode("Breathing", |choice| ModeChoice {
            colors: Some(vec![RED, BLUE]),
            ..choice
        });
        assert_eq!(
            &breathing[2][5..21],
            &[4, 0, 50, 100, 0x10, 0x04, 0, 0xAA, 0x11, 0x22, 0x33, 0x44, 0xBB, 0, 0, 0]
        );

        for (name, value) in [("Reactive", 5), ("Matrix", 6), ("Yeti", 8)] {
            let sent = run_mode(name, |choice| ModeChoice {
                speed: Some(0),
                brightness: Some(1),
                colors: Some(vec![BLUE, RED]),
                ..choice
            });
            assert_eq!(&sent[1][9], &(value as u8), "{name}");
            assert_eq!(
                &sent[2][5..18],
                &[
                    value as u8,
                    0,
                    0,
                    25,
                    0x10,
                    0x04,
                    0,
                    0x33,
                    0x44,
                    0xBB,
                    0xAA,
                    0x11,
                    0x22
                ],
                "{name}"
            );
        }
    }

    #[test]
    fn off_sends_an_empty_mode_report() {
        let sent = run_mode("Off", |choice| choice);

        assert_eq!(&sent[1][..10], &[0, 0x16, 0x46, 0x23, 0xEA, 1, 0, 0, 0, 9]);
        assert_eq!(
            &sent[2][..12],
            &[0, 0x17, 0x46, 0x23, 0xEA, 9, 0, 0, 0, 0x00, 0x04, 0]
        );
    }

    #[test]
    fn direct_uses_its_own_brightness() {
        let (mut device, log) = device();
        let modes = device.modes();
        let settings = modes[0].settings(&ModeChoice {
            brightness: Some(2),
            ..ModeChoice::new("Direct")
        });

        device
            .set_mode(0, &settings, &vec![RED; LED_COUNT])
            .unwrap();

        let commands = commands(&log);
        assert_eq!(commands[0], (Kind::Feature, 0x03));
        assert_eq!(commands[2], (Kind::Feature, 0x16));
        assert_eq!(commands[4], (Kind::Feature, 0x34));
        assert_eq!(log.lock().unwrap()[4].1[5], 50);

        // At the highest step it is exactly what set_colors sends
        let (mut other, other_log) = self::device();
        other
            .set_mode(0, &modes[0].defaults, &vec![RED; LED_COUNT])
            .unwrap();
        let (mut plain, plain_log) = self::device();
        plain.set_colors(&vec![RED; LED_COUNT]).unwrap();
        assert_eq!(*other_log.lock().unwrap(), *plain_log.lock().unwrap());
    }

    #[test]
    fn reset_and_select_go_out_only_when_needed() {
        let (mut device, log) = device();
        let modes = device.modes();
        let colors = vec![RED; LED_COUNT];

        device.set_mode(2, &modes[2].defaults, &colors).unwrap();
        // reset + select + mode report, each followed by a read
        assert_eq!(log.lock().unwrap().len(), 6);

        device.set_mode(2, &modes[2].defaults, &colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 8);

        // Colours switch back to the custom mode
        device.set_colors(&colors).unwrap();
        let commands = commands(&log);
        assert_eq!(commands[8], (Kind::Feature, 0x16));
        assert_eq!(commands[10], (Kind::Feature, 0x34));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![RED; LED_COUNT];
        let (mut fresh, fresh_log) = device();
        fresh.set_colors(&colors).unwrap();
        let fresh_entries = fresh_log.lock().unwrap().clone();
        // The reset and the custom mode select go out before the colours
        assert_eq!(fresh_entries[0].1[1], CMD_RESET);
        assert_eq!(fresh_entries[2].1[1], CMD_SELECT_MODE);

        for index in 1..mode_list().len() {
            let (mut device, log) = self::device();
            let modes = device.modes();

            device
                .set_mode(index, &modes[index].defaults, &colors)
                .unwrap();
            log.lock().unwrap().clear();

            // The keyboard is reset already; the select-mode report of
            // the custom mode and the upload follow, as on a fresh instance
            device.set_colors(&colors).unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                fresh_entries[2..],
                "after {}",
                modes[index].name
            );
        }
    }

    #[test]
    fn modes_never_send_the_save_report() {
        let (mut device, log) = device();
        let colors = vec![RED; LED_COUNT];

        for (index, mode) in device.modes().iter().enumerate() {
            device.set_mode(index, &mode.defaults, &colors).unwrap();
        }

        assert!(commands(&log)
            .iter()
            .filter(|(kind, _)| *kind == Kind::Feature)
            .all(|(_, command)| *command != 0x1A));
    }

    #[test]
    fn unknown_modes_and_wrong_colour_counts_are_errors() {
        let (mut device, log) = device();
        let settings = device.modes()[0].defaults.clone();

        assert!(device.set_mode(10, &settings, &[]).is_err());
        assert!(device.set_mode(0, &settings, &[Rgb::WHITE]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }
}
