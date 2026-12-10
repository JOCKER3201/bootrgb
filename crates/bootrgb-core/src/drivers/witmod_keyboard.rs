// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Witmod platform keyboards (GK8110 87-key and GK8120 104-key boards, resold
//! as Dark Project KD87A/KD104A, Red Square Keyrox TKL Classic and others)
//! over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/WitmodKeyboardController`
//! (vlack, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_I("Witmod Keyboard", ..., 0x0416, 0xC345,
//! 2)`: vendor 0x0416, product 0xC345, USB interface 2 (any usage).
//!
//! Both board sizes share their USB ids, so the model comes from OpenRGB's
//! device info request, the only write detection makes: the 64-byte report
//! `01 0D 00 ...`. The answer is a string such as
//! `2M252,01,KB,JC,GK8120SKRGB,V1.04.04`; `GK8120` selects the 104-key
//! layout, `GK8110` the 87-key one, and a board that does not answer (ten
//! tries of 150 ms) or reports another model keeps the 87-key default. The
//! request only reads, so it is sent in a dry run as well.
//!
//! # Colours
//!
//! The keyboard is one zone, `Keyboard`, with one LED per key in row-major
//! order of OpenRGB's ANSI QWERTY layout (rows top to bottom, keys left to
//! right, number pad keys after the arrow block of their row). [`key_names`]
//! gives the OpenRGB LED name of every index. OpenRGB's matrix map is not
//! needed for output.
//!
//! `set_colors` sends OpenRGB's "Direct" mode: first the mode report
//! `01 07 00 00 00 00 0A <brightness 4> <speed 0> ...` (custom mode at full
//! brightness), then the eight 64-byte LED reports `01 0F 00 00 <n> <size>
//! ...` carrying the 512-byte colour buffer, where key `i` has its R, G, B
//! bytes at `offset - 1`, `offset`, `offset + 1` of the buffer. Both are
//! followed by the 10 ms pause OpenRGB documents as necessary. Nothing is
//! saved: OpenRGB has no save command for this board.
//!
//! # Modes
//!
//! The 14 modes of OpenRGB's `RGBController_WitmodKeyboard` (Static, Direct,
//! Wave, Breathing, Radar, Star, Line, Ripple, Stars, Cross, Horizontal bars,
//! Ripple random, Running line, Fireworks; every one with a brightness of 0
//! to 4, most with a speed of 0 to 4). `set_mode` sends `SetMode()`: one mode
//! report `01 07 00 00 00 00 <mode> <brightness> <speed> <front R G B> <back
//! R G B> <direction> <random>` and the 10 ms pause. "Direct" is the custom
//! mode, so it also sends the LED reports like `set_colors`, with the
//! chosen brightness. The effects take a front and a background colour (the
//! background is not sent in random colour mode), Static only the front
//! colour. Radar and Running line turn clockwise (`Right`) or anticlockwise
//! (`Left`); the other effects use OpenRGB's direction numbers, and the
//! diagonals send 0 as in OpenRGB. The keyboard has no save command here.
//! `set_colors` keeps no state: it always sends the custom-mode report at
//! full brightness first, which replaces an effect (also one started by an
//! earlier process) and restores the brightness.
//!
//! Wired layouts other than ANSI are not covered by OpenRGB (the regional
//! overlay table is empty), so ISO keys are not exposed.

use std::io;
use std::thread::sleep;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const WITMOD_VID: u16 = 0x0416;
const WITMOD_KEYBOARD_PID: u16 = 0xC345;
const WITMOD_INTERFACE: u8 = 2;

const PACKET_LEN: usize = 64;
const LED_PACKETS: usize = 8;
const LED_BUFFER_LEN: usize = PACKET_LEN * LED_PACKETS;

const REPORT_ID: u8 = 0x01;
const COMMAND_INFO: u8 = 0x0D;
const COMMAND_MODE: u8 = 0x07;
const COMMAND_LEDS: u8 = 0x0F;

const MODE_CUSTOM: u8 = 0x0A;
const MODE_CONST: u32 = 0x00;
const MODE_WAVE: u32 = 0x02;
const MODE_FADE: u32 = 0x03;
const MODE_RADAR: u32 = 0x04;
const MODE_STAR: u32 = 0x06;
const MODE_LINE: u32 = 0x07;
const MODE_RIPPLE: u32 = 0x08;
const MODE_STARS: u32 = 0x09;
const MODE_CROSS: u32 = 0x0B;
const MODE_WTF: u32 = 0x0C;
const MODE_RIPPLE_RANDOM: u32 = 0x0E;
const MODE_RUNNING_LINE: u32 = 0x0F;
const MODE_FIREWORK: u32 = 0x10;

const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u32 = 0x04;
const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0x04;

const INFO_RETRIES: usize = 10;
const INFO_TIMEOUT: Duration = Duration::from_millis(150);
const WRITE_PAUSE: Duration = Duration::from_millis(10);

const MODEL_GK8110: &str = "GK8110";
const MODEL_GK8120: &str = "GK8120";

const DEFAULT_NAME: &str = "Witmod Keyboard";
/// OpenRGB's description of these controllers.
const OPENRGB_DESCRIPTION: &str = "Witmod Keyboard Device";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(WitmodKeyboard)]
}

// ---------------------------------------------------------------------------
// Layout
// ---------------------------------------------------------------------------

/// Board size, told apart by the model in the info string.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Size {
    /// GK8110, 87 keys.
    Tkl,
    /// GK8120, 104 keys.
    Full,
}

/// One key: OpenRGB LED name, offset in the LED buffer, whether it is a
/// number pad key (only present on the full-size board).
struct Key {
    name: &'static str,
    offset: u16,
    numpad: bool,
}

const fn key(name: &'static str, offset: u16) -> Key {
    Key {
        name,
        offset,
        numpad: false,
    }
}

const fn pad(name: &'static str, offset: u16) -> Key {
    Key {
        name,
        offset,
        numpad: true,
    }
}

/// OpenRGB's `gk8120_offset_values` applied to the ANSI QWERTY key list of
/// KeyboardLayoutManager, in its row-major order. The ISO-only keys of the
/// offset table (`#` at 284 and the extra `\` at 314) are removed by the
/// ANSI layout and absent here; the 87 keys without `numpad` are the
/// GK8110 layout, whose offsets are identical.
const KEYS: [Key; 104] = [
    // Row 0
    key("Key: Escape", 7),
    key("Key: F1", 13),
    key("Key: F2", 16),
    key("Key: F3", 19),
    key("Key: F4", 22),
    key("Key: F5", 28),
    key("Key: F6", 31),
    key("Key: F7", 34),
    key("Key: F8", 37),
    key("Key: F9", 40),
    key("Key: F10", 43),
    key("Key: F11", 46),
    key("Key: F12", 49),
    key("Key: Print Screen", 52),
    key("Key: Scroll Lock", 55),
    key("Key: Pause/Break", 58),
    // Row 1
    key("Key: `", 83),
    key("Key: 1", 86),
    key("Key: 2", 89),
    key("Key: 3", 92),
    key("Key: 4", 95),
    key("Key: 5", 98),
    key("Key: 6", 101),
    key("Key: 7", 104),
    key("Key: 8", 107),
    key("Key: 9", 110),
    key("Key: 0", 113),
    key("Key: -", 116),
    key("Key: =", 119),
    key("Key: Backspace", 135),
    key("Key: Insert", 138),
    key("Key: Home", 141),
    key("Key: Page Up", 144),
    pad("Key: Num Lock", 147),
    pad("Key: Number Pad /", 150),
    pad("Key: Number Pad *", 153),
    pad("Key: Number Pad -", 156),
    // Row 2
    key("Key: Tab", 159),
    key("Key: Q", 162),
    key("Key: W", 165),
    key("Key: E", 168),
    key("Key: R", 171),
    key("Key: T", 174),
    key("Key: Y", 177),
    key("Key: U", 180),
    key("Key: I", 183),
    key("Key: O", 186),
    key("Key: P", 199),
    key("Key: [", 202),
    key("Key: ]", 205),
    key("Key: \\ (ANSI)", 211),
    key("Key: Delete", 214),
    key("Key: End", 217),
    key("Key: Page Down", 220),
    pad("Key: Number Pad 7", 223),
    pad("Key: Number Pad 8", 226),
    pad("Key: Number Pad 9", 229),
    pad("Key: Number Pad +", 232),
    // Row 3
    key("Key: Caps Lock", 235),
    key("Key: A", 241),
    key("Key: S", 244),
    key("Key: D", 247),
    key("Key: F", 250),
    key("Key: G", 263),
    key("Key: H", 266),
    key("Key: J", 269),
    key("Key: K", 272),
    key("Key: L", 275),
    key("Key: ;", 278),
    key("Key: '", 281),
    key("Key: Enter", 287),
    pad("Key: Number Pad 4", 299),
    pad("Key: Number Pad 5", 302),
    pad("Key: Number Pad 6", 305),
    // Row 4
    key("Key: Left Shift", 311),
    key("Key: Z", 327),
    key("Key: X", 330),
    key("Key: C", 333),
    key("Key: V", 336),
    key("Key: B", 339),
    key("Key: N", 342),
    key("Key: M", 345),
    key("Key: ,", 348),
    key("Key: .", 351),
    key("Key: /", 354),
    key("Key: Right Shift", 363),
    key("Key: Up Arrow", 369),
    pad("Key: Number Pad 1", 375),
    pad("Key: Number Pad 2", 378),
    pad("Key: Number Pad 3", 391),
    pad("Key: Number Pad Enter", 394),
    // Row 5
    key("Key: Left Control", 397),
    key("Key: Left Windows", 400),
    key("Key: Left Alt", 403),
    key("Key: Space", 415),
    key("Key: Right Alt", 427),
    key("Key: Right Fn", 430),
    key("Key: Menu", 433),
    key("Key: Right Control", 436),
    key("Key: Left Arrow", 442),
    key("Key: Down Arrow", 455),
    key("Key: Right Arrow", 458),
    pad("Key: Number Pad 0", 461),
    pad("Key: Number Pad .", 467),
];

fn keys(size: Size) -> impl Iterator<Item = &'static Key> {
    KEYS.iter()
        .filter(move |key| size == Size::Full || !key.numpad)
}

/// OpenRGB's LED names of the board, in colour order.
pub fn key_names(full_size: bool) -> Vec<&'static str> {
    let size = if full_size { Size::Full } else { Size::Tkl };
    keys(size).map(|key| key.name).collect()
}

// ---------------------------------------------------------------------------
// Reports
// ---------------------------------------------------------------------------

/// The device info request.
fn info_request() -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = COMMAND_INFO;
    packet
}

/// What the info string says.
#[derive(Debug, PartialEq, Eq)]
struct BoardInfo {
    size: Option<Size>,
    version: String,
}

/// Parses the answer to the info request, like OpenRGB `ReadDeviceInfo()`:
/// skips the command bytes and the padding in front of the string, which
/// ends at the first NUL. `None` when the report is not the answer (effects
/// send reports of their own) or holds no string.
fn parse_info_reply(reply: &[u8]) -> Option<BoardInfo> {
    if reply.len() < 3 || reply[0] != REPORT_ID || reply[1] != COMMAND_INFO {
        return None;
    }

    // OpenRGB compares signed chars: bytes of 0x80 and up are not text.
    let start = reply[2..]
        .iter()
        .position(|&byte| (byte as i8) > b' ' as i8)?
        + 2;
    let text = &reply[start..];
    let end = text
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(text.len());
    let info = String::from_utf8_lossy(&text[..end]).into_owned();

    let version = info.rfind('V').map(|at| info[at..].to_string());
    let size = if info.contains(MODEL_GK8120) {
        Some(Size::Full)
    } else if info.contains(MODEL_GK8110) {
        Some(Size::Tkl)
    } else {
        None
    };

    Some(BoardInfo {
        size,
        version: version.unwrap_or_default(),
    })
}

/// The mode report of "Direct": custom mode, no colours, speed 0,
/// direction 0, not random.
fn direct_report(brightness: u32) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = COMMAND_MODE;
    packet[6] = MODE_CUSTOM;
    packet[7] = brightness as u8;
    packet[8] = 0;
    packet
}

/// OpenRGB `GetDirection()`.
fn direction_code(direction: Direction) -> u8 {
    match direction {
        Direction::Left => 0x00,
        Direction::Right => 0x01,
        Direction::Up => 0x02,
        Direction::Down => 0x03,
        // "Out" and "in".
        Direction::Horizontal => 0x04,
        Direction::Vertical => 0x05,
        _ => 0x00,
    }
}

/// OpenRGB `GetDirectionRound()`: anticlockwise and clockwise.
fn round_direction_code(direction: Direction) -> u8 {
    match direction {
        Direction::Left => 0x07,
        Direction::Right => 0x06,
        _ => 0x00,
    }
}

/// OpenRGB `SetMode()`: the mode report of `mode` with `settings`.
fn mode_packet(mode: &ModeInfo, settings: &ModeSettings) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = COMMAND_MODE;
    packet[6] = mode.value as u8;
    packet[7] = settings.brightness as u8;
    packet[8] = settings.speed as u8;

    // The colours are the mode's own list, whatever the colour mode is.
    if matches!(mode.colors_max, 1 | 2) {
        if let Some(front) = settings.colors.first() {
            packet[9..12].copy_from_slice(&[front.r, front.g, front.b]);
        }
    }

    if mode.colors_max == 2 && settings.color_mode != ColorMode::Random {
        if let Some(back) = settings.colors.get(1) {
            packet[12..15].copy_from_slice(&[back.r, back.g, back.b]);
        }
    }

    packet[15] = if matches!(mode.value, MODE_RADAR | MODE_RUNNING_LINE) {
        round_direction_code(settings.direction)
    } else {
        direction_code(settings.direction)
    };
    packet[16] = u8::from(settings.color_mode == ColorMode::Random);
    packet
}

/// OpenRGB `RGBController_WitmodKeyboard` constructor.
fn witmod_modes() -> Vec<ModeInfo> {
    const LR: ModeFlags = ModeFlags::DIRECTION_LR;
    const UD: ModeFlags = ModeFlags::DIRECTION_UD;
    const HV: ModeFlags = ModeFlags::DIRECTION_HV;

    // Name, value, speed, directions: the effects of OpenRGB's table. All of
    // them but Static and Direct have the base flags mode-specific and
    // random colours.
    let effects: [(&str, u32, bool, ModeFlags); 12] = [
        ("Wave", MODE_WAVE, true, LR.union(UD).union(HV)),
        ("Breathing", MODE_FADE, true, ModeFlags::NONE),
        ("Radar", MODE_RADAR, true, LR),
        ("Star (Interactive)", MODE_STAR, true, ModeFlags::NONE),
        ("Line (Interactive)", MODE_LINE, true, HV),
        ("Ripple (Interactive)", MODE_RIPPLE, true, ModeFlags::NONE),
        ("Stars", MODE_STARS, true, ModeFlags::NONE),
        ("Cross (Interactive)", MODE_CROSS, true, ModeFlags::NONE),
        ("Horizontal bars (Interactive)", MODE_WTF, false, UD),
        ("Ripple random", MODE_RIPPLE_RANDOM, true, ModeFlags::NONE),
        ("Running line", MODE_RUNNING_LINE, true, LR),
        (
            "Fireworks (Interactive)",
            MODE_FIREWORK,
            true,
            ModeFlags::NONE,
        ),
    ];

    let with_brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    let mut modes = vec![
        // Foreground colour only.
        with_brightness(ModeInfo::new("Static", MODE_CONST)).with_mode_colors(1, 1, &[Rgb::WHITE]),
        with_brightness(ModeInfo::new("Direct", u32::from(MODE_CUSTOM))).with_per_led_colors(),
    ];

    for (name, value, speed, directions) in effects {
        let mut mode = with_brightness(ModeInfo::new(name, value));

        if speed {
            mode = mode.with_speed(SPEED_MIN, SPEED_MAX, (SPEED_MAX - SPEED_MIN) / 2);
        }

        if directions != ModeFlags::NONE {
            mode = mode.with_directions(directions, Direction::Left);
        }

        // Foreground and background colours.
        modes.push(
            mode.with_mode_colors(2, 2, &[Rgb::WHITE, Rgb::BLACK])
                .with_random_colors(),
        );
    }

    modes
}

/// OpenRGB `SetLEDsData()`: the 512-byte colour buffer, key `i` at its
/// offset (R at `offset - 1`).
fn led_buffer(size: Size, colors: &[Rgb]) -> [u8; LED_BUFFER_LEN] {
    let mut buffer = [0u8; LED_BUFFER_LEN];

    for (key, color) in keys(size).zip(colors) {
        let offset = usize::from(key.offset);
        buffer[offset - 1] = color.r;
        buffer[offset] = color.g;
        buffer[offset + 1] = color.b;
    }

    buffer
}

/// The eight LED reports for a colour buffer. Report `i` carries buffer
/// bytes `64 * i + 6 .. 64 * i + 64` in its payload bytes 6..64; byte 4 is
/// the packet number and byte 5 the size (0x36, and 0x12 for the last).
fn led_reports(buffer: &[u8; LED_BUFFER_LEN]) -> [[u8; PACKET_LEN]; LED_PACKETS] {
    let mut reports = [[0u8; PACKET_LEN]; LED_PACKETS];

    for (index, packet) in reports.iter_mut().enumerate() {
        packet[0] = REPORT_ID;
        packet[1] = COMMAND_LEDS;
        packet[4] = index as u8;
        packet[5] = if index == LED_PACKETS - 1 { 0x12 } else { 0x36 };

        let base = PACKET_LEN * index;
        packet[6..].copy_from_slice(&buffer[base + 6..base + PACKET_LEN]);
    }

    reports
}

// ---------------------------------------------------------------------------
// Driver and device
// ---------------------------------------------------------------------------

struct WitmodKeyboard;

impl Driver for WitmodKeyboard {
    fn name(&self) -> &'static str {
        "witmod_keyboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !node.matches(WITMOD_VID, WITMOD_KEYBOARD_PID)
                || node.interface_number != Some(WITMOD_INTERFACE)
            {
                continue;
            }

            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let mut hid = match node.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            let board = read_board_info(&mut hid);
            let (size, name) = match board.as_ref().and_then(|board| board.size) {
                Some(Size::Full) => (Size::Full, "Witmod GK8120"),
                Some(Size::Tkl) => (Size::Tkl, "Witmod GK8110"),
                None => {
                    ctx.log(format!(
                        "{}: unknown model, using the 87 key layout",
                        node.path.display()
                    ));
                    (Size::Tkl, DEFAULT_NAME)
                }
            };

            let leds = keys(size).count();
            let info = DeviceInfo {
                id: node.stable_id(),
                name: name.to_string(),
                vendor: "Witmod".to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", leds)],
            };

            devices.push(Box::new(WitmodDevice { info, hid, size }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Sends the info request and waits for its answer, like OpenRGB.
fn read_board_info(hid: &mut HidDevice) -> Option<BoardInfo> {
    hid.write(&info_request()).ok()?;

    for _ in 0..INFO_RETRIES {
        let mut reply = [0u8; PACKET_LEN];

        match hid.read_timeout(&mut reply, INFO_TIMEOUT) {
            Ok(len) if len > 0 => {
                if let Some(board) = parse_info_reply(&reply[..len]) {
                    return Some(board);
                }
            }
            Ok(_) => {}
            Err(_) => return None,
        }
    }

    None
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Witmod" || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path
            && node.matches(WITMOD_VID, WITMOD_KEYBOARD_PID)
            && node.interface_number == Some(WITMOD_INTERFACE)
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.as_str(),
        colors,
    ))
}

/// What the lighting commands need from the node, so that tests can record
/// the reports.
trait Output: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
}

impl Output for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }
}

struct WitmodDevice<T: Output> {
    info: DeviceInfo,
    hid: T,
    size: Size,
}

impl<T: Output> WitmodDevice<T> {
    /// "Direct": the custom-mode report, then the LED reports.
    fn write_direct(&mut self, brightness: u32, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.hid
            .write_report(&direct_report(brightness))
            .map_err(|err| Error::io("Witmod mode report", err))?;
        sleep(WRITE_PAUSE);

        let buffer = led_buffer(self.size, colors);

        for report in led_reports(&buffer) {
            self.hid
                .write_report(&report)
                .map_err(|err| Error::io("Witmod LED report", err))?;
        }

        sleep(WRITE_PAUSE);
        Ok(())
    }
}

impl<T: Output> Device for WitmodDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.write_direct(BRIGHTNESS_MAX, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        witmod_modes()
    }

    /// OpenRGB `SetMode()`; "Direct" also sends the LED colours.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = witmod_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        if mode.value == u32::from(MODE_CUSTOM) {
            return self.write_direct(settings.brightness, colors);
        }

        self.hid
            .write_report(&mode_packet(&mode, settings))
            .map_err(|err| Error::io("Witmod mode report", err))?;
        sleep(WRITE_PAUSE);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeChoice};
    use std::collections::HashSet;

    use std::sync::{Arc, Mutex};

    type Log = Arc<Mutex<Vec<Vec<u8>>>>;

    /// Records the reports a device writes.
    struct Recorder(Log);

    impl Output for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }
    }

    fn recorded_device() -> (WitmodDevice<Recorder>, Log) {
        let log = Arc::default();
        let info = DeviceInfo {
            id: "witmod".into(),
            name: DEFAULT_NAME.into(),
            vendor: "Witmod".into(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: "witmod_keyboard".into(),
            zones: vec![ZoneInfo::fixed("Keyboard", keys(Size::Tkl).count())],
        };
        let device = WitmodDevice {
            info,
            hid: Recorder(Arc::clone(&log)),
            size: Size::Tkl,
        };
        (device, log)
    }

    #[test]
    fn set_colors_after_mode_sends_the_custom_mode_at_full_brightness() {
        let colors: Vec<Rgb> = (0..87).map(|i| Rgb::new(i as u8, 2, 3)).collect();

        let (mut fresh, fresh_log) = recorded_device();
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_log.lock().unwrap().clone();
        assert_eq!(expected.len(), 1 + LED_PACKETS);
        assert_eq!(expected[0], direct_report(BRIGHTNESS_MAX).to_vec());

        let (mut device, log) = recorded_device();
        let modes = device.modes();

        for (index, mode) in modes.iter().enumerate() {
            let mut settings = mode.settings(&ModeChoice::new(&mode.name));
            settings.brightness = BRIGHTNESS_MIN;
            device.set_mode(index, &settings, &colors).unwrap();
            log.lock().unwrap().clear();

            device.set_colors(&colors).unwrap();
            assert_eq!(*log.lock().unwrap(), expected, "{}", mode.name);
        }
    }

    #[test]
    fn layouts_have_openrgb_key_counts() {
        assert_eq!(keys(Size::Tkl).count(), 87);
        assert_eq!(keys(Size::Full).count(), 104);
        assert_eq!(key_names(false).len(), 87);
        assert_eq!(key_names(true).len(), 104);
        assert_eq!(key_names(true)[0], "Key: Escape");
        assert_eq!(key_names(true)[103], "Key: Number Pad .");
    }

    #[test]
    fn offsets_are_unique_increasing_and_fit_the_buffer() {
        let mut seen = HashSet::new();
        let mut last = 0;

        for key in &KEYS {
            assert!(seen.insert(key.offset), "{} repeats an offset", key.name);
            assert!(key.offset > last, "{} is out of order", key.name);
            // Each key owns offset - 1 ..= offset + 1.
            assert!(key.offset >= 1 && usize::from(key.offset) + 1 < LED_BUFFER_LEN);
            last = key.offset;
        }

        let names: HashSet<&str> = KEYS.iter().map(|key| key.name).collect();
        assert_eq!(names.len(), KEYS.len(), "duplicate LED names");
    }

    #[test]
    fn tkl_uses_the_same_offsets_without_the_number_pad() {
        let tkl: Vec<u16> = keys(Size::Tkl).map(|key| key.offset).collect();
        assert_eq!(tkl[0], 7);
        assert_eq!(*tkl.last().unwrap(), 458);
        assert!(!tkl.contains(&147));
        assert!(!tkl.contains(&461));
    }

    #[test]
    fn info_request_and_mode_report_bytes() {
        let request = info_request();
        assert_eq!(&request[..3], &[0x01, 0x0D, 0x00]);
        assert_eq!(request.len(), 64);

        let mode = direct_report(BRIGHTNESS_MAX);
        assert_eq!(
            &mode[..10],
            &[0x01, 0x07, 0, 0, 0, 0, 0x0A, 0x04, 0x00, 0x00]
        );
        assert!(mode[10..].iter().all(|&byte| byte == 0));
    }

    fn reply(text: &str, padding: usize) -> Vec<u8> {
        let mut bytes = vec![0x01, 0x0D];
        bytes.extend(std::iter::repeat_n(0, padding));
        bytes.extend_from_slice(text.as_bytes());
        bytes.resize(64, 0);
        bytes
    }

    #[test]
    fn parses_the_info_string() {
        let full = parse_info_reply(&reply("2M252,01,KB,JC,GK8120SKRGB,V1.04.04", 4)).unwrap();
        assert_eq!(full.size, Some(Size::Full));
        assert_eq!(full.version, "V1.04.04");

        let tkl = parse_info_reply(&reply("2M251,01,KB,JC,GK8110SKRGB,V1.02.00", 0)).unwrap();
        assert_eq!(tkl.size, Some(Size::Tkl));

        let unknown = parse_info_reply(&reply("OTHER,V9", 1)).unwrap();
        assert_eq!(unknown.size, None);
        assert_eq!(unknown.version, "V9");
    }

    #[test]
    fn ignores_foreign_and_empty_replies() {
        let mut other = reply("GK8120", 0);
        other[1] = 0x07;
        assert_eq!(parse_info_reply(&other), None);

        let mut other = reply("GK8120", 0);
        other[0] = 0x02;
        assert_eq!(parse_info_reply(&other), None);

        assert_eq!(parse_info_reply(&reply("", 3)), None);
        assert_eq!(parse_info_reply(&[0x01]), None);
    }

    #[test]
    fn led_buffer_places_rgb_around_the_offset() {
        let mut colors = vec![Rgb::BLACK; 87];
        colors[0] = Rgb::new(1, 2, 3);
        colors[86] = Rgb::new(4, 5, 6);

        let buffer = led_buffer(Size::Tkl, &colors);
        assert_eq!(&buffer[6..9], &[1, 2, 3]);
        assert_eq!(&buffer[457..460], &[4, 5, 6]);
        assert_eq!(buffer[0], 0);
        assert_eq!(buffer[511], 0);
    }

    #[test]
    fn led_reports_split_the_buffer_like_openrgb() {
        let mut buffer = [0u8; LED_BUFFER_LEN];

        for (index, byte) in buffer.iter_mut().enumerate() {
            *byte = (index % 251) as u8 + 1;
        }

        let reports = led_reports(&buffer);

        for (index, report) in reports.iter().enumerate() {
            assert_eq!(&report[..4], &[0x01, 0x0F, 0x00, 0x00]);
            assert_eq!(report[4], index as u8);
            assert_eq!(report[5], if index == 7 { 0x12 } else { 0x36 });
            assert_eq!(report[6], buffer[64 * index + 6]);
            assert_eq!(report[63], buffer[64 * index + 63]);
        }
    }

    fn choose(modes: &[ModeInfo], name: &str, mut choice: ModeChoice) -> (usize, ModeSettings) {
        let index = crate::mode::find_mode(modes, name).unwrap();
        choice.name = name.to_string();
        (index, modes[index].settings(&choice))
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = witmod_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 14);

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Static",
                "Direct",
                "Wave",
                "Breathing",
                "Radar",
                "Star (Interactive)",
                "Line (Interactive)",
                "Ripple (Interactive)",
                "Stars",
                "Cross (Interactive)",
                "Horizontal bars (Interactive)",
                "Ripple random",
                "Running line",
                "Fireworks (Interactive)"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0x00, 0x0A, 0x02, 0x03, 0x04, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0C, 0x0E, 0x0F, 0x10]
        );

        // Static: foreground colour only, no speed, brightness 0 to 4.
        let static_mode = &modes[0];
        assert_eq!(
            static_mode.flags,
            ModeFlags::BRIGHTNESS | ModeFlags::MODE_SPECIFIC_COLOR
        );
        assert_eq!((static_mode.colors_min, static_mode.colors_max), (1, 1));
        assert_eq!(static_mode.defaults.colors, [Rgb::WHITE]);
        assert_eq!(static_mode.defaults.brightness, 4);

        // Direct: per-LED colours only.
        assert_eq!(
            modes[1].flags,
            ModeFlags::BRIGHTNESS | ModeFlags::PER_LED_COLOR
        );
        assert_eq!(modes[1].defaults.color_mode, ColorMode::PerLed);

        // Wave: all three direction pairs, speed 2 by default.
        let wave = &modes[2];
        assert_eq!(wave.defaults.speed, 2);
        assert_eq!((wave.speed_min, wave.speed_max), (0, 4));
        assert_eq!(wave.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(wave.defaults.colors, [Rgb::WHITE, Rgb::BLACK]);
        assert_eq!(
            wave.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down,
                Direction::Horizontal,
                Direction::Vertical
            ]
        );
        assert!(wave.has(ModeFlags::RANDOM_COLOR));

        // Horizontal bars has no speed.
        assert!(!modes[10].has_speed());
        assert_eq!(modes[10].directions(), [Direction::Up, Direction::Down]);
    }

    #[test]
    fn static_mode_sends_the_front_colour_only() {
        let modes = witmod_modes();
        let (index, settings) = choose(
            &modes,
            "Static",
            ModeChoice {
                brightness: Some(3),
                colors: Some(vec![Rgb::new(10, 20, 30)]),
                ..ModeChoice::default()
            },
        );
        let packet = mode_packet(&modes[index], &settings);

        assert_eq!(&packet[..6], &[0x01, 0x07, 0, 0, 0, 0]);
        assert_eq!(&packet[6..9], &[0x00, 3, 0]);
        assert_eq!(&packet[9..12], &[10, 20, 30]);
        assert_eq!(&packet[12..], &[0u8; 52][..]);
    }

    #[test]
    fn effects_send_speed_both_colours_and_direction() {
        let modes = witmod_modes();

        // Wave, speed 4, direction down, white on blue.
        let (index, settings) = choose(
            &modes,
            "Wave",
            ModeChoice {
                speed: Some(4),
                direction: Some(Direction::Down),
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::default()
            },
        );
        let packet = mode_packet(&modes[index], &settings);
        assert_eq!(&packet[6..9], &[0x02, 4, 4]);
        assert_eq!(&packet[9..15], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(packet[15], 0x03);
        assert_eq!(packet[16], 0);

        // Radar turns clockwise (right) as 6, anticlockwise (left) as 7.
        let (index, settings) = choose(
            &modes,
            "Radar",
            ModeChoice {
                direction: Some(Direction::Right),
                ..ModeChoice::default()
            },
        );
        assert_eq!(mode_packet(&modes[index], &settings)[15], 0x06);
        let (index, settings) = choose(
            &modes,
            "Running line",
            ModeChoice {
                direction: Some(Direction::Left),
                ..ModeChoice::default()
            },
        );
        let packet = mode_packet(&modes[index], &settings);
        assert_eq!(packet[6], 0x0F);
        assert_eq!(packet[15], 0x07);

        // Defaults: speed 2, brightness 4, white front, black back.
        let (index, settings) = choose(&modes, "Stars", ModeChoice::default());
        let packet = mode_packet(&modes[index], &settings);
        assert_eq!(&packet[6..15], &[0x09, 4, 2, 255, 255, 255, 0, 0, 0]);
        assert_eq!(packet[15], 0);
    }

    #[test]
    fn random_colours_drop_the_background() {
        let modes = witmod_modes();
        let (index, settings) = choose(
            &modes,
            "Breathing",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                colors: Some(vec![Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)]),
                ..ModeChoice::default()
            },
        );
        let packet = mode_packet(&modes[index], &settings);
        assert_eq!(&packet[9..12], &[9, 8, 7]);
        assert_eq!(&packet[12..15], &[0, 0, 0]);
        assert_eq!(packet[16], 1);
    }

    #[test]
    fn direct_mode_report_is_the_custom_mode() {
        let modes = witmod_modes();
        let (index, settings) = choose(&modes, "Direct", ModeChoice::default());
        assert_eq!(settings.brightness, 4);
        assert_eq!(
            direct_report(settings.brightness),
            direct_report(BRIGHTNESS_MAX)
        );
        assert_eq!(
            mode_packet(&modes[index], &settings),
            direct_report(BRIGHTNESS_MAX)
        );

        let dim = direct_report(1);
        assert_eq!(&dim[6..9], &[0x0A, 1, 0]);
    }

    #[test]
    fn imports_only_witmod_controllers() {
        let controller = OpenRgbController {
            name: "Witmod GK8110".into(),
            vendor: "Witmod".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw9".into(),
            colors: vec![Rgb::WHITE; 87],
            ..OpenRgbController::default()
        };

        // No matching node on a test system: nothing to map to.
        assert_eq!(import_with(&controller, &[]), None);

        let other = OpenRgbController {
            vendor: "Other".into(),
            ..controller
        };
        assert_eq!(import_with(&other, &[]), None);
    }
}
