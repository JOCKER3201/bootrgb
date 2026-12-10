// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Clevo laptop per-key RGB keyboards on ITE 8291 (048d:600b) and ITE 829x
//! (048d:8910) controllers, over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/ClevoKeyboardController`
//! (Kyle Cascade, Valentin Lobstein, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the two detectors, both wire
//! protocols and both layouts (`layouts.rs`).
//!
//! # Drivers and detection
//!
//! Two drivers, one per controller, like OpenRGB's two
//! `REGISTER_HID_DETECTOR_PU` entries. A node is matched by vendor 048d,
//! product id and usage page / usage (any interface), then only opened;
//! nothing is sent during detection.
//!
//! | Driver | Product | Usage page / usage | Reports |
//! |---|---|---|---|
//! | `clevo_keyboard_ite8291` | 600b | 0xFF03 / 0x01 | 8-byte feature reports and 65-byte output reports |
//! | `clevo_keyboard_ite829x` | 8910 | 0xFF89 / 0xCC | 6-byte feature reports with report id 0xCC |
//!
//! # Write sequence of `set_colors` (OpenRGB "Direct" mode)
//!
//! ITE 8291, at full brightness (0x32):
//!
//! 1. feature report `08 02 33 00 32 00 00 00` (power on, direct mode),
//! 2. for each of the 6 rows: feature report `16 00 <row> 00 00 00 00 00`,
//!    then the output report of 65 bytes (report id 0): 2 zero bytes, then
//!    the row's 21 blue values, 21 green values and 21 red values.
//!
//! ITE 829x, at full brightness (0x0A), speed 0:
//!
//! 1. feature report `CC 09 0A 00 00 00`,
//! 2. for each of the 6 x 20 grid cells: `CC 01 <id> <r> <g> <b>` with id
//!    `(row << 5) | column`; cells without a key are written black.
//!
//! Neither controller needs, and neither sequence contains, a save command.
//! OpenRGB's "Save" for the 829x (`CC 20 01`, store in the BIOS) is never
//! sent here.
//!
//! # Lighting modes
//!
//! The mode lists are OpenRGB's, chosen by controller:
//!
//! - ITE 8291 (11 modes): Direct, Rainbow, Wave, Breathing, Reactive,
//!   Ripple, Marquee, Raindrop, Aurora, Spark, Off. Effects send the colour
//!   report `14 00 01 R G B` (when the mode has a colour) and the mode report
//!   `08 02 <mode> <speed> <brightness> 08 <behaviour>`; Wave's behaviour byte
//!   is the direction number plus one.
//! - ITE 829x (11 modes): Direct, Wave, Breathing, Flashing, Random, Scan,
//!   Snake, Spectrum Cycle, Rainbow Wave, Fn Highlight, Off. The effect
//!   commands of `SetEffect829x` (animation select, colour slots, direction
//!   slots) are followed by the brightness/speed report `CC 09`. OpenRGB
//!   remembers the last mode, brightness and speed and skips repeated
//!   animation-select and brightness/speed reports; this port does the same,
//!   but forgets them whenever the direct-colour path or "Off" ran in between
//!   (those change the keyboard's state without updating OpenRGB's memory,
//!   which would otherwise swallow the next effect's reports).
//!
//! After an effect, `set_colors` (also in a new process) sends the colour
//! path as above: on the 8291 its first report switches the controller back
//! to the direct mode (`08 02 33 ..`); on the 829x it only sets the
//! brightness and writes every key, exactly like OpenRGB's Direct, which
//! never sends the animation-stop command (`CC 00 03`, `StopAnimation829x`,
//! unused in OpenRGB) either. Whether the 829x firmware drops a running
//! animation when the key writes arrive is unverified on hardware; bootrgb
//! does not add a command OpenRGB never sends.
//!
//! OpenRGB marks the 829x effects `MODE_FLAG_MANUAL_SAVE` and saves them
//! with `CC 20 01`; bootrgb has no such flag and never sends that command,
//! so the effects last until the keyboard loses power or its firmware
//! resets them. "Off" is OpenRGB's `TurnOff`: brightness 0 on the 829x
//! (`CC 09 00 00 00 00`), power off on the 8291 (`08 01 00 ...`).
//!
//! # Deviations from OpenRGB
//!
//! - OpenRGB maps the ITE 829x's four placeholder keys (Scroll Lock,
//!   Pause, `#`, ISO backslash) to LED id 0, so the Escape key shows the
//!   colour of the last of them. Here those keys have no LED and are
//!   ignored; the zone keeps all 105 entries so that OpenRGB profiles
//!   import position by position.
//! - The location does not show the firmware version (OpenRGB takes it from
//!   hidapi's `release_number`, which the hidraw layer does not provide).

mod layouts;

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

pub use layouts::{Key, KEYS_8291, KEYS_829X, NO_LED};

const VENDOR: &str = "CLEVO Computers";
const NAME: &str = "CLEVO Keyboard";

/// ITE Tech vendor id.
const ITE_VID: u16 = 0x048D;

const ITE8291_PID: u16 = 0x600B;
const ITE8291_USAGE_PAGE: u16 = 0xFF03;
const ITE8291_USAGE: u16 = 0x01;
const ITE829X_PID: u16 = 0x8910;
const ITE829X_USAGE_PAGE: u16 = 0xFF89;
const ITE829X_USAGE: u16 = 0xCC;

const ITE8291_REPORT_SIZE: usize = 8;
const ITE8291_ROW_DATA_SIZE: usize = 65;
const ITE8291_ROWS: usize = 6;
const ITE8291_COLS: usize = 21;
const ITE8291_BRIGHTNESS_MAX: u8 = 0x32;
const ITE8291_CMD_MODE: u8 = 0x08;
const ITE8291_CMD_ROW: u8 = 0x16;
const ITE8291_POWER_ON: u8 = 0x02;
const ITE8291_CMD_COLOR: u8 = 0x14;
const ITE8291_POWER_OFF: u8 = 0x01;
const ITE8291_MODE_FLAG: u8 = 0x08;
const ITE8291_MODE_DIRECT: u8 = 0x33;
const ITE8291_MODE_BREATH: u8 = 0x02;
const ITE8291_MODE_WAVE: u8 = 0x03;
const ITE8291_MODE_REACTIVE: u8 = 0x04;
const ITE8291_MODE_RAINBOW: u8 = 0x05;
const ITE8291_MODE_RIPPLE: u8 = 0x06;
const ITE8291_MODE_MARQUEE: u8 = 0x09;
const ITE8291_MODE_RAINDROP: u8 = 0x0A;
const ITE8291_MODE_AURORA: u8 = 0x0E;
const ITE8291_MODE_SPARK: u8 = 0x11;

const ITE829X_REPORT_ID: u8 = 0xCC;
const ITE829X_ROWS: usize = 6;
const ITE829X_COLS: usize = 20;
const ITE829X_BRIGHTNESS_MAX: u8 = 0x0A;
const ITE829X_CMD_SET_LED: u8 = 0x01;
const ITE829X_CMD_BRIGHTNESS: u8 = 0x09;
const ITE829X_CMD_ANIM: u8 = 0x00;
const ITE829X_CMD_CLEAR: u8 = 0x0C;
const ITE829X_CMD_WAVE_COLOR: u8 = 0x15;
const ITE829X_CMD_SNAKE_COLOR: u8 = 0x16;
const ITE829X_CMD_SCAN_COLOR: u8 = 0x17;
const ITE829X_CMD_RANDOM_COLOR: u8 = 0x18;
const ITE829X_COLOR_CUSTOM: u8 = 0xAA;
const ITE829X_COLOR_SLOT_BASE: u8 = 0xA1;
const ITE829X_PRESET_SLOT_BASE: u8 = 0x71;
const ITE829X_MODE_WAVE: u8 = 0xA0;
const ITE829X_MODE_BREATH: u8 = 0xA1;
const ITE829X_MODE_BLINK: u8 = 0xA2;
const ITE829X_MODE_RANDOM: u8 = 0xA3;
const ITE829X_MODE_SCAN: u8 = 0xA4;
const ITE829X_MODE_SNAKE: u8 = 0xA6;
const ITE829X_MODE_RAINBOW_CYCLE: u8 = 0xA7;
const ITE829X_MODE_RAINBOW_GRAD: u8 = 0xA8;
const ITE829X_MODE_FN_COLOR: u8 = 0xAF;

/// Keys the "Fn Highlight" mode paints (LED ids of the function row and
/// the Fn-layer keys, as in OpenRGB).
const ITE829X_FN_KEYS: [u8; 19] = [
    0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x21, 0x23, 0x31, 0x32, 0x33,
    0x53, 0x73, 0xA2,
];

const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0x0A;
const SPEED_DEFAULT: u32 = 0x00;

/// Value of OpenRGB's "Direct" mode on both controllers.
const MODE_DIRECT: u32 = 0x33;
/// Value of OpenRGB's "Off" mode on both controllers.
const MODE_OFF: u32 = 0xFF;

/// The two controllers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Ite8291,
    Ite829x,
}

impl Kind {
    fn driver_name(self) -> &'static str {
        match self {
            Kind::Ite8291 => "clevo_keyboard_ite8291",
            Kind::Ite829x => "clevo_keyboard_ite829x",
        }
    }

    fn keys(self) -> &'static [Key] {
        match self {
            Kind::Ite8291 => &KEYS_8291,
            Kind::Ite829x => &KEYS_829X,
        }
    }

    /// OpenRGB's `GetBrightnessMax`.
    fn brightness_max(self) -> u8 {
        match self {
            Kind::Ite8291 => ITE8291_BRIGHTNESS_MAX,
            Kind::Ite829x => ITE829X_BRIGHTNESS_MAX,
        }
    }

    fn matches(self, info: &HidDeviceInfo) -> bool {
        match self {
            Kind::Ite8291 => {
                info.matches(ITE_VID, ITE8291_PID)
                    && info.has_usage(ITE8291_USAGE_PAGE, ITE8291_USAGE)
            }
            Kind::Ite829x => {
                info.matches(ITE_VID, ITE829X_PID)
                    && info.has_usage(ITE829X_USAGE_PAGE, ITE829X_USAGE)
            }
        }
    }
}

/// LED names of a controller in colour order (for front ends that label
/// keys).
pub fn led_names(ite829x: bool) -> Vec<&'static str> {
    let kind = if ite829x {
        Kind::Ite829x
    } else {
        Kind::Ite8291
    };

    kind.keys().iter().map(|key| key.name).collect()
}

/// The report layer: what the protocols need from a hidraw node.
trait Port {
    /// A feature report; `data[0]` is the report id (hidapi semantics).
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    /// An output report; `data[0]` is the report id.
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

struct HidPort(HidDevice);

impl Port for HidPort {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.send_feature_report(data).map(|_| ())
    }

    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.write(data).map(|_| ())
    }
}

/// Colours of the hardware grid, `rows * cols` cells of RGB, in row-major
/// order, from the LEDs in colour order. Cells without a key stay black.
///
/// `led_id(row, col)` maps a cell to the id the layout uses.
fn grid_colors(
    kind: Kind,
    colors: &[Rgb],
    rows: usize,
    cols: usize,
    led_id: impl Fn(usize, usize) -> usize,
) -> Vec<Rgb> {
    let mut by_id = vec![Rgb::BLACK; 256];

    for (key, &color) in kind.keys().iter().zip(colors) {
        if key.led != NO_LED {
            by_id[usize::from(key.led)] = color;
        }
    }

    (0..rows)
        .flat_map(|row| (0..cols).map(move |col| (row, col)))
        .map(|(row, col)| by_id[led_id(row, col)])
        .collect()
}

/// OpenRGB `SendColors` for the ITE 8291; `brightness` is limited to the
/// controller's maximum.
fn send_colors_8291(port: &mut dyn Port, colors: &[Rgb], brightness: u8) -> io::Result<()> {
    let grid = grid_colors(
        Kind::Ite8291,
        colors,
        ITE8291_ROWS,
        ITE8291_COLS,
        |row, col| row * ITE8291_COLS + col,
    );

    let mut control = [0u8; ITE8291_REPORT_SIZE];
    control[0] = ITE8291_CMD_MODE;
    control[1] = ITE8291_POWER_ON;
    control[2] = ITE8291_MODE_DIRECT;
    control[4] = brightness.min(ITE8291_BRIGHTNESS_MAX);
    port.send_feature(&control)?;

    for row in 0..ITE8291_ROWS {
        let mut select = [0u8; ITE8291_REPORT_SIZE];
        select[0] = ITE8291_CMD_ROW;
        select[2] = row as u8;
        port.send_feature(&select)?;

        let mut data = [0u8; ITE8291_ROW_DATA_SIZE];

        for col in 0..ITE8291_COLS {
            let color = grid[row * ITE8291_COLS + col];

            data[2 + col] = color.b;
            data[2 + ITE8291_COLS + col] = color.g;
            data[2 + ITE8291_COLS * 2 + col] = color.r;
        }

        port.write(&data)?;
    }

    Ok(())
}

/// `CLEVO_829X_LED_ID`.
fn led_id_829x(row: usize, col: usize) -> usize {
    ((row & 0x07) << 5) | (col & 0x1F)
}

/// OpenRGB `SendCommand829x`.
fn command_829x(port: &mut dyn Port, command: u8, data: [u8; 4]) -> io::Result<()> {
    port.send_feature(&[
        ITE829X_REPORT_ID,
        command,
        data[0],
        data[1],
        data[2],
        data[3],
    ])
}

/// OpenRGB `SendColors` for the ITE 829x; `brightness` is limited to the
/// controller's maximum.
fn send_colors_829x(
    port: &mut dyn Port,
    colors: &[Rgb],
    brightness: u8,
    speed: u8,
) -> io::Result<()> {
    let grid = grid_colors(
        Kind::Ite829x,
        colors,
        ITE829X_ROWS,
        ITE829X_COLS,
        led_id_829x,
    );

    command_829x(
        port,
        ITE829X_CMD_BRIGHTNESS,
        [brightness.min(ITE829X_BRIGHTNESS_MAX), speed, 0, 0],
    )?;

    for row in 0..ITE829X_ROWS {
        for col in 0..ITE829X_COLS {
            let color = grid[row * ITE829X_COLS + col];

            command_829x(
                port,
                ITE829X_CMD_SET_LED,
                [led_id_829x(row, col) as u8, color.r, color.g, color.b],
            )?;
        }
    }

    Ok(())
}

/// OpenRGB `TurnOff`, the "Off" mode.
fn turn_off(port: &mut dyn Port, kind: Kind) -> io::Result<()> {
    match kind {
        Kind::Ite829x => command_829x(port, ITE829X_CMD_BRIGHTNESS, [0; 4]),
        Kind::Ite8291 => {
            let mut report = [0u8; ITE8291_REPORT_SIZE];
            report[0] = ITE8291_CMD_MODE;
            report[1] = ITE8291_POWER_OFF;
            port.send_feature(&report)
        }
    }
}

/// OpenRGB `SetModeColor` for the ITE 8291.
fn set_mode_color_8291(port: &mut dyn Port, index: u8, color: Rgb) -> io::Result<()> {
    let mut report = [0u8; ITE8291_REPORT_SIZE];
    report[0] = ITE8291_CMD_COLOR;
    report[2] = index;
    report[3] = color.r;
    report[4] = color.g;
    report[5] = color.b;
    port.send_feature(&report)
}

/// OpenRGB `SetMode` for the ITE 8291.
fn set_mode_8291(
    port: &mut dyn Port,
    mode: u8,
    brightness: u8,
    speed: u8,
    behaviour: u8,
) -> io::Result<()> {
    let mut report = [0u8; ITE8291_REPORT_SIZE];
    report[0] = ITE8291_CMD_MODE;
    report[1] = ITE8291_POWER_ON;
    report[2] = mode;
    report[3] = speed;
    report[4] = brightness;
    report[5] = ITE8291_MODE_FLAG;
    report[6] = behaviour;
    port.send_feature(&report)
}

/// What OpenRGB's `ClevoKeyboardController` remembers about the 829x
/// (`current_mode_829x` and friends); 0xFF means unknown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct State829x {
    mode: u8,
    brightness: u8,
    speed: u8,
}

impl State829x {
    const UNKNOWN: State829x = State829x {
        mode: 0xFF,
        brightness: 0xFF,
        speed: 0xFF,
    };
}

/// OpenRGB `SetBrightnessSpeed829x`: only sent when it changed.
fn set_brightness_speed_829x(
    port: &mut dyn Port,
    state: &mut State829x,
    brightness: u8,
    speed: u8,
) -> io::Result<()> {
    let brightness = brightness.min(ITE829X_BRIGHTNESS_MAX);

    if brightness != state.brightness || speed != state.speed {
        state.brightness = brightness;
        state.speed = speed;
        command_829x(port, ITE829X_CMD_BRIGHTNESS, [brightness, speed, 0, 0])?;
    }

    Ok(())
}

/// OpenRGB `SendColorSlot829x`.
fn color_slot_829x(port: &mut dyn Port, command: u8, slot: u8, color: Rgb) -> io::Result<()> {
    command_829x(port, command, [slot, color.r, color.g, color.b])
}

/// Firmware slot index of a direction for Wave and Rainbow Wave
/// (`dir_to_wave_idx`).
fn wave_slot_index(direction: Direction) -> u8 {
    match direction {
        Direction::Left | Direction::Horizontal => 6,
        Direction::Right => 7,
        Direction::Up | Direction::Vertical => 4,
        Direction::Down => 5,
        Direction::UpLeft => 0,
        Direction::UpRight => 1,
        Direction::DownLeft => 2,
        Direction::DownRight => 3,
    }
}

/// Firmware slot index of a direction for Snake (`dir_to_snake_idx`).
fn snake_slot_index(direction: Direction) -> u8 {
    match direction {
        Direction::UpRight => 1,
        Direction::DownLeft => 2,
        Direction::DownRight => 3,
        _ => 0,
    }
}

/// OpenRGB `SetEffect829x`.
fn set_effect_829x(
    port: &mut dyn Port,
    state: &mut State829x,
    mode: u8,
    colors: &[Rgb],
    direction: Direction,
    color_mode: ColorMode,
) -> io::Result<()> {
    let mode_changed = mode != state.mode;
    state.mode = mode;
    let custom = if color_mode != ColorMode::Random {
        colors.first().copied()
    } else {
        None
    };

    // Animation modes: select the animation on a mode change
    let animation = match mode {
        ITE829X_MODE_WAVE | ITE829X_MODE_RAINBOW_GRAD => Some(0x04),
        ITE829X_MODE_RANDOM => Some(0x09),
        ITE829X_MODE_SCAN => Some(0x0A),
        ITE829X_MODE_SNAKE => Some(0x0B),
        ITE829X_MODE_RAINBOW_CYCLE => Some(0x02),
        _ => None,
    };

    if let (Some(animation), true) = (animation, mode_changed) {
        command_829x(port, ITE829X_CMD_ANIM, [animation, 0, 0, 0])?;
    }

    // Direction-based effects: slot = base + direction index; a custom
    // colour uses the colour slots, otherwise the preset slots
    let base = if custom.is_some() {
        ITE829X_COLOR_SLOT_BASE
    } else {
        ITE829X_PRESET_SLOT_BASE
    };
    let directional = match mode {
        ITE829X_MODE_WAVE | ITE829X_MODE_RAINBOW_GRAD => {
            Some((ITE829X_CMD_WAVE_COLOR, wave_slot_index(direction)))
        }
        ITE829X_MODE_SNAKE => Some((ITE829X_CMD_SNAKE_COLOR, snake_slot_index(direction))),
        _ => None,
    };

    if let Some((command, index)) = directional {
        match custom {
            Some(color) => color_slot_829x(port, command, base + index, color)?,
            None => command_829x(port, command, [base + index, 0, 0, 0])?,
        }
    }

    // Breathing and Flashing: random or custom colour
    for (effect, command) in [(ITE829X_MODE_BREATH, 0x0A), (ITE829X_MODE_BLINK, 0x0B)] {
        if mode == effect {
            match custom {
                Some(color) => color_slot_829x(port, command, ITE829X_COLOR_CUSTOM, color)?,
                None => command_829x(port, command, [0; 4])?,
            }
        }
    }

    // Random: custom colour only (multicolour is the default)
    if let (ITE829X_MODE_RANDOM, Some(color)) = (mode, custom) {
        color_slot_829x(
            port,
            ITE829X_CMD_RANDOM_COLOR,
            ITE829X_COLOR_SLOT_BASE,
            color,
        )?;
    }

    // Scan: two colour bands, always from the mode colours
    if mode == ITE829X_MODE_SCAN {
        for (index, color) in colors.iter().take(2).enumerate() {
            color_slot_829x(
                port,
                ITE829X_CMD_SCAN_COLOR,
                ITE829X_COLOR_SLOT_BASE + index as u8,
                *color,
            )?;
        }
    }

    // Fn Highlight: one colour on the function keys
    if let (ITE829X_MODE_FN_COLOR, Some(color)) = (mode, colors.first()) {
        command_829x(port, ITE829X_CMD_ANIM, [ITE829X_CMD_CLEAR, 0, 0, 0])?;

        for key in ITE829X_FN_KEYS {
            command_829x(port, ITE829X_CMD_SET_LED, [key, color.r, color.g, color.b])?;
        }
    }

    Ok(())
}

/// The mode list of a controller, as `RGBController_ClevoKeyboard` builds it
/// (without OpenRGB's `MODE_FLAG_MANUAL_SAVE`, which bootrgb never offers).
fn mode_list(kind: Kind) -> Vec<ModeInfo> {
    let bright_max = u32::from(kind.brightness_max());
    let direct = ModeInfo::new("Direct", MODE_DIRECT)
        .with_brightness(0, bright_max, bright_max)
        .with_per_led_colors();
    let off = ModeInfo::new("Off", MODE_OFF);
    let lr_ud = ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD;
    let all_directions = lr_ud | ModeFlags::DIRECTION_DIAG;
    let red = [Rgb::new(255, 0, 0)];

    match kind {
        Kind::Ite8291 => {
            // OpenRGB has speed_min = 0x0A (slowest), speed_max = 0
            let effect = |name: &str, value: u8, colored: bool| {
                let mode = ModeInfo::new(name, u32::from(value))
                    .with_speed(SPEED_MAX, SPEED_MIN, SPEED_DEFAULT)
                    .with_brightness(0, bright_max, bright_max);

                if colored {
                    mode.with_mode_colors(1, 1, &[Rgb::BLACK])
                } else {
                    mode
                }
            };

            vec![
                direct,
                effect("Rainbow", ITE8291_MODE_RAINBOW, false),
                effect("Wave", ITE8291_MODE_WAVE, true).with_directions(lr_ud, Direction::Left),
                effect("Breathing", ITE8291_MODE_BREATH, true),
                effect("Reactive", ITE8291_MODE_REACTIVE, true),
                effect("Ripple", ITE8291_MODE_RIPPLE, true),
                effect("Marquee", ITE8291_MODE_MARQUEE, true),
                effect("Raindrop", ITE8291_MODE_RAINDROP, true),
                effect("Aurora", ITE8291_MODE_AURORA, true),
                effect("Spark", ITE8291_MODE_SPARK, true),
                off,
            ]
        }
        Kind::Ite829x => {
            let effect = |name: &str, value: u8| {
                ModeInfo::new(name, u32::from(value))
                    .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
                    .with_brightness(0, bright_max, bright_max)
            };

            vec![
                direct,
                effect("Wave", ITE829X_MODE_WAVE)
                    .with_mode_colors(1, 1, &red)
                    .with_random_colors()
                    .with_directions(all_directions, Direction::Left),
                effect("Breathing", ITE829X_MODE_BREATH)
                    .with_mode_colors(1, 1, &red)
                    .with_random_colors(),
                effect("Flashing", ITE829X_MODE_BLINK)
                    .with_mode_colors(1, 1, &red)
                    .with_random_colors(),
                effect("Random", ITE829X_MODE_RANDOM)
                    .with_mode_colors(1, 1, &red)
                    .with_random_colors(),
                effect("Scan", ITE829X_MODE_SCAN).with_mode_colors(
                    2,
                    2,
                    &[Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)],
                ),
                effect("Snake", ITE829X_MODE_SNAKE)
                    .with_mode_colors(1, 1, &red)
                    .with_random_colors()
                    .with_directions(ModeFlags::DIRECTION_DIAG, Direction::UpLeft),
                effect("Spectrum Cycle", ITE829X_MODE_RAINBOW_CYCLE),
                effect("Rainbow Wave", ITE829X_MODE_RAINBOW_GRAD)
                    .with_directions(all_directions, Direction::Left),
                // No speed: speed 0 is sent
                ModeInfo::new("Fn Highlight", u32::from(ITE829X_MODE_FN_COLOR))
                    .with_brightness(0, bright_max, bright_max)
                    .with_mode_colors(1, 1, &red),
                off,
            ]
        }
    }
}

struct ClevoDriver(Kind);

impl Driver for ClevoDriver {
    fn name(&self) -> &'static str {
        self.0.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| self.0.matches(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let taken = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            devices.push(Box::new(ClevoKeyboard {
                kind: self.0,
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Keyboard,
                    location: info.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Keyboard", self.0.keys().len())],
                },
                port: HidPort(device),
                state: State829x::UNKNOWN,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != NAME {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our controllers.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;
        let colors = controller.effective_colors();

        if !self.0.matches(&info) || colors.len() != self.0.keys().len() {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

struct ClevoKeyboard<P = HidPort> {
    kind: Kind,
    info: DeviceInfo,
    port: P,
    /// OpenRGB's memory of the last 829x mode, brightness and speed.
    state: State829x,
}

impl<P: Port> ClevoKeyboard<P> {
    /// The direct-colour path with the given brightness and speed. The
    /// 829x state is forgotten afterwards: the colour path changes the
    /// brightness and the animation behind OpenRGB's memory.
    fn send_colors(&mut self, colors: &[Rgb], brightness: u8, speed: u8) -> Result<(), Error> {
        let expected = self.kind.keys().len();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.state = State829x::UNKNOWN;

        let result = match self.kind {
            Kind::Ite8291 => send_colors_8291(&mut self.port, colors, brightness),
            Kind::Ite829x => send_colors_829x(&mut self.port, colors, brightness, speed),
        };

        result.map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

impl<P: Port + Send> Device for ClevoKeyboard<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_colors(colors, self.kind.brightness_max(), 0)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.kind)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list(self.kind)
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let brightness = u8::try_from(settings.brightness).unwrap_or(u8::MAX);
        let speed = u8::try_from(settings.speed).unwrap_or(u8::MAX);
        let name = self.info.name.clone();
        let failed = |err| Error::io(format!("setting a mode on {name}"), err);

        match mode.value {
            MODE_DIRECT => self.send_colors(colors, brightness, speed),
            MODE_OFF => {
                // The off command changes the brightness behind OpenRGB's memory
                self.state = State829x::UNKNOWN;
                turn_off(&mut self.port, self.kind).map_err(failed)
            }
            value => match self.kind {
                Kind::Ite829x => {
                    let value = value as u8;

                    set_effect_829x(
                        &mut self.port,
                        &mut self.state,
                        value,
                        &settings.colors,
                        settings.direction,
                        settings.color_mode,
                    )
                    .and_then(|()| {
                        set_brightness_speed_829x(
                            &mut self.port,
                            &mut self.state,
                            brightness,
                            speed,
                        )
                    })
                    .map_err(failed)
                }
                Kind::Ite8291 => {
                    let behaviour = if value == u32::from(ITE8291_MODE_WAVE) {
                        settings.direction.openrgb_value() as u8 + 1
                    } else {
                        0
                    };

                    if let Some(color) = settings.colors.first() {
                        set_mode_color_8291(&mut self.port, 1, *color).map_err(failed)?;
                    }

                    set_mode_8291(&mut self.port, value as u8, brightness, speed, behaviour)
                        .map_err(failed)
                }
            },
        }
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(ClevoDriver(Kind::Ite8291)),
        Box::new(ClevoDriver(Kind::Ite829x)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use std::collections::HashSet;

    #[derive(Default)]
    struct Fake {
        features: Vec<Vec<u8>>,
        outputs: Vec<Vec<u8>>,
    }

    impl Port for Fake {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.features.push(data.to_vec());
            Ok(())
        }

        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.outputs.push(data.to_vec());
            Ok(())
        }
    }

    fn hid_info(product: u16, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: ITE_VID,
            product_id: product,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-8/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    fn kind_of(info: &HidDeviceInfo) -> Option<Kind> {
        [Kind::Ite8291, Kind::Ite829x]
            .into_iter()
            .find(|kind| kind.matches(info))
    }

    fn named(name: &str, keys: &[Key]) -> usize {
        keys.iter().position(|key| key.name == name).unwrap()
    }

    #[test]
    fn layouts_match_the_openrgb_dump() {
        assert_eq!(KEYS_8291.len(), 102);
        assert_eq!(KEYS_829X.len(), 105);
        assert_eq!(led_names(false).len(), 102);
        assert_eq!(led_names(true).len(), 105);

        // 8291: ids are grid indices, all unique, all inside 6 x 21
        let ids: HashSet<u8> = KEYS_8291.iter().map(|key| key.led).collect();
        assert_eq!(ids.len(), 102);
        assert!(KEYS_8291
            .iter()
            .all(|key| usize::from(key.led) < ITE8291_ROWS * ITE8291_COLS));
        assert_eq!(KEYS_8291[named("Key: Escape", &KEYS_8291)].led, 105);
        assert_eq!(KEYS_8291[named("Key: Left Control", &KEYS_8291)].led, 0);
        assert_eq!(KEYS_8291[named("Key: Space", &KEYS_8291)].led, 7);
        assert_eq!(KEYS_8291[named("Key: Number Pad .", &KEYS_8291)].led, 17);

        // 829x: four keys without a LED, the others unique and on the grid
        let real: Vec<u8> = KEYS_829X
            .iter()
            .filter(|key| key.led != NO_LED)
            .map(|key| key.led)
            .collect();
        assert_eq!(real.len(), 101);
        assert_eq!(real.iter().collect::<HashSet<_>>().len(), 101);
        assert!(real.iter().all(|&led| {
            usize::from(led >> 5) < ITE829X_ROWS && usize::from(led & 0x1F) < ITE829X_COLS
        }));
        assert_eq!(KEYS_829X[named("Key: Escape", &KEYS_829X)].led, 0);
        assert_eq!(KEYS_829X[named("Key: Space", &KEYS_829X)].led, 0xA4);
        assert_eq!(KEYS_829X[named("Key: Right Arrow", &KEYS_829X)].led, 0xB0);
        for name in [
            "Key: Scroll Lock",
            "Key: Pause/Break",
            "Key: #",
            "Key: \\ (ISO)",
        ] {
            assert_eq!(KEYS_829X[named(name, &KEYS_829X)].led, NO_LED, "{name}");
        }
    }

    #[test]
    fn detectors_match_openrgb() {
        let ite8291 = hid_info(0x600B, 0xFF03, 0x01);
        let ite829x = hid_info(0x8910, 0xFF89, 0xCC);

        assert_eq!(kind_of(&ite8291), Some(Kind::Ite8291));
        assert_eq!(kind_of(&ite829x), Some(Kind::Ite829x));
        // Right product, wrong usage; right usage, wrong product
        assert_eq!(kind_of(&hid_info(0x600B, 0xFF89, 0xCC)), None);
        assert_eq!(kind_of(&hid_info(0x8910, 0xFF03, 0x01)), None);
        assert_eq!(kind_of(&hid_info(0x8911, 0xFF89, 0xCC)), None);

        let mut other_vendor = ite8291;
        other_vendor.vendor_id = 0x1234;
        assert_eq!(kind_of(&other_vendor), None);
    }

    #[test]
    fn ite8291_write_sequence() {
        let mut colors = vec![Rgb::BLACK; 102];
        colors[named("Key: Escape", &KEYS_8291)] = Rgb::new(0x11, 0x22, 0x33);
        colors[named("Key: Left Control", &KEYS_8291)] = Rgb::new(0x44, 0x55, 0x66);
        let mut port = Fake::default();

        send_colors_8291(&mut port, &colors, ITE8291_BRIGHTNESS_MAX).unwrap();

        assert_eq!(port.features.len(), 1 + 6);
        assert_eq!(port.features[0], [0x08, 0x02, 0x33, 0x00, 0x32, 0, 0, 0]);
        assert_eq!(port.outputs.len(), 6);

        for row in 0..6 {
            assert_eq!(
                port.features[1 + row],
                [0x16, 0x00, row as u8, 0, 0, 0, 0, 0]
            );
            assert_eq!(port.outputs[row].len(), 65);
            assert_eq!(port.outputs[row][..2], [0, 0]);
        }

        // Escape is id 105 = row 5, column 0: blue, green, red planes
        let row5 = &port.outputs[5];
        assert_eq!(row5[2], 0x33);
        assert_eq!(row5[2 + 21], 0x22);
        assert_eq!(row5[2 + 42], 0x11);
        // Left Control is id 0 = row 0, column 0
        let row0 = &port.outputs[0];
        assert_eq!(row0[2], 0x66);
        assert_eq!(row0[2 + 21], 0x55);
        assert_eq!(row0[2 + 42], 0x44);
        // Everything else stays black
        assert_eq!(row0[3..23].iter().map(|&b| u32::from(b)).sum::<u32>(), 0);
    }

    #[test]
    fn ite829x_write_sequence() {
        let mut colors = vec![Rgb::BLACK; 105];
        colors[named("Key: Escape", &KEYS_829X)] = Rgb::new(1, 2, 3);
        colors[named("Key: Space", &KEYS_829X)] = Rgb::new(4, 5, 6);
        // The placeholder keys must not leak into the Escape key
        colors[named("Key: \\ (ISO)", &KEYS_829X)] = Rgb::new(250, 250, 250);
        colors[named("Key: Scroll Lock", &KEYS_829X)] = Rgb::new(251, 251, 251);
        let mut port = Fake::default();

        send_colors_829x(&mut port, &colors, ITE829X_BRIGHTNESS_MAX, 0).unwrap();

        assert!(port.outputs.is_empty());
        assert_eq!(port.features.len(), 1 + 120);
        assert_eq!(port.features[0], [0xCC, 0x09, 0x0A, 0x00, 0x00, 0x00]);
        assert!(port.features.iter().all(|report| report.len() == 6));

        let report = |id: u8| {
            port.features[1..]
                .iter()
                .find(|report| report[2] == id)
                .unwrap()
                .clone()
        };

        assert_eq!(report(0x00), [0xCC, 0x01, 0x00, 1, 2, 3]);
        assert_eq!(report(0xA4), [0xCC, 0x01, 0xA4, 4, 5, 6]);
        // Cells in order: row 0 first, id = (row << 5) | column
        assert_eq!(port.features[1][2], 0x00);
        assert_eq!(port.features[2][2], 0x01);
        assert_eq!(port.features[21][2], 0x20);
        assert_eq!(port.features[120][2], 0xB3);
        // Every cell is written exactly once
        let ids: HashSet<u8> = port.features[1..].iter().map(|report| report[2]).collect();
        assert_eq!(ids.len(), 120);
        // No white leaked anywhere
        assert!(port.features[1..]
            .iter()
            .all(|report| report[3..].iter().all(|&byte| byte < 200)));
    }

    fn keyboard(kind: Kind) -> ClevoKeyboard<Fake> {
        ClevoKeyboard {
            kind,
            info: DeviceInfo {
                id: "test".to_string(),
                name: NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: kind.driver_name().to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", kind.keys().len())],
            },
            port: Fake::default(),
            state: State829x::UNKNOWN,
        }
    }

    /// Runs the mode called `name` with the choice's settings; returns the
    /// feature reports sent.
    fn run(kb: &mut ClevoKeyboard<Fake>, choice: ModeChoice) -> Vec<Vec<u8>> {
        let modes = kb.modes();
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);
        let colors = vec![Rgb::new(9, 8, 7); kb.kind.keys().len()];

        kb.port.features.clear();
        kb.set_mode(index, &settings, &colors).unwrap();
        kb.port.features.clone()
    }

    #[test]
    fn mode_lists_match_openrgb() {
        for kind in [Kind::Ite8291, Kind::Ite829x] {
            let modes = mode_list(kind);

            assert!(check_modes(&modes).is_empty(), "{kind:?}");
            assert_eq!(modes.len(), 11);
            assert_eq!(modes[0].name, "Direct");
            assert_eq!(modes[10].name, "Off");
            assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        }

        let names =
            |kind| -> Vec<String> { mode_list(kind).into_iter().map(|mode| mode.name).collect() };

        assert_eq!(
            names(Kind::Ite8291),
            [
                "Direct",
                "Rainbow",
                "Wave",
                "Breathing",
                "Reactive",
                "Ripple",
                "Marquee",
                "Raindrop",
                "Aurora",
                "Spark",
                "Off"
            ]
        );
        assert_eq!(
            names(Kind::Ite829x),
            [
                "Direct",
                "Wave",
                "Breathing",
                "Flashing",
                "Random",
                "Scan",
                "Snake",
                "Spectrum Cycle",
                "Rainbow Wave",
                "Fn Highlight",
                "Off"
            ]
        );

        let m8291 = mode_list(Kind::Ite8291);
        let wave = &m8291[2];
        assert_eq!((wave.speed_min, wave.speed_max), (0x0A, 0));
        assert_eq!(wave.brightness_max, 0x32);
        assert_eq!(
            wave.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(wave.defaults.colors, [Rgb::BLACK]);
        assert_eq!(wave.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(m8291[1].color_modes(), [ColorMode::None]);

        let m829x = mode_list(Kind::Ite829x);
        assert_eq!(m829x[1].brightness_max, 0x0A);
        assert_eq!(
            m829x[1].color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(m829x[1].defaults.colors, [Rgb::new(255, 0, 0)]);
        assert_eq!(m829x[5].colors_min, 2);
        assert_eq!(m829x[5].defaults.colors[1], Rgb::new(0, 0, 255));
        assert_eq!(m829x[6].defaults.direction, Direction::UpLeft);
        assert_eq!(m829x[6].directions().len(), 4);
        assert!(!m829x[9].has_speed());
        assert_eq!(m829x[9].value, 0xAF);
    }

    #[test]
    fn ite8291_effects() {
        let mut kb = keyboard(Kind::Ite8291);

        // Direct at the chosen brightness, same sequence as set_colors
        let reports = run(
            &mut kb,
            ModeChoice {
                brightness: Some(0x10),
                ..ModeChoice::new("Direct")
            },
        );
        assert_eq!(reports.len(), 7);
        assert_eq!(reports[0], [0x08, 0x02, 0x33, 0x00, 0x10, 0, 0, 0]);

        // Rainbow: speed and brightness only
        let reports = run(
            &mut kb,
            ModeChoice {
                speed: Some(4),
                brightness: Some(0x20),
                ..ModeChoice::new("Rainbow")
            },
        );
        assert_eq!(reports, [[0x08, 0x02, 0x05, 4, 0x20, 0x08, 0x00, 0x00]]);

        // Wave: colour first, then the mode with direction + 1
        let reports = run(
            &mut kb,
            ModeChoice {
                speed: Some(2),
                direction: Some(Direction::Down),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Wave")
            },
        );
        assert_eq!(
            reports,
            [
                [0x14, 0x00, 0x01, 1, 2, 3, 0, 0],
                [0x08, 0x02, 0x03, 2, 0x32, 0x08, 4, 0],
            ]
        );

        // Other effects have no behaviour byte
        let reports = run(&mut kb, ModeChoice::new("Spark"));
        assert_eq!(reports[0], [0x14, 0x00, 0x01, 0, 0, 0, 0, 0]);
        assert_eq!(reports[1], [0x08, 0x02, 0x11, 0, 0x32, 0x08, 0, 0]);

        let reports = run(&mut kb, ModeChoice::new("Off"));
        assert_eq!(reports, [[0x08, 0x01, 0, 0, 0, 0, 0, 0]]);
    }

    #[test]
    fn ite829x_effects() {
        let mut kb = keyboard(Kind::Ite829x);
        let report = |cmd: u8, data: [u8; 4]| vec![0xCC, cmd, data[0], data[1], data[2], data[3]];

        // Direct: brightness and speed 0, then 120 cells
        let reports = run(&mut kb, ModeChoice::new("Direct"));
        assert_eq!(reports.len(), 121);
        assert_eq!(reports[0], report(0x09, [0x0A, 0, 0, 0]));

        // Wave, custom colour, direction Down-left: animation select,
        // colour slot 0xA1 + 2, brightness/speed
        let reports = run(
            &mut kb,
            ModeChoice {
                speed: Some(3),
                brightness: Some(5),
                direction: Some(Direction::DownLeft),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Wave")
            },
        );
        assert_eq!(
            reports,
            [
                report(0x00, [0x04, 0, 0, 0]),
                report(0x15, [0xA3, 1, 2, 3]),
                report(0x09, [5, 3, 0, 0]),
            ]
        );

        // The same mode again: no animation select, unchanged brightness and
        // speed are skipped (OpenRGB's memory)
        let reports = run(
            &mut kb,
            ModeChoice {
                speed: Some(3),
                brightness: Some(5),
                direction: Some(Direction::Up),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Wave")
            },
        );
        assert_eq!(reports, [report(0x15, [0xA1 + 4, 1, 2, 3])]);

        // The direct path forgets it
        run(&mut kb, ModeChoice::new("Direct"));
        let reports = run(&mut kb, ModeChoice::new("Wave"));
        assert_eq!(reports[0], report(0x00, [0x04, 0, 0, 0]));
        assert_eq!(*reports.last().unwrap(), report(0x09, [0x0A, 0, 0, 0]));

        // Random colours use the preset slots (0x71 + index)
        let reports = run(
            &mut kb,
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                direction: Some(Direction::Right),
                ..ModeChoice::new("Rainbow Wave")
            },
        );
        assert_eq!(reports[0], report(0x00, [0x04, 0, 0, 0]));
        assert_eq!(reports[1], report(0x15, [0x71 + 7, 0, 0, 0]));

        // Breathing: custom colour, then random
        let reports = run(&mut kb, ModeChoice::new("Breathing"));
        assert_eq!(reports[0], report(0x0A, [0xAA, 255, 0, 0]));
        let reports = run(
            &mut kb,
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::new("Breathing")
            },
        );
        assert_eq!(reports[0], report(0x0A, [0, 0, 0, 0]));

        // Flashing
        let reports = run(&mut kb, ModeChoice::new("Flashing"));
        assert_eq!(reports[0], report(0x0B, [0xAA, 255, 0, 0]));

        // Random effect with a custom colour; Snake direction
        let reports = run(&mut kb, ModeChoice::new("Random"));
        assert_eq!(reports[0], report(0x00, [0x09, 0, 0, 0]));
        assert_eq!(reports[1], report(0x18, [0xA1, 255, 0, 0]));
        let reports = run(
            &mut kb,
            ModeChoice {
                direction: Some(Direction::DownRight),
                ..ModeChoice::new("Snake")
            },
        );
        assert_eq!(reports[0], report(0x00, [0x0B, 0, 0, 0]));
        assert_eq!(reports[1], report(0x16, [0xA1 + 3, 255, 0, 0]));

        // Scan: two colour bands
        let reports = run(&mut kb, ModeChoice::new("Scan"));
        assert_eq!(reports[0], report(0x00, [0x0A, 0, 0, 0]));
        assert_eq!(reports[1], report(0x17, [0xA1, 255, 0, 0]));
        assert_eq!(reports[2], report(0x17, [0xA2, 0, 0, 255]));

        // Spectrum Cycle: animation select only (brightness and speed are
        // unchanged since Scan)
        let reports = run(&mut kb, ModeChoice::new("Spectrum Cycle"));
        assert_eq!(reports[0], report(0x00, [0x02, 0, 0, 0]));
        assert_eq!(reports.len(), 1);

        // Fn Highlight: clear, 19 keys
        let reports = run(&mut kb, ModeChoice::new("Fn Highlight"));
        assert_eq!(reports[0], report(0x00, [0x0C, 0, 0, 0]));
        assert_eq!(reports[1], report(0x01, [0x01, 255, 0, 0]));
        assert_eq!(reports[19], report(0x01, [0xA2, 255, 0, 0]));
        assert_eq!(reports.len(), 1 + 19);

        // Off, and the memory is cleared
        let reports = run(&mut kb, ModeChoice::new("Off"));
        assert_eq!(reports, [report(0x09, [0, 0, 0, 0])]);
        let reports = run(&mut kb, ModeChoice::new("Fn Highlight"));
        assert_eq!(*reports.last().unwrap(), report(0x09, [0x0A, 0, 0, 0]));
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        for kind in [Kind::Ite8291, Kind::Ite829x] {
            let colors = vec![Rgb::new(9, 8, 7); kind.keys().len()];
            let mut fresh = keyboard(kind);

            fresh.set_colors(&colors).unwrap();

            // Every effect, then Off, which turns the backlight down
            for index in 1..mode_list(kind).len() {
                let mut kb = keyboard(kind);
                let mode = kb.modes()[index].clone();
                let settings = mode.settings(&ModeChoice::new(&mode.name));

                kb.set_colors(&colors).unwrap();
                kb.set_mode(index, &settings, &colors).unwrap();

                let (features, outputs) = (kb.port.features.len(), kb.port.outputs.len());
                kb.set_colors(&colors).unwrap();

                // Power on and Direct (8291) or full brightness (829x)
                // come back, then every key
                assert_eq!(
                    kb.port.features[features..],
                    fresh.port.features[..],
                    "{kind:?} after {}",
                    mode.name
                );
                assert_eq!(
                    kb.port.outputs[outputs..],
                    fresh.port.outputs[..],
                    "{kind:?} after {}",
                    mode.name
                );
            }
        }
    }

    #[test]
    fn imports_nothing_without_a_matching_node() {
        let controller = OpenRgbController {
            name: NAME.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw-none-such".to_string(),
            colors: vec![Rgb::BLACK; 102],
            ..OpenRgbController::default()
        };

        assert!(ClevoDriver(Kind::Ite8291)
            .import_openrgb(&controller)
            .is_none());

        let other = OpenRgbController {
            vendor: "Other".to_string(),
            ..controller
        };
        assert!(ClevoDriver(Kind::Ite829x).import_openrgb(&other).is_none());
    }

    #[test]
    fn driver_registration() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();

        assert_eq!(names, ["clevo_keyboard_ite8291", "clevo_keyboard_ite829x"]);
    }
}
