// SPDX-License-Identifier: GPL-2.0-or-later
//
//! OpenRGB's fixed-protocol Logitech controllers: G213 keyboard,
//! G Lightsync mice (G203 Prodigy, G303, G403 HERO, G Pro, G Pro HERO),
//! G203 Lightsync, G600, G933 headset and the X56 HOTAS. Each uses
//! hard-coded HID++ feature indices or vendor reports; detection only
//! matches the HID registration (no request is sent, like OpenRGB).
//!
//! Lighting modes are OpenRGB's (`RGBController_<X>` constructors and
//! `DeviceUpdateMode`), with these differences, all to keep every write
//! volatile:
//! - G Lightsync: OpenRGB releases software control (`SetDirectMode(false)`,
//!   0x8A `[0, 0]`, which its comment says re-enables saving to flash)
//!   before every mode but Direct; here software control stays claimed
//!   (`[1, 1]`, as in Direct) and the effect is sent on top of it.
//! - G203 Lightsync: OpenRGB sets the persistence byte of SetEffect (byte
//!   16) to 1; it is 0 here. The "enable software control" report of
//!   OpenRGB's constructor is sent before every mode.
//! - Modes without per-LED colours send black where OpenRGB would send the
//!   LED colours it happens to hold.
//!
//! No device keeps state between calls: every `set_colors` sends its colour
//! path's own mode switch (G213: Static per zone; G Lightsync: the
//! software-control claim, then Static per zone; G203 Lightsync: the
//! software-control report before the frame; G600: the report with mode 0;
//! G933: `SetDirectMode` per zone), so colours sent after `set_mode`, in
//! the same process or a new one, end the effect like on a freshly
//! detected device.

use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::hidpp::{write_and_read, Link};
use super::LOGITECH_VID;

const X56_VID: u16 = 0x0738;

/// OpenRGB `LOGITECH_READ_TIMEOUT` and friends; the legacy controllers
/// block on `hid_read`, bounded here.
const READ_TIMEOUT: Duration = Duration::from_millis(300);
const G203L_READ_TIMEOUT: Duration = Duration::from_millis(10);
const G933_READ_TIMEOUT: Duration = Duration::from_millis(20);

/// The fixed protocols.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// `LogitechG213Controller`.
    G213,
    /// `LogitechGLightsyncController` (device index 0xFF, feature index
    /// 0x0E, function byte 0x3A or 0x3C).
    GLightsync { two_zones: bool, function: u8 },
    /// `LogitechG203LController`.
    G203L,
    /// `LogitechG600Controller`.
    G600,
    /// `LogitechG933Controller`.
    G933,
    /// `LogitechX56Controller`.
    X56,
}

/// One OpenRGB registration of a fixed-protocol device.
pub struct Registration {
    pub driver: &'static str,
    pub name: &'static str,
    pub vendor_id: u16,
    pub product_id: u16,
    pub interface: u8,
    pub usage_page: u16,
    /// `None` for `REGISTER_HID_DETECTOR_IP`.
    pub usage: Option<u16>,
    pub protocol: Protocol,
    pub kind: DeviceKind,
    pub description: &'static str,
}

#[allow(clippy::too_many_arguments)]
const fn reg(
    driver: &'static str,
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: Option<u16>,
    protocol: Protocol,
    kind: DeviceKind,
    description: &'static str,
) -> Registration {
    Registration {
        driver,
        name,
        vendor_id,
        product_id,
        interface,
        usage_page,
        usage,
        protocol,
        kind,
        description,
    }
}

pub const DRIVER_G213: &str = "logitech_g213";
pub const DRIVER_GLIGHTSYNC: &str = "logitech_glightsync";
pub const DRIVER_G203L: &str = "logitech_g203l";
pub const DRIVER_G600: &str = "logitech_g600";
pub const DRIVER_G933: &str = "logitech_g933";
pub const DRIVER_X56: &str = "logitech_x56";

const ONE_ZONE: Protocol = Protocol::GLightsync {
    two_zones: false,
    function: 0x3A,
};
const TWO_ZONES: Protocol = Protocol::GLightsync {
    two_zones: true,
    function: 0x3A,
};
const GPRO: Protocol = Protocol::GLightsync {
    two_zones: false,
    function: 0x3C,
};

/// Every fixed-protocol registration of `LogitechControllerDetect.cpp`.
pub const REGISTRATIONS: [Registration; 14] = [
    reg(
        DRIVER_G213,
        "Logitech G213",
        LOGITECH_VID,
        0xC336,
        1,
        0xFF43,
        Some(0x0602),
        Protocol::G213,
        DeviceKind::Keyboard,
        "Logitech G213 Keyboard Device",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G203 Prodigy",
        LOGITECH_VID,
        0xC084,
        1,
        0xFF00,
        None,
        ONE_ZONE,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse Single Zone",
    ),
    reg(
        DRIVER_G203L,
        "Logitech G203 Lightsync",
        LOGITECH_VID,
        0xC092,
        1,
        0xFF00,
        Some(2),
        Protocol::G203L,
        DeviceKind::Mouse,
        "Logitech Mouse Device",
    ),
    reg(
        DRIVER_G203L,
        "Logitech G203 Lightsync",
        LOGITECH_VID,
        0xC09D,
        1,
        0xFF00,
        Some(2),
        Protocol::G203L,
        DeviceKind::Mouse,
        "Logitech Mouse Device",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G303 Daedalus Apex",
        LOGITECH_VID,
        0xC080,
        1,
        0xFF00,
        None,
        TWO_ZONES,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G403 HERO",
        LOGITECH_VID,
        0xC08F,
        1,
        0xFF00,
        None,
        TWO_ZONES,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse",
    ),
    reg(
        DRIVER_G600,
        "Logitech G600 Gaming Mouse",
        LOGITECH_VID,
        0xC24A,
        1,
        0xFF80,
        None,
        Protocol::G600,
        DeviceKind::Mouse,
        "Logitech Mouse Device",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G Pro Gaming Mouse",
        LOGITECH_VID,
        0xC085,
        1,
        0xFF00,
        None,
        GPRO,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse Single Zone",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G Pro HERO Gaming Mouse",
        LOGITECH_VID,
        0xC08C,
        1,
        0xFF00,
        None,
        GPRO,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse Single Zone",
    ),
    reg(
        DRIVER_G933,
        "Logitech G933 Lightsync Headset",
        LOGITECH_VID,
        0x0A5B,
        3,
        0xFF43,
        Some(514),
        Protocol::G933,
        DeviceKind::Headset,
        "Logitech G933 Lightsync Headset",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Joystick",
        X56_VID,
        0x2221,
        2,
        0xFF00,
        Some(1),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Throttle",
        X56_VID,
        0xA221,
        2,
        0xFF00,
        Some(1),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Joystick",
        X56_VID,
        0x2221,
        2,
        0xFF00,
        Some(3),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Throttle",
        X56_VID,
        0xA221,
        2,
        0xFF00,
        Some(3),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
];

impl Registration {
    pub fn matches(&self, info: &HidDeviceInfo) -> bool {
        if !info.matches(self.vendor_id, self.product_id)
            || info.interface_number != Some(self.interface)
        {
            return false;
        }

        match (self.protocol, self.usage) {
            // OpenRGB opens the usage-1 and usage-2 collections; on Linux
            // both live on the one node
            (Protocol::GLightsync { .. }, _) => {
                info.has_usage(self.usage_page, 1) && info.has_usage(self.usage_page, 2)
            }
            (_, Some(usage)) => info.has_usage(self.usage_page, usage),
            (_, None) => info.has_usage_page(self.usage_page),
        }
    }
}

/// Zones and LED values of a protocol, OpenRGB `SetupZones`.
pub fn zones(protocol: Protocol) -> Vec<ZoneInfo> {
    match protocol {
        Protocol::G213 => vec![ZoneInfo::fixed("Keyboard", 5)],
        Protocol::GLightsync {
            two_zones: true, ..
        } => vec![ZoneInfo::fixed("DPI", 1), ZoneInfo::fixed("Logo", 1)],
        Protocol::GLightsync { .. } => vec![ZoneInfo::fixed("Logo", 1)],
        Protocol::G203L => vec![ZoneInfo::fixed("Mouse Zone", 3)],
        Protocol::G600 => vec![ZoneInfo::fixed("Side Lights", 1)],
        Protocol::G933 => vec![ZoneInfo::fixed("Logo", 1), ZoneInfo::fixed("LED Strip", 1)],
        Protocol::X56 => vec![ZoneInfo::fixed("X56", 1)],
    }
}

/// G213 Direct: `[0x11, 0xFF, 0x0C, 0x3A, zone, 0x01, R, G, B, 0x02]` per
/// area (zones 1-5: left, middle, right, arrows/home keys, numpad).
pub fn g213_direct(zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..10].copy_from_slice(&[
        0x11, 0xFF, 0x0C, 0x3A, zone, 0x01, color.r, color.g, color.b, 0x02,
    ]);
    report
}

/// G Lightsync `SetDirectMode(true)`: short report on the usage-1
/// collection.
pub fn glightsync_direct_mode() -> [u8; 7] {
    [0x10, 0xFF, 0x0E, 0x8A, 0x01, 0x01, 0x00]
}

/// G Lightsync `UpdateMouseLED` with the Static mode Direct is sent as.
pub fn glightsync_static(function: u8, zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..10].copy_from_slice(&[
        0x11, 0xFF, 0x0E, function, zone, 0x01, color.r, color.g, color.b, 0x02,
    ]);
    report
}

/// G203 Lightsync "enable software control" (sent by OpenRGB's
/// constructor; here before the first frame).
pub fn g203l_software_control() -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..7].copy_from_slice(&[0x11, 0xFF, 0x0E, 0x50, 0x01, 0x03, 0x07]);
    report
}

/// G203 Lightsync `SetDevice`: the three LEDs in one report.
pub fn g203l_frame(colors: &[Rgb; 3]) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..4].copy_from_slice(&[0x11, 0xFF, 0x12, 0x10]);

    for (index, color) in colors.iter().enumerate() {
        let base = 4 + index * 4;
        report[base] = index as u8 + 1;
        report[base + 1] = color.r;
        report[base + 2] = color.g;
        report[base + 3] = color.b;
    }

    report[0x10] = 0xFF;
    report
}

/// G203 Lightsync `SendApply`.
pub fn g203l_apply() -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..4].copy_from_slice(&[0x11, 0xFF, 0x12, 0x70]);
    report
}

/// G600 `SetMode` in Direct mode: feature report 0xF1.
pub fn g600_direct(color: Rgb) -> [u8; 8] {
    [0xF1, color.r, color.g, color.b, 0x00, 0x00, 0x00, 0x00]
}

/// G933 `SetDirectMode` (sent by OpenRGB when Direct is selected).
pub fn g933_direct_mode(zone: u8) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..5].copy_from_slice(&[0x11, 0xFF, 0x04, 0xCA, zone]);
    report
}

/// G933 `SendHeadsetMode` in Direct mode.
pub fn g933_color(zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..10].copy_from_slice(&[
        0x11, 0xFF, 0x04, 0x3A, zone, 0x01, color.r, color.g, color.b, 0x02,
    ]);
    report
}

/// X56 `SetColor`: brightness then colour, as 64-byte feature reports
/// (Direct brightness 0x64). `Save()` is never sent.
pub fn x56_reports(color: Rgb) -> [[u8; 64]; 2] {
    x56_reports_with_brightness(color, X56_BRIGHTNESS_MAX as u8)
}

/// X56 `SetColor` with the Direct mode's brightness (0..=0x64).
pub fn x56_reports_with_brightness(color: Rgb, level: u8) -> [[u8; 64]; 2] {
    let mut brightness = [0u8; 64];
    brightness[0] = 0x09;
    brightness[2] = 0x02;
    brightness[3] = level;

    let mut rgb = [0u8; 64];
    rgb[0] = 0x09;
    rgb[2] = 0x03;
    rgb[3] = color.r;
    rgb[4] = color.g;
    rgb[5] = color.b;

    [brightness, rgb]
}

// ---------------------------------------------------------------------------
// Lighting modes
// ---------------------------------------------------------------------------

/// OpenRGB `LOGITECH_*_SPEED_*` of the G213, G Lightsync, G815 and G915:
/// a delay in units of 100 ms (slowest 0xC8, fastest 0x0A).
pub const SPEED_SLOWEST: u32 = 0xC8;
pub const SPEED_NORMAL: u32 = 0x32;
pub const SPEED_FASTEST: u32 = 0x0A;

const G213_MODE_DIRECT: u32 = 0xFFFF;
const G213_MODE_OFF: u32 = 0x00;
const G213_MODE_BREATHING: u32 = 0x02;
const G213_MODE_CYCLE: u32 = 0x03;
const G213_MODE_WAVE: u32 = 0x04;

const GLIGHTSYNC_MODE_DIRECT: u32 = 0xFF;
const GLIGHTSYNC_MODE_OFF: u32 = 0x00;
const GLIGHTSYNC_MODE_STATIC: u32 = 0x01;
const GLIGHTSYNC_MODE_CYCLE: u32 = 0x02;
const GLIGHTSYNC_MODE_BREATHING: u32 = 0x03;

const G203L_MODE_DIRECT: u32 = 0x07;
const G203L_MODE_OFF: u32 = 0x00;
const G203L_MODE_STATIC: u32 = 0x01;
const G203L_MODE_CYCLE: u32 = 0x02;
const G203L_MODE_WAVE: u32 = 0x03;
const G203L_MODE_BREATHING: u32 = 0x04;
const G203L_MODE_COLORMIXING: u32 = 0x06;
/// G203 Lightsync speed: a period in milliseconds.
const G203L_SPEED_SLOWEST: u32 = 0x4E20;
const G203L_SPEED_FASTEST: u32 = 0x03E8;
const G203L_BRIGHTNESS_MAX: u32 = 20;

const G600_MODE_DIRECT: u32 = 0x00;
const G600_MODE_BREATHING: u32 = 0x01;
const G600_MODE_CYCLE: u32 = 0x02;
const G600_SPEED_SLOWEST: u32 = 0x0F;
const G600_SPEED_NORMAL: u32 = 0x03;
const G600_SPEED_FASTEST: u32 = 0x01;

const G933_MODE_OFF: u32 = 0x00;
const G933_MODE_DIRECT: u32 = 0x01;

const X56_BRIGHTNESS_MAX: u32 = 0x64;

/// The modes of a protocol, as the OpenRGB constructor pushes them.
///
/// Where OpenRGB's initial values are inconsistent they are adjusted so
/// [`crate::mode::check_modes`] holds: the G203 Lightsync effects start at
/// speed 0, outside their 0x4E20..0x03E8 range, and start at the nearest
/// bound (0x03E8) here; the G933 "Off" mode claims per-LED colours without
/// the flag and has none here.
pub fn legacy_modes(protocol: Protocol) -> Vec<ModeInfo> {
    match protocol {
        Protocol::G213 => vec![
            ModeInfo::new("Direct", G213_MODE_DIRECT).with_per_led_colors(),
            ModeInfo::new("Off", G213_MODE_OFF),
            ModeInfo::new("Cycle", G213_MODE_CYCLE).with_speed(
                SPEED_SLOWEST,
                SPEED_FASTEST,
                SPEED_NORMAL,
            ),
            ModeInfo::new("Wave", G213_MODE_WAVE)
                .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
                .with_directions(
                    ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
                    Direction::Left,
                ),
            ModeInfo::new("Breathing", G213_MODE_BREATHING)
                .with_mode_colors(1, 1, &[Rgb::BLACK])
                .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL),
        ],
        Protocol::GLightsync { .. } => vec![
            ModeInfo::new("Off", GLIGHTSYNC_MODE_OFF),
            ModeInfo::new("Direct", GLIGHTSYNC_MODE_DIRECT).with_per_led_colors(),
            ModeInfo::new("Static", GLIGHTSYNC_MODE_STATIC).with_per_led_colors(),
            ModeInfo::new("Spectrum Cycle", GLIGHTSYNC_MODE_CYCLE)
                .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
                .with_brightness(0, 100, 100),
            ModeInfo::new("Breathing", GLIGHTSYNC_MODE_BREATHING)
                .with_per_led_colors()
                .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
                .with_brightness(0, 100, 100),
        ],
        Protocol::G203L => {
            let effect = |name: &str, value: u32| {
                ModeInfo::new(name, value)
                    .with_speed(
                        G203L_SPEED_SLOWEST,
                        G203L_SPEED_FASTEST,
                        G203L_SPEED_FASTEST,
                    )
                    .with_brightness(0, G203L_BRIGHTNESS_MAX, G203L_BRIGHTNESS_MAX)
            };

            vec![
                ModeInfo::new("Direct", G203L_MODE_DIRECT).with_per_led_colors(),
                ModeInfo::new("Off", G203L_MODE_OFF),
                ModeInfo::new("Static", G203L_MODE_STATIC).with_mode_colors(0, 0, &[Rgb::BLACK]),
                effect("Cycle", G203L_MODE_CYCLE),
                effect("Breathing", G203L_MODE_BREATHING).with_mode_colors(0, 0, &[Rgb::BLACK]),
                effect("Wave", G203L_MODE_WAVE)
                    .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
                effect("Colormixing", G203L_MODE_COLORMIXING),
            ]
        }
        Protocol::G600 => vec![
            ModeInfo::new("Direct", G600_MODE_DIRECT).with_per_led_colors(),
            ModeInfo::new("Breathing", G600_MODE_BREATHING)
                .with_per_led_colors()
                .with_speed(G600_SPEED_SLOWEST, G600_SPEED_FASTEST, G600_SPEED_NORMAL),
            ModeInfo::new("Spectrum Cycle", G600_MODE_CYCLE).with_speed(
                G600_SPEED_SLOWEST,
                G600_SPEED_FASTEST,
                G600_SPEED_NORMAL,
            ),
        ],
        Protocol::G933 => vec![
            ModeInfo::new("Off", G933_MODE_OFF),
            ModeInfo::new("Direct", G933_MODE_DIRECT).with_per_led_colors(),
        ],
        // OpenRGB also flags MODE_FLAG_MANUAL_SAVE (`Save()`), never used here
        Protocol::X56 => vec![ModeInfo::new("Direct", 0)
            .with_per_led_colors()
            .with_brightness(0, X56_BRIGHTNESS_MAX, X56_BRIGHTNESS_MAX)],
    }
}

/// OpenRGB multiplies the speed by 100 into an `unsigned short`.
fn speed_word(speed: u32) -> [u8; 2] {
    (speed.wrapping_mul(100) as u16).to_be_bytes()
}

/// G213 `SendMode` on the keyboard zone (0): feature 0x0C function 0x3C.
pub fn g213_mode(mode: u8, speed: u32, direction: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..9].copy_from_slice(&[
        0x11, 0xFF, 0x0C, 0x3C, 0x00, mode, color.r, color.g, color.b,
    ]);
    let [high, low] = speed_word(speed);

    match u32::from(mode) {
        G213_MODE_BREATHING => {
            report[0x09] = high;
            report[0x0A] = low;
            report[0x0C] = 0x64;
        }
        G213_MODE_CYCLE => {
            report[0x0B] = high;
            report[0x0C] = low;
            report[0x0D] = 0x64;
        }
        G213_MODE_WAVE => {
            report[0x0B] = high;
            report[0x0C] = low;
            report[0x0D] = direction;
            report[0x0F] = high;
        }
        _ => {}
    }

    report
}

/// G213 wave direction (`LOGITECH_G213_WAVE_MODE_*`).
fn g213_direction(direction: Direction) -> u8 {
    match direction {
        Direction::Left => 0x06,
        Direction::Right => 0x01,
        Direction::Up => 0x08,
        Direction::Down => 0x03,
        _ => 0x00,
    }
}

/// G Lightsync `UpdateMouseLED`: SetEffect on feature 0x0E for one zone.
pub fn glightsync_effect(
    function: u8,
    zone: u8,
    mode: u8,
    speed: u32,
    brightness: u8,
    color: Rgb,
) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..9].copy_from_slice(&[
        0x11, 0xFF, 0x0E, function, zone, mode, color.r, color.g, color.b,
    ]);
    let [high, low] = speed_word(speed);

    match u32::from(mode) {
        GLIGHTSYNC_MODE_STATIC => report[0x09] = 0x02,
        GLIGHTSYNC_MODE_CYCLE => {
            report[0x0B] = high;
            report[0x0C] = low;
            report[0x0D] = brightness;
        }
        GLIGHTSYNC_MODE_BREATHING => {
            report[0x09] = high;
            report[0x0A] = low;
            report[0x0C] = brightness;
        }
        _ => {}
    }

    report
}

/// G203 Lightsync `SetMode`: SetEffect on feature 0x0E (0x8071), with the
/// persistence byte 16 at 0 (OpenRGB: 1). `brightness` is 0..=20.
pub fn g203l_mode(mode: u8, speed: u32, brightness: u32, right: bool, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..9].copy_from_slice(&[
        0x11, 0xFF, 0x0E, 0x10, 0x00, mode, color.r, color.g, color.b,
    ]);
    let level = match (brightness as u8).wrapping_mul(5) {
        0 => 1,
        level => level,
    };
    let [high, low] = (speed as u16).to_be_bytes();

    match u32::from(mode) {
        G203L_MODE_STATIC => report[0x09] = 0x02,
        G203L_MODE_CYCLE => {
            report[0x0B] = high;
            report[0x0C] = low;
            report[0x0D] = level;
        }
        G203L_MODE_BREATHING => {
            report[0x09] = high;
            report[0x0A] = low;
            report[0x0C] = level;
        }
        G203L_MODE_WAVE => {
            report[0x0C] = low;
            // 0x01: left to right, 0x06: right to left
            report[0x0D] = if right { 0x01 } else { 0x06 };
            report[0x0E] = level;
            report[0x0F] = high;
        }
        G203L_MODE_COLORMIXING => {
            report[0x0C] = low;
            report[0x0D] = high;
            report[0x0E] = level;
        }
        _ => {}
    }

    report
}

/// G600 `SetMode`: feature report 0xF1 with mode and speed.
pub fn g600_mode(mode: u8, speed: u32, color: Rgb) -> [u8; 8] {
    [
        0xF1,
        color.r,
        color.g,
        color.b,
        mode,
        speed as u8,
        0x00,
        0x00,
    ]
}

/// G933 `SetOffMode`.
pub fn g933_off_mode(zone: u8) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..5].copy_from_slice(&[0x11, 0xFF, 0x04, 0x3F, zone]);
    report
}

/// G933 `SendHeadsetMode` in Off mode (no 0x02 parameter).
pub fn g933_off_color(zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..9].copy_from_slice(&[
        0x11, 0xFF, 0x04, 0x3A, zone, 0x00, color.r, color.g, color.b,
    ]);
    report
}

/// The mode colour OpenRGB reads from `colors[0]`, black when there is
/// none.
fn first_mode_color(settings: &ModeSettings) -> Rgb {
    if settings.color_mode == ColorMode::ModeSpecific {
        settings.colors.first().copied().unwrap_or(Rgb::BLACK)
    } else {
        Rgb::BLACK
    }
}

pub struct LegacyDevice<L: Link> {
    info: DeviceInfo,
    link: L,
    protocol: Protocol,
}

impl<L: Link> LegacyDevice<L> {
    pub fn new(info: DeviceInfo, link: L, protocol: Protocol) -> LegacyDevice<L> {
        LegacyDevice {
            info,
            link,
            protocol,
        }
    }

    fn write(&mut self, report: &[u8], timeout: Duration) -> Result<(), Error> {
        write_and_read(&mut self.link, report, timeout)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }

    /// G933 `fail_retry_write`: up to three attempts, 1 ms before each.
    fn write_retry(&mut self, report: &[u8]) -> Result<(), Error> {
        let mut last = None;

        for _ in 0..3 {
            thread::sleep(Duration::from_millis(1));

            match self.link.write_report(report) {
                Ok(20) => {
                    thread::sleep(Duration::from_millis(1));
                    let mut buffer = [0u8; 20];
                    let _ = self.link.read_report(&mut buffer, G933_READ_TIMEOUT);
                    return Ok(());
                }
                Ok(_) => {}
                Err(err) => last = Some(err),
            }

            thread::sleep(Duration::from_millis(10));
        }

        Err(match last {
            Some(err) => Error::io(format!("writing to {}", self.info.name), err),
            None => Error::protocol(format!("short write to {}", self.info.name)),
        })
    }

    fn feature(&mut self, report: &[u8]) -> Result<(), Error> {
        self.link
            .send_feature(report)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }
}

impl<L: Link> Device for LegacyDevice<L> {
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

        match self.protocol {
            Protocol::G213 => {
                for (zone, &color) in (1u8..).zip(colors) {
                    self.write(&g213_direct(zone, color), READ_TIMEOUT)?;
                }
            }
            Protocol::GLightsync { function, .. } => {
                self.write(&glightsync_direct_mode(), READ_TIMEOUT)?;

                for (zone, &color) in (0u8..).zip(colors) {
                    self.write(&glightsync_static(function, zone, color), READ_TIMEOUT)?;
                }
            }
            Protocol::G203L => {
                let frame = [colors[0], colors[1], colors[2]];
                self.write(&g203l_software_control(), G203L_READ_TIMEOUT)?;

                // OpenRGB sends the frame twice ("workaround for colour lag")
                for _ in 0..2 {
                    self.write(&g203l_frame(&frame), G203L_READ_TIMEOUT)?;
                    self.write(&g203l_apply(), G203L_READ_TIMEOUT)?;
                }
            }
            Protocol::G600 => self.feature(&g600_direct(colors[0]))?,
            Protocol::G933 => {
                for (zone, &color) in (0u8..).zip(colors) {
                    self.write_retry(&g933_direct_mode(zone))?;
                    self.write_retry(&g933_color(zone, color))?;
                }
            }
            Protocol::X56 => {
                for report in x56_reports(colors[0]) {
                    self.feature(&report)?;
                }
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        legacy_modes(self.protocol)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.modes().get(index).cloned().ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;

        if mode.name == "Direct" && self.protocol != Protocol::X56 {
            return self.set_colors(colors);
        }

        let per_led = settings.color_mode == ColorMode::PerLed;

        if per_led && colors.len() != self.info.led_count() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        // The colour of LED `index` when the mode shows per-LED colours
        let led_color = |index: usize| {
            if per_led {
                colors[index]
            } else {
                Rgb::BLACK
            }
        };
        let value = mode.value as u8;

        match self.protocol {
            Protocol::G213 => {
                let report = g213_mode(
                    value,
                    settings.speed,
                    g213_direction(settings.direction),
                    first_mode_color(settings),
                );
                self.write(&report, READ_TIMEOUT)?;
            }
            Protocol::GLightsync { function, .. } => {
                // Software control stays claimed (OpenRGB releases it here)
                self.write(&glightsync_direct_mode(), READ_TIMEOUT)?;

                for zone in 0..self.info.led_count() {
                    let report = glightsync_effect(
                        function,
                        zone as u8,
                        value,
                        settings.speed,
                        settings.brightness as u8,
                        led_color(zone),
                    );
                    self.write(&report, READ_TIMEOUT)?;
                }
            }
            Protocol::G203L => {
                let report = g203l_mode(
                    value,
                    settings.speed,
                    settings.brightness,
                    mode.has(ModeFlags::DIRECTION_LR) && settings.direction != Direction::Left,
                    first_mode_color(settings),
                );
                self.write(&g203l_software_control(), G203L_READ_TIMEOUT)?;
                self.write(&report, G203L_READ_TIMEOUT)?;
            }
            Protocol::G600 => {
                self.feature(&g600_mode(value, settings.speed, led_color(0)))?;
            }
            Protocol::G933 => {
                for zone in 0..self.info.led_count() as u8 {
                    self.write_retry(&g933_off_mode(zone))?;
                }

                for zone in 0..self.info.led_count() {
                    self.write_retry(&g933_off_color(zone as u8, led_color(zone)))?;
                }
            }
            Protocol::X56 => {
                let reports = x56_reports_with_brightness(led_color(0), settings.brightness as u8);

                for report in reports {
                    self.feature(&report)?;
                }
            }
        }

        Ok(())
    }
}

/// One driver per family.
pub struct LegacyDriver {
    pub name: &'static str,
}

impl Driver for LegacyDriver {
    fn name(&self) -> &'static str {
        self.name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut found: Vec<(HidDeviceInfo, &'static Registration)> = Vec::new();

        for info in ctx.hid_devices() {
            if let Some(registration) = REGISTRATIONS
                .iter()
                .find(|registration| registration.driver == self.name && registration.matches(info))
            {
                found.push((info.clone(), registration));
            }
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, registration) in found {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let link = match node.open() {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let info = DeviceInfo {
                id: node.stable_id(),
                name: registration
                    .name
                    .strip_prefix("Logitech ")
                    .unwrap_or(registration.name)
                    .to_string(),
                vendor: "Logitech".to_string(),
                kind: registration.kind,
                location: node.location(),
                driver: self.name.to_string(),
                zones: zones(registration.protocol),
            };

            devices.push(Box::new(LegacyDevice::new(
                info,
                link,
                registration.protocol,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.name, controller, &hid::enumerate())
    }
}

fn import_with(
    driver: &str,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let registration = REGISTRATIONS.iter().find(|registration| {
        registration.driver == driver
            && registration.description == controller.description
            && registration.matches(node)
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let name = registration
        .name
        .strip_prefix("Logitech ")
        .unwrap_or(registration.name);

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

#[cfg(test)]
mod tests {
    use super::super::hidpp::fake::FakeLink;
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    fn node(vid: u16, pid: u16, interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: "ABC".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    fn registration_for(info: &HidDeviceInfo) -> Option<&'static Registration> {
        REGISTRATIONS
            .iter()
            .find(|registration| registration.matches(info))
    }

    #[test]
    fn matches_openrgb_registrations() {
        let g213 = node(
            LOGITECH_VID,
            0xC336,
            1,
            &[(0xFF43, 0x0602), (0xFF43, 0x0604)],
        );
        assert_eq!(registration_for(&g213).map(|r| r.driver), Some(DRIVER_G213));

        let g203 = node(LOGITECH_VID, 0xC084, 1, &[(0xFF00, 1), (0xFF00, 2)]);
        assert_eq!(registration_for(&g203).map(|r| r.protocol), Some(ONE_ZONE));

        let g203_one_usage = node(LOGITECH_VID, 0xC084, 1, &[(0xFF00, 1)]);
        assert!(registration_for(&g203_one_usage).is_none());

        let x56 = node(X56_VID, 0xA221, 2, &[(0xFF00, 3)]);
        assert_eq!(registration_for(&x56).map(|r| r.driver), Some(DRIVER_X56));

        let wrong_interface = node(LOGITECH_VID, 0x0A5B, 1, &[(0xFF43, 514)]);
        assert!(registration_for(&wrong_interface).is_none());
    }

    #[test]
    fn builds_reports() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        assert_eq!(
            g213_direct(3, color)[..10],
            [0x11, 0xFF, 0x0C, 0x3A, 3, 1, 0x11, 0x22, 0x33, 2]
        );
        assert_eq!(glightsync_static(0x3C, 0, color)[3], 0x3C);
        assert_eq!(g600_direct(color), [0xF1, 0x11, 0x22, 0x33, 0, 0, 0, 0]);

        let frame = g203l_frame(&[color, Rgb::BLACK, Rgb::WHITE]);
        assert_eq!(
            frame[4..16],
            [1, 0x11, 0x22, 0x33, 2, 0, 0, 0, 3, 255, 255, 255]
        );
        assert_eq!(frame[16], 0xFF);

        let [brightness, rgb] = x56_reports(color);
        assert_eq!(brightness[..4], [0x09, 0, 0x02, 0x64]);
        assert_eq!(rgb[..6], [0x09, 0, 0x03, 0x11, 0x22, 0x33]);
    }

    #[test]
    fn writes_g933_and_glightsync_frames() {
        let link = FakeLink::new(Box::new(|_| vec![vec![0x11; 20]]));
        let written = link.written.clone();
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "G933".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Headset,
            location: String::new(),
            driver: DRIVER_G933.to_string(),
            zones: zones(Protocol::G933),
        };
        let mut device = LegacyDevice::new(info, link, Protocol::G933);
        device.set_colors(&[Rgb::WHITE, Rgb::BLACK]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 4);
        assert_eq!(written[0][3], 0xCA);
        assert_eq!(written[3][..6], [0x11, 0xFF, 0x04, 0x3A, 1, 1]);

        let link = FakeLink::silent();
        let written = link.written.clone();
        let info = DeviceInfo {
            id: "y".to_string(),
            name: "G303".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Mouse,
            location: String::new(),
            driver: DRIVER_GLIGHTSYNC.to_string(),
            zones: zones(TWO_ZONES),
        };
        let mut device = LegacyDevice::new(info, link, TWO_ZONES);
        device.set_colors(&[Rgb::WHITE, Rgb::BLACK]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written[0], glightsync_direct_mode().to_vec());
        assert_eq!(written[2][4], 1);
    }

    fn device(protocol: Protocol, link: FakeLink) -> LegacyDevice<FakeLink> {
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "Test".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Mouse,
            location: String::new(),
            driver: String::new(),
            zones: zones(protocol),
        };
        LegacyDevice::new(info, link, protocol)
    }

    /// Runs mode `name` with `adjust` applied to its initial settings and
    /// returns the written reports and feature reports.
    fn run_mode(
        protocol: Protocol,
        name: &str,
        adjust: impl FnOnce(&mut ModeSettings),
        colors: &[Rgb],
    ) -> (Vec<Vec<u8>>, Vec<Vec<u8>>) {
        let link = FakeLink::silent();
        let written = link.written.clone();
        let features = link.features.clone();
        let mut device = device(protocol, link);
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).expect("mode");
        let mut settings = modes[index].defaults.clone();
        adjust(&mut settings);
        device.set_mode(index, &settings, colors).unwrap();

        let written = written.lock().unwrap().clone();
        let features = features.lock().unwrap().clone();
        (written, features)
    }

    #[test]
    fn mode_lists_are_consistent() {
        for protocol in [
            Protocol::G213,
            ONE_ZONE,
            TWO_ZONES,
            GPRO,
            Protocol::G203L,
            Protocol::G600,
            Protocol::G933,
            Protocol::X56,
        ] {
            let modes = legacy_modes(protocol);
            assert!(
                crate::mode::check_modes(&modes).is_empty(),
                "{protocol:?}: {:?}",
                crate::mode::check_modes(&modes)
            );
        }

        let names: Vec<String> = legacy_modes(Protocol::G213)
            .into_iter()
            .map(|mode| mode.name)
            .collect();
        assert_eq!(names, ["Direct", "Off", "Cycle", "Wave", "Breathing"]);
        assert_eq!(legacy_modes(Protocol::G203L).len(), 7);
        assert_eq!(legacy_modes(ONE_ZONE)[0].name, "Off");
    }

    #[test]
    fn g213_wave_and_breathing_packets() {
        let (written, _) = run_mode(
            Protocol::G213,
            "Wave",
            |settings| {
                settings.speed = 0x0A;
                settings.direction = Direction::Down;
            },
            &[],
        );
        // speed 10 * 100 = 1000 = 0x03E8, center to edge 0x03
        assert_eq!(
            written,
            vec![vec![
                0x11, 0xFF, 0x0C, 0x3C, 0x00, 0x04, 0, 0, 0, 0, 0, 0x03, 0xE8, 0x03, 0, 0x03, 0, 0,
                0, 0
            ]]
        );

        let red = Rgb::new(0xFF, 0x10, 0x20);
        let (written, _) = run_mode(
            Protocol::G213,
            "Breathing",
            |settings| settings.colors = vec![red],
            &[],
        );
        // speed 0x32 * 100 = 5000 = 0x1388
        assert_eq!(
            written[0][..13],
            [0x11, 0xFF, 0x0C, 0x3C, 0x00, 0x02, 0xFF, 0x10, 0x20, 0x13, 0x88, 0, 0x64]
        );
    }

    #[test]
    fn glightsync_breathing_keeps_software_control() {
        let blue = Rgb::new(0, 0, 0xFF);
        let (written, _) = run_mode(
            TWO_ZONES,
            "Breathing",
            |settings| settings.brightness = 40,
            &[blue, Rgb::WHITE],
        );

        assert_eq!(written.len(), 3);
        assert_eq!(written[0], glightsync_direct_mode().to_vec());
        assert_eq!(
            written[1][..13],
            [0x11, 0xFF, 0x0E, 0x3A, 0, 0x03, 0, 0, 0xFF, 0x13, 0x88, 0, 40]
        );
        assert_eq!(written[2][4..9], [1, 0x03, 0xFF, 0xFF, 0xFF]);

        let (written, _) = run_mode(GPRO, "Spectrum Cycle", |_| {}, &[Rgb::WHITE]);
        // No per-LED colours: black; speed 0x1388, brightness 100
        assert_eq!(
            written[1][..14],
            [0x11, 0xFF, 0x0E, 0x3C, 0, 0x02, 0, 0, 0, 0, 0, 0x13, 0x88, 100]
        );
    }

    #[test]
    fn g203l_packets_are_volatile() {
        let (written, _) = run_mode(
            Protocol::G203L,
            "Wave",
            |settings| {
                settings.speed = 0x1234;
                settings.brightness = 10;
                settings.direction = Direction::Right;
            },
            &[],
        );

        assert_eq!(written[0], g203l_software_control().to_vec());
        assert_eq!(
            written[1],
            vec![
                0x11, 0xFF, 0x0E, 0x10, 0x00, 0x03, 0, 0, 0, 0, 0, 0, 0x34, 0x01, 50, 0x12, 0x00,
                0, 0, 0
            ]
        );

        let green = Rgb::new(0, 0xFF, 0);
        let (written, _) = run_mode(
            Protocol::G203L,
            "Breathing",
            |settings| {
                settings.colors = vec![green];
                settings.brightness = 0;
            },
            &[],
        );
        // Speed 0x03E8, brightness 0 is sent as 1, persistence byte 0
        assert_eq!(
            written[1][..13],
            [0x11, 0xFF, 0x0E, 0x10, 0x00, 0x04, 0, 0xFF, 0, 0x03, 0xE8, 0, 1]
        );
        assert_eq!(written[1][16], 0x00);
    }

    #[test]
    fn g600_g933_and_x56_mode_packets() {
        let color = Rgb::new(1, 2, 3);
        let (_, features) = run_mode(Protocol::G600, "Breathing", |_| {}, &[color]);
        assert_eq!(features, vec![vec![0xF1, 1, 2, 3, 0x01, 0x03, 0, 0]]);

        let (written, _) = run_mode(Protocol::G933, "Off", |_| {}, &[color, color]);
        assert_eq!(written.len(), 4);
        assert_eq!(written[0][..5], [0x11, 0xFF, 0x04, 0x3F, 0]);
        assert_eq!(written[1][..5], [0x11, 0xFF, 0x04, 0x3F, 1]);
        assert_eq!(written[3][..10], [0x11, 0xFF, 0x04, 0x3A, 1, 0, 0, 0, 0, 0]);

        let (_, features) = run_mode(
            Protocol::X56,
            "Direct",
            |settings| settings.brightness = 0x20,
            &[color],
        );
        assert_eq!(features[0][..4], [0x09, 0, 0x02, 0x20]);
        assert_eq!(features[1][..6], [0x09, 0, 0x03, 1, 2, 3]);
    }

    /// The reports and feature reports `set_colors(colors)` writes, after
    /// mode `name` when there is one.
    fn colors_after(
        protocol: Protocol,
        name: Option<&str>,
        colors: &[Rgb],
    ) -> (Vec<Vec<u8>>, Vec<Vec<u8>>) {
        let link = FakeLink::silent();
        let written = link.written.clone();
        let features = link.features.clone();
        let mut device = device(protocol, link);

        if let Some(name) = name {
            let modes = device.modes();
            let index = crate::mode::find_mode(&modes, name).expect("mode");
            let settings = modes[index].defaults.clone();
            device.set_mode(index, &settings, colors).unwrap();
            written.lock().unwrap().clear();
            features.lock().unwrap().clear();
        }

        device.set_colors(colors).unwrap();
        let written = written.lock().unwrap().clone();
        let features = features.lock().unwrap().clone();
        (written, features)
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for protocol in [
            Protocol::G213,
            ONE_ZONE,
            TWO_ZONES,
            GPRO,
            Protocol::G203L,
            Protocol::G600,
            Protocol::G933,
        ] {
            let colors: Vec<Rgb> = (0..device(protocol, FakeLink::silent()).info.led_count())
                .map(|led| Rgb::new(led as u8 + 1, 0x20, 0x30))
                .collect();
            let expected = colors_after(protocol, None, &colors);

            for mode in legacy_modes(protocol) {
                if mode.name == "Direct" {
                    continue;
                }

                let after = colors_after(protocol, Some(&mode.name), &colors);
                assert_eq!(after, expected, "{protocol:?} {}", mode.name);
            }
        }

        // The colour paths' own mode switches come first
        let color = Rgb::new(1, 2, 3);
        let (written, _) = colors_after(TWO_ZONES, Some("Breathing"), &[color, color]);
        assert_eq!(written[0], glightsync_direct_mode().to_vec());
        assert_eq!(written[1], glightsync_static(0x3A, 0, color).to_vec());
        let (written, _) = colors_after(Protocol::G203L, Some("Cycle"), &[color; 3]);
        assert_eq!(written[0], g203l_software_control().to_vec());
        assert_eq!(written[1], g203l_frame(&[color; 3]).to_vec());
        let (_, features) = colors_after(Protocol::G600, Some("Spectrum Cycle"), &[color]);
        assert_eq!(features, vec![g600_direct(color).to_vec()]);
        let (written, _) = colors_after(Protocol::G933, Some("Off"), &[color, color]);
        assert_eq!(written[0], g933_direct_mode(0).to_vec());
        assert_eq!(written[1], g933_color(0, color).to_vec());
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let (written, _) = run_mode(Protocol::G213, "Direct", |_| {}, &[Rgb::WHITE; 5]);
        assert_eq!(written.len(), 5);
        assert_eq!(written[4], g213_direct(5, Rgb::WHITE).to_vec());
    }

    #[test]
    fn imports_by_description_and_node() {
        let nodes = vec![node(LOGITECH_VID, 0xC336, 1, &[(0xFF43, 0x0602)])];
        let controller = OpenRgbController {
            name: "Logitech G213".to_string(),
            vendor: "Logitech".to_string(),
            description: "Logitech G213 Keyboard Device".to_string(),
            version: String::new(),
            serial: String::new(),
            location: "HID: /dev/hidraw4".to_string(),
            device_type: 0,
            active_mode: None,
            modes: Vec::new(),
            zones: Vec::new(),
            colors: vec![Rgb::WHITE; 5],
        };

        let config = import_with(DRIVER_G213, &controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:046d:c336:ABC");
        assert_eq!(config.name, "G213");
        assert!(import_with(DRIVER_G600, &controller, &nodes).is_none());
    }
}
