// SPDX-License-Identifier: GPL-2.0-only
//
//! This file ports OpenRGB's `LianLiUniHubSLController`, which is
//! GPL-2.0-only, so the whole file is GPL-2.0-only.
//!
//! The Uni Hubs with a HID protocol (report id 0xE0): SL (0cf2:a100,
//! `LianLiUniHubSLController`), AL with firmware v1.7 (0cf2:a101,
//! `LianLiUniHubALController`), SL V2 / AL V2 / SL V2 v0.5 (0cf2:a103,
//! a104, a105, `LianLiUniHubSLV2Controller`) and SL Infinity (0cf2:a102,
//! `LianLiUniHubSLInfinityController`). All colours are in R, B, G order.
//!
//! Modes (OpenRGB's lists: SL 16, AL 19, SL V2 and SL Infinity 18 each):
//!
//! - SL: `UpdateMode()` with every mode, including the merged ones (only
//!   channel 1 gets colours and mode then). OpenRGB's "Custom" mode sends
//!   nothing; here it is the "Static" path with its brightness, which is
//!   what [`Device::set_colors`] sends at the default brightness.
//! - AL, SL V2, SL Infinity: "Custom" is `DeviceUpdateLEDs()`
//!   (`SetChannelLEDs()` scaled by brightness / 50, = `set_colors` at the
//!   default brightness); every other mode is `SetChannelMode()` per
//!   channel, stopping at the first channel without LEDs like OpenRGB.
//! - Mode colours OpenRGB indexes beyond the ones given (AL "Static Color"
//!   and "Breathing" read four) are sent black. The AL "Contest" mode
//!   allows two colours but OpenRGB starts it with three black ones; here
//!   it starts with two (the bytes are the same).

use super::uni_hub_usb::{detect_al10, limit_white, UNI_HUB_AL_NAME, UNI_HUB_AL_PID};
use super::{
    channel_zones, import_hid, is_hub_interface, open_hid, resize, scale, write_reports,
    zone_colors, ENE_VID, PACKET_PAUSE, VENDOR,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const REPORT_ID: u8 = 0xE0;

const SL_PID: u16 = 0xA100;
const SL_INFINITY_PID: u16 = 0xA102;
const SL_NAME: &str = "Lian Li Uni Hub - SL";
const SL_INFINITY_NAME: &str = "Lian Li Uni Hub - SL Infinity";
/// The SL V2 registrations: product id and OpenRGB detector name.
const SL_V2_MODELS: [(u16, &str); 3] = [
    (0xA103, "Lian Li Uni Hub - SL V2"),
    (0xA104, "Lian Li Uni Hub - AL V2"),
    (0xA105, "Lian Li Uni Hub - SL V2 v0.5"),
];

/// Static colour effect, slowest speed, left-to-right, full brightness:
/// what every `SetChannelLEDs()` commits.
const EFFECT_STATIC: u8 = 0x01;
const SPEED_000: u8 = 0x02;
const DIRECTION_LTR: u8 = 0x00;
const BRIGHTNESS_100: u8 = 0x00;

/// The text after the last `-` of the product string (the whole string
/// without one), like OpenRGB's `substr(find_last_of('-') + 1)`.
fn product_suffix(product: &str) -> &str {
    product.rsplit('-').next().unwrap_or(product)
}

/// OpenRGB `LianLiUniHubSLController::ReadVersion()`: `LianLi-UNI FAN-SL-v1.8`
/// -> `v1.8`, trailing spaces removed.
fn sl_version(product: &str) -> &str {
    product_suffix(product).trim_end_matches(' ')
}

/// OpenRGB `GetFirmwareVersionString()` of the AL and SL V2 controllers:
/// four characters after the last `-`.
fn firmware_version(product: &str) -> String {
    product_suffix(product).chars().take(4).collect()
}

// ----------------------------------------------------------------------
// Uni Hub SL (firmware v1.8)
// ----------------------------------------------------------------------

const SL_CHANNELS: usize = 4;
const SL_MAX_FANS: usize = 4;
const SL_LEDS_PER_FAN: usize = 16;
/// `UNIHUB_SL_LED_SPEED_000`: OpenRGB's "Static" mode keeps speed 0.
const SL_SPEED_000: u8 = 0x02;
/// `ConvertBrightness(4)`, the default brightness.
const SL_BRIGHTNESS_100: u8 = 0x00;
const SL_BRIGHTNESS_MAX: u32 = 4;
/// `ConvertSpeed`: 0 -> `UNIHUB_SL_LED_SPEED_000` ... 4 -> `_100`.
const SL_SPEEDS: [u8; 5] = [0x02, 0x01, 0x00, 0xFF, 0xFE];
/// `ConvertBrightness`: 0 -> `UNIHUB_SL_LED_BRIGHTNESS_000` ... 4.
const SL_BRIGHTNESSES: [u8; 5] = [0x08, 0x03, 0x02, 0x01, 0x00];
const SL_DIRECTION_RTL: u8 = 0x01;

const SL_MODE_RAINBOW: u8 = 0x05;
const SL_MODE_RAINBOW_MORPH: u8 = 0x04;
const SL_MODE_BREATHING: u8 = 0x02;
const SL_MODE_COLOR_CYCLE: u8 = 0x23;
const SL_MODE_RUNWAY: u8 = 0x1C;
const SL_MODE_STAGGERED: u8 = 0x18;
const SL_MODE_TIDE: u8 = 0x1A;
const SL_MODE_METEOR: u8 = 0x24;
const SL_MODE_MIXING: u8 = 0x1E;
const SL_MODE_STACK: u8 = 0x20;
const SL_MODE_STACK_MULTI_COLOR: u8 = 0x21;
const SL_MODE_NEON: u8 = 0x22;

/// The modes `RGBController_LianLiUniHubSL` pushes, in its order, with
/// its default mode colours (red, green, blue, white, up to `colors_max`).
fn sl_modes() -> Vec<ModeInfo> {
    const DEFAULT_COLORS: [Rgb; 4] = [
        Rgb::new(255, 0, 0),
        Rgb::new(0, 255, 0),
        Rgb::new(0, 0, 255),
        Rgb::new(255, 255, 255),
    ];
    let brightness = |mode: ModeInfo| mode.with_brightness(0, SL_BRIGHTNESS_MAX, SL_BRIGHTNESS_MAX);
    let effect = |name: &str, value: u8| {
        brightness(ModeInfo::new(name, u32::from(value))).with_speed(0, 4, 0)
    };
    let lr = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    let colored = |mode: ModeInfo, count: usize| {
        mode.with_mode_colors(count, count, &DEFAULT_COLORS[..count])
    };
    let static_value = u32::from(EFFECT_STATIC);

    vec![
        brightness(ModeInfo::new("Custom", static_value)).with_per_led_colors(),
        lr(effect("Rainbow", SL_MODE_RAINBOW)),
        lr(effect("Rainbow Morph", SL_MODE_RAINBOW_MORPH)),
        brightness(ModeInfo::new("Static", static_value)).with_per_led_colors(),
        effect("Breathing", SL_MODE_BREATHING).with_per_led_colors(),
        colored(lr(effect("Color Cycle", SL_MODE_COLOR_CYCLE)), 3),
        colored(effect("Runway", SL_MODE_RUNWAY), 2),
        colored(effect("Runway Merged", SL_MODE_RUNWAY), 2),
        colored(effect("Staggered", SL_MODE_STAGGERED), 2),
        colored(effect("Tide", SL_MODE_TIDE), 2),
        colored(lr(effect("Meteor", SL_MODE_METEOR)), 2),
        colored(lr(effect("Meteor Merged", SL_MODE_METEOR)), 2),
        colored(effect("Mixing", SL_MODE_MIXING), 2),
        colored(lr(effect("Stack", SL_MODE_STACK)), 1),
        lr(effect("Stack Multi Color", SL_MODE_STACK_MULTI_COLOR)),
        effect("Neon", SL_MODE_NEON),
    ]
}

/// How `UpdateMode()` fills a channel's 64-LED colour buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SlFill {
    /// `FillStaticColorBuffer()`: one colour per fan (16 LEDs).
    PerFan,
    /// `FillDynamicColorBuffer()`: the colours on the first LEDs.
    FirstLeds,
    /// No colours.
    Nothing,
}

/// One `LianLiUniHubSLController::UpdateMode()`.
#[derive(Clone, Debug, PartialEq)]
struct SlUpdate {
    effect: u8,
    speed: u8,
    direction: u8,
    brightness: u8,
    /// `brightness / brightness_max`.
    scale: f32,
    merged: bool,
    /// The per-LED colours (one per fan and channel) instead of `colors`.
    per_led: bool,
    fill: SlFill,
    colors: Vec<Rgb>,
}

impl SlUpdate {
    /// What `set_colors` sends: the "Static" mode at full brightness.
    fn static_colors() -> SlUpdate {
        SlUpdate {
            effect: EFFECT_STATIC,
            speed: SL_SPEED_000,
            direction: DIRECTION_LTR,
            brightness: SL_BRIGHTNESS_100,
            scale: 1.0,
            merged: false,
            per_led: true,
            fill: SlFill::PerFan,
            colors: Vec::new(),
        }
    }

    fn from_settings(mode: &ModeInfo, settings: &ModeSettings) -> SlUpdate {
        let effect = mode.value as u8;
        let fill = match effect {
            EFFECT_STATIC | SL_MODE_BREATHING => SlFill::PerFan,
            SL_MODE_COLOR_CYCLE | SL_MODE_RUNWAY | SL_MODE_STAGGERED | SL_MODE_TIDE
            | SL_MODE_METEOR | SL_MODE_MIXING | SL_MODE_STACK => SlFill::FirstLeds,
            _ => SlFill::Nothing,
        };

        SlUpdate {
            effect,
            speed: SL_SPEEDS
                .get(settings.speed as usize)
                .copied()
                .unwrap_or(SL_SPEEDS[2]),
            direction: if settings.direction == Direction::Right {
                SL_DIRECTION_RTL
            } else {
                DIRECTION_LTR
            },
            brightness: SL_BRIGHTNESSES
                .get(settings.brightness as usize)
                .copied()
                .unwrap_or(SL_BRIGHTNESS_100),
            scale: settings.brightness as f32 / mode.brightness_max as f32,
            merged: mode.name.contains("Merged"),
            per_led: settings.color_mode == ColorMode::PerLed,
            fill,
            colors: settings.colors.clone(),
        }
    }
}

fn short_report(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; 11];
    report[0] = REPORT_ID;
    report[1] = command;
    report[2..2 + payload.len()].copy_from_slice(payload);
    report
}

/// A channel's colour buffer: `colors` scaled, one per fan or on the first
/// LEDs, at most four.
fn sl_color_buffer(colors: &[Rgb], fill: SlFill, factor: f32) -> Vec<u8> {
    let mut buffer = vec![0u8; SL_MAX_FANS * SL_LEDS_PER_FAN * 3];
    let leds_per_color = match fill {
        SlFill::PerFan => SL_LEDS_PER_FAN,
        SlFill::FirstLeds => 1,
        SlFill::Nothing => return buffer,
    };

    for (index, color) in colors.iter().take(SL_MAX_FANS).enumerate() {
        let bytes = [
            scale(color.r, factor),
            scale(color.b, factor),
            scale(color.g, factor),
        ];
        let start = index * leds_per_color * 3;
        for led in buffer[start..start + leds_per_color * 3]
            .as_chunks_mut::<3>()
            .0
        {
            *led = bytes;
        }
    }

    buffer
}

/// OpenRGB `LianLiUniHubSLController::UpdateMode()`: activate every channel
/// with its fan count, merge on or off, then colours and mode per channel
/// (in merged mode only the first channel, except for per-LED colours).
fn sl_update_reports(channels: &[Vec<Rgb>], update: &SlUpdate) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    for channel in 0..SL_CHANNELS {
        let fans = channels.get(channel).map_or(0, Vec::len).min(SL_MAX_FANS);
        reports.push(short_report(
            0x10,
            &[0x32, 0x10 * channel as u8 + fans as u8],
        ));
    }

    if update.merged {
        reports.push(short_report(0x10, &[0x33, 0x00, 0x01, 0x02, 0x03, 0x08]));
    } else {
        reports.push(short_report(0x10, &[0x34]));
    }

    for channel in 0..SL_CHANNELS {
        let colors = if update.per_led {
            sl_color_buffer(
                channels.get(channel).map_or(&[][..], Vec::as_slice),
                SlFill::PerFan,
                update.scale,
            )
        } else if update.merged && channel > 0 {
            continue;
        } else {
            sl_color_buffer(&update.colors, update.fill, update.scale)
        };

        let mut report = vec![REPORT_ID, 0x30 + channel as u8];
        report.extend_from_slice(&colors);
        reports.push(report);
        reports.push(short_report(
            0x10 + channel as u8,
            &[
                update.effect,
                update.speed,
                update.direction,
                update.brightness,
            ],
        ));
    }

    reports
}

/// OpenRGB `LianLiUniHubSLController::UpdateMode()` with the "Static" mode:
/// each zone LED is one fan whose colour fills its 16 LEDs.
pub(super) fn sl_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    sl_update_reports(channels, &SlUpdate::static_colors())
}

// ----------------------------------------------------------------------
// Uni Hub AL (firmware v1.7)
// ----------------------------------------------------------------------

const AL_CHANNELS: usize = 4;
const AL_MAX_LEDS: usize = 80;
const AL_LEDS_PER_FAN: usize = 20;
const AL_FAN_LEDS: usize = 8;
const AL_EDGE_LEDS: usize = 12;
/// OpenRGB "Custom" mode: brightness 37 of 50.
const AL_CUSTOM_BRIGHTNESS: u32 = 37;
/// `brightness_max` of the "Custom" modes of AL, SL V2 and SL Infinity.
const CUSTOM_BRIGHTNESS_MAX: u32 = 50;

const AL_MODE_RAINBOW: u8 = 0x28;
const AL_MODE_RAINBOW_MORPH: u8 = 0x35;
const AL_MODE_BREATHING: u8 = 0x02;
const AL_MODE_TAICHI: u8 = 0x2C;
const AL_MODE_COLOR_CYCLE: u8 = 0x2B;
const AL_MODE_RUNWAY: u8 = 0x1A;
const AL_MODE_METEOR: u8 = 0x19;
const AL_MODE_WARNING: u8 = 0x2D;
const AL_MODE_VOICE: u8 = 0x2E;
const AL_MODE_SPINNING_TEACUP: u8 = 0x38;
const AL_MODE_TORNADO: u8 = 0x36;
const AL_MODE_MIXING: u8 = 0x2F;
const AL_MODE_STACK: u8 = 0x30;
const AL_MODE_STAGGERED: u8 = 0x37;
const AL_MODE_TIDE: u8 = 0x31;
const AL_MODE_SCAN: u8 = 0x32;
const AL_MODE_CONTEST: u8 = 0x33;

/// `speed_code` of AL, SL V2 and SL Infinity: 0 (slowest) ... 4.
const SPEED_CODES: [u8; 5] = [0x02, 0x01, 0x00, 0xFF, 0xFE];
/// `brightness_code` of AL, SL V2 and SL Infinity: 0 (off) ... 4.
const BRIGHTNESS_CODES: [u8; 5] = [0x08, 0x03, 0x02, 0x01, 0x00];

/// "Custom" (per-LED colours, brightness 0-50) of AL, SL V2 and SL
/// Infinity.
fn custom_mode(brightness: u32) -> ModeInfo {
    ModeInfo::new("Custom", u32::from(EFFECT_STATIC))
        .with_brightness(0, CUSTOM_BRIGHTNESS_MAX, brightness)
        .with_per_led_colors()
}

/// An effect of AL, SL V2 or SL Infinity: speed and brightness 0-4 with
/// these initial values.
fn hub_effect(name: &str, value: u8, speed: u32, brightness: u32) -> ModeInfo {
    ModeInfo::new(name, u32::from(value))
        .with_speed(0, 4, speed)
        .with_brightness(0, 4, brightness)
}

fn left_right(mode: ModeInfo) -> ModeInfo {
    mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
}

/// `count` black mode colours, none required.
fn black_colors(mode: ModeInfo, count: usize) -> ModeInfo {
    mode.with_mode_colors(0, count, &vec![Rgb::BLACK; count])
}

/// The modes `RGBController_LianLiUniHubAL` pushes, in its order.
fn al_modes() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| hub_effect(name, value, 3, 3);

    vec![
        custom_mode(AL_CUSTOM_BRIGHTNESS),
        left_right(effect("Rainbow Wave", AL_MODE_RAINBOW)),
        effect("Rainbow Morph", AL_MODE_RAINBOW_MORPH),
        black_colors(
            ModeInfo::new("Static Color", u32::from(EFFECT_STATIC)).with_brightness(0, 4, 3),
            4,
        ),
        black_colors(effect("Breathing", AL_MODE_BREATHING), 4),
        black_colors(left_right(effect("Taichi", AL_MODE_TAICHI)), 2),
        black_colors(left_right(effect("ColorCycle", AL_MODE_COLOR_CYCLE)), 4),
        black_colors(effect("Runway", AL_MODE_RUNWAY), 2),
        black_colors(left_right(effect("Meteor", AL_MODE_METEOR)), 4),
        black_colors(effect("Warning", AL_MODE_WARNING), 4),
        black_colors(left_right(effect("Voice", AL_MODE_VOICE)), 4),
        black_colors(
            left_right(effect("SpinningTeacup", AL_MODE_SPINNING_TEACUP)),
            4,
        ),
        black_colors(left_right(effect("Tornado", AL_MODE_TORNADO)), 4),
        black_colors(effect("Mixing", AL_MODE_MIXING), 2),
        black_colors(left_right(effect("Stack", AL_MODE_STACK)), 2),
        black_colors(effect("Staggered", AL_MODE_STAGGERED), 4),
        black_colors(effect("Tide", AL_MODE_TIDE), 4),
        black_colors(effect("Scan", AL_MODE_SCAN), 2),
        black_colors(left_right(effect("Contest", AL_MODE_CONTEST)), 2),
    ]
}

/// `brightness / brightness_max` of a "Custom" mode.
fn custom_factor(brightness: u32) -> f32 {
    brightness as f32 / CUSTOM_BRIGHTNESS_MAX as f32
}

/// The commit of OpenRGB's effect parameters: `speed_code[speed]`, the raw
/// direction (left 0, right 1) and `brightness_code[brightness]`.
fn effect_bytes(settings: &ModeSettings) -> [u8; 3] {
    let index = |value: u32| (value as usize).min(4);
    [
        SPEED_CODES[index(settings.speed)],
        settings.direction.openrgb_value() as u8,
        BRIGHTNESS_CODES[index(settings.brightness)],
    ]
}

fn al_start(channel: usize, fans: usize) -> Vec<u8> {
    let mut report = vec![0u8; 65];
    report[..5].copy_from_slice(&[REPORT_ID, 0x10, 0x40, channel as u8 + 1, fans as u8]);
    report
}

fn al_colors(channel: usize, part: u8, data: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; 146];
    report[0] = REPORT_ID;
    report[1] = 0x30 + part + channel as u8 * 2;
    report[2..2 + data.len()].copy_from_slice(data);
    report
}

fn al_commit(channel: usize, part: u8, effect: u8, bytes: [u8; 3]) -> Vec<u8> {
    let mut report = vec![0u8; 65];
    report[..6].copy_from_slice(&[
        REPORT_ID,
        0x10 + part + channel as u8 * 2,
        effect,
        bytes[0],
        bytes[1],
        bytes[2],
    ]);
    report
}

/// What `SetChannelLEDs()` commits: static colour, slowest, left to
/// right, full brightness.
const STATIC_COMMIT: [u8; 3] = [SPEED_000, DIRECTION_LTR, BRIGHTNESS_100];

/// OpenRGB `LianLiUniHubALController::SetChannelLEDs()` for one channel in
/// use: fan ring (8 LEDs per fan) and edge (12 LEDs per fan) separately.
fn al_channel_reports(channel: usize, leds: &[Rgb], factor: f32) -> Vec<Vec<u8>> {
    let leds = &leds[..leds.len().min(AL_MAX_LEDS)];
    if leds.is_empty() {
        return Vec::new();
    }

    let fans = (leds.len() - 1) / AL_LEDS_PER_FAN + 1;
    let mut fan_data = [0u8; 4 * AL_FAN_LEDS * 3];
    let mut edge_data = [0u8; 4 * AL_EDGE_LEDS * 3];

    for (index, &color) in leds.iter().enumerate() {
        let fan = index / AL_LEDS_PER_FAN;
        let position = index % AL_LEDS_PER_FAN;
        let color = limit_white(color);
        let bytes = [
            scale(color.r, factor),
            scale(color.b, factor),
            scale(color.g, factor),
        ];

        if position < AL_FAN_LEDS {
            let offset = (position + fan * AL_FAN_LEDS) * 3;
            fan_data[offset..offset + 3].copy_from_slice(&bytes);
        } else {
            let offset = (position - AL_FAN_LEDS + fan * AL_EDGE_LEDS) * 3;
            edge_data[offset..offset + 3].copy_from_slice(&bytes);
        }
    }

    vec![
        al_start(channel, fans),
        al_colors(channel, 0, &fan_data[..fans * AL_FAN_LEDS * 3]),
        al_commit(channel, 0, EFFECT_STATIC, STATIC_COMMIT),
        al_start(channel, fans),
        al_colors(channel, 1, &edge_data[..fans * AL_EDGE_LEDS * 3]),
        al_commit(channel, 1, EFFECT_STATIC, STATIC_COMMIT),
    ]
}

/// `DeviceUpdateLEDs()` in "Custom" mode with brightness `factor`.
fn al_custom_reports(channels: &[Vec<Rgb>], factor: f32) -> Vec<Vec<u8>> {
    channels
        .iter()
        .take(AL_CHANNELS)
        .enumerate()
        .flat_map(|(channel, leds)| al_channel_reports(channel, leds, factor))
        .collect()
}

pub(super) fn al_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    al_custom_reports(channels, custom_factor(AL_CUSTOM_BRIGHTNESS))
}

/// OpenRGB `LianLiUniHubALController::SetChannelMode()` for one channel
/// with `leds` LEDs.
fn al_channel_mode_reports(
    channel: usize,
    leds: usize,
    effect: u8,
    settings: &ModeSettings,
) -> Vec<Vec<u8>> {
    // `(leds / 20) - 1`, at least 0, plus one.
    let fans = (leds / AL_LEDS_PER_FAN).max(1);
    let both = matches!(
        effect,
        EFFECT_STATIC | AL_MODE_BREATHING | AL_MODE_RUNWAY | AL_MODE_METEOR
    );
    let mut fan_data = [0u8; 4 * AL_FAN_LEDS * 3];
    let mut edge_data = [0u8; 4 * AL_EDGE_LEDS * 3];
    let colors = &settings.colors;
    let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);

    if !colors.is_empty() {
        if matches!(effect, EFFECT_STATIC | AL_MODE_BREATHING) {
            // One colour per fan on all 8 + 12 LEDs, limited and scaled.
            let factor = settings.brightness as f32 / 4.0;
            for fan in 0..4 {
                let color = limit_white(color(fan));
                let bytes = [
                    scale(color.r, factor),
                    scale(color.b, factor),
                    scale(color.g, factor),
                ];
                for led in fan_data[fan * AL_FAN_LEDS * 3..(fan + 1) * AL_FAN_LEDS * 3]
                    .as_chunks_mut::<3>()
                    .0
                {
                    *led = bytes;
                }
                for led in edge_data[fan * AL_EDGE_LEDS * 3..(fan + 1) * AL_EDGE_LEDS * 3]
                    .as_chunks_mut::<3>()
                    .0
                {
                    *led = bytes;
                }
            }
        } else {
            // The four colours (missing ones black) once per fan.
            for (index, led) in fan_data[..4 * 4 * 3]
                .as_chunks_mut::<3>()
                .0
                .iter_mut()
                .enumerate()
            {
                let color = color(index % 4);
                *led = [color.r, color.b, color.g];
            }
        }
    }

    let bytes = effect_bytes(settings);
    let mut reports = vec![
        al_start(channel, fans),
        al_colors(channel, 0, &fan_data[..fans * AL_FAN_LEDS * 3]),
        al_commit(channel, 0, effect, bytes),
    ];

    if both {
        reports.push(al_start(channel, fans));
        reports.push(al_colors(channel, 1, &edge_data[..fans * AL_EDGE_LEDS * 3]));
        reports.push(al_commit(channel, 1, effect, bytes));
    }

    reports
}

/// OpenRGB `RGBController_LianLiUniHubAL::DeviceUpdateMode()` for any mode
/// but "Custom": `SetChannelMode()` per channel up to the first empty one.
fn al_mode_reports(sizes: &[usize], effect: u8, settings: &ModeSettings) -> Vec<Vec<u8>> {
    sizes
        .iter()
        .take(AL_CHANNELS)
        .take_while(|&&leds| leds > 0)
        .enumerate()
        .flat_map(|(channel, &leds)| al_channel_mode_reports(channel, leds, effect, settings))
        .collect()
}

// ----------------------------------------------------------------------
// Uni Hub SL V2 and SL Infinity
// ----------------------------------------------------------------------

const V2_LEDS_PER_FAN: usize = 16;
const V2_MAX_FANS: usize = 6;
const V2_MAX_LEDS: usize = V2_LEDS_PER_FAN * V2_MAX_FANS;
const SL_V2_CHANNELS: usize = 4;
const SL_INFINITY_CHANNELS: usize = 8;
/// OpenRGB "Custom" mode brightness: SL V2 50 of 50, SL Infinity 37 of 50.
const SL_V2_CUSTOM_BRIGHTNESS: u32 = 50;
const SL_INFINITY_CUSTOM_BRIGHTNESS: u32 = 37;

const V2_MODE_BREATHING: u8 = 0x02;
const V2_MODE_RAINBOW_MORPH: u8 = 0x04;
const V2_MODE_RAINBOW: u8 = 0x05;
const V2_MODE_STAGGERED: u8 = 0x18;
const V2_MODE_TIDE: u8 = 0x1A;
const V2_MODE_RUNWAY: u8 = 0x1C;
const V2_MODE_MIXING: u8 = 0x1E;
const V2_MODE_STACK: u8 = 0x20;
const V2_MODE_STACK_MULTI_COLOR: u8 = 0x21;
const V2_MODE_NEON: u8 = 0x22;
const V2_MODE_COLOR_CYCLE: u8 = 0x23;
const V2_MODE_METEOR: u8 = 0x24;
const V2_MODE_VOICE: u8 = 0x26;
const V2_MODE_GROOVE: u8 = 0x27;
const V2_MODE_RENDER: u8 = 0x28;
const V2_MODE_TUNNEL: u8 = 0x29;

/// The modes `RGBController_LianLiUniHubSLV2` and `..SLInfinity` push, in
/// their order; they differ only in the "Custom" brightness.
///
/// OpenRGB builds "Stack Multi Color" by reusing the "Stack" object, so it
/// keeps one black colour without offering mode colours; that colour only
/// adds black, which an empty list sends as well.
fn v2_modes(custom_brightness: u32) -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| hub_effect(name, value, 2, 4);

    vec![
        custom_mode(custom_brightness),
        black_colors(
            ModeInfo::new("Static", u32::from(EFFECT_STATIC)).with_brightness(0, 4, 4),
            6,
        ),
        black_colors(effect("Breathing", V2_MODE_BREATHING), 6),
        effect("Spectrum Cycle", V2_MODE_RAINBOW_MORPH),
        left_right(effect("Rainbow Wave", V2_MODE_RAINBOW)),
        black_colors(effect("Staggered", V2_MODE_STAGGERED), 2),
        black_colors(effect("Tide", V2_MODE_TIDE), 2),
        black_colors(effect("Runway", V2_MODE_RUNWAY), 2),
        black_colors(effect("Mixing", V2_MODE_MIXING), 2),
        black_colors(left_right(effect("Stack", V2_MODE_STACK)), 1),
        left_right(effect("Stack Multi Color", V2_MODE_STACK_MULTI_COLOR)),
        effect("Neon", V2_MODE_NEON),
        black_colors(left_right(effect("ColorCycle", V2_MODE_COLOR_CYCLE)), 3),
        black_colors(effect("Meteor", V2_MODE_METEOR), 2),
        effect("Voice", V2_MODE_VOICE),
        black_colors(left_right(effect("Groove", V2_MODE_GROOVE)), 1),
        black_colors(left_right(effect("Render", V2_MODE_RENDER)), 4),
        black_colors(left_right(effect("Tunnel", V2_MODE_TUNNEL)), 4),
    ]
}

/// OpenRGB `brightnessLimit()`: colours whose components add up to more
/// than 460 are scaled down to 460.
fn sum_limit(color: Rgb) -> f32 {
    let sum = u32::from(color.r) + u32::from(color.g) + u32::from(color.b);

    if sum > 460 {
        460.0 / sum as f32
    } else {
        1.0
    }
}

/// `color` in R, B, G order scaled by `brightness` and the sum limiter.
fn v2_bytes(color: Rgb, brightness: f32) -> [u8; 3] {
    let factor = brightness * sum_limit(color);
    [
        scale(color.r, factor),
        scale(color.b, factor),
        scale(color.g, factor),
    ]
}

/// Colour data and fan count of `SetChannelLEDs()` (SL V2 / SL Infinity).
fn v2_color_data(leds: &[Rgb], brightness: f32) -> (usize, Vec<u8>) {
    let leds = &leds[..leds.len().min(V2_MAX_LEDS)];
    let fans = leds.len().saturating_sub(1) / V2_LEDS_PER_FAN + 1;
    let mut data = vec![0u8; fans * V2_LEDS_PER_FAN * 3];

    for (slot, &color) in data.as_chunks_mut::<3>().0.iter_mut().zip(leds) {
        *slot = v2_bytes(color, brightness);
    }

    (fans, data)
}

fn padded(size: usize, head: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; size];
    report[..head.len()].copy_from_slice(head);
    report
}

fn commit_report(size: usize, channel: usize, effect: u8, bytes: [u8; 3]) -> Vec<u8> {
    padded(
        size,
        &[
            REPORT_ID,
            0x10 + channel as u8,
            effect,
            bytes[0],
            bytes[1],
            bytes[2],
        ],
    )
}

fn color_report(channel: usize, data: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; 353];
    report[0] = REPORT_ID;
    report[1] = 0x30 + channel as u8;
    report[2..2 + data.len()].copy_from_slice(data);
    report
}

/// SL V2 and SL Infinity differ in the channel count, the report size of
/// start and commit actions and the start action itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum V2Variant {
    SlV2,
    SlInfinity,
}

impl V2Variant {
    fn channels(self) -> usize {
        match self {
            V2Variant::SlV2 => SL_V2_CHANNELS,
            V2Variant::SlInfinity => SL_INFINITY_CHANNELS,
        }
    }

    fn short_size(self) -> usize {
        match self {
            V2Variant::SlV2 => 353,
            V2Variant::SlInfinity => 65,
        }
    }

    /// `SendStartAction()`: SL V2 announces `fans`; SL Infinity names the
    /// fan group (two channels each) and always four fans.
    fn start(self, channel: usize, fans: usize) -> Vec<u8> {
        match self {
            V2Variant::SlV2 => padded(
                353,
                &[REPORT_ID, 0x10, 0x60, ((channel as u8) << 4) + fans as u8],
            ),
            V2Variant::SlInfinity => {
                padded(65, &[REPORT_ID, 0x10, 0x60, 1 + channel as u8 / 2, 0x04])
            }
        }
    }

    fn custom_brightness(self) -> u32 {
        match self {
            V2Variant::SlV2 => SL_V2_CUSTOM_BRIGHTNESS,
            V2Variant::SlInfinity => SL_INFINITY_CUSTOM_BRIGHTNESS,
        }
    }
}

/// `SetChannelLEDs()` for every channel in use ("Custom" mode).
fn v2_custom_reports(variant: V2Variant, channels: &[Vec<Rgb>], factor: f32) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    for (channel, leds) in channels.iter().take(variant.channels()).enumerate() {
        if leds.is_empty() {
            continue;
        }

        let (fans, data) = v2_color_data(leds, factor);
        reports.push(variant.start(channel, fans));
        reports.push(color_report(channel, &data));
        reports.push(commit_report(
            variant.short_size(),
            channel,
            EFFECT_STATIC,
            STATIC_COMMIT,
        ));
    }

    reports
}

/// OpenRGB `LianLiUniHubSLV2Controller::SetChannelLEDs()` for every channel
/// in use (353-byte reports).
pub(super) fn sl_v2_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    v2_custom_reports(
        V2Variant::SlV2,
        channels,
        custom_factor(SL_V2_CUSTOM_BRIGHTNESS),
    )
}

/// OpenRGB `LianLiUniHubSLInfinityController::SetChannelLEDs()` for every
/// channel in use: two channels per fan group (ring and side band), the
/// start action always announces four fans.
pub(super) fn sl_infinity_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    v2_custom_reports(
        V2Variant::SlInfinity,
        channels,
        custom_factor(SL_INFINITY_CUSTOM_BRIGHTNESS),
    )
}

/// `SetChannelMode()` for one channel with `leds` LEDs.
fn v2_channel_mode_reports(
    variant: V2Variant,
    channel: usize,
    leds: usize,
    effect: u8,
    settings: &ModeSettings,
) -> Vec<Vec<u8>> {
    // OpenRGB passes `leds / 16 - 1` unclamped and adds one again, so a
    // channel with fewer than 16 LEDs announces and sends zero fans.
    let fans = (leds / V2_LEDS_PER_FAN).min(V2_MAX_FANS);
    let mut data = [0u8; V2_MAX_LEDS * 3];
    let colors = &settings.colors;
    let brightness = settings.brightness as f32 / 4.0;

    if colors.len() == V2_MAX_FANS {
        // One colour per fan on all 16 LEDs.
        for (fan, &color) in colors.iter().enumerate() {
            let bytes = v2_bytes(color, brightness);
            for led in data[fan * V2_LEDS_PER_FAN * 3..(fan + 1) * V2_LEDS_PER_FAN * 3]
                .as_chunks_mut::<3>()
                .0
            {
                *led = bytes;
            }
        }
    } else if !colors.is_empty() {
        // Four colours (missing ones black), once per fan.
        for (index, led) in data[..V2_MAX_FANS * 4 * 3]
            .as_chunks_mut::<3>()
            .0
            .iter_mut()
            .enumerate()
        {
            let color = colors.get(index % 4).copied().unwrap_or(Rgb::BLACK);
            *led = v2_bytes(color, brightness);
        }
    }

    vec![
        variant.start(channel, fans),
        color_report(channel, &data[..fans * V2_LEDS_PER_FAN * 3]),
        commit_report(
            variant.short_size(),
            channel,
            effect,
            effect_bytes(settings),
        ),
    ]
}

/// `DeviceUpdateMode()` of SL V2 and SL Infinity for any mode but
/// "Custom": `SetChannelMode()` per channel up to the first empty one.
fn v2_mode_reports(
    variant: V2Variant,
    sizes: &[usize],
    effect: u8,
    settings: &ModeSettings,
) -> Vec<Vec<u8>> {
    sizes
        .iter()
        .take(variant.channels())
        .take_while(|&&leds| leds > 0)
        .enumerate()
        .flat_map(|(channel, &leds)| {
            v2_channel_mode_reports(variant, channel, leds, effect, settings)
        })
        .collect()
}

// ----------------------------------------------------------------------
// Devices and drivers
// ----------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    Sl,
    Al,
    SlV2,
    SlInfinity,
}

impl Protocol {
    fn reports(self, channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
        match self {
            Protocol::Sl => sl_reports(channels),
            Protocol::Al => al_reports(channels),
            Protocol::SlV2 => sl_v2_reports(channels),
            Protocol::SlInfinity => sl_infinity_reports(channels),
        }
    }

    fn modes(self) -> Vec<ModeInfo> {
        match self {
            Protocol::Sl => sl_modes(),
            Protocol::Al => al_modes(),
            Protocol::SlV2 => v2_modes(V2Variant::SlV2.custom_brightness()),
            Protocol::SlInfinity => v2_modes(V2Variant::SlInfinity.custom_brightness()),
        }
    }

    /// The reports of mode `mode` with `settings`; `channels` are the
    /// per-LED colours of every zone.
    fn mode_reports(
        self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        channels: &[Vec<Rgb>],
    ) -> Vec<Vec<u8>> {
        let sizes: Vec<usize> = channels.iter().map(Vec::len).collect();
        let effect = mode.value as u8;
        let custom = mode.name == "Custom";
        let factor = custom_factor(settings.brightness);

        match self {
            Protocol::Sl => sl_update_reports(channels, &SlUpdate::from_settings(mode, settings)),
            Protocol::Al if custom => al_custom_reports(channels, factor),
            Protocol::Al => al_mode_reports(&sizes, effect, settings),
            Protocol::SlV2 | Protocol::SlInfinity => {
                let variant = if self == Protocol::SlV2 {
                    V2Variant::SlV2
                } else {
                    V2Variant::SlInfinity
                };
                if custom {
                    v2_custom_reports(variant, channels, factor)
                } else {
                    v2_mode_reports(variant, &sizes, effect, settings)
                }
            }
        }
    }

    /// Channel count and LEDs per channel (fans for the SL).
    fn layout(self) -> (usize, usize) {
        match self {
            Protocol::Sl => (SL_CHANNELS, SL_MAX_FANS),
            Protocol::Al => (AL_CHANNELS, AL_MAX_LEDS),
            Protocol::SlV2 => (SL_V2_CHANNELS, V2_MAX_LEDS),
            Protocol::SlInfinity => (SL_INFINITY_CHANNELS, V2_MAX_LEDS),
        }
    }
}

struct HidHub {
    info: DeviceInfo,
    device: HidDevice,
    protocol: Protocol,
}

impl Device for HidHub {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let reports = self.protocol.reports(&zone_colors(&self.info, colors));
        write_reports(
            &mut self.device,
            &self.info.name,
            &reports,
            Some(PACKET_PAUSE),
        )
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.protocol.modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = self.protocol.modes().into_iter().nth(index) else {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };

        let channels = zone_colors(&self.info, colors);
        let reports = self.protocol.mode_reports(&mode, settings, &channels);
        write_reports(
            &mut self.device,
            &self.info.name,
            &reports,
            Some(PACKET_PAUSE),
        )
    }
}

fn hub_device(
    ctx: &mut DetectContext,
    info: &HidDeviceInfo,
    name: &str,
    driver: &'static str,
    protocol: Protocol,
) -> Option<Box<dyn Device>> {
    let device = open_hid(ctx, info, name)?;
    let (channels, max) = protocol.layout();

    Some(Box::new(HidHub {
        info: DeviceInfo {
            id: info.stable_id(),
            name: name.into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Cooler,
            location: info.location(),
            driver: driver.into(),
            zones: channel_zones(channels, max),
        },
        device,
        protocol,
    }))
}

/// The matched, unclaimed hub nodes for `product_id`.
fn hub_nodes(ctx: &mut DetectContext, product_id: u16) -> Vec<HidDeviceInfo> {
    let nodes: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| is_hub_interface(info, product_id))
        .cloned()
        .collect();

    nodes
        .into_iter()
        .filter(|info| ctx.claim(info.path.display().to_string()))
        .collect()
}

/// OpenRGB `DetectLianLiUniHubSL`: only firmware v1.8.
pub(super) struct UniHubSlDriver;

impl Driver for UniHubSlDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_sl"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for info in hub_nodes(ctx, SL_PID) {
            let version = sl_version(&info.product);
            if version != "v1.8" {
                ctx.log(format!(
                    "{}: {SL_NAME} firmware `{version}` is not supported (v1.8 only)",
                    info.path.display()
                ));
                continue;
            }

            devices.extend(hub_device(ctx, &info, SL_NAME, self.name(), Protocol::Sl));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &[SL_NAME], &[(ENE_VID, SL_PID)], true)
    }
}

/// OpenRGB `DetectLianLiUniHubAL`: firmware v1.7 uses the HID protocol,
/// v1.0 the control-transfer protocol of `uni_hub_usb`.
pub(super) struct UniHubAlDriver;

impl Driver for UniHubAlDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_al"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for info in hub_nodes(ctx, UNI_HUB_AL_PID) {
            match firmware_version(&info.product).as_str() {
                "v1.7" => devices.extend(hub_device(
                    ctx,
                    &info,
                    UNI_HUB_AL_NAME,
                    self.name(),
                    Protocol::Al,
                )),
                "v1.0" => devices.extend(detect_al10(ctx, &info, self.name())),
                version => ctx.log(format!(
                    "{}: {UNI_HUB_AL_NAME} firmware `{version}` is not supported (v1.0, v1.7)",
                    info.path.display()
                )),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.location.starts_with("USB: ") {
            return import_al10(controller);
        }

        import_hid(
            controller,
            &[UNI_HUB_AL_NAME],
            &[(ENE_VID, UNI_HUB_AL_PID)],
            true,
        )
    }
}

/// An AL v1.0 controller (location `USB: <ports>`): the id is that of the
/// hub's vendor hidraw node.
fn import_al10(controller: &OpenRgbController) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != UNI_HUB_AL_NAME {
        return None;
    }

    let ports = super::parse_usb_location(&controller.location);
    let info = crate::hid::enumerate().into_iter().find(|info| {
        is_hub_interface(info, UNI_HUB_AL_PID)
            && super::usb_device_of(info)
                .is_some_and(|usb| ports.as_ref().is_none_or(|ports| &usb.ports == ports))
    })?;

    let mut config = DeviceConfig::new(
        info.stable_id(),
        controller.name.clone(),
        super::import_colors(controller),
    );
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

/// OpenRGB `DetectLianLiUniHubSLV2` (SL V2, AL V2, SL V2 v0.5).
pub(super) struct UniHubSlV2Driver;

impl Driver for UniHubSlV2Driver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_sl_v2"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for (product_id, name) in SL_V2_MODELS {
            for info in hub_nodes(ctx, product_id) {
                devices.extend(hub_device(ctx, &info, name, self.name(), Protocol::SlV2));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let names = SL_V2_MODELS.map(|(_, name)| name);
        let ids = SL_V2_MODELS.map(|(product_id, _)| (ENE_VID, product_id));
        import_hid(controller, &names, &ids, true)
    }
}

/// OpenRGB `DetectLianLiUniHubSLInfinity`.
pub(super) struct UniHubSlInfinityDriver;

impl Driver for UniHubSlInfinityDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_sl_infinity"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for info in hub_nodes(ctx, SL_INFINITY_PID) {
            devices.extend(hub_device(
                ctx,
                &info,
                SL_INFINITY_NAME,
                self.name(),
                Protocol::SlInfinity,
            ));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(
            controller,
            &[SL_INFINITY_NAME],
            &[(ENE_VID, SL_INFINITY_PID)],
            true,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect::DetectContext;
    use crate::dmi::DmiInfo;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    fn mode_and_settings(
        protocol: Protocol,
        name: &str,
        choice: impl FnOnce(&mut ModeChoice),
    ) -> (ModeInfo, ModeSettings) {
        let modes = protocol.modes();
        let mode = modes[find_mode(&modes, name).unwrap()].clone();
        let mut chosen = ModeChoice::new(name);
        choice(&mut chosen);
        let settings = mode.settings(&chosen);
        (mode, settings)
    }

    #[test]
    fn mode_lists() {
        for (protocol, count) in [
            (Protocol::Sl, 16),
            (Protocol::Al, 19),
            (Protocol::SlV2, 18),
            (Protocol::SlInfinity, 18),
        ] {
            let modes = protocol.modes();
            assert!(check_modes(&modes).is_empty(), "{protocol:?}");
            assert_eq!(modes.len(), count, "{protocol:?}");
            assert_eq!(modes[0].name, "Custom");
            assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        }

        let sl = sl_modes();
        assert_eq!(
            sl[5].defaults.colors,
            [
                Rgb::new(255, 0, 0),
                Rgb::new(0, 255, 0),
                Rgb::new(0, 0, 255)
            ]
        );
        assert_eq!(sl[7].name, "Runway Merged");
        assert_eq!(al_modes()[0].defaults.brightness, 37);
        assert_eq!(al_modes()[18].colors_max, 2);
        assert_eq!(v2_modes(50)[0].defaults.brightness, 50);
        assert_eq!(Protocol::SlInfinity.modes()[0].defaults.brightness, 37);
        assert_eq!(v2_modes(50)[10].name, "Stack Multi Color");
        assert!(!v2_modes(50)[10].has_mode_colors());
    }

    #[test]
    fn custom_modes_match_set_colors() {
        let channels = vec![vec![Rgb::new(200, 100, 50); 20], vec![], vec![], vec![]];
        for protocol in [Protocol::Sl, Protocol::Al, Protocol::SlV2] {
            let (mode, custom) = mode_and_settings(protocol, "Custom", |_| {});
            assert_eq!(
                protocol.mode_reports(&mode, &custom, &channels),
                protocol.reports(&channels),
                "{protocol:?}"
            );
        }
        let channels = vec![vec![Rgb::new(200, 100, 50); 20]; 8];
        let (mode, custom) = mode_and_settings(Protocol::SlInfinity, "Custom", |_| {});
        assert_eq!(
            Protocol::SlInfinity.mode_reports(&mode, &custom, &channels),
            sl_infinity_reports(&channels)
        );

        // Custom brightness 25 of 50 on the SL V2: 200 * 0.5 = 100.
        let (mode, half) = mode_and_settings(Protocol::SlV2, "Custom", |choice| {
            choice.brightness = Some(25);
        });
        let reports = Protocol::SlV2.mode_reports(&mode, &half, &[vec![Rgb::new(200, 0, 0)]]);
        assert_eq!(&reports[1][2..5], &[100, 0, 0]);
    }

    /// The hubs keep no state between calls (and own a hidraw node, so they
    /// cannot be built here): `set_colors` is [`Protocol::reports`], which
    /// depends on the colours only. After any effect it commits the static
    /// effect on every channel with LEDs (the SL also switches the merge
    /// off), exactly as on a fresh instance.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for protocol in [
            Protocol::Sl,
            Protocol::Al,
            Protocol::SlV2,
            Protocol::SlInfinity,
        ] {
            let (channel_count, _) = protocol.layout();
            let channels: Vec<Vec<Rgb>> = (0..channel_count)
                .map(|channel| match channel {
                    0 | 2 => vec![Rgb::new(10, 20, 30); 3],
                    _ => Vec::new(),
                })
                .collect();
            let colour_reports = protocol.reports(&channels);

            // The static commit of every channel the colours cover
            let commits: Vec<Vec<u8>> = (0..channel_count)
                .filter(|&channel| !channels[channel].is_empty())
                .flat_map(|channel| match protocol {
                    Protocol::Al => vec![
                        al_commit(channel, 0, EFFECT_STATIC, STATIC_COMMIT),
                        al_commit(channel, 1, EFFECT_STATIC, STATIC_COMMIT),
                    ],
                    Protocol::Sl => vec![short_report(
                        0x10 + channel as u8,
                        &[
                            EFFECT_STATIC,
                            SL_SPEED_000,
                            DIRECTION_LTR,
                            SL_BRIGHTNESS_100,
                        ],
                    )],
                    Protocol::SlV2 | Protocol::SlInfinity => {
                        let variant = if protocol == Protocol::SlV2 {
                            V2Variant::SlV2
                        } else {
                            V2Variant::SlInfinity
                        };
                        vec![commit_report(
                            variant.short_size(),
                            channel,
                            EFFECT_STATIC,
                            STATIC_COMMIT,
                        )]
                    }
                })
                .collect();
            assert!(!commits.is_empty());

            for commit in &commits {
                assert!(colour_reports.contains(commit), "{protocol:?}");
            }

            if protocol == Protocol::Sl {
                // The merged modes are left: the merge is switched off
                assert!(colour_reports.contains(&short_report(0x10, &[0x34])));
            }

            let modes = protocol.modes();
            for mode in modes.iter().filter(|mode| mode.name != "Custom") {
                let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
                let effect = protocol.mode_reports(mode, &settings, &channels);

                if mode.value != u32::from(EFFECT_STATIC) {
                    // the effect's commit is not the static one
                    assert!(
                        commits.iter().any(|commit| !effect.contains(commit)),
                        "{protocol:?} {}",
                        mode.name
                    );
                }
            }
        }
    }

    #[test]
    fn sl_mode_reports() {
        let red = Rgb::new(200, 0, 0);
        let channels = vec![vec![red; 2], vec![red], vec![], vec![]];

        // Breathing: per-LED colours at brightness 2 of 4, speed 3.
        let (mode, breathing) = mode_and_settings(Protocol::Sl, "Breathing", |choice| {
            choice.brightness = Some(2);
            choice.speed = Some(3);
        });
        let reports = Protocol::Sl.mode_reports(&mode, &breathing, &channels);
        assert_eq!(reports.len(), 4 + 1 + 8);
        assert_eq!(reports[4], short_report(0x10, &[0x34]));
        assert_eq!(&reports[5][..5], &[0xE0, 0x30, 100, 0, 0]);
        assert_eq!(&reports[5][2 + 31 * 3..2 + 33 * 3], &[100, 0, 0, 0, 0, 0]);
        assert_eq!(reports[6], short_report(0x10, &[0x02, 0xFF, 0x00, 0x02]));

        // Meteor Merged: merge on, only channel 1 gets the two colours.
        let (mode, meteor) = mode_and_settings(Protocol::Sl, "Meteor Merged", |choice| {
            choice.direction = Some(Direction::Right);
        });
        let reports = Protocol::Sl.mode_reports(&mode, &meteor, &channels);
        assert_eq!(reports.len(), 4 + 1 + 2);
        assert_eq!(
            reports[4],
            short_report(0x10, &[0x33, 0x00, 0x01, 0x02, 0x03, 0x08])
        );
        assert_eq!(&reports[5][..8], &[0xE0, 0x30, 255, 0, 0, 0, 0, 255]);
        assert_eq!(&reports[5][8..11], &[0, 0, 0]);
        assert_eq!(reports[6], short_report(0x10, &[0x24, 0x02, 0x01, 0x00]));

        // Rainbow: no colours on any channel.
        let (mode, rainbow) = mode_and_settings(Protocol::Sl, "Rainbow", |_| {});
        let reports = Protocol::Sl.mode_reports(&mode, &rainbow, &channels);
        assert_eq!(reports.len(), 13);
        assert!(reports[11][2..].iter().all(|&byte| byte == 0));
        assert_eq!(reports[12], short_report(0x13, &[0x05, 0x02, 0x00, 0x00]));
    }

    #[test]
    fn al_mode_reports_per_channel() {
        let leds = vec![Rgb::BLACK; 40];
        // channel 3 is never reached: channel 2 is empty
        let channels = vec![leds.clone(), vec![], leds.clone(), vec![]];

        // Static Color: both arrays, white limited and scaled by 2/4.
        let (mode, static_color) = mode_and_settings(Protocol::Al, "Static Color", |choice| {
            choice.brightness = Some(2);
            choice.colors = Some(vec![Rgb::WHITE, Rgb::new(100, 50, 10)]);
        });
        let reports = Protocol::Al.mode_reports(&mode, &static_color, &channels);
        assert_eq!(reports.len(), 6);
        assert_eq!(&reports[0][..5], &[0xE0, 0x10, 0x40, 0x01, 0x02]);
        let fan = &reports[1];
        assert_eq!(fan[1], 0x30);
        assert_eq!(&fan[2..5], &[76, 76, 76]);
        assert_eq!(&fan[2 + 7 * 3..2 + 9 * 3], &[76, 76, 76, 50, 5, 25]);
        assert!(fan[2 + 16 * 3..].iter().all(|&byte| byte == 0));
        // speed 0 (no speed flag), left, brightness 2 = 0x02
        assert_eq!(&reports[2][..6], &[0xE0, 0x10, 0x01, 0x02, 0x00, 0x02]);
        let edge = &reports[4];
        assert_eq!(edge[1], 0x31);
        assert_eq!(&edge[2 + 11 * 3..2 + 13 * 3], &[76, 76, 76, 50, 5, 25]);
        assert_eq!(&reports[5][..3], &[0xE0, 0x11, 0x01]);

        // Taichi: fan array only, four colours per fan unscaled.
        let (mode, taichi) = mode_and_settings(Protocol::Al, "Taichi", |choice| {
            choice.colors = Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
            choice.direction = Some(Direction::Right);
            choice.speed = Some(4);
        });
        let reports = Protocol::Al.mode_reports(&mode, &taichi, &[vec![Rgb::BLACK; 10]]);
        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0][4], 0x01);
        assert_eq!(
            &reports[1][2..2 + 24],
            &[1, 3, 2, 4, 6, 5, 0, 0, 0, 0, 0, 0, 1, 3, 2, 4, 6, 5, 0, 0, 0, 0, 0, 0]
        );
        assert!(reports[1][2 + 24..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[2][..6], &[0xE0, 0x10, 0x2C, 0xFE, 0x01, 0x01]);
    }

    #[test]
    fn v2_mode_reports_per_channel() {
        // Static with six colours: one per fan, brightness 4, sum limit.
        let six = vec![
            Rgb::WHITE,
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::BLACK,
            Rgb::BLACK,
            Rgb::new(7, 8, 9),
        ];
        let (mode, static_six) = mode_and_settings(Protocol::SlV2, "Static", |choice| {
            choice.colors = Some(six);
        });
        let channels = vec![vec![Rgb::BLACK; 33], vec![Rgb::BLACK; 15]];
        let reports = Protocol::SlV2.mode_reports(&mode, &static_six, &channels);
        assert_eq!(reports.len(), 6);
        assert!(reports.iter().all(|report| report.len() == 353));
        assert_eq!(&reports[0][..4], &[0xE0, 0x10, 0x60, 0x02]);
        assert_eq!(&reports[1][2..5], &[153, 153, 153]);
        assert_eq!(&reports[1][2 + 16 * 3..2 + 17 * 3], &[1, 3, 2]);
        // only two fans' worth of data is copied
        assert!(reports[1][2 + 32 * 3..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[2][..6], &[0xE0, 0x10, 0x01, 0x02, 0x00, 0x00]);
        // 15 LEDs: zero fans announced, no data
        assert_eq!(&reports[3][..4], &[0xE0, 0x10, 0x60, 0x10]);
        assert!(reports[4][2..].iter().all(|&byte| byte == 0));
        assert_eq!(reports[4][1], 0x31);

        // Runway with two colours: four slots per fan, at brightness 2.
        let (mode, runway) = mode_and_settings(Protocol::SlV2, "Runway", |choice| {
            choice.colors = Some(vec![Rgb::new(100, 0, 0), Rgb::new(0, 0, 100)]);
            choice.brightness = Some(2);
        });
        let reports = Protocol::SlV2.mode_reports(&mode, &runway, &[vec![Rgb::BLACK; 16]]);
        assert_eq!(reports.len(), 3);
        assert_eq!(
            &reports[1][2..2 + 15],
            &[50, 0, 0, 0, 50, 0, 0, 0, 0, 0, 0, 0, 50, 0, 0]
        );
        assert_eq!(&reports[2][..6], &[0xE0, 0x10, 0x1C, 0x00, 0x00, 0x02]);

        // SL Infinity: 65-byte start and commit, fan group in the start.
        let (mode, wave) = mode_and_settings(Protocol::SlInfinity, "Rainbow Wave", |choice| {
            choice.direction = Some(Direction::Right);
        });
        let channels = vec![vec![Rgb::BLACK; 16]; 8];
        let reports = Protocol::SlInfinity.mode_reports(&mode, &wave, &channels);
        assert_eq!(reports.len(), 24);
        assert_eq!(reports[9].len(), 65);
        assert_eq!(&reports[9][..5], &[0xE0, 0x10, 0x60, 0x02, 0x04]);
        assert_eq!(reports[10].len(), 353);
        assert_eq!(reports[10][1], 0x33);
        assert_eq!(reports[11].len(), 65);
        assert_eq!(&reports[11][..6], &[0xE0, 0x13, 0x05, 0x00, 0x01, 0x00]);
    }

    #[test]
    fn version_strings() {
        assert_eq!(sl_version("LianLi-UNI FAN-SL-v1.8  "), "v1.8");
        assert_eq!(sl_version("LianLi-UNI FAN-SL-v1.7"), "v1.7");
        assert_eq!(sl_version("v1.8"), "v1.8");
        assert_eq!(firmware_version("LianLi-UNI FAN-AL-v1.7"), "v1.7");
        assert_eq!(firmware_version("LianLi-UNI FAN-AL-v1.0x"), "v1.0");
        assert_eq!(firmware_version("LianLi-UNI FAN-AL-"), "");
    }

    #[test]
    fn sl_static_mode_reports() {
        let red = Rgb::new(0xAA, 0xBB, 0xCC);
        let channels = vec![vec![red, Rgb::BLACK], vec![], vec![], vec![Rgb::WHITE; 4]];
        let reports = sl_reports(&channels);

        assert_eq!(reports.len(), 4 + 1 + 8);
        assert_eq!(reports[0], short_report(0x10, &[0x32, 0x02]));
        assert_eq!(reports[1], short_report(0x10, &[0x32, 0x10]));
        assert_eq!(reports[3], short_report(0x10, &[0x32, 0x34]));
        assert_eq!(reports[4], short_report(0x10, &[0x34]));
        assert_eq!(reports[4].len(), 11);

        let colors = &reports[5];
        assert_eq!(colors.len(), 194);
        assert_eq!(&colors[..5], &[0xE0, 0x30, 0xAA, 0xCC, 0xBB]);
        assert_eq!(&colors[2 + 45..2 + 48], &[0xAA, 0xCC, 0xBB]);
        assert_eq!(&colors[2 + 48..2 + 51], &[0, 0, 0]);
        assert_eq!(reports[6], short_report(0x10, &[0x01, 0x02, 0x00, 0x00]));
        assert_eq!(reports[12], short_report(0x13, &[0x01, 0x02, 0x00, 0x00]));
        assert_eq!(reports[11][1], 0x33);
        assert!(reports[11][2..].iter().all(|&byte| byte == 0xFF));
    }

    #[test]
    fn al_reports_split_fan_and_edge() {
        let mut leds = vec![Rgb::new(100, 50, 10); 21];
        leds[8] = Rgb::WHITE;
        let reports = al_reports(&[vec![], leds, vec![], vec![]]);

        assert_eq!(reports.len(), 6);
        assert_eq!(reports[0].len(), 65);
        assert_eq!(&reports[0][..5], &[0xE0, 0x10, 0x40, 0x02, 0x02]);

        let fan = &reports[1];
        assert_eq!(fan.len(), 146);
        assert_eq!(fan[1], 0x32);
        // 100 * 0.74 = 74, 10 * 0.74 = 7.4, 50 * 0.74 = 37
        assert_eq!(&fan[2..5], &[74, 7, 37]);
        // second fan: LED 20 lands at fan position 8
        assert_eq!(&fan[2 + 24..2 + 27], &[74, 7, 37]);
        assert_eq!(&fan[2 + 27..2 + 30], &[0, 0, 0]);
        assert!(fan[2 + 48..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[2][..6], &[0xE0, 0x12, 0x01, 0x02, 0x00, 0x00]);

        let edge = &reports[4];
        assert_eq!(edge[1], 0x33);
        // white limited to 153, then scaled: 153 * 0.74 = 113.2
        assert_eq!(&edge[2..5], &[113, 113, 113]);
        assert_eq!(&reports[5][..6], &[0xE0, 0x13, 0x01, 0x02, 0x00, 0x00]);
    }

    #[test]
    fn sl_v2_and_infinity_reports() {
        let leds = vec![Rgb::new(255, 255, 255); 17];
        let reports = sl_v2_reports(&[vec![], vec![], leds.clone(), vec![]]);

        assert_eq!(reports.len(), 3);
        assert!(reports.iter().all(|report| report.len() == 353));
        assert_eq!(&reports[0][..4], &[0xE0, 0x10, 0x60, 0x22]);
        assert_eq!(reports[1][1], 0x32);
        // 255 * 3 = 765 > 460: factor 460 / 765, 255 * 0.6013 = 153.3
        assert_eq!(&reports[1][2..5], &[153, 153, 153]);
        assert_eq!(&reports[1][2 + 16 * 3..2 + 17 * 3], &[153, 153, 153]);
        assert!(reports[1][2 + 17 * 3..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[2][..6], &[0xE0, 0x12, 0x01, 0x02, 0x00, 0x00]);

        let red = vec![Rgb::new(200, 0, 0); 3];
        let reports =
            sl_infinity_reports(&[vec![], vec![], vec![], vec![], vec![], red, vec![], vec![]]);
        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0].len(), 65);
        assert_eq!(&reports[0][..5], &[0xE0, 0x10, 0x60, 0x03, 0x04]);
        assert_eq!(reports[1].len(), 353);
        assert_eq!(reports[1][1], 0x35);
        // 200 * 0.74 = 148
        assert_eq!(&reports[1][2..5], &[148, 0, 0]);
        assert_eq!(reports[2].len(), 65);
        assert_eq!(&reports[2][..6], &[0xE0, 0x15, 0x01, 0x02, 0x00, 0x00]);
    }

    #[test]
    fn layouts() {
        assert_eq!(Protocol::Sl.layout(), (4, 4));
        assert_eq!(Protocol::Al.layout(), (4, 80));
        assert_eq!(Protocol::SlV2.layout(), (4, 96));
        assert_eq!(Protocol::SlInfinity.layout(), (8, 96));
    }

    #[test]
    fn unsupported_firmware_is_skipped_without_opening() {
        let usage = [(0xFF72, 0xA1)];
        let nodes = vec![
            super::super::tests::hid_info(
                0x0CF2,
                SL_PID,
                Some(1),
                &usage,
                "LianLi-UNI FAN-SL-v1.7",
            ),
            super::super::tests::hid_info(
                0x0CF2,
                UNI_HUB_AL_PID,
                Some(1),
                &usage,
                "LianLi-UNI FAN-AL-v2.0",
            ),
        ];
        let mut nodes = nodes;
        nodes[1].path = "/dev/hidraw4".into();
        let mut ctx = DetectContext::with_parts(Vec::new(), nodes, DmiInfo::default(), true);

        assert!(UniHubSlDriver.detect(&mut ctx).is_empty());
        assert!(UniHubAlDriver.detect(&mut ctx).is_empty());
        assert_eq!(ctx.messages().len(), 2);
    }
}
