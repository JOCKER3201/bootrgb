// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The hubs OpenRGB drives with libusb vendor control transfers: the
//! original Uni Hub (0cf2:7750, `LianLiUniHubController`) and the Uni Hub
//! AL with firmware v1.0 (0cf2:a101, `LianLiUniHub_AL10Controller`).
//!
//! Every write is `bmRequestType 0x40, bRequest 0x80, wValue 0` with the
//! register address as `wIndex` and the payload as data; a "commit" writes
//! `01` to a commit address and waits 5 ms. Colours are in R, B, G order.
//!
//! Modes: OpenRGB's 15 Uni Hub and 15 AL v1.0 modes. `set_mode` sends the
//! whole `Synchronize()` sequence of `DeviceUpdateMode()` with the mode's
//! colours (per-LED colours, the mode colours from the first LED on, or
//! none), effect, speed and direction on every channel; "Custom" is
//! [`Device::set_colors`]. Deliberate differences:
//!
//! - Uni Hub: OpenRGB's modes start at speed 0, below their range 1-5,
//!   which its `convertLedSpeed` turns into the medium speed; here they
//!   start at 3, the same medium speed. The brightness flag has the range
//!   0-0 and OpenRGB never sends a brightness, so the hub stays at 100 %.
//! - AL v1.0: OpenRGB lays the colours out for the effect the channel ran
//!   *before* (`SetLedColors()` looks at the old mode); here the layout is
//!   the one of the new effect, as OpenRGB's next update sends it. The
//!   "Contest" mode allows two colours but OpenRGB starts it with three
//!   black ones; here it starts with two (the bytes are the same).

use std::thread;
use std::time::Duration;

use super::{
    channel_zones, find_usb_device, import_colors, io_error, parse_usb_location, resize,
    usb_device_of, zone_colors, ENE_VID, PACKET_PAUSE, VENDOR,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::usb::{self, UsbDevice};

/// OpenRGB `UNI_HUB_PID`.
pub(super) const UNI_HUB_PID: u16 = 0x7750;
/// OpenRGB `UNI_HUB_AL_PID`.
pub(super) const UNI_HUB_AL_PID: u16 = 0xA101;

const UNI_HUB_NAME: &str = "Lian Li Uni Hub";
pub(super) const UNI_HUB_AL_NAME: &str = "Lian Li Uni Hub - AL";

const CHANNELS: usize = 4;
const REQUEST_TYPE_VENDOR_OUT: u8 = 0x40;
const REQUEST_WRITE: u8 = 0x80;
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(1000);

/// One vendor control write followed by a pause (zero for none).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct ControlWrite {
    pub index: u16,
    pub data: Vec<u8>,
    pub pause: Duration,
}

impl ControlWrite {
    fn new(index: u16, data: Vec<u8>) -> ControlWrite {
        ControlWrite {
            index,
            data,
            pause: Duration::ZERO,
        }
    }

    fn paused(index: u16, data: Vec<u8>) -> ControlWrite {
        ControlWrite {
            index,
            data,
            pause: PACKET_PAUSE,
        }
    }
}

/// `UNIHUB_ANY_FAN_COUNT_*`: 0 fans is a dummy 0xFF, n fans is n - 1.
fn any_fan_count(fans: usize) -> u8 {
    match fans {
        0 => 0xFF,
        1..=4 => (fans - 1) as u8,
        _ => 0x00,
    }
}

// ----------------------------------------------------------------------
// Uni Hub (0cf2:7750)
// ----------------------------------------------------------------------

const UNIHUB_ACTION_ADDRESS: u16 = 0xE021;
const UNIHUB_COMMIT_ADDRESS: u16 = 0xE02F;
const UNIHUB_CHANLED_COUNT: usize = 0x40;
const UNIHUB_FAN_COUNT_OFFSETS: [u8; CHANNELS] = [0x00, 0x10, 0x20, 0x30];
const UNIHUB_LED_ACTION_ADDRESSES: [u16; CHANNELS] = [0xE300, 0xE3C0, 0xE480, 0xE540];
const UNIHUB_LED_COMMIT_ADDRESSES: [u16; CHANNELS] = [0xE02F, 0xE03F, 0xE04F, 0xE05F];
/// Mode address per channel; speed, direction and brightness follow at +1,
/// +2 and +8.
const UNIHUB_LED_MODE_ADDRESSES: [u16; CHANNELS] = [0xE021, 0xE031, 0xE041, 0xE051];
const UNIHUB_LED_MODE_STATIC_COLOR: u8 = 0x01;
/// "Custom" has no speed flag, so OpenRGB sends `UNIHUB_LED_SPEED_000`.
const UNIHUB_LED_SPEED_000: u8 = 0x04;
const UNIHUB_LED_DIRECTION_LTR: u8 = 0x00;
/// Never changed by OpenRGB's RGBController: `UNIHUB_LED_BRIGHTNESS_100`.
const UNIHUB_LED_BRIGHTNESS_100: u8 = 0x00;

/// `convertLedCountToFanCount`: 0 -> 0, 1-16 -> 1, ..., 49-64+ -> 4.
fn uni_hub_fan_count(leds: usize) -> usize {
    match leds {
        0 => 0,
        _ => (leds.min(UNIHUB_CHANLED_COUNT) - 1) / 16 + 1,
    }
}

fn commit(index: u16) -> ControlWrite {
    ControlWrite::paused(index, vec![0x01])
}

/// `UNIHUB_LED_MODE_*`; the "Sync" modes add 0x0100, "RGB Header" 0x0200.
const UNIHUB_LED_MODE_RAINBOW: u8 = 0x05;
const UNIHUB_LED_MODE_BREATHING: u8 = 0x02;
const UNIHUB_LED_MODE_COLOR_CYCLE: u8 = 0x04;
const UNIHUB_LED_MODE_RUNWAY: u8 = 0x1C;
const UNIHUB_LED_MODE_STAGGERED: u8 = 0x18;
const UNIHUB_LED_MODE_MIXING: u8 = 0x1A;
const UNIHUB_LED_MODE_METEOR: u8 = 0x07;
const UNIHUB_LED_MODE_FIREWORK: u8 = 0x1F;
const UNIHUB_LED_MODE_STACK: u8 = 0x21;
const UNIHUB_LED_MODE_STACK_MULTI_COLOR: u8 = 0x22;
const UNIHUB_LED_MODE_NEON: u8 = 0x23;
const UNIHUB_SYNC_FLAG: u32 = 0x0100;
const UNIHUB_RGBH_FLAG: u32 = 0x0200;
/// `convertLedSpeed`: 1 -> `UNIHUB_LED_SPEED_000` ... 5 -> `_100`.
const UNIHUB_LED_SPEEDS: [u8; 5] = [0x04, 0x03, 0x02, 0x01, 0x00];
const UNIHUB_LED_DIRECTION_RTL: u8 = 0x01;

/// The modes `RGBController_LianLiUniHub` pushes, in its order.
fn uni_hub_modes() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_speed(1, 5, 3)
            .with_brightness(0, 0, 0)
    };
    let lr = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    let colored = |mode: ModeInfo, count: usize| {
        mode.with_mode_colors(count, count, &vec![Rgb::BLACK; count])
    };
    let value = u32::from;

    vec![
        ModeInfo::new("Custom", value(UNIHUB_LED_MODE_STATIC_COLOR))
            .with_brightness(0, 0, 0)
            .with_per_led_colors(),
        lr(effect("Rainbow Wave", value(UNIHUB_LED_MODE_RAINBOW))),
        effect("Breathing", value(UNIHUB_LED_MODE_BREATHING)).with_per_led_colors(),
        colored(
            lr(effect("Color Cycle", value(UNIHUB_LED_MODE_COLOR_CYCLE))),
            3,
        ),
        colored(effect("Runway", value(UNIHUB_LED_MODE_RUNWAY)), 2),
        colored(
            effect(
                "Runway Sync",
                value(UNIHUB_LED_MODE_RUNWAY) | UNIHUB_SYNC_FLAG,
            ),
            2,
        ),
        colored(effect("Staggered", value(UNIHUB_LED_MODE_STAGGERED)), 2),
        colored(effect("Mixing", value(UNIHUB_LED_MODE_MIXING)), 2),
        colored(effect("Meteor", value(UNIHUB_LED_MODE_METEOR)), 2),
        colored(
            effect(
                "Meteor Sync",
                value(UNIHUB_LED_MODE_METEOR) | UNIHUB_SYNC_FLAG,
            ),
            2,
        ),
        colored(effect("Firework", value(UNIHUB_LED_MODE_FIREWORK)), 2),
        colored(lr(effect("Stack", value(UNIHUB_LED_MODE_STACK))), 1),
        lr(effect(
            "Stack Multi Color",
            value(UNIHUB_LED_MODE_STACK_MULTI_COLOR),
        )),
        effect("Neon", value(UNIHUB_LED_MODE_NEON)),
        ModeInfo::new(
            "RGB Header",
            value(UNIHUB_LED_MODE_STATIC_COLOR) | UNIHUB_RGBH_FLAG,
        ),
    ]
}

/// What `DeviceUpdateMode()` stores in every channel before
/// `Synchronize()`: effect, speed and direction bytes, and whether the
/// sync or RGB header pass-through is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct UniHubMode {
    pub effect: u8,
    pub speed: u8,
    pub direction: u8,
    pub sync: bool,
    pub rgb_header: bool,
}

/// "Custom": static colour, `UNIHUB_LED_SPEED_000`, left to right.
const UNIHUB_CUSTOM: UniHubMode = UniHubMode {
    effect: UNIHUB_LED_MODE_STATIC_COLOR,
    speed: UNIHUB_LED_SPEED_000,
    direction: UNIHUB_LED_DIRECTION_LTR,
    sync: false,
    rgb_header: false,
};

impl UniHubMode {
    fn from_settings(mode: &ModeInfo, settings: &ModeSettings) -> UniHubMode {
        let speed = if mode.has_speed() {
            settings
                .speed
                .checked_sub(1)
                .and_then(|index| UNIHUB_LED_SPEEDS.get(index as usize))
                .copied()
                .unwrap_or(UNIHUB_LED_SPEEDS[2])
        } else {
            UNIHUB_LED_SPEED_000
        };
        let direction =
            if mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Right {
                UNIHUB_LED_DIRECTION_RTL
            } else {
                UNIHUB_LED_DIRECTION_LTR
            };
        let rgb_header = mode.value & UNIHUB_RGBH_FLAG != 0;

        UniHubMode {
            effect: mode.value as u8,
            speed,
            direction,
            sync: !rgb_header && mode.value & UNIHUB_SYNC_FLAG != 0,
            rgb_header,
        }
    }
}

/// The writes of `LianLiUniHubController::Synchronize()` after OpenRGB's
/// "Custom" mode was set up with these per-channel colours (sync and RGB
/// header modes off).
pub(super) fn uni_hub_plan(channels: &[Vec<Rgb>]) -> Vec<ControlWrite> {
    let sizes: Vec<usize> = channels.iter().map(Vec::len).collect();
    uni_hub_mode_plan(&sizes, channels, UNIHUB_CUSTOM)
}

/// The writes of `LianLiUniHubController::Synchronize()`: the fan count
/// of each channel comes from its zone size (`sizes`), `colors` are the
/// colours `SetLedColors()` got for each channel (from the first LED on,
/// the rest black).
pub(super) fn uni_hub_mode_plan(
    sizes: &[usize],
    colors: &[Vec<Rgb>],
    mode: UniHubMode,
) -> Vec<ControlWrite> {
    let any_counts: Vec<u8> = (0..CHANNELS)
        .map(|channel| any_fan_count(uni_hub_fan_count(sizes.get(channel).copied().unwrap_or(0))))
        .collect();
    let mut plan = vec![
        ControlWrite::new(UNIHUB_ACTION_ADDRESS, vec![0x34]),
        commit(UNIHUB_COMMIT_ADDRESS),
    ];

    for channel in 0..CHANNELS {
        // The hub does not know zero fans.
        let count = match any_counts[channel] {
            0xFF => 0x00,
            count => count,
        };
        plan.push(ControlWrite::new(
            UNIHUB_ACTION_ADDRESS,
            vec![0x32, UNIHUB_FAN_COUNT_OFFSETS[channel] | count],
        ));
        plan.push(commit(UNIHUB_COMMIT_ADDRESS));
    }

    if mode.sync {
        let mut config = vec![0x33];
        config.extend(
            (0..CHANNELS)
                .filter(|&channel| any_counts[channel] != 0xFF)
                .map(|channel| channel as u8),
        );
        config.push(0x08);
        plan.push(ControlWrite::new(UNIHUB_ACTION_ADDRESS, config));
        plan.push(commit(UNIHUB_COMMIT_ADDRESS));
    }

    for channel in 0..CHANNELS {
        let mode_address = UNIHUB_LED_MODE_ADDRESSES[channel];
        let mut data = vec![0u8; UNIHUB_CHANLED_COUNT * 3];
        let in_use = any_counts[channel] != 0xFF;

        if in_use {
            if let Some(leds) = colors.get(channel) {
                for (slot, color) in data.as_chunks_mut::<3>().0.iter_mut().zip(leds) {
                    *slot = [color.r, color.b, color.g];
                }
            }

            // "No idea what this does ..." (OpenRGB)
            if mode.sync {
                data[0x06..0x09].copy_from_slice(&[0x66, 0x33, 0xCC]);
                data[0x09..].fill(0x00);
            }
        }

        plan.push(ControlWrite::new(
            UNIHUB_LED_ACTION_ADDRESSES[channel],
            data,
        ));
        plan.push(ControlWrite::new(
            mode_address,
            vec![if in_use {
                mode.effect
            } else {
                UNIHUB_LED_MODE_STATIC_COLOR
            }],
        ));
        plan.push(ControlWrite::new(mode_address + 1, vec![mode.speed]));
        plan.push(ControlWrite::new(mode_address + 2, vec![mode.direction]));
        plan.push(ControlWrite::new(
            mode_address + 8,
            vec![UNIHUB_LED_BRIGHTNESS_100],
        ));
        plan.push(commit(UNIHUB_LED_COMMIT_ADDRESSES[channel]));
    }

    // RGB header pass-through on or off.
    plan.push(ControlWrite::new(
        UNIHUB_ACTION_ADDRESS,
        vec![0x30, u8::from(mode.rgb_header)],
    ));
    plan.push(commit(UNIHUB_COMMIT_ADDRESS));
    plan
}

// ----------------------------------------------------------------------
// Uni Hub AL, firmware v1.0 (0cf2:a101)
// ----------------------------------------------------------------------

const AL10_ACTION_ADDRESS: u16 = 0xE020;
const AL10_CHANLED_COUNT: usize = 0x50;
const AL10_LED_ACTION_ADDRESSES: [u16; CHANNELS] = [0xE500, 0xE5F0, 0xE6E0, 0xE7D0];
const AL10_LED_MODE_STATIC_COLOR: u8 = 0x01;
/// "Custom" has no speed flag: OpenRGB sends `UNIHUB_AL10_LED_SPEED_075`.
const AL10_LED_SPEED_075: u8 = 0xFF;
const AL10_LED_DIRECTION_LTR: u8 = 0x00;
/// "Custom" has no brightness flag: `UNIHUB_AL10_LED_BRIGHTNESS_100`.
const AL10_LED_BRIGHTNESS_100: u8 = 0x00;
const AL10_LEDS_PER_FAN: usize = 20;
const AL10_FAN_LEDS: usize = 8;
const AL10_RIM_LEDS: usize = 12;

/// OpenRGB's `convertLedCountToFanCount` for the AL v1.0: 0 -> 0, exact
/// multiples of 20 -> fans, anything else is passed through (an LED strip),
/// which `convertAnyFanCount` then treats as one fan.
fn al10_fan_count(leds: usize) -> usize {
    let leds = leds.min(AL10_CHANLED_COUNT);

    if leds.is_multiple_of(AL10_LEDS_PER_FAN) {
        leds / AL10_LEDS_PER_FAN
    } else {
        leds
    }
}

/// OpenRGB's LED limiter: bright whites above 153 are reduced to 153.
pub(super) fn limit_white(color: Rgb) -> Rgb {
    if color.r > 153 && color.r == color.b && color.r == color.g {
        Rgb::new(153, 153, 153)
    } else {
        color
    }
}

/// `UNIHUB_AL10_LED_MODE_*` of the modes OpenRGB offers.
const AL10_LED_MODE_RAINBOW: u8 = 0x05;
const AL10_LED_MODE_BREATHING: u8 = 0x02;
const AL10_LED_MODE_TAICHI: u8 = 0x2C;
const AL10_LED_MODE_COLOR_CYCLE: u8 = 0x2B;
const AL10_LED_MODE_WARNING: u8 = 0x2D;
const AL10_LED_MODE_VOICE: u8 = 0x22;
const AL10_LED_MODE_SPINNING_TEACUP: u8 = 0x36;
const AL10_LED_MODE_TORNADO: u8 = 0x34;
const AL10_LED_MODE_MIXING: u8 = 0x23;
const AL10_LED_MODE_STAGGERED: u8 = 0x35;
const AL10_LED_MODE_TIDE: u8 = 0x25;
const AL10_LED_MODE_SCAN: u8 = 0x26;
const AL10_LED_MODE_CONTEST: u8 = 0x33;
/// `convertLedSpeed`: 0 -> `UNIHUB_AL10_LED_SPEED_000` ... 4 -> `_100`.
const AL10_LED_SPEEDS: [u8; 5] = [0x02, 0x01, 0x00, 0xFF, 0xFE];
/// `convertLedBrightness`: 0 -> `UNIHUB_AL10_LED_BRIGHTNESS_000` ... 4.
const AL10_LED_BRIGHTNESSES: [u8; 5] = [0x08, 0x03, 0x02, 0x01, 0x00];
const AL10_LED_DIRECTION_RTL: u8 = 0x01;

/// The modes `RGBController_LianLiUniHub_AL10` pushes, in its order (the
/// ones OpenRGB comments out are left out).
fn al10_modes() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value))
            .with_speed(0, 4, 3)
            .with_brightness(0, 4, 3)
    };
    let lr = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    let colored =
        |mode: ModeInfo, count: usize| mode.with_mode_colors(0, count, &vec![Rgb::BLACK; count]);

    vec![
        ModeInfo::new("Custom", u32::from(AL10_LED_MODE_STATIC_COLOR)).with_per_led_colors(),
        lr(effect("Rainbow Wave", AL10_LED_MODE_RAINBOW)),
        colored(
            ModeInfo::new("Static Color", u32::from(AL10_LED_MODE_STATIC_COLOR))
                .with_brightness(0, 4, 3),
            4,
        ),
        colored(effect("Breathing", AL10_LED_MODE_BREATHING), 4),
        colored(lr(effect("Taichi", AL10_LED_MODE_TAICHI)), 2),
        colored(lr(effect("ColorCycle", AL10_LED_MODE_COLOR_CYCLE)), 4),
        colored(effect("Warning", AL10_LED_MODE_WARNING), 4),
        colored(lr(effect("Voice", AL10_LED_MODE_VOICE)), 4),
        colored(
            lr(effect("SpinningTeacup", AL10_LED_MODE_SPINNING_TEACUP)),
            4,
        ),
        colored(lr(effect("Tornado", AL10_LED_MODE_TORNADO)), 4),
        colored(effect("Mixing", AL10_LED_MODE_MIXING), 2),
        colored(effect("Staggered", AL10_LED_MODE_STAGGERED), 4),
        colored(effect("Tide", AL10_LED_MODE_TIDE), 4),
        colored(effect("Scan", AL10_LED_MODE_SCAN), 2),
        colored(lr(effect("Contest", AL10_LED_MODE_CONTEST)), 2),
    ]
}

/// What `DeviceUpdateMode()` stores in every AL v1.0 channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Al10Mode {
    pub effect: u8,
    pub speed: u8,
    pub direction: u8,
    pub brightness: u8,
}

/// "Custom": no speed or brightness flag.
const AL10_CUSTOM: Al10Mode = Al10Mode {
    effect: AL10_LED_MODE_STATIC_COLOR,
    speed: AL10_LED_SPEED_075,
    direction: AL10_LED_DIRECTION_LTR,
    brightness: AL10_LED_BRIGHTNESS_100,
};

impl Al10Mode {
    fn from_settings(mode: &ModeInfo, settings: &ModeSettings) -> Al10Mode {
        let speed = if mode.has_speed() {
            AL10_LED_SPEEDS
                .get(settings.speed as usize)
                .copied()
                .unwrap_or(AL10_LED_SPEEDS[2])
        } else {
            AL10_LED_SPEED_075
        };
        let direction =
            if mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Right {
                AL10_LED_DIRECTION_RTL
            } else {
                AL10_LED_DIRECTION_LTR
            };
        let brightness = if mode.has_brightness() {
            AL10_LED_BRIGHTNESSES
                .get(settings.brightness as usize)
                .copied()
                .unwrap_or(AL10_LED_BRIGHTNESS_100)
        } else {
            AL10_LED_BRIGHTNESS_100
        };

        Al10Mode {
            effect: mode.value as u8,
            speed,
            direction,
            brightness,
        }
    }
}

/// `LianLiUniHub_AL10Controller::SetLedColors()`: the 80 LEDs of a channel
/// for `effect` (rainbow: a fixed first LED; breathing: one colour per
/// fan; scan: colours on LEDs 0 and 8; anything else: the colours from the
/// first LED on with the white limiter). The rest is black.
pub(super) fn al10_channel_leds(effect: u8, colors: &[Rgb]) -> Vec<Rgb> {
    let colors = &colors[..colors.len().min(AL10_CHANLED_COUNT)];
    let mut leds = vec![Rgb::BLACK; AL10_CHANLED_COUNT];

    match effect {
        AL10_LED_MODE_RAINBOW => leds[0] = Rgb::new(0xFC, 0xFC, 0xFC),
        AL10_LED_MODE_BREATHING => {
            for (fan, &color) in leds.chunks_mut(AL10_LEDS_PER_FAN).zip(colors) {
                fan.fill(color);
            }
        }
        AL10_LED_MODE_SCAN => {
            leds[0x00] = colors.first().copied().unwrap_or(Rgb::BLACK);
            leds[0x08] = colors.get(1).copied().unwrap_or(Rgb::BLACK);
        }
        _ => {
            for (led, &color) in leds.iter_mut().zip(colors) {
                *led = limit_white(color);
            }
        }
    }

    leds
}

/// The writes of `LianLiUniHub_AL10Controller::Synchronize()` after
/// OpenRGB's "Custom" mode was set up with these per-channel colours.
pub(super) fn al10_plan(channels: &[Vec<Rgb>]) -> Vec<ControlWrite> {
    let sizes: Vec<usize> = channels.iter().map(Vec::len).collect();
    let leds: Vec<Vec<Rgb>> = channels
        .iter()
        .map(|colors| al10_channel_leds(AL10_LED_MODE_STATIC_COLOR, colors))
        .collect();
    al10_mode_plan(&sizes, &leds, AL10_CUSTOM)
}

/// The writes of `LianLiUniHub_AL10Controller::Synchronize()`: fan counts
/// from the zone sizes, `leds` the 80 LED colours of each channel (see
/// [`al10_channel_leds`]).
pub(super) fn al10_mode_plan(
    sizes: &[usize],
    leds: &[Vec<Rgb>],
    mode: Al10Mode,
) -> Vec<ControlWrite> {
    let mut init = vec![0u8; 16];
    init[0x0F] = 0x01;
    let mut plan = vec![ControlWrite::paused(AL10_ACTION_ADDRESS, init)];

    let any_counts: Vec<u8> = (0..CHANNELS)
        .map(|channel| any_fan_count(al10_fan_count(sizes.get(channel).copied().unwrap_or(0))))
        .collect();

    for (channel, &any) in any_counts.iter().enumerate() {
        let count = if any == 0xFF { 0x00 } else { any };
        let mut packet = vec![0u8; 16];
        packet[0x01] = 0x40;
        packet[0x02] = channel as u8 + 1;
        packet[0x03] = count + 1;
        packet[0x0F] = 0x01;
        plan.push(ControlWrite::paused(AL10_ACTION_ADDRESS, packet));
    }

    for (channel, &any) in any_counts.iter().enumerate() {
        let in_use = any != 0xFF;
        let action = AL10_LED_ACTION_ADDRESSES[channel];
        let mode_address = AL10_ACTION_ADDRESS + channel as u16 * 32;

        // 80 LEDs in R, B, G order; an unused channel is black.
        let mut colors = vec![0u8; AL10_CHANLED_COUNT * 3];
        if in_use {
            if let Some(leds) = leds.get(channel) {
                for (slot, color) in colors.as_chunks_mut::<3>().0.iter_mut().zip(leds) {
                    *slot = [color.r, color.b, color.g];
                }
            }
        }

        let mut led_config = vec![0u8; 16];
        led_config[0x01] = if in_use {
            mode.effect
        } else {
            AL10_LED_MODE_STATIC_COLOR
        };
        led_config[0x02] = mode.speed;
        led_config[0x03] = mode.direction;
        if in_use {
            led_config[0x09] = mode.brightness;
        }
        led_config[0x0F] = 0x01;

        for fan in 0..4 {
            let start = fan * AL10_LEDS_PER_FAN * 3;
            plan.push(ControlWrite::paused(
                action + (60 * fan) as u16,
                colors[start..start + AL10_FAN_LEDS * 3].to_vec(),
            ));
        }

        plan.push(ControlWrite::paused(mode_address, led_config.clone()));

        for fan in 0..4 {
            let start = (fan * AL10_LEDS_PER_FAN + AL10_FAN_LEDS) * 3;
            plan.push(ControlWrite::paused(
                action + 24 + (60 * fan) as u16,
                colors[start..start + AL10_RIM_LEDS * 3].to_vec(),
            ));
        }

        plan.push(ControlWrite::paused(mode_address + 16, led_config));
    }

    plan
}

// ----------------------------------------------------------------------
// Devices and drivers
// ----------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    UniHub,
    Al10,
}

struct UsbHub {
    info: DeviceInfo,
    device: UsbDevice,
    protocol: Protocol,
}

impl Device for UsbHub {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let channels = zone_colors(&self.info, colors);
        let plan = match self.protocol {
            Protocol::UniHub => uni_hub_plan(&channels),
            Protocol::Al10 => al10_plan(&channels),
        };
        self.send(plan)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        match self.protocol {
            Protocol::UniHub => uni_hub_modes(),
            Protocol::Al10 => al10_modes(),
        }
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = self.modes().into_iter().nth(index) else {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };

        if mode.name == "Custom" {
            return self.set_colors(colors);
        }

        let sizes: Vec<usize> = self.info.zones.iter().map(|zone| zone.led_count).collect();
        let per_led = zone_colors(&self.info, colors);
        let channel_colors: Vec<Vec<Rgb>> = (0..CHANNELS)
            .map(|channel| match settings.color_mode {
                ColorMode::PerLed => per_led.get(channel).cloned().unwrap_or_default(),
                ColorMode::ModeSpecific => settings.colors.clone(),
                ColorMode::None | ColorMode::Random => Vec::new(),
            })
            .collect();

        let plan = match self.protocol {
            Protocol::UniHub => uni_hub_mode_plan(
                &sizes,
                &channel_colors,
                UniHubMode::from_settings(&mode, settings),
            ),
            Protocol::Al10 => {
                let mode = Al10Mode::from_settings(&mode, settings);
                let leds: Vec<Vec<Rgb>> = channel_colors
                    .iter()
                    .map(|colors| al10_channel_leds(mode.effect, colors))
                    .collect();
                al10_mode_plan(&sizes, &leds, mode)
            }
        };
        self.send(plan)
    }
}

impl UsbHub {
    /// Sends the vendor control writes of a plan, pausing where it says.
    fn send(&mut self, plan: Vec<ControlWrite>) -> Result<(), Error> {
        for write in plan {
            let mut data = write.data;
            self.device
                .control_transfer(
                    REQUEST_TYPE_VENDOR_OUT,
                    REQUEST_WRITE,
                    0,
                    write.index,
                    &mut data,
                    TRANSFER_TIMEOUT,
                )
                .map_err(|err| {
                    io_error(
                        &self.info.name,
                        &format!("control write to 0x{:04X}", write.index),
                        err,
                    )
                })?;

            if !write.pause.is_zero() {
                thread::sleep(write.pause);
            }
        }

        Ok(())
    }
}

/// OpenRGB `DetectLianLiUniHub`: every 0cf2:7750 USB device.
pub(super) struct UniHubDriver;

impl Driver for UniHubDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in usb::enumerate() {
            if !info.matches(ENE_VID, UNI_HUB_PID)
                || !ctx.claim(info.dev_path.display().to_string())
            {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!(
                        "cannot open {} ({UNI_HUB_NAME}): {err}",
                        info.dev_path.display()
                    ));
                    continue;
                }
            };

            devices.push(Box::new(UsbHub {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: UNI_HUB_NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::Cooler,
                    location: info.location(),
                    driver: self.name().into(),
                    zones: channel_zones(CHANNELS, UNIHUB_CHANLED_COUNT),
                },
                device,
                protocol: Protocol::UniHub,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != UNI_HUB_NAME {
            return None;
        }

        let ports = parse_usb_location(&controller.location);
        let info = find_usb_device(ENE_VID, UNI_HUB_PID, ports.as_deref())?;
        let mut config = DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            import_colors(controller),
        );
        config.zone_sizes = controller.zone_sizes();
        Some(config)
    }
}

/// Creates the AL v1.0 device for the USB device behind an AL hidraw node
/// whose product string reported firmware v1.0. The id is the HID node's,
/// so the configuration does not depend on the firmware variant.
pub(super) fn detect_al10(
    ctx: &mut DetectContext,
    hid_info: &HidDeviceInfo,
    driver: &'static str,
) -> Option<Box<dyn Device>> {
    let Some(info) = usb_device_of(hid_info) else {
        ctx.log(format!(
            "{}: no USB device found for {UNI_HUB_AL_NAME} v1.0",
            hid_info.path.display()
        ));
        return None;
    };

    if !ctx.claim(info.dev_path.display().to_string()) {
        return None;
    }

    let device = match info.open() {
        Ok(device) => device,
        Err(err) => {
            ctx.log(format!(
                "cannot open {} ({UNI_HUB_AL_NAME} v1.0): {err}",
                info.dev_path.display()
            ));
            return None;
        }
    };

    Some(Box::new(UsbHub {
        info: DeviceInfo {
            id: hid_info.stable_id(),
            name: UNI_HUB_AL_NAME.into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Cooler,
            location: info.location(),
            driver: driver.into(),
            zones: channel_zones(CHANNELS, AL10_CHANLED_COUNT),
        },
        device,
        protocol: Protocol::Al10,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    fn mode_and_settings(
        modes: &[ModeInfo],
        name: &str,
        choice: impl FnOnce(&mut ModeChoice),
    ) -> (ModeInfo, ModeSettings) {
        let mode = modes[find_mode(modes, name).unwrap()].clone();
        let mut chosen = ModeChoice::new(name);
        choice(&mut chosen);
        let settings = mode.settings(&chosen);
        (mode, settings)
    }

    #[test]
    fn mode_lists() {
        let modes = uni_hub_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 15);
        assert_eq!(modes[0].name, "Custom");
        assert_eq!(modes[5].value, 0x011C);
        assert_eq!(modes[14].value, 0x0201);
        assert_eq!(modes[3].colors_min, 3);

        let modes = al10_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 15);
        assert_eq!(modes[14].name, "Contest");
        assert_eq!(modes[14].colors_max, 2);
        assert_eq!(modes[2].defaults.colors.len(), 4);
        assert!(!modes[2].has_speed());
    }

    #[test]
    fn uni_hub_mode_sequences() {
        let modes = uni_hub_modes();
        let sizes = [17, 0, 16, 0];

        // Rainbow Wave, speed 5 (0x00), right to left; no colours.
        let (mode, rainbow) = mode_and_settings(&modes, "Rainbow Wave", |choice| {
            choice.speed = Some(5);
            choice.direction = Some(Direction::Right);
        });
        let plan = uni_hub_mode_plan(
            &sizes,
            &[vec![], vec![], vec![], vec![]],
            UniHubMode::from_settings(&mode, &rainbow),
        );
        assert_eq!(plan.len(), 2 + 8 + 24 + 2);
        assert_eq!(plan[2].data, [0x32, 0x01]);
        assert_eq!(plan[6].data, [0x32, 0x20]);
        let channel1 = &plan[10..16];
        assert!(channel1[0].data.iter().all(|&byte| byte == 0));
        assert_eq!(channel1[1].data, [0x05]);
        assert_eq!(channel1[2].data, [0x00]);
        assert_eq!(channel1[3].data, [0x01]);
        assert_eq!(channel1[4].data, [0x00]);
        // unused channel 2: static black, but the mode's speed and direction
        assert_eq!(plan[17].data, [0x01]);
        assert_eq!(plan[18].data, [0x00]);
        assert_eq!(plan[19].data, [0x01]);
        assert_eq!(plan[34].data, [0x30, 0x00]);

        // Meteor Sync: mode colours, sync list of the used channels.
        let red = Rgb::new(0x10, 0x20, 0x30);
        let (mode, meteor) = mode_and_settings(&modes, "Meteor Sync", |choice| {
            choice.colors = Some(vec![red, red]);
        });
        let colors = vec![meteor.colors.clone(); 4];
        let plan = uni_hub_mode_plan(&sizes, &colors, UniHubMode::from_settings(&mode, &meteor));
        assert_eq!(plan.len(), 2 + 8 + 2 + 24 + 2);
        assert_eq!(
            plan[10],
            ControlWrite::new(0xE021, vec![0x33, 0x00, 0x02, 0x08])
        );
        assert_eq!(plan[11].index, 0xE02F);
        let channel1 = &plan[12..18];
        assert_eq!(
            &channel1[0].data[..12],
            &[0x10, 0x30, 0x20, 0x10, 0x30, 0x20, 0x66, 0x33, 0xCC, 0, 0, 0]
        );
        assert_eq!(channel1[1].data, [0x07]);
        // default speed 3 = UNIHUB_LED_SPEED_050
        assert_eq!(channel1[2].data, [0x02]);
        assert!(plan[18].data.iter().all(|&byte| byte == 0));

        // RGB header: black, static, pass-through on.
        let (mode, header) = mode_and_settings(&modes, "RGB Header", |_| {});
        let plan = uni_hub_mode_plan(
            &sizes,
            &[vec![], vec![], vec![], vec![]],
            UniHubMode::from_settings(&mode, &header),
        );
        assert_eq!(plan[11].data, [0x01]);
        assert_eq!(plan[12].data, [0x04]);
        assert_eq!(plan[34].data, [0x30, 0x01]);

        // Breathing shows the per-LED colours.
        let (mode, breathing) = mode_and_settings(&modes, "Breathing", |_| {});
        let leds = vec![vec![red; 17], vec![], vec![red; 16], vec![]];
        let plan = uni_hub_mode_plan(&sizes, &leds, UniHubMode::from_settings(&mode, &breathing));
        assert_eq!(&plan[10].data[48..54], &[0x10, 0x30, 0x20, 0, 0, 0]);
        assert_eq!(plan[11].data, [0x02]);

        // Custom is exactly the set_colors sequence.
        let (mode, custom) = mode_and_settings(&modes, "Custom", |_| {});
        assert_eq!(UniHubMode::from_settings(&mode, &custom), UNIHUB_CUSTOM);
    }

    /// The hub keeps no state between calls (and owns a usbfs node, so it
    /// cannot be built here): `set_colors` is [`uni_hub_plan`], which depends
    /// on the colours only and writes the static effect to every channel and
    /// switches the RGB header pass-through off, whatever mode ran before.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let modes = uni_hub_modes();
        let sizes = [17, 0, 16, 0];
        let colors = vec![
            vec![Rgb::new(1, 2, 3); 17],
            vec![],
            vec![Rgb::new(1, 2, 3); 16],
            vec![],
        ];
        let plan = uni_hub_plan(&colors);

        for mode in modes.iter().skip(1) {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            let channels: Vec<Vec<Rgb>> = vec![settings.colors.clone(); 4];
            let effect = uni_hub_mode_plan(
                &sizes,
                &channels,
                UniHubMode::from_settings(mode, &settings),
            );

            // The effect (or the pass-through of the RGB header) is active
            assert_ne!(effect, plan, "{}", mode.name);

            // The writes after a channel's colour data are its mode, speed,
            // direction and brightness
            for address in UNIHUB_LED_ACTION_ADDRESSES {
                let start = plan
                    .iter()
                    .position(|write| write.index == address)
                    .unwrap();
                assert_eq!(
                    plan[start + 1].data,
                    [UNIHUB_LED_MODE_STATIC_COLOR],
                    "{}",
                    mode.name
                );
                assert_eq!(plan[start + 2].data, [UNIHUB_LED_SPEED_000]);
                assert_eq!(plan[start + 3].data, [UNIHUB_LED_DIRECTION_LTR]);
            }
        }

        // No sync list, and the RGB header pass-through is switched off
        assert!(plan.iter().all(|write| write.data.first() != Some(&0x33)));
        let last_but_one = &plan[plan.len() - 2];
        assert_eq!(last_but_one.data, [0x30, 0x00]);
    }

    /// Like the Uni Hub: `set_colors` is [`al10_plan`], which selects the
    /// static effect on every channel.
    #[test]
    fn al10_set_colors_after_mode_ends_the_effect() {
        let modes = al10_modes();
        let sizes = [40, 0, 0, 0];
        let colors = vec![vec![Rgb::new(1, 2, 3); 40], vec![], vec![], vec![]];
        let plan = al10_plan(&colors);

        for mode in modes.iter().skip(1) {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            let al10 = Al10Mode::from_settings(mode, &settings);
            let leds: Vec<Vec<Rgb>> = (0..CHANNELS)
                .map(|_| al10_channel_leds(al10.effect, &settings.colors))
                .collect();
            let effect = al10_mode_plan(&sizes, &leds, al10);

            // "Static Color" is the colour path's effect at its own
            // brightness; every other mode differs in the effect byte
            if al10.effect != AL10_LED_MODE_STATIC_COLOR {
                assert_eq!(al10_effect_byte(&effect, 0), al10.effect, "{}", mode.name);
                assert_ne!(effect, plan, "{}", mode.name);
            }
        }

        for channel in 0..CHANNELS {
            // The mode packet follows the colour data of the four fans
            let config = &plan[al10_config_position(&plan, channel)];
            assert_eq!(config.data[1], AL10_LED_MODE_STATIC_COLOR);
            assert_eq!(config.data[2], AL10_LED_SPEED_075);
            assert_eq!(config.data[3], AL10_LED_DIRECTION_LTR);
        }
    }

    /// Position of the first mode packet of `channel` in an AL v1.0 plan.
    fn al10_config_position(plan: &[ControlWrite], channel: usize) -> usize {
        let last_fan = AL10_LED_ACTION_ADDRESSES[channel] + 60 * 3;
        plan.iter()
            .position(|write| write.index == last_fan)
            .unwrap()
            + 1
    }

    fn al10_effect_byte(plan: &[ControlWrite], channel: usize) -> u8 {
        plan[al10_config_position(plan, channel)].data[1]
    }

    #[test]
    fn al10_mode_sequences() {
        let modes = al10_modes();
        let sizes = [40, 0, 0, 0];

        // Breathing: one colour per fan, speed 0 (0x02), brightness 1 (0x03).
        let (mode, breathing) = mode_and_settings(&modes, "Breathing", |choice| {
            choice.speed = Some(0);
            choice.brightness = Some(1);
            choice.colors = Some(vec![Rgb::new(1, 2, 3), Rgb::new(200, 200, 200)]);
        });
        let al10 = Al10Mode::from_settings(&mode, &breathing);
        assert_eq!(
            al10,
            Al10Mode {
                effect: 0x02,
                speed: 0x02,
                direction: 0x00,
                brightness: 0x03,
            }
        );
        let leds = vec![al10_channel_leds(al10.effect, &breathing.colors); 4];
        assert_eq!(leds[0][19], Rgb::new(1, 2, 3));
        // no white limiter in the breathing layout
        assert_eq!(leds[0][20], Rgb::new(200, 200, 200));
        assert_eq!(leds[0][40], Rgb::BLACK);
        let plan = al10_mode_plan(&sizes, &leds, al10);
        assert_eq!(plan.len(), 1 + 4 + 40);
        assert_eq!(&plan[1].data[..4], &[0x00, 0x40, 0x01, 0x02]);
        let channel1 = &plan[5..15];
        assert_eq!(&channel1[0].data[..3], &[1, 3, 2]);
        assert_eq!(&channel1[1].data[..3], &[200, 200, 200]);
        assert_eq!(&channel1[4].data[..4], &[0x00, 0x02, 0x02, 0x00]);
        assert_eq!(channel1[4].data[0x09], 0x03);
        // unused channel: static, mode speed, no brightness
        assert_eq!(&plan[19].data[..4], &[0x00, 0x01, 0x02, 0x00]);
        assert_eq!(plan[19].data[0x09], 0x00);

        // Rainbow Wave: a fixed first LED, direction right = 0x01.
        let (mode, rainbow) = mode_and_settings(&modes, "Rainbow Wave", |choice| {
            choice.direction = Some(Direction::Right);
        });
        let al10 = Al10Mode::from_settings(&mode, &rainbow);
        assert_eq!(
            (al10.speed, al10.direction, al10.brightness),
            (0xFF, 0x01, 0x01)
        );
        let leds = al10_channel_leds(al10.effect, &[]);
        assert_eq!(leds[0], Rgb::new(0xFC, 0xFC, 0xFC));
        assert!(leds[1..].iter().all(|&led| led == Rgb::BLACK));

        // Scan: LEDs 0 and 8.
        let scan = al10_channel_leds(AL10_LED_MODE_SCAN, &[Rgb::WHITE, Rgb::new(4, 5, 6)]);
        assert_eq!((scan[0], scan[8]), (Rgb::WHITE, Rgb::new(4, 5, 6)));
        assert_eq!(scan[1], Rgb::BLACK);

        // Static Color: no speed flag (0xFF), limiter on whites.
        let (mode, static_color) = mode_and_settings(&modes, "Static Color", |choice| {
            choice.colors = Some(vec![Rgb::WHITE]);
        });
        let al10 = Al10Mode::from_settings(&mode, &static_color);
        assert_eq!(
            (al10.effect, al10.speed, al10.brightness),
            (0x01, 0xFF, 0x01)
        );
        let leds = al10_channel_leds(al10.effect, &static_color.colors);
        assert_eq!(leds[0], Rgb::new(153, 153, 153));

        let (mode, custom) = mode_and_settings(&modes, "Custom", |_| {});
        assert_eq!(Al10Mode::from_settings(&mode, &custom), AL10_CUSTOM);
    }

    fn indexes(plan: &[ControlWrite]) -> Vec<u16> {
        plan.iter().map(|write| write.index).collect()
    }

    #[test]
    fn fan_counts() {
        assert_eq!(uni_hub_fan_count(0), 0);
        assert_eq!(uni_hub_fan_count(1), 1);
        assert_eq!(uni_hub_fan_count(16), 1);
        assert_eq!(uni_hub_fan_count(17), 2);
        assert_eq!(uni_hub_fan_count(64), 4);
        assert_eq!(uni_hub_fan_count(200), 4);
        assert_eq!(any_fan_count(0), 0xFF);
        assert_eq!(any_fan_count(3), 0x02);
        assert_eq!(any_fan_count(30), 0x00);

        assert_eq!(al10_fan_count(0), 0);
        assert_eq!(al10_fan_count(40), 2);
        assert_eq!(al10_fan_count(30), 30);
        assert_eq!(al10_fan_count(100), 4);
        assert_eq!(any_fan_count(al10_fan_count(30)), 0x00);
    }

    #[test]
    fn uni_hub_synchronize_sequence() {
        let red = Rgb::new(0x11, 0x22, 0x33);
        let channels = vec![vec![red; 17], vec![], vec![], vec![]];
        let plan = uni_hub_plan(&channels);

        // init + commit, 4 x (fan count + commit), 4 x 6 LED writes, header + commit
        assert_eq!(plan.len(), 2 + 8 + 24 + 2);
        assert_eq!(plan[0], ControlWrite::new(0xE021, vec![0x34]));
        assert_eq!(plan[1], ControlWrite::paused(0xE02F, vec![0x01]));
        // channel 1: 17 LEDs = 2 fans -> 0x01; empty channels report one fan
        assert_eq!(plan[2].data, [0x32, 0x01]);
        assert_eq!(plan[4].data, [0x32, 0x10]);
        assert_eq!(plan[8].data, [0x32, 0x30]);

        let channel1 = &plan[10..16];
        assert_eq!(
            indexes(channel1),
            [0xE300, 0xE021, 0xE022, 0xE023, 0xE029, 0xE02F]
        );
        assert_eq!(channel1[0].data.len(), 192);
        assert_eq!(
            &channel1[0].data[..6],
            &[0x11, 0x33, 0x22, 0x11, 0x33, 0x22]
        );
        assert_eq!(&channel1[0].data[48..54], &[0x11, 0x33, 0x22, 0, 0, 0]);
        assert_eq!(channel1[1].data, [0x01]);
        assert_eq!(channel1[2].data, [0x04]);
        assert_eq!(channel1[3].data, [0x00]);
        assert_eq!(channel1[4].data, [0x00]);

        let channel4 = &plan[28..34];
        assert_eq!(
            indexes(channel4),
            [0xE540, 0xE051, 0xE052, 0xE053, 0xE059, 0xE05F]
        );
        assert!(channel4[0].data.iter().all(|&byte| byte == 0));
        assert_eq!(channel4[1].data, [0x01]);

        assert_eq!(plan[34], ControlWrite::new(0xE021, vec![0x30, 0x00]));
        assert_eq!(plan[35].index, 0xE02F);
    }

    #[test]
    fn al10_synchronize_sequence() {
        let white = Rgb::new(200, 200, 200);
        let mut leds = vec![Rgb::new(1, 2, 3); 40];
        leds[8] = white;
        let channels = vec![vec![], leds, vec![], vec![]];
        let plan = al10_plan(&channels);

        // init, 4 fan counts, 4 x (4 fan + mode + 4 rim + mode)
        assert_eq!(plan.len(), 1 + 4 + 40);
        assert!(plan.iter().all(|write| write.pause == PACKET_PAUSE));
        assert_eq!(plan[0].index, 0xE020);
        assert_eq!(plan[0].data[0x0F], 0x01);
        assert!(plan[0].data[..0x0F].iter().all(|&byte| byte == 0));

        assert_eq!(&plan[1].data[..4], &[0x00, 0x40, 0x01, 0x01]);
        assert_eq!(&plan[2].data[..4], &[0x00, 0x40, 0x02, 0x02]);

        // channel 2 (index 1): fans at 0xE5F0 + 60n, rims at +24
        let channel2 = &plan[15..25];
        assert_eq!(
            indexes(channel2),
            [0xE5F0, 0xE62C, 0xE668, 0xE6A4, 0xE040, 0xE608, 0xE644, 0xE680, 0xE6BC, 0xE050]
        );
        assert_eq!(channel2[0].data.len(), 24);
        assert_eq!(&channel2[0].data[..3], &[1, 3, 2]);
        assert_eq!(channel2[5].data.len(), 36);
        // LED 8 is the first rim LED, limited to 153
        assert_eq!(&channel2[5].data[..3], &[153, 153, 153]);
        assert!(channel2[2].data.iter().all(|&byte| byte == 0));
        assert_eq!(&channel2[4].data[..4], &[0x00, 0x01, 0xFF, 0x00]);
        assert_eq!(channel2[4].data[0x09], 0x00);
        assert_eq!(channel2[4].data[0x0F], 0x01);
        assert_eq!(
            channel2[4],
            ControlWrite {
                index: 0xE040,
                ..channel2[9].clone()
            }
        );

        // an unused channel still gets black colours and the static mode
        let channel1 = &plan[5..15];
        assert_eq!(channel1[4].index, 0xE020);
        assert_eq!(&channel1[4].data[..4], &[0x00, 0x01, 0xFF, 0x00]);
    }

    #[test]
    fn white_limiter() {
        assert_eq!(
            limit_white(Rgb::new(255, 255, 255)),
            Rgb::new(153, 153, 153)
        );
        assert_eq!(
            limit_white(Rgb::new(153, 153, 153)),
            Rgb::new(153, 153, 153)
        );
        assert_eq!(
            limit_white(Rgb::new(255, 255, 254)),
            Rgb::new(255, 255, 254)
        );
    }
}
