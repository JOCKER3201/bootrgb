// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The fixed-layout Cooler Master devices: MP750 mouse pads, MasterMouse
//! (MM530/MM720/MM730), MM711, MM712, Radeon RX 6000 GPUs, the RGB LED
//! controller, the ARGB monitors and the GD160 desk.
//!
//! All reports are 65 bytes, report id 0. "Write" means `hid_write` only,
//! "write+read" `hid_write` followed by one read whose data is unused, as
//! in OpenRGB. Packets below omit the leading report id.
//!
//! - MP750 (`CMMP750Controller`, no direct mode): every call writes the
//!   Static mode `01 04 R G B 80` (speed byte "normal").
//! - MasterMouse (`CMMMController`, "Direct" = custom mode 0xB0), first
//!   call: `41 80` (init), `51 30 00 00` (using zones), `51 <2C|2B> 00 00
//!   B0 00 20 FF FF FF 00..` with 0xFF from byte 17 on, `51 28 00 00 B0`;
//!   every call: `51 A8 00 00 ...` with the LED colours at the positions
//!   OpenRGB uses (MM530: buttons 5-7, logo 8-10, wheel 11-13; MM7xx:
//!   wheel 5-7, logo 8-10). All write+read.
//! - MM711 (`CMMM711Controller`): first call `41 80`; every call `51 A8 00
//!   00 wR wG wB lR lG lB`. Write+read.
//! - MM712 (`CMMM712Controller`): first call `5A 81 02` (direct state);
//!   every call `5A 81 03 R G B`. Write only (the direct state answers
//!   nothing).
//! - Radeon RX 6000 (`CMR6000Controller`, Direct = mode 0x00, speed 0xFF,
//!   brightness 0xFF): `41 80` (w+r), RX 6900 only `51 9C 01 00 R G B 00 00
//!   00` (w+r), `51 2C 01 00 00 FF 00 FF FF FF R G B 00 00 00` + 0xFF
//!   (write), `51 A0 01 00 00 03 00 00 05 06` + mode bytes (w+r), `51 28 00
//!   00 E0` (w+r), every call.
//! - RGB controller (`CMRGBController`, 4 LEDs, "Custom" = mode 0x04):
//!   `41 80`, `51 30`, `51 A8 00 00 <4 x RGB>`, `51 28 00 00 04`, `51 30`,
//!   `51 2C 00 00 04 00 00 FF FF FF R G B 00 00 00` + 0xFF, `41 00`, all
//!   write+read, every call. OpenRGB's `SendApply()` (`50 55`) before the
//!   last `41 00` is left out of the colour path: the same bytes are the
//!   "save profile" command of the vendor's other protocols, and whether
//!   this controller stores anything on them is unverified, so the boot
//!   path does not send them. Whether the colours then end an effect that
//!   `set_mode` applied is unverified on hardware.
//! - Monitors (`CMMonitorController`, 47 LEDs): first call `80 07 02 02 00
//!   01` (software mode); every call 7 packets `00 07 02 02 01 80 <58
//!   bytes>`, `01..05 <63 bytes>`, `86 <63 bytes>` of RGB data. Write only.
//! - GD160 (`CMGD160Controller`, 2 x 96 LEDs): first call `80 07 02 <side>
//!   00 01` for sides 1 and 2; every call per side the 7 packets `00 07 02
//!   <side> 01 FF <58 bytes>`, `01..05 <63>`, `86 <63>`. Write only.
//!
//! # Modes
//!
//! - MP750 (6): `SetMode()` and, for the per-LED modes, `SetColor()` each
//!   send `<mode> 04 R G B <speed byte>` (cycle modes: `<mode> 04 <speed
//!   byte> 00 00 00`). OpenRGB reads the running speed at start; the
//!   initial speed here is its fallback, "normal".
//! - MasterMouse (7): `SendUpdate()`: `41 80` and `51 28 00 00 <mode>` (or
//!   `51 30 00 00` for the custom mode), `51 <2C|2B> 00 00 <mode> <speed>
//!   <20|00> FF FF <brightness> R G B 00 00 00` + 0xFF (not for "Turn
//!   Off"), then `51 28 00 00 B0` for the custom mode; "Stars" sends `51
//!   28 00 00 03` and `51 <2C|2B> 00 00 03 <speed> 00 21 FF <brightness>
//!   <colour 1> <colour 2>` + 0xFF. "Direct" scales the colours by its
//!   brightness like OpenRGB. All write+read.
//! - MM711 (6): `51 2B 00 00 <mode> <speed> 20 FF FF <brightness> R G B`
//!   and `51 28 00 00 <mode>`, write+read; "Direct" only sends colours.
//! - MM712 (5): `5A 81 01` (write), `4C 81 04 <mode> FF <brightness>
//!   <speed> R G B FF` and `4C 81 08 <mode>` (write+read). OpenRGB adds an
//!   init packet when the mode it read at start was the direct one; that
//!   state is not read here.
//! - Radeon RX 6000 (4, RX 6900: 8): `SetMode()`: `41 43` for "Off",
//!   otherwise the direct update's packets with the mode, speed, options
//!   byte, brightness and colours.
//! - RGB controller (6, all `MODE_FLAG_AUTOMATIC_SAVE` in bootrgb, because
//!   `50 55` may be stored): `SetMode()`: `41 01`, `51 2C ...` (config),
//!   `51 28 00 00 <mode>`, `50 55` (apply), `41 00`, write+read; "Custom"
//!   then sends the direct update.
//! - Monitors and GD160 (8 each, `MODE_FLAG_AUTOMATIC_SAVE` except
//!   "Direct": the firmware stores them): `80 07 02 <side> 00 00` (leave
//!   software mode, when the direct path ran), then `80 <0B, 0F off> 02
//!   <side> <mode> <08, 00 off> <speed> <brightness> R G B`; "Custom"
//!   sends the 7 colour packets per side with the header `10 02 <side> 80
//!   <brightness>`. Write only. OpenRGB sends "Custom" twice on the
//!   monitor (mode and LED update); it is sent once.

use super::{
    apply_brightness, byte, mode_color, report, report_filled, rgb_bytes, zone_colors, ModePlan,
    ModeState, Protocol, Step, PACKET_LEN, PID_MM530, PID_MM531,
};
use crate::device::{Rgb, ZoneInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};

pub(crate) const RGB_LED_COUNT: usize = 4;
pub(crate) const MONITOR_LEDS: usize = 47;
pub(crate) const GD160_LEDS_PER_SIDE: usize = 96;

/// Bytes of colour data per monitor/desk side (7 packets).
const SIDE_DATA_LEN: usize = 436;
const FIRST_PACKET_DATA: usize = PACKET_LEN - 7;
const PACKET_DATA: usize = PACKET_LEN - 2;

// ---------------------------------------------------------------------------
// MP750
// ---------------------------------------------------------------------------

/// `speed_mode_data[MP750_SPEED_NORMAL]`.
const MP750_SPEED_NORMAL: u8 = 0x80;

/// `speed_mode_data`, indexed by OpenRGB's speed 0 (slowest) to 8.
const MP750_SPEEDS: [u8; 9] = [0xFF, 0xE0, 0xC0, 0xA0, 0x80, 0x60, 0x40, 0x20, 0x00];
const MP750_MODE_OFF: u32 = 0x00;
const MP750_MODE_STATIC: u32 = 0x01;
const MP750_MODE_BLINK: u32 = 0x02;
const MP750_MODE_BREATHING: u32 = 0x03;
const MP750_MODE_COLOR_CYCLE: u32 = 0x04;
const MP750_MODE_BREATH_CYCLE: u32 = 0x05;
const MP750_SPEED_SLOWEST: u32 = 0;
const MP750_SPEED_FASTEST: u32 = 8;
/// OpenRGB's fallback speed index when the status read fails.
const MP750_SPEED_INDEX_NORMAL: u32 = 4;

/// `CMMP750Controller::SendUpdate()`.
fn mp750_update(mode: u32, speed: u32, color: Rgb) -> Step {
    let speed = MP750_SPEEDS[usize::try_from(speed)
        .unwrap_or(0)
        .min(MP750_SPEEDS.len() - 1)];
    let bytes = if mode > MP750_MODE_BREATHING {
        [byte(mode), 0x04, speed, 0x00, 0x00, 0x00]
    } else {
        [byte(mode), 0x04, color.r, color.g, color.b, speed]
    };
    let mut buffer = report(&bytes);
    if mode == MP750_MODE_OFF {
        // colour_mode_data[OFF] has 00 where the others have 04
        buffer[2] = 0x00;
    }
    Step::Write(buffer)
}

pub(crate) struct Mp750Protocol;

impl Protocol for Mp750Protocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], _first: bool) -> Vec<Step> {
        let c = colors.first().copied().unwrap_or_default();
        vec![Step::Write(report(&[
            0x01,
            0x04,
            c.r,
            c.g,
            c.b,
            MP750_SPEED_NORMAL,
        ]))]
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let speed = |mode: ModeInfo| {
            mode.with_speed(
                MP750_SPEED_SLOWEST,
                MP750_SPEED_FASTEST,
                MP750_SPEED_INDEX_NORMAL,
            )
        };
        vec![
            ModeInfo::new("Static", MP750_MODE_STATIC).with_per_led_colors(),
            speed(ModeInfo::new("Blink", MP750_MODE_BLINK)).with_per_led_colors(),
            speed(ModeInfo::new("Breathing", MP750_MODE_BREATHING)).with_per_led_colors(),
            speed(ModeInfo::new("Color Cycle", MP750_MODE_COLOR_CYCLE)),
            speed(ModeInfo::new("Breath Cycle", MP750_MODE_BREATH_CYCLE)),
            ModeInfo::new("Turn Off", MP750_MODE_OFF),
        ]
    }

    fn mode_plan(
        &self,
        _zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        // SetMode() keeps the last colour; bootrgb only knows the new one
        let color = colors.first().copied().unwrap_or_default();
        let mut steps = vec![mp750_update(mode.value, settings.speed, color)];
        if settings.color_mode == ColorMode::PerLed {
            // DeviceUpdateLEDs() -> SetColor()
            steps.push(mp750_update(mode.value, settings.speed, color));
        }
        ModePlan::effect(steps)
    }
}

// ---------------------------------------------------------------------------
// MasterMouse
// ---------------------------------------------------------------------------

const MM_MODE_CUSTOM: u8 = 0xB0;
const MM5XX_COMMAND: u8 = 0x2C;
const MM7XX_COMMAND: u8 = 0x2B;

// `CM_MM_MODE_*` and `CM_MM_SPEED_*` (MasterMouse; the MM711 uses the same
// mode numbers with other speeds).
const MM_MODE_STATIC: u32 = 0;
const MM_MODE_BREATHING: u32 = 1;
const MM_MODE_SPECTRUM_CYCLE: u32 = 2;
const MM_MODE_STARS: u32 = 3;
const MM_MODE_INDICATOR: u32 = 4;
const MM_MODE_MULTILAYER: u32 = 224;
const MM_MODE_OFF: u32 = 254;
const MM_SPEED_1: u32 = 0x3C;
const MM_SPEED_3: u32 = 0x31;
const MM_SPEED_5: u32 = 0x26;
const MM711_SPEED_SLOWEST: u32 = 0x5F;
const MM711_SPEED_NORMAL: u32 = 0x38;
const MM711_SPEED_FASTEST: u32 = 0x20;
const MM712_MODE_STATIC: u32 = 0;
const MM712_MODE_BREATHING: u32 = 1;
const MM712_MODE_SPECTRUM_CYCLE: u32 = 2;
const MM712_MODE_OFF: u32 = 3;
const MM712_MODE_DIRECT: u32 = 4;
const MM712_SPEED_SLOWEST: u32 = 0;
const MM712_SPEED_NORMAL: u32 = 2;
const MM712_SPEED_FASTEST: u32 = 4;
const MM_BRIGHTNESS_MAX: u32 = 0xFF;
const MM_BRIGHTNESS_MAX_SPECTRUM: u32 = 0x7F;

/// Speed fields without `MODE_FLAG_HAS_SPEED` (OpenRGB sets them on some
/// static modes; the speed is still sent).
fn with_hidden_speed(mut mode: ModeInfo, min: u32, max: u32, default: u32) -> ModeInfo {
    mode.speed_min = min;
    mode.speed_max = max;
    mode.defaults.speed = default;
    mode
}

/// The modes of the MasterMouse family and the MM711/MM712 share this
/// layout: Direct/custom with brightness, Static, Breathing, Spectrum
/// Cycle.
fn mm_colour_mode(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value)
        .with_mode_colors(1, 1, &[Rgb::BLACK])
        .with_brightness(0, MM_BRIGHTNESS_MAX, MM_BRIGHTNESS_MAX)
}

fn mm_direct(value: u32) -> ModeInfo {
    ModeInfo::new("Direct", value)
        .with_per_led_colors()
        .with_brightness(0, MM_BRIGHTNESS_MAX, MM_BRIGHTNESS_MAX)
}

fn mm_spectrum(min: u32, max: u32, default: u32) -> ModeInfo {
    ModeInfo::new("Spectrum Cycle", MM_MODE_SPECTRUM_CYCLE)
        .with_speed(min, max, default)
        .with_brightness(0, MM_BRIGHTNESS_MAX_SPECTRUM, MM_BRIGHTNESS_MAX_SPECTRUM)
}

/// A write+read command.
fn command(bytes: &[u8]) -> Step {
    Step::WriteRead(report(bytes))
}

pub(crate) struct MasterMouseProtocol {
    mm5xx: bool,
}

impl MasterMouseProtocol {
    pub(crate) fn new(product_id: u16) -> MasterMouseProtocol {
        MasterMouseProtocol {
            mm5xx: product_id == PID_MM530 || product_id == PID_MM531,
        }
    }

    /// Wheel, (buttons on MM530), logo.
    pub(crate) fn led_count(&self) -> usize {
        if self.mm5xx {
            3
        } else {
            2
        }
    }

    fn command(&self) -> u8 {
        if self.mm5xx {
            MM5XX_COMMAND
        } else {
            MM7XX_COMMAND
        }
    }

    fn direct_packet(&self, colors: &[Rgb]) -> Vec<u8> {
        let get = |index: usize| colors.get(index).copied().unwrap_or_default();
        let wheel = get(0);
        let (buttons, logo) = if self.mm5xx {
            (get(1), get(2))
        } else {
            (Rgb::BLACK, get(1))
        };
        let (buttons_at, wheel_at) = if self.mm5xx { (5, 11) } else { (11, 5) };

        let mut buffer = report(&[0x51, 0xA8, 0x00, 0x00]);
        buffer[buttons_at..buttons_at + 3].copy_from_slice(&[buttons.r, buttons.g, buttons.b]);
        buffer[8..11].copy_from_slice(&[logo.r, logo.g, logo.b]);
        buffer[wheel_at..wheel_at + 3].copy_from_slice(&[wheel.r, wheel.g, wheel.b]);
        buffer
    }
}

impl MasterMouseProtocol {
    /// `CMMMController::SendUpdate()` with one colour.
    fn send_update(&self, mode: u8, speed: u8, color: Rgb, brightness: u8) -> Vec<Step> {
        let zoned = mode == MM_MODE_CUSTOM || u32::from(mode) == MM_MODE_MULTILAYER;
        let mut steps = if zoned {
            vec![command(&[0x51, 0x30, 0x00, 0x00])]
        } else {
            vec![
                command(&[0x41, 0x80]),
                command(&[0x51, 0x28, 0x00, 0x00, mode]),
            ]
        };

        let nfi = match u32::from(mode) {
            MM_MODE_STATIC | MM_MODE_SPECTRUM_CYCLE => 0x00,
            _ => 0x20,
        };
        if u32::from(mode) != MM_MODE_OFF {
            let mut buffer = report(&[
                0x51,
                self.command(),
                0x00,
                0x00,
                mode,
                speed,
                nfi,
                0xFF,
                0xFF,
                brightness,
                color.r,
                color.g,
                color.b,
                0x00,
                0x00,
                0x00,
            ]);
            for byte in &mut buffer[17..] {
                *byte = 0xFF;
            }
            steps.push(Step::WriteRead(buffer));
        }

        if zoned {
            steps.push(command(&[0x51, 0x28, 0x00, 0x00, mode]));
        }
        steps
    }

    /// `CMMMController::SendUpdate()` with two colours (Stars).
    fn send_update_two(
        &self,
        mode: u8,
        speed: u8,
        one: Rgb,
        two: Rgb,
        brightness: u8,
    ) -> Vec<Step> {
        let mut buffer = report(&[
            0x51,
            self.command(),
            0x00,
            0x00,
            mode,
            speed,
            0x00,
            0x21,
            0xFF,
            brightness,
            one.r,
            one.g,
            one.b,
            two.r,
            two.g,
            two.b,
        ]);
        for byte in &mut buffer[17..] {
            *byte = 0xFF;
        }
        vec![
            command(&[0x51, 0x28, 0x00, 0x00, mode]),
            Step::WriteRead(buffer),
        ]
    }
}

impl Protocol for MasterMouseProtocol {
    fn modes(&self) -> Vec<ModeInfo> {
        vec![
            mm_direct(u32::from(MM_MODE_CUSTOM)),
            with_hidden_speed(
                mm_colour_mode("Static", MM_MODE_STATIC),
                MM_SPEED_1,
                MM_SPEED_5,
                MM_SPEED_3,
            ),
            mm_colour_mode("Breathing", MM_MODE_BREATHING)
                .with_speed(MM_SPEED_1, MM_SPEED_5, MM_SPEED_3),
            mm_spectrum(MM_SPEED_1, MM_SPEED_5, MM_SPEED_3),
            ModeInfo::new("Stars", MM_MODE_STARS)
                .with_speed(MM_SPEED_1, MM_SPEED_5, MM_SPEED_3)
                .with_mode_colors(2, 2, &[Rgb::BLACK, Rgb::BLACK])
                .with_brightness(0, MM_BRIGHTNESS_MAX, MM_BRIGHTNESS_MAX),
            ModeInfo::new("Indicator", MM_MODE_INDICATOR),
            ModeInfo::new("Turn Off", MM_MODE_OFF),
        ]
    }

    fn mode_plan(
        &self,
        _zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        let speed = byte(settings.speed);
        let brightness = byte(settings.brightness);
        let specific = settings.color_mode == ColorMode::ModeSpecific;
        let one = if specific {
            mode_color(settings, 0)
        } else {
            Rgb::BLACK
        };

        if mode.value == u32::from(MM_MODE_CUSTOM) {
            // The first direct update's setup with this brightness, then
            // DeviceUpdateLEDs() with the colours scaled by it
            let mut steps = vec![command(&[0x41, 0x80])];
            steps.extend(self.send_update(MM_MODE_CUSTOM, speed, Rgb::BLACK, brightness));
            let scaled: Vec<Rgb> = colors
                .iter()
                .map(|&c| apply_brightness(c, settings.brightness))
                .collect();
            steps.push(Step::WriteRead(self.direct_packet(&scaled)));
            return ModePlan::direct(steps);
        }

        if mode.value == MM_MODE_STARS {
            let two = if specific {
                mode_color(settings, 1)
            } else {
                Rgb::BLACK
            };
            return ModePlan::effect(self.send_update_two(
                byte(mode.value),
                speed,
                one,
                two,
                brightness,
            ));
        }

        ModePlan::effect(self.send_update(byte(mode.value), speed, one, brightness))
    }

    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            // SendInitPacket(), then SendUpdate(CUSTOM, speed 0, black, 0xFF)
            steps.push(Step::WriteRead(report(&[0x41, 0x80])));
            steps.push(Step::WriteRead(report(&[0x51, 0x30, 0x00, 0x00])));

            let mut mode = report_filled(&[0x51, self.command(), 0x00, 0x00], 0x00);
            mode[5] = MM_MODE_CUSTOM;
            mode[6] = 0x00;
            mode[7] = 0x20;
            mode[8] = 0xFF;
            mode[9] = 0xFF;
            mode[10] = 0xFF;
            for byte in &mut mode[17..] {
                *byte = 0xFF;
            }
            steps.push(Step::WriteRead(mode));
            steps.push(Step::WriteRead(report(&[
                0x51,
                0x28,
                0x00,
                0x00,
                MM_MODE_CUSTOM,
            ])));
        }

        steps.push(Step::WriteRead(self.direct_packet(colors)));
        steps
    }
}

// ---------------------------------------------------------------------------
// MM711 and MM712
// ---------------------------------------------------------------------------

pub(crate) struct Mm711Protocol;

impl Protocol for Mm711Protocol {
    fn modes(&self) -> Vec<ModeInfo> {
        vec![
            mm_direct(u32::from(MM_MODE_CUSTOM)),
            with_hidden_speed(
                mm_colour_mode("Static", MM_MODE_STATIC),
                MM711_SPEED_SLOWEST,
                MM711_SPEED_FASTEST,
                MM711_SPEED_NORMAL,
            ),
            mm_colour_mode("Breathing", MM_MODE_BREATHING).with_speed(
                MM711_SPEED_SLOWEST,
                MM711_SPEED_FASTEST,
                MM711_SPEED_NORMAL,
            ),
            mm_spectrum(MM711_SPEED_SLOWEST, MM711_SPEED_FASTEST, MM711_SPEED_NORMAL),
            ModeInfo::new("Indicator", MM_MODE_INDICATOR),
            ModeInfo::new("Turn Off", MM_MODE_OFF),
        ]
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        state: ModeState,
    ) -> ModePlan {
        if mode.value == u32::from(MM_MODE_CUSTOM) {
            // DeviceUpdateMode() sends nothing; DeviceUpdateLEDs() the
            // colours scaled by the brightness
            let scaled: Vec<Rgb> = colors
                .iter()
                .map(|&c| apply_brightness(c, settings.brightness))
                .collect();
            return ModePlan::direct(self.plan(zones, &scaled, !state.direct));
        }

        let color = if settings.color_mode == ColorMode::ModeSpecific {
            mode_color(settings, 0)
        } else {
            Rgb::BLACK
        };
        let value = byte(mode.value);
        ModePlan::effect(vec![
            command(&[
                0x51,
                0x2B,
                0x00,
                0x00,
                value,
                byte(settings.speed),
                0x20,
                0xFF,
                0xFF,
                byte(settings.brightness),
                color.r,
                color.g,
                color.b,
            ]),
            command(&[0x51, 0x28, 0x00, 0x00, value]),
        ])
    }

    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let wheel = colors.first().copied().unwrap_or_default();
        let logo = colors.get(1).copied().unwrap_or_default();
        let mut steps = Vec::new();

        if first {
            steps.push(Step::WriteRead(report(&[0x41, 0x80])));
        }

        steps.push(Step::WriteRead(report(&[
            0x51, 0xA8, 0x00, 0x00, wheel.r, wheel.g, wheel.b, logo.r, logo.g, logo.b,
        ])));
        steps
    }
}

pub(crate) struct Mm712Protocol;

impl Protocol for Mm712Protocol {
    fn modes(&self) -> Vec<ModeInfo> {
        let mut direct = ModeInfo::new("Direct", MM712_MODE_DIRECT).with_per_led_colors();
        // Brightness fields without the flag, as in OpenRGB
        direct.brightness_max = MM_BRIGHTNESS_MAX;
        direct.defaults.brightness = MM_BRIGHTNESS_MAX;

        vec![
            direct,
            with_hidden_speed(
                mm_colour_mode("Static", MM712_MODE_STATIC),
                MM712_SPEED_SLOWEST,
                MM712_SPEED_FASTEST,
                MM712_SPEED_NORMAL,
            ),
            mm_colour_mode("Breathing", MM712_MODE_BREATHING).with_speed(
                MM712_SPEED_SLOWEST,
                MM712_SPEED_FASTEST,
                MM712_SPEED_NORMAL,
            ),
            ModeInfo::new("Spectrum Cycle", MM712_MODE_SPECTRUM_CYCLE)
                .with_speed(MM712_SPEED_SLOWEST, MM712_SPEED_FASTEST, MM712_SPEED_NORMAL)
                .with_brightness(0, MM_BRIGHTNESS_MAX_SPECTRUM, MM_BRIGHTNESS_MAX_SPECTRUM),
            ModeInfo::new("Off", MM712_MODE_OFF),
        ]
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        if mode.value == MM712_MODE_DIRECT {
            return ModePlan::direct(self.plan(zones, colors, true));
        }

        let color = if settings.color_mode == ColorMode::ModeSpecific {
            mode_color(settings, 0)
        } else {
            Rgb::BLACK
        };
        let value = byte(mode.value);
        ModePlan::effect(vec![
            Step::Write(report(&[0x5A, 0x81, 0x01])),
            command(&[
                0x4C,
                0x81,
                0x04,
                value,
                0xFF,
                byte(settings.brightness),
                byte(settings.speed),
                color.r,
                color.g,
                color.b,
                0xFF,
            ]),
            command(&[0x4C, 0x81, 0x08, value]),
        ])
    }

    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let c = colors.first().copied().unwrap_or_default();
        let mut steps = Vec::new();

        if first {
            steps.push(Step::Write(report(&[0x5A, 0x81, 0x02])));
        }

        steps.push(Step::Write(report(&[0x5A, 0x81, 0x03, c.r, c.g, c.b])));
        steps
    }
}

// ---------------------------------------------------------------------------
// Radeon RX 6000
// ---------------------------------------------------------------------------

const R6000_MODE_DIRECT: u8 = 0x00;
const R6000_MODE_BREATHE: u32 = 0x01;
const R6000_MODE_COLOR_CYCLE: u32 = 0x02;
const R6000_MODE_RAINBOW: u32 = 0x07;
const R6000_MODE_BOUNCE: u32 = 0x08;
const R6000_MODE_CHASE: u32 = 0x09;
const R6000_MODE_SWIRL: u32 = 0x0A;
const R6000_MODE_OFF: u32 = 0xFF;
const R6000_CYCLE_SPEED_SLOWEST: u32 = 0x96;
const R6000_CYCLE_SPEED_NORMAL: u32 = 0x80;
const R6000_CYCLE_SPEED_FASTEST: u32 = 0x68;
const R6000_RAINBOW_SPEED_SLOWEST: u32 = 0x78;
const R6000_RAINBOW_SPEED_NORMAL: u32 = 0x6B;
const R6000_RAINBOW_SPEED_FASTEST: u32 = 0x60;
const R6000_BREATHE_SPEED_SLOWEST: u32 = 0x3C;
const R6000_BREATHE_SPEED_NORMAL: u32 = 0x31;
const R6000_BREATHE_SPEED_FASTEST: u32 = 0x26;

pub(crate) struct GpuProtocol {
    pub rx6900: bool,
}

impl GpuProtocol {
    /// `CMR6000Controller::SetMode()` / `SendUpdate()`.
    fn update(
        &self,
        mode: u8,
        speed: u8,
        c1: Rgb,
        c2: Rgb,
        random: u8,
        brightness: u8,
    ) -> Vec<Step> {
        if u32::from(mode) == R6000_MODE_OFF {
            return vec![Step::Write(report(&[0x41, 0x43]))];
        }

        let mut steps = vec![Step::WriteRead(report(&[0x41, 0x80]))];

        if self.rx6900 {
            steps.push(Step::WriteRead(report(&[
                0x51, 0x9C, 0x01, 0x00, c1.r, c1.g, c1.b, c2.r, c2.g, c2.b,
            ])));
        }

        let cycle = u32::from(mode) == R6000_MODE_COLOR_CYCLE;
        let mut main = report_filled(&[], 0xFF);
        main[1..8].copy_from_slice(&[0x51, 0x2C, 0x01, 0x00, mode, speed, random]);
        main[0x08] = match u32::from(mode) {
            R6000_MODE_BREATHE => 0x03,
            R6000_MODE_RAINBOW => 0x05,
            R6000_MODE_CHASE => 0xC3,
            R6000_MODE_SWIRL => 0x4A,
            _ => 0xFF,
        };
        main[0x0A] = brightness;
        main[0x0B..0x0E].copy_from_slice(&if cycle { [0xFF; 3] } else { [c1.r, c1.g, c1.b] });
        main[0x0E..0x11].copy_from_slice(&[0x00, 0x00, 0x00]);
        steps.push(Step::Write(main));

        let mut config = report(&[0x51, 0xA0, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x05, 0x06]);
        for byte in &mut config[0x0B..0x1A] {
            *byte = mode;
        }
        steps.push(Step::WriteRead(config));
        steps.push(Step::WriteRead(report(&[0x51, 0x28, 0x00, 0x00, 0xE0])));
        steps
    }
}

impl Protocol for GpuProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], _first: bool) -> Vec<Step> {
        // Direct: speed 0xFF, second colour black, options 0, brightness 0xFF
        let c = colors.first().copied().unwrap_or_default();
        self.update(R6000_MODE_DIRECT, 0xFF, c, Rgb::BLACK, 0x00, 0xFF)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let mut direct = ModeInfo::new("Direct", u32::from(R6000_MODE_DIRECT))
            .with_per_led_colors()
            .with_brightness(0, 0xFF, 0xFF);
        direct.defaults.speed = 0xFF;

        let mut modes = vec![
            ModeInfo::new("Off", R6000_MODE_OFF),
            direct,
            ModeInfo::new("Spectrum Cycle", R6000_MODE_COLOR_CYCLE)
                .with_speed(
                    R6000_CYCLE_SPEED_SLOWEST,
                    R6000_CYCLE_SPEED_FASTEST,
                    R6000_CYCLE_SPEED_NORMAL,
                )
                .with_brightness(0, 0xFF, 0x7F),
            ModeInfo::new("Breathing", R6000_MODE_BREATHE)
                .with_speed(
                    R6000_BREATHE_SPEED_SLOWEST,
                    R6000_BREATHE_SPEED_FASTEST,
                    R6000_BREATHE_SPEED_NORMAL,
                )
                .with_mode_colors(1, 1, &[Rgb::BLACK])
                .with_random_colors(),
        ];

        if self.rx6900 {
            let cycle_speed = |mode: ModeInfo| {
                mode.with_speed(
                    R6000_CYCLE_SPEED_SLOWEST,
                    R6000_CYCLE_SPEED_FASTEST,
                    R6000_CYCLE_SPEED_NORMAL,
                )
                .with_brightness(0, 0xFF, 0xFF)
            };
            modes.extend([
                ModeInfo::new("Rainbow Wave", R6000_MODE_RAINBOW)
                    .with_speed(
                        R6000_RAINBOW_SPEED_SLOWEST,
                        R6000_RAINBOW_SPEED_FASTEST,
                        R6000_RAINBOW_SPEED_NORMAL,
                    )
                    .with_brightness(0, 0xFF, 0xFF),
                cycle_speed(ModeInfo::new("Bounce", R6000_MODE_BOUNCE)),
                cycle_speed(ModeInfo::new("Chase", R6000_MODE_CHASE))
                    .with_mode_colors(2, 2, &[Rgb::BLACK, Rgb::BLACK])
                    .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
                cycle_speed(ModeInfo::new("Swirl", R6000_MODE_SWIRL))
                    .with_mode_colors(1, 1, &[Rgb::BLACK])
                    .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
            ]);
        }

        modes
    }

    fn mode_plan(
        &self,
        _zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        // DeviceUpdateMode() is DeviceUpdateLEDs()
        let c1 = settings
            .colors
            .first()
            .or(colors.first())
            .copied()
            .unwrap_or_default();
        let c2 = settings.colors.get(1).copied().unwrap_or(Rgb::BLACK);
        let brightness = if mode.has_brightness() {
            byte(settings.brightness)
        } else {
            0xFF
        };
        let random = match mode.value {
            R6000_MODE_BREATHE if settings.color_mode == ColorMode::Random => 0xA0,
            R6000_MODE_BREATHE => 0x20,
            R6000_MODE_SWIRL | R6000_MODE_CHASE => byte(settings.direction.openrgb_value()),
            _ => 0x00,
        };
        let steps = self.update(
            byte(mode.value),
            byte(settings.speed),
            c1,
            c2,
            random,
            brightness,
        );

        if mode.value == u32::from(R6000_MODE_DIRECT) {
            ModePlan::direct(steps)
        } else {
            ModePlan::effect(steps)
        }
    }
}

// ---------------------------------------------------------------------------
// RGB LED controller
// ---------------------------------------------------------------------------

const RGBC_MODE_MULTIPLE: u8 = 0x04;
const RGBC_MODE_STATIC: u32 = 0x00;
const RGBC_MODE_BREATHING: u32 = 0x01;
const RGBC_MODE_COLOR_CYCLE: u32 = 0x02;
const RGBC_MODE_STAR: u32 = 0x03;
const RGBC_MODE_OFF: u32 = 0xFE;
const RGBC_SPEED_BREATHING_SLOWEST: u32 = 0x3C;
const RGBC_SPEED_BREATHING_FASTEST: u32 = 0x26;
const RGBC_SPEED_COLOR_CYCLE_SLOWEST: u32 = 0x96;
const RGBC_SPEED_COLOR_CYCLE_FASTEST: u32 = 0x68;
const RGBC_SPEED_STAR_SLOWEST: u32 = 0x46;
const RGBC_SPEED_STAR_FASTEST: u32 = 0x32;

/// `CMRGBController::SendSetConfig()` (full config, single layer).
fn rgbc_set_config(mode: u8, speed: u8, brightness: u8, color_1: Rgb, color_2: Rgb) -> Step {
    let (brightness, color_1, color_2) = match u32::from(mode) {
        RGBC_MODE_COLOR_CYCLE => (0xDF, Rgb::WHITE, Rgb::BLACK),
        RGBC_MODE_OFF => (0x03, color_1, color_2),
        _ => (brightness, color_1, color_2),
    };
    let mut buffer = report(&[0x51, 0x2C, 0x00]);
    buffer[5] = mode;
    buffer[6] = speed;
    buffer[7] = if u32::from(mode) == RGBC_MODE_BREATHING {
        0x20
    } else {
        0x00
    };
    buffer[8] = if u32::from(mode) == RGBC_MODE_STAR {
        0x19
    } else {
        0xFF
    };
    buffer[9] = 0xFF;
    buffer[10] = brightness;
    buffer[11..14].copy_from_slice(&[color_1.r, color_1.g, color_1.b]);
    buffer[14..17].copy_from_slice(&[color_2.r, color_2.g, color_2.b]);
    for byte in &mut buffer[17..] {
        *byte = 0xFF;
    }
    Step::WriteRead(buffer)
}

pub(crate) struct RgbControllerProtocol;

impl Protocol for RgbControllerProtocol {
    fn modes(&self) -> Vec<ModeInfo> {
        let full = |mode: ModeInfo| mode.with_brightness(0, 0xFF, 0xFF);
        let mut custom =
            full(ModeInfo::new("Custom", u32::from(RGBC_MODE_MULTIPLE))).with_per_led_colors();
        // One colour slot without MODE_FLAG_HAS_MODE_SPECIFIC_COLOR, as in
        // OpenRGB
        custom.colors_min = 1;
        custom.colors_max = 1;
        custom.defaults.colors = vec![Rgb::BLACK];

        // Every mode goes through SetMode(), which ends with `50 55`: the
        // "save profile" bytes of the vendor's other protocols. Until
        // hardware shows it is only an apply here, treat each mode as one
        // the firmware may store: boot leaves a configured mode alone,
        // set-mode needs --force and the GUI throttles it.
        let modes = vec![
            full(ModeInfo::new("Static", RGBC_MODE_STATIC)).with_mode_colors(1, 1, &[Rgb::BLACK]),
            full(ModeInfo::new("Breathing", RGBC_MODE_BREATHING))
                .with_speed(
                    RGBC_SPEED_BREATHING_SLOWEST,
                    RGBC_SPEED_BREATHING_FASTEST,
                    RGBC_SPEED_BREATHING_SLOWEST,
                )
                .with_mode_colors(1, 1, &[Rgb::BLACK]),
            full(ModeInfo::new("Spectrum Cycle", RGBC_MODE_COLOR_CYCLE))
                .with_speed(
                    RGBC_SPEED_COLOR_CYCLE_SLOWEST,
                    RGBC_SPEED_COLOR_CYCLE_FASTEST,
                    RGBC_SPEED_COLOR_CYCLE_SLOWEST,
                )
                .with_random_colors(),
            full(ModeInfo::new("Star", RGBC_MODE_STAR))
                .with_speed(
                    RGBC_SPEED_STAR_SLOWEST,
                    RGBC_SPEED_STAR_FASTEST,
                    RGBC_SPEED_STAR_SLOWEST,
                )
                .with_mode_colors(2, 2, &[Rgb::BLACK, Rgb::BLACK]),
            custom,
            ModeInfo::new("Off", RGBC_MODE_OFF),
        ];
        modes
            .into_iter()
            .map(|mode| mode.with_flags(ModeFlags::AUTOMATIC_SAVE))
            .collect()
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        let specific = settings.color_mode == ColorMode::ModeSpecific;
        let color = |index: usize| {
            if specific {
                mode_color(settings, index)
            } else {
                Rgb::BLACK
            }
        };
        let value = byte(mode.value);

        // SetMode(): flow control, config, mode, apply (`50 55`), flow control
        let mut steps = vec![
            command(&[0x41, 0x01]),
            rgbc_set_config(
                value,
                byte(settings.speed),
                byte(settings.brightness),
                color(0),
                color(1),
            ),
            command(&[0x51, 0x28, 0x00, 0x00, value]),
            command(&[0x50, 0x55]),
            command(&[0x41, 0x00]),
        ];

        if value == RGBC_MODE_MULTIPLE {
            steps.extend(self.plan(zones, colors, false));
            return ModePlan::direct(steps);
        }
        ModePlan::effect(steps)
    }

    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], _first: bool) -> Vec<Step> {
        let get = |index: usize| colors.get(index).copied().unwrap_or_default();
        let custom_start = report(&[0x51, 0x30]);

        let mut custom = report(&[0x51, 0xA8]);
        for led in 0..RGB_LED_COUNT {
            let c = get(led);
            let at = 5 + led * 3;
            custom[at..at + 3].copy_from_slice(&[c.r, c.g, c.b]);
        }

        // SendSetConfig(MULTIPLE, speed 0, brightness 0xFF, colour 1, black)
        let first = get(0);
        let mut config = report_filled(&[0x51, 0x2C, 0x00], 0x00);
        config[5] = RGBC_MODE_MULTIPLE;
        config[6] = 0x00;
        config[7] = 0x00;
        config[8] = 0xFF;
        config[9] = 0xFF;
        config[10] = 0xFF;
        config[11..14].copy_from_slice(&[first.r, first.g, first.b]);
        config[14..17].copy_from_slice(&[0x00, 0x00, 0x00]);
        for byte in &mut config[17..] {
            *byte = 0xFF;
        }

        vec![
            Step::WriteRead(report(&[0x41, 0x80])),
            Step::WriteRead(custom_start.clone()),
            Step::WriteRead(custom),
            Step::WriteRead(report(&[0x51, 0x28, 0x00, 0x00, RGBC_MODE_MULTIPLE])),
            Step::WriteRead(custom_start),
            Step::WriteRead(config),
            // OpenRGB's SendApply() (`50 55`) is left out: possibly a save
            Step::WriteRead(report(&[0x41, 0x00])),
        ]
    }
}

// ---------------------------------------------------------------------------
// Monitors and the GD160 desk
// ---------------------------------------------------------------------------

/// The 7 packets of one side: header bytes, then the colour data.
fn side_packets(header: [u8; 5], data: &[u8]) -> Vec<Step> {
    let mut padded = data.to_vec();
    padded.resize(SIDE_DATA_LEN, 0x00);
    let mut steps = Vec::with_capacity(7);
    let mut offset = 0;

    for packet in 0..7u8 {
        let mut buffer = vec![0u8; PACKET_LEN];
        buffer[1] = if packet < 6 { packet } else { 0x86 };

        if packet == 0 {
            buffer[2..7].copy_from_slice(&header);
            buffer[7..].copy_from_slice(&padded[..FIRST_PACKET_DATA]);
            offset += FIRST_PACKET_DATA;
        } else {
            buffer[2..].copy_from_slice(&padded[offset..offset + PACKET_DATA]);
            offset += PACKET_DATA;
        }

        steps.push(Step::Write(buffer));
    }

    steps
}

const SIDE_MODE_SPECTRUM: u32 = 0x00;
const SIDE_MODE_RELOAD: u32 = 0x01;
const SIDE_MODE_RECOIL: u32 = 0x02;
const SIDE_MODE_BREATHING: u32 = 0x03;
const SIDE_MODE_REFILL: u32 = 0x04;
const SIDE_MODE_OFF: u32 = 0x06;
const SIDE_MODE_CUSTOM: u32 = 0xFE;
const SIDE_MODE_DIRECT: u32 = 0xFF;
const SIDE_SPEED_MAX: u32 = 0x04;

/// The modes of the monitors and the desk; `off_value` is what OpenRGB
/// gives "Off" (the monitor's copies the spectrum value).
fn side_modes(spectrum_name: &str, off_value: u32) -> Vec<ModeInfo> {
    let saved = |mode: ModeInfo| mode.with_flags(ModeFlags::AUTOMATIC_SAVE);
    let effect = |name: &str, value: u32| {
        saved(ModeInfo::new(name, value))
            .with_speed(0, SIDE_SPEED_MAX, SIDE_SPEED_MAX / 2)
            .with_brightness(0, 0xFF, 0xFF)
    };
    let coloured =
        |name: &str, value: u32| effect(name, value).with_mode_colors(1, 1, &[Rgb::BLACK]);

    vec![
        ModeInfo::new("Direct", SIDE_MODE_DIRECT).with_per_led_colors(),
        effect(spectrum_name, SIDE_MODE_SPECTRUM),
        coloured("Reload", SIDE_MODE_RELOAD),
        coloured("Recoil", SIDE_MODE_RECOIL),
        coloured("Breathing", SIDE_MODE_BREATHING),
        coloured("Refill", SIDE_MODE_REFILL),
        ModeInfo::new("Custom", SIDE_MODE_CUSTOM)
            .with_per_led_colors()
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
            .with_brightness(0, 0xFF, 0xFF),
        saved(ModeInfo::new("Off", off_value)),
    ]
}

/// `SetMode()` of the monitor and the desk for one side.
fn side_mode_packet(side: u8, mode: u8, color: Rgb, speed: u8, brightness: u8) -> Step {
    let off = u32::from(mode) == SIDE_MODE_OFF;
    Step::Write(report(&[
        0x80,
        if off { 0x0F } else { 0x0B },
        0x02,
        side,
        mode,
        if off { 0x00 } else { 0x08 },
        speed,
        brightness,
        color.r,
        color.g,
        color.b,
    ]))
}

/// Mode packets for the given sides of a monitor or the desk.
fn side_mode_plan(
    sides: &[(u8, &[Rgb])],
    mode: &ModeInfo,
    settings: &ModeSettings,
    state: ModeState,
) -> Vec<Step> {
    let mut steps = Vec::new();
    let leave_software = |steps: &mut Vec<Step>| {
        if state.direct {
            for &(side, _) in sides {
                steps.push(Step::Write(report(&[0x80, 0x07, 0x02, side, 0x00, 0x00])));
            }
        }
    };

    match mode.value {
        SIDE_MODE_CUSTOM => {
            leave_software(&mut steps);
            for &(side, colors) in sides {
                steps.extend(side_packets(
                    [0x10, 0x02, side, 0x80, byte(settings.brightness)],
                    &rgb_bytes(colors),
                ));
            }
        }
        SIDE_MODE_DIRECT => {}
        value => {
            let color = match value {
                SIDE_MODE_SPECTRUM | SIDE_MODE_OFF => Rgb::BLACK,
                _ => mode_color(settings, 0),
            };
            leave_software(&mut steps);
            for &(side, _) in sides {
                steps.push(side_mode_packet(
                    side,
                    byte(value),
                    color,
                    byte(settings.speed),
                    byte(settings.brightness),
                ));
            }
        }
    }

    steps
}

pub(crate) struct MonitorProtocol;

impl Protocol for MonitorProtocol {
    fn modes(&self) -> Vec<ModeInfo> {
        side_modes("Spectrum cycle", SIDE_MODE_SPECTRUM)
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        state: ModeState,
    ) -> ModePlan {
        if mode.name == "Direct" {
            return ModePlan::direct(self.plan(zones, colors, !state.direct));
        }
        ModePlan::effect(side_mode_plan(&[(0x02, colors)], mode, settings, state))
    }

    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            steps.push(Step::Write(report(&[0x80, 0x07, 0x02, 0x02, 0x00, 0x01])));
        }

        steps.extend(side_packets(
            [0x07, 0x02, 0x02, 0x01, 0x80],
            &rgb_bytes(colors),
        ));
        steps
    }
}

pub(crate) struct Gd160Protocol;

impl Protocol for Gd160Protocol {
    fn modes(&self) -> Vec<ModeInfo> {
        side_modes("Spectrum Cycle", SIDE_MODE_OFF)
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        state: ModeState,
    ) -> ModePlan {
        if mode.name == "Direct" {
            return ModePlan::direct(self.plan(zones, colors, !state.direct));
        }
        let front = if zones.is_empty() {
            &[][..]
        } else {
            zone_colors(zones, colors, 0)
        };
        let back = if zones.len() > 1 {
            zone_colors(zones, colors, 1)
        } else {
            &[][..]
        };
        ModePlan::effect(side_mode_plan(
            &[(0x01, front), (0x02, back)],
            mode,
            settings,
            state,
        ))
    }

    fn plan(&self, zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            for side in 1..=2u8 {
                steps.push(Step::Write(report(&[0x80, 0x07, 0x02, side, 0x00, 0x01])));
            }
        }

        for side in 1..=2u8 {
            let data = rgb_bytes(zone_colors(zones, colors, usize::from(side - 1)));
            steps.extend(side_packets([0x07, 0x02, side, 0x01, 0xFF], &data));
        }

        steps
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    fn plan_for(
        protocol: &dyn Protocol,
        zones: &[ZoneInfo],
        name: &str,
        edit: impl FnOnce(&mut ModeSettings),
        colors: &[Rgb],
        state: ModeState,
    ) -> ModePlan {
        let modes = protocol.modes();
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let mut settings = mode.settings(&ModeChoice::new(name));
        edit(&mut settings);
        protocol.mode_plan(zones, mode, &settings, colors, state)
    }

    #[test]
    fn mode_lists_are_consistent() {
        let protocols: Vec<(Box<dyn Protocol>, usize)> = vec![
            (Box::new(Mp750Protocol), 6),
            (Box::new(MasterMouseProtocol::new(PID_MM530)), 7),
            (
                Box::new(MasterMouseProtocol::new(super::super::PID_MM720)),
                7,
            ),
            (Box::new(Mm711Protocol), 6),
            (Box::new(Mm712Protocol), 5),
            (Box::new(GpuProtocol { rx6900: false }), 4),
            (Box::new(GpuProtocol { rx6900: true }), 8),
            (Box::new(RgbControllerProtocol), 6),
            (Box::new(MonitorProtocol), 8),
            (Box::new(Gd160Protocol), 8),
        ];
        for (protocol, count) in protocols {
            let modes = protocol.modes();
            assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
            assert_eq!(modes.len(), count);
        }
        let monitor = MonitorProtocol.modes();
        assert!(monitor[1..].iter().all(|m| m.saves_automatically()));
        assert!(!monitor[0].saves_automatically());
        // Every RGB controller mode ends with `50 55`, which may be stored
        assert!(RgbControllerProtocol
            .modes()
            .iter()
            .all(|m| m.saves_automatically()));
    }

    #[test]
    fn mp750_mode_packets() {
        let plan = plan_for(
            &Mp750Protocol,
            &[],
            "Breathing",
            |s| s.speed = 8,
            &[RED],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 2);
        assert_eq!(&r[0][..7], &[0, 0x03, 0x04, 0x11, 0x22, 0x33, 0x00]);
        let plan = plan_for(
            &Mp750Protocol,
            &[],
            "Color Cycle",
            |s| s.speed = 0,
            &[RED],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 1);
        assert_eq!(&r[0][..7], &[0, 0x04, 0x04, 0xFF, 0, 0, 0]);
    }

    #[test]
    fn master_mouse_mode_packets() {
        let mm720 = MasterMouseProtocol::new(super::super::PID_MM720);
        let plan = plan_for(
            &mm720,
            &[],
            "Breathing",
            |s| {
                s.speed = 0x26;
                s.brightness = 0x40;
                s.colors = vec![BLUE];
            },
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 3);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(&r[1][..6], &[0, 0x51, 0x28, 0, 0, 0x01]);
        assert_eq!(
            &r[2][..17],
            &[0, 0x51, 0x2B, 0, 0, 0x01, 0x26, 0x20, 0xFF, 0xFF, 0x40, 0x44, 0x55, 0x66, 0, 0, 0]
        );
        assert!(r[2][17..].iter().all(|&b| b == 0xFF));

        let mm530 = MasterMouseProtocol::new(PID_MM530);
        let plan = plan_for(
            &mm530,
            &[],
            "Stars",
            |s| s.colors = vec![RED, GREEN],
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 2);
        assert_eq!(&r[0][..6], &[0, 0x51, 0x28, 0, 0, 0x03]);
        assert_eq!(
            &r[1][..17],
            &[
                0, 0x51, 0x2C, 0, 0, 0x03, 0x31, 0x00, 0x21, 0xFF, 0xFF, 0x11, 0x22, 0x33, 0x77,
                0x88, 0x99
            ]
        );

        let plan = plan_for(&mm530, &[], "Turn Off", |_| {}, &[], ModeState::default());
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 2);

        // Direct at full brightness is the first direct update
        let plan = plan_for(
            &mm720,
            &[],
            "Direct",
            |_| {},
            &[RED, BLUE],
            ModeState::default(),
        );
        assert!(plan.direct);
        assert_eq!(plan.steps, mm720.plan(&[], &[RED, BLUE], true));
        let plan = plan_for(
            &mm720,
            &[],
            "Direct",
            |s| s.brightness = 0,
            &[RED, BLUE],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r[2][10], 0x00);
        assert!(r[4][5..11].iter().all(|&b| b == 0));
    }

    #[test]
    fn mm711_and_mm712_mode_packets() {
        let plan = plan_for(
            &Mm711Protocol,
            &[],
            "Static",
            |s| s.colors = vec![RED],
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(
            &r[0][..14],
            &[0, 0x51, 0x2B, 0, 0, 0x00, 0x38, 0x20, 0xFF, 0xFF, 0xFF, 0x11, 0x22, 0x33]
        );
        assert_eq!(&r[1][..6], &[0, 0x51, 0x28, 0, 0, 0x00]);

        let plan = plan_for(
            &Mm712Protocol,
            &[],
            "Spectrum Cycle",
            |s| s.speed = 4,
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 3);
        assert!(matches!(plan.steps[0], Step::Write(_)));
        assert_eq!(&r[0][..4], &[0, 0x5A, 0x81, 0x01]);
        assert_eq!(
            &r[1][..13],
            &[0, 0x4C, 0x81, 0x04, 0x02, 0xFF, 0x7F, 0x04, 0, 0, 0, 0xFF, 0]
        );
        assert_eq!(&r[2][..6], &[0, 0x4C, 0x81, 0x08, 0x02, 0]);
    }

    #[test]
    fn gpu_mode_packets() {
        let gpu = GpuProtocol { rx6900: true };
        let plan = plan_for(
            &gpu,
            &[],
            "Chase",
            |s| {
                s.direction = Direction::Right;
                s.colors = vec![RED, BLUE];
            },
            &[GREEN],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 5);
        assert_eq!(
            &r[1][..11],
            &[0, 0x51, 0x9C, 0x01, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
        );
        assert_eq!(
            &r[2][..0x0E],
            &[0, 0x51, 0x2C, 0x01, 0, 0x09, 0x80, 0x01, 0xC3, 0xFF, 0xFF, 0x11, 0x22, 0x33]
        );

        let plan = plan_for(
            &gpu,
            &[],
            "Breathing",
            |s| s.color_mode = ColorMode::Random,
            &[GREEN],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(&r[2][5..0x0B], &[0x01, 0x31, 0xA0, 0x03, 0xFF, 0xFF]);

        let plan = plan_for(&gpu, &[], "Off", |_| {}, &[GREEN], ModeState::default());
        assert_eq!(reports(&plan.steps), vec![report(&[0x41, 0x43])]);

        let plan = plan_for(&gpu, &[], "Direct", |_| {}, &[GREEN], ModeState::default());
        assert!(plan.direct);
        assert_eq!(plan.steps, gpu.plan(&[], &[GREEN], false));
    }

    #[test]
    fn rgb_controller_mode_packets() {
        let plan = plan_for(
            &RgbControllerProtocol,
            &[],
            "Star",
            |s| s.colors = vec![RED, BLUE],
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 5);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x01]);
        assert_eq!(
            &r[1][..17],
            &[
                0, 0x51, 0x2C, 0, 0, 0x03, 0x46, 0x00, 0x19, 0xFF, 0xFF, 0x11, 0x22, 0x33, 0x44,
                0x55, 0x66
            ]
        );
        assert_eq!(&r[2][..6], &[0, 0x51, 0x28, 0, 0, 0x03]);
        // OpenRGB's SendApply() before the closing flow control
        assert_eq!(&r[3][..3], &[0, 0x50, 0x55]);
        assert_eq!(&r[4][..3], &[0, 0x41, 0x00]);

        let plan = plan_for(
            &RgbControllerProtocol,
            &[],
            "Spectrum Cycle",
            |_| {},
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(
            &r[1][5..17],
            &[0x02, 0x96, 0x00, 0xFF, 0xFF, 0xDF, 0xFF, 0xFF, 0xFF, 0, 0, 0]
        );

        // Custom: the mode, then the direct update; its config equals the
        // direct update's
        let colors = [RED, BLUE, GREEN, Rgb::WHITE];
        let plan = plan_for(
            &RgbControllerProtocol,
            &[],
            "Custom",
            |_| {},
            &colors,
            ModeState::default(),
        );
        assert!(plan.direct);
        assert_eq!(plan.steps.len(), 5 + 7);
        let direct = RgbControllerProtocol.plan(&[], &colors, false);
        assert_eq!(rgbc_set_config(0x04, 0, 0xFF, RED, Rgb::BLACK), direct[5]);
    }

    #[test]
    fn monitor_and_desk_mode_packets() {
        let plan = plan_for(
            &MonitorProtocol,
            &[],
            "Reload",
            |s| {
                s.speed = 3;
                s.colors = vec![RED];
            },
            &[],
            ModeState {
                direct: true,
                colors_sent: true,
            },
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 2);
        assert_eq!(&r[0][..7], &[0, 0x80, 0x07, 0x02, 0x02, 0x00, 0x00]);
        assert_eq!(
            &r[1][..12],
            &[0, 0x80, 0x0B, 0x02, 0x02, 0x01, 0x08, 3, 0xFF, 0x11, 0x22, 0x33]
        );

        // "Off" of the monitor has the spectrum value in OpenRGB
        let plan = plan_for(
            &MonitorProtocol,
            &[],
            "Off",
            |_| {},
            &[],
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 1);
        assert_eq!(&r[0][..9], &[0, 0x80, 0x0B, 0x02, 0x02, 0x00, 0x08, 0, 0]);

        let colors = vec![RED; MONITOR_LEDS];
        let plan = plan_for(
            &MonitorProtocol,
            &[],
            "Custom",
            |s| s.brightness = 0x40,
            &colors,
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 7);
        assert_eq!(
            &r[0][..10],
            &[0, 0x00, 0x10, 0x02, 0x02, 0x80, 0x40, 0x11, 0x22, 0x33]
        );

        let zones = [
            ZoneInfo::fixed("Front Desk", GD160_LEDS_PER_SIDE),
            ZoneInfo::fixed("Back Desk", GD160_LEDS_PER_SIDE),
        ];
        let plan = plan_for(
            &Gd160Protocol,
            &zones,
            "Off",
            |_| {},
            &[],
            ModeState {
                direct: true,
                colors_sent: true,
            },
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 4);
        assert_eq!(&r[1][..7], &[0, 0x80, 0x07, 0x02, 0x02, 0x00, 0x00]);
        assert_eq!(&r[2][..8], &[0, 0x80, 0x0F, 0x02, 0x01, 0x06, 0x00, 0x00]);
        assert_eq!(&r[3][..5], &[0, 0x80, 0x0F, 0x02, 0x02]);

        let mut colors = vec![RED; GD160_LEDS_PER_SIDE];
        colors.extend(vec![BLUE; GD160_LEDS_PER_SIDE]);
        let plan = plan_for(
            &Gd160Protocol,
            &zones,
            "Custom",
            |_| {},
            &colors,
            ModeState::default(),
        );
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 14);
        assert_eq!(
            &r[7][..10],
            &[0, 0x00, 0x10, 0x02, 0x02, 0x80, 0xFF, 0x44, 0x55, 0x66]
        );

        let plan = plan_for(
            &Gd160Protocol,
            &zones,
            "Direct",
            |_| {},
            &colors,
            ModeState::default(),
        );
        assert!(plan.direct);
        assert_eq!(plan.steps, Gd160Protocol.plan(&zones, &colors, true));
    }

    fn reports(steps: &[Step]) -> Vec<Vec<u8>> {
        steps.iter().map(|s| s.report().to_vec()).collect()
    }

    const RED: Rgb = Rgb::new(0x11, 0x22, 0x33);
    const BLUE: Rgb = Rgb::new(0x44, 0x55, 0x66);
    const GREEN: Rgb = Rgb::new(0x77, 0x88, 0x99);

    #[test]
    fn mp750_static_packet() {
        let steps = Mp750Protocol.plan(&[], &[RED], true);
        assert_eq!(steps.len(), 1);
        assert_eq!(
            &steps[0].report()[..8],
            &[0, 0x01, 0x04, 0x11, 0x22, 0x33, 0x80, 0]
        );
        assert!(matches!(steps[0], Step::Write(_)));
    }

    #[test]
    fn master_mouse_layouts() {
        let mm530 = MasterMouseProtocol::new(PID_MM530);
        assert_eq!(mm530.led_count(), 3);
        let r = reports(&mm530.plan(&[], &[RED, BLUE, GREEN], false));
        assert_eq!(r.len(), 1);
        // wheel at 11-13, buttons at 5-7, logo at 8-10
        assert_eq!(
            &r[0][..14],
            &[0, 0x51, 0xA8, 0, 0, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0x11, 0x22, 0x33]
        );

        let mm720 = MasterMouseProtocol::new(super::super::PID_MM720);
        assert_eq!(mm720.led_count(), 2);
        let r = reports(&mm720.plan(&[], &[RED, BLUE], true));
        assert_eq!(r.len(), 5);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(&r[1][..5], &[0, 0x51, 0x30, 0, 0]);
        assert_eq!(
            &r[2][..12],
            &[0, 0x51, 0x2B, 0, 0, 0xB0, 0x00, 0x20, 0xFF, 0xFF, 0xFF, 0]
        );
        assert!(r[2][17..].iter().all(|&b| b == 0xFF));
        assert_eq!(&r[3][..6], &[0, 0x51, 0x28, 0, 0, 0xB0]);
        // wheel at 5-7, logo at 8-10, buttons (black) at 11-13
        assert_eq!(
            &r[4][..14],
            &[0, 0x51, 0xA8, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0, 0, 0]
        );
    }

    #[test]
    fn mm711_packets() {
        let r = reports(&Mm711Protocol.plan(&[], &[RED, BLUE], true));
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(
            &r[1][..11],
            &[0, 0x51, 0xA8, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
        );
    }

    #[test]
    fn gpu_packets() {
        let r = reports(&GpuProtocol { rx6900: true }.plan(&[], &[RED], false));
        assert_eq!(r.len(), 5);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(
            &r[1][..11],
            &[0, 0x51, 0x9C, 0x01, 0, 0x11, 0x22, 0x33, 0, 0, 0]
        );
        assert_eq!(
            &r[2][..0x12],
            &[
                0, 0x51, 0x2C, 0x01, 0, 0x00, 0xFF, 0x00, 0xFF, 0xFF, 0xFF, 0x11, 0x22, 0x33, 0, 0,
                0, 0xFF
            ]
        );
        assert_eq!(
            &r[3][..0x0B],
            &[0, 0x51, 0xA0, 0x01, 0, 0, 0x03, 0, 0, 0x05, 0x06]
        );
        assert!(r[3][0x0B..0x1A].iter().all(|&b| b == 0));
        assert_eq!(&r[4][..6], &[0, 0x51, 0x28, 0, 0, 0xE0]);

        let r = reports(&GpuProtocol { rx6900: false }.plan(&[], &[RED], false));
        assert_eq!(r.len(), 4);
    }

    #[test]
    fn rgb_controller_packets() {
        let r = reports(&RgbControllerProtocol.plan(&[], &[RED, BLUE, GREEN, Rgb::WHITE], false));
        assert_eq!(r.len(), 7);
        assert_eq!(
            &r[2][..17],
            &[
                0, 0x51, 0xA8, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xFF,
                0xFF, 0xFF
            ]
        );
        assert_eq!(&r[3][..6], &[0, 0x51, 0x28, 0, 0, 0x04]);
        assert_eq!(
            &r[5][..17],
            &[0, 0x51, 0x2C, 0, 0, 0x04, 0, 0, 0xFF, 0xFF, 0xFF, 0x11, 0x22, 0x33, 0, 0, 0]
        );
        assert!(r[5][17..].iter().all(|&b| b == 0xFF));
        // no SendApply() (`50 55`): the colour path never sends it
        assert!(r.iter().all(|p| p[1..3] != [0x50, 0x55]));
        assert_eq!(&r[6][..3], &[0, 0x41, 0x00]);
    }

    #[test]
    fn monitor_packets() {
        let colors: Vec<Rgb> = (0..MONITOR_LEDS as u8).map(|i| Rgb::new(i, i, i)).collect();
        let r = reports(&MonitorProtocol.plan(&[], &colors, true));
        assert_eq!(r.len(), 8);
        assert_eq!(&r[0][..7], &[0, 0x80, 0x07, 0x02, 0x02, 0x00, 0x01]);
        assert_eq!(
            &r[1][..10],
            &[0, 0x00, 0x07, 0x02, 0x02, 0x01, 0x80, 0, 0, 0]
        );
        // LED 19 starts at data byte 57: first packet holds 58 bytes
        assert_eq!(r[1][7 + 57], 19);
        assert_eq!(&r[2][..5], &[0, 0x01, 19, 19, 20]);
        assert_eq!(r[7][1], 0x86);
    }

    #[test]
    fn gd160_packets() {
        let zones = [
            ZoneInfo::fixed("Front Desk", GD160_LEDS_PER_SIDE),
            ZoneInfo::fixed("Back Desk", GD160_LEDS_PER_SIDE),
        ];
        let mut colors = vec![RED; GD160_LEDS_PER_SIDE];
        colors.extend(vec![BLUE; GD160_LEDS_PER_SIDE]);
        let r = reports(&Gd160Protocol.plan(&zones, &colors, true));
        assert_eq!(r.len(), 2 + 14);
        assert_eq!(&r[1][..7], &[0, 0x80, 0x07, 0x02, 0x02, 0x00, 0x01]);
        assert_eq!(
            &r[2][..10],
            &[0, 0x00, 0x07, 0x02, 0x01, 0x01, 0xFF, 0x11, 0x22, 0x33]
        );
        assert_eq!(
            &r[9][..10],
            &[0, 0x00, 0x07, 0x02, 0x02, 0x01, 0xFF, 0x44, 0x55, 0x66]
        );
        assert_eq!(r[15][1], 0x86);
    }
}
