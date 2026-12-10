// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ROYUAN-based keyboards (USB vendor id 0x3151): Akko 3068B Plus,
//! Skyloong GK68HE Pro, Epomaker TH80 Pro (cable and dongle) and Attack
//! Shark K86.
//!
//! Ported from OpenRGB 1.1 `Controllers/RoyuanKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! shared `RoyuanKeyboardController` (feature-report framing, checksums,
//! `GET_LED_PARAMS` readback, `SET_LED_PARAMS`, `SET_DIRECT_COLOR`,
//! `SET_USERPIC`), its three profiles (`EpomakerLegacy`, `AkkoBSeries`,
//! `GK68HEPro`) and the zone/LED layouts of `RGBController_AkkoKeyboard`,
//! `RGBController_EpomakerController` and `RGBController_SkyloongGK68HEPro`.
//!
//! Detectors, all `REGISTER_HID_DETECTOR_I` (vendor, product, USB
//! interface), five in total:
//!
//! | Product | PID | Interface | Profile |
//! |---|---|---|---|
//! | Akko 3068B Plus | 0x4003 | 0 | Akko B series |
//! | Skyloong GK68HE Pro | 0x5029 | 2 | GK68HE Pro |
//! | Epomaker TH80 Pro (USB cable) | 0x4010 | 2 | legacy |
//! | Epomaker TH80 Pro (USB dongle) | 0x4011 | 2 | legacy |
//! | Attack Shark K86 (USB cable) | 0x4015 | 2 | legacy |
//!
//! Every report is a 64-byte feature report sent through hidraw with
//! report id 0 (65 bytes on the wire):
//!
//! - `SET_LED_PARAMS` 0x07: `[0x07, mode, speed, brightness, option |
//!   dazzle, R, G, B, checksum]`;
//! - `GET_LED_PARAMS` 0x87 (request `[0x87, 0 x6, checksum]`, answered by a
//!   feature report read: `[0x87, mode, speed, brightness, option, R, G,
//!   B]`);
//! - `SET_DIRECT_COLOR` 0x0E (GK68HE Pro): `[0x0E, R, G, B, 0 x4,
//!   checksum]`;
//! - `SET_USERPIC` 0x0C (GK68HE Pro): seven frames carrying a 128 slot RGB
//!   picture.
//!
//! Akko and GK68HE Pro use the one's complement checksum (`0xFF - sum`),
//! the legacy keyboards the "next power of two" checksum
//! (`npot(sum) - sum - 1`), over the bytes after the report id up to the
//! checksum byte. The Akko and GK68HE Pro speed byte counts backwards
//! (`speed_max - speed`).
//!
//! What `set_colors` does:
//!
//! - Legacy keyboards and the Akko have no direct mode. Their one LED
//!   ("Keyboard LEDs") is shown in the Static / "Always on" effect (mode 1)
//!   with one `SET_LED_PARAMS` report. The firmware keeps these settings
//!   itself (OpenRGB marks the modes as automatic save); there is no
//!   command that avoids it and none that saves explicitly.
//! - The GK68HE Pro has a Direct effect (0x15): `SET_LED_PARAMS` to select
//!   it, then `SET_DIRECT_COLOR` with the colour. This is used when all 67
//!   LEDs have one colour. When they differ, the "Custom Static Profile 1"
//!   path of OpenRGB is used: the 67 colours go into the 128 slot user
//!   picture of layer 0 (`SET_USERPIC`, 7 reports) and effect 0x0D is
//!   selected. The keyboard stores the user picture in its own memory, so
//!   `royuan_keyboard` is one of the `PERSISTENT_WRITE_DRIVERS` (the GUI
//!   writes it at most every two seconds).
//!
//! The brightness the keyboard reports at detection time is kept (and
//! 0 is replaced by the default), speed and the dazzle/option byte come from
//! OpenRGB's profile defaults. The GK68HE Pro's LED names (OpenRGB key
//! names, in LED order) are available from [`gk68he_pro_led_names`].
//!
//! Detection: the legacy keyboards are not probed at all (OpenRGB creates
//! their controller as soon as the node opens). Akko and GK68HE Pro send
//! one `GET_LED_PARAMS` request and expect the answer within five 80 ms
//! polls, exactly like OpenRGB; a node that does not answer is skipped. The
//! request does not change device state, so a dry run detects identically.
//!
//! Differences from OpenRGB:
//!
//! - one report per colour change (state fields are set first, then sent)
//!   instead of OpenRGB's "set mode, then set colour" that first sends the
//!   previous colour;
//! - the answer to `GET_LED_PARAMS` is also accepted when the kernel
//!   returns it without the leading report id byte;
//! - the Attack Shark K86 is labelled with its own vendor name.
//!
//! Lighting modes (49 in all, ported from the three `RGBController_*`
//! constructors and their `DeviceUpdateMode`):
//!
//! - Epomaker TH80 Pro / Attack Shark K86 (19): Off, Direct (the always-on
//!   effect), Breathing, Spectrum Cycle, Drift, Waves ripple, Stars twinkle,
//!   Steady stream, Reactive, Peaks rising one after another, Sine wave,
//!   Caispring Surging, Flowers blooming, Laser, Peak turn, Inclined Rain,
//!   Snow, Meteor, Through the snow (non trace). OpenRGB declares most of
//!   them with `MODE_COLORS_PER_LED | MODE_COLORS_RANDOM`, which is 3, so
//!   the initial colour mode of those is Random (both options are offered).
//!   The direction picks the option nibble (Drift left/right/up/down,
//!   Steady stream zig-zag/return, Caispring Surging out/in, Flowers
//!   blooming right/left, Peak turn anti-clockwise/clockwise); random
//!   colours switch the dazzle bit (0x08 instead of 0x07).
//! - Akko 3068B Plus (6): Off, Static, Breathing, Wave, Ripple, Reactive;
//!   the colour is the global colour (`SetColor(colors[0])`) after every
//!   mode report, as `DeviceUpdateMode` ends with `DeviceUpdateLEDs`.
//! - Skyloong GK68HE Pro (24): Direct, Static, Breathing, Spectrum Cycle,
//!   Wave, Ripple, Starlight, Stream, Reactive, Mountain Wave, Sine Wave,
//!   Color Spring, Flower Wave, Custom Static Profile 1 to 5, Kill Two
//!   Birds, Circle Wave, Colorful Cross, Snow Fall, Meteor, Traceless
//!   Snowstep. The effects use one mode colour (random = the "rainbow"
//!   option); the direction sits in the high option nibble.
//!
//! The lists are built once at detection. For the two keyboards with a
//! readback (Akko, GK68HE Pro) the detected state seeds what OpenRGB seeds:
//! the active mode (the first one with the reported effect value) takes the
//! reported brightness and speed, and every mode colour starts as the
//! reported colour. A reported brightness of 0 is replaced by the profile
//! default (the same rule `set_colors` follows), so an unset brightness
//! never lights a mode dark.
//!
//! Differences and notes for the mode paths:
//!
//! - each mode sends OpenRGB's reports in OpenRGB's order, including the
//!   first report that still carries the previous colour;
//! - the legacy "Direct" mode is the always-on effect with OpenRGB's
//!   brightness and random-colour options, so it is sent like every other
//!   mode rather than through `set_colors`; the GK68HE Pro "Direct" runs the
//!   Direct effect with its mode colour;
//! - "Custom Static Profile 1" to "5" always write the user picture of
//!   their layer (OpenRGB skips it when the colours equal what it believes
//!   it wrote earlier, which a fresh process cannot know). The firmware
//!   keeps the picture and the effect itself (every mode here carries
//!   `AUTOMATIC_SAVE` or is declared by OpenRGB without a save command);
//!   nothing sends a separate save.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "royuan_keyboard";

const ROYUAN_VENDOR_ID: u16 = 0x3151;

const AKKO_B_SERIES_PID: u16 = 0x4003;
const EPOMAKER_TH80_PRO_USB_PID: u16 = 0x4010;
const EPOMAKER_TH80_PRO_DONGLE_PID: u16 = 0x4011;
const ATTACKSHARK_K86_USB_PID: u16 = 0x4015;
const SKYLOONG_GK68HE_PRO_PID: u16 = 0x5029;

/// Payload bytes of a report; the buffer is one longer (report id 0).
const REPORT_LENGTH: usize = 64;
const BUFFER_LENGTH: usize = REPORT_LENGTH + 1;

const COMMAND_SET_LED_PARAMS: u8 = 0x07;
const COMMAND_GET_LED_PARAMS: u8 = 0x87;
const COMMAND_SET_DIRECT_COLOR: u8 = 0x0E;
const COMMAND_SET_USERPIC: u8 = 0x0C;

/// Static / "Always on", the same value on all three profiles.
const EFFECT_STATIC: u8 = 0x01;
/// GK68HE Pro "Custom Static Profile 1" (user picture).
const GK68HE_PRO_EFFECT_CUSTOM: u8 = 0x0D;
/// GK68HE Pro Direct effect.
const GK68HE_PRO_EFFECT_DIRECT: u8 = 0x15;
/// GK68HE Pro option byte of "Custom Static Profile 1": pattern 1.
const GK68HE_PRO_OPTION_PATTERN_1: u8 = 0x00;

const GK68HE_PRO_USERPIC_SLOTS: usize = 128;
const GK68HE_PRO_USERPIC_FRAMES: usize = 7;

/// How often and how long `GET_LED_PARAMS` is polled for its answer.
const READ_ATTEMPTS: usize = 5;
const READ_DELAY: Duration = Duration::from_millis(80);

pub const GK68HE_PRO_LED_COUNT: usize = 67;

/// Slot of each LED in the user picture (OpenRGB `led_slots`).
const GK68HE_PRO_LED_SLOTS: [u8; GK68HE_PRO_LED_COUNT] = [
    0, 6, 12, 18, 24, 30, 36, 42, 48, 54, 60, 66, 72, 78, //
    1, 7, 13, 19, 25, 31, 37, 43, 49, 55, 61, 67, 73, 79, 85, //
    2, 8, 14, 20, 26, 32, 38, 44, 50, 56, 62, 68, 80, 86, //
    3, 15, 21, 27, 33, 39, 45, 51, 57, 63, 69, 75, 81, 87, //
    4, 10, 16, 40, 58, 64, 70, 76, 82, 88,
];

/// OpenRGB key names of the GK68HE Pro LEDs, in LED order (matrix of 5
/// rows, row by row).
const GK68HE_PRO_LED_NAMES: [&str; GK68HE_PRO_LED_COUNT] = [
    "Key: Escape",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: 7",
    "Key: 8",
    "Key: 9",
    "Key: 0",
    "Key: -",
    "Key: =",
    "Key: Backspace",
    "Key: Tab",
    "Key: Q",
    "Key: W",
    "Key: E",
    "Key: R",
    "Key: T",
    "Key: Y",
    "Key: U",
    "Key: I",
    "Key: O",
    "Key: P",
    "Key: [",
    "Key: ]",
    "Key: \\ (ANSI)",
    "Key: Delete",
    "Key: Caps Lock",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: ;",
    "Key: '",
    "Key: Enter (ANSI)",
    "Key: Page Up",
    "Key: Left Shift",
    "Key: Z",
    "Key: X",
    "Key: C",
    "Key: V",
    "Key: B",
    "Key: N",
    "Key: M",
    "Key: ,",
    "Key: .",
    "Key: /",
    "Key: Right Shift",
    "Key: Up Arrow",
    "Key: Page Down",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
];

/// The LED names of the Skyloong GK68HE Pro zone, in LED order.
pub fn gk68he_pro_led_names() -> &'static [&'static str] {
    &GK68HE_PRO_LED_NAMES
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RoyuanKeyboard)]
}

// ---------------------------------------------------------------------------
// Profiles and the detector table
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Checksum {
    NextPowerOfTwo,
    OnesComplement,
}

/// OpenRGB `RoyuanKeyboardProfile`, reduced to what a colour-only driver
/// uses.
#[derive(Clone, Copy, Debug)]
struct Profile {
    /// `RoyuanKeyboardProtocol::Legacy` (else `AkkoBSeries`).
    legacy: bool,
    checksum: Checksum,
    speed_max: u8,
    speed_default: u8,
    brightness_max: u8,
    brightness_default: u8,
    option_default: u8,
    dazzle_default: u8,
    direct_mode_id: u8,
    reverse_speed: bool,
    supports_readback: bool,
    supports_direct_mode: bool,
    solid_option_default: u8,
    solid_option_overrides_static: bool,
    force_option_default: bool,
}

impl Profile {
    /// `RoyuanKeyboardProfile::EpomakerLegacy()`.
    const fn epomaker_legacy() -> Profile {
        Profile {
            legacy: true,
            checksum: Checksum::NextPowerOfTwo,
            speed_max: 0x05,
            speed_default: 0x04,
            brightness_max: 0x04,
            brightness_default: 0x04,
            option_default: 0x00,
            dazzle_default: 0x07,
            direct_mode_id: 0x00,
            reverse_speed: false,
            supports_readback: false,
            supports_direct_mode: false,
            solid_option_default: 0x00,
            solid_option_overrides_static: false,
            force_option_default: false,
        }
    }

    /// `RoyuanKeyboardProfile::AkkoBSeries()`.
    const fn akko_b_series() -> Profile {
        Profile {
            legacy: false,
            checksum: Checksum::OnesComplement,
            speed_max: 0x04,
            speed_default: 0x00,
            brightness_max: 0x04,
            brightness_default: 0x03,
            option_default: 0x08,
            dazzle_default: 0x00,
            direct_mode_id: 0x00,
            reverse_speed: true,
            supports_readback: true,
            supports_direct_mode: false,
            solid_option_default: 0x00,
            solid_option_overrides_static: false,
            force_option_default: true,
        }
    }

    /// `RoyuanKeyboardProfile::GK68HEPro()`.
    const fn gk68he_pro() -> Profile {
        Profile {
            legacy: false,
            checksum: Checksum::OnesComplement,
            speed_max: 0x04,
            speed_default: 0x02,
            brightness_max: 0x04,
            brightness_default: 0x04,
            option_default: 0x08,
            dazzle_default: 0x00,
            direct_mode_id: GK68HE_PRO_EFFECT_DIRECT,
            reverse_speed: true,
            supports_readback: true,
            supports_direct_mode: true,
            solid_option_default: 0x07,
            solid_option_overrides_static: true,
            force_option_default: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Family {
    Legacy,
    Akko,
    Gk68hePro,
}

impl Family {
    fn profile(self) -> Profile {
        match self {
            Family::Legacy => Profile::epomaker_legacy(),
            Family::Akko => Profile::akko_b_series(),
            Family::Gk68hePro => Profile::gk68he_pro(),
        }
    }
}

/// One `REGISTER_HID_DETECTOR_I` line.
struct Model {
    label: &'static str,
    vendor: &'static str,
    product_id: u16,
    interface: u8,
    family: Family,
}

const MODELS: [Model; 5] = [
    Model {
        label: "Akko 3068B Plus",
        vendor: "Akko",
        product_id: AKKO_B_SERIES_PID,
        interface: 0,
        family: Family::Akko,
    },
    Model {
        label: "Skyloong GK68HE Pro",
        vendor: "Skyloong",
        product_id: SKYLOONG_GK68HE_PRO_PID,
        interface: 2,
        family: Family::Gk68hePro,
    },
    Model {
        label: "Epomaker TH80 Pro (USB Cable)",
        vendor: "Epomaker",
        product_id: EPOMAKER_TH80_PRO_USB_PID,
        interface: 2,
        family: Family::Legacy,
    },
    Model {
        label: "Epomaker TH80 Pro (USB Dongle)",
        vendor: "Epomaker",
        product_id: EPOMAKER_TH80_PRO_DONGLE_PID,
        interface: 2,
        family: Family::Legacy,
    },
    Model {
        label: "Attack Shark K86 (USB Cable)",
        vendor: "Attack Shark",
        product_id: ATTACKSHARK_K86_USB_PID,
        interface: 2,
        family: Family::Legacy,
    },
];

fn model_of(node: &HidDeviceInfo) -> Option<&'static Model> {
    MODELS.iter().find(|model| {
        node.matches(ROYUAN_VENDOR_ID, model.product_id)
            && node.interface_number == Some(model.interface)
    })
}

// ---------------------------------------------------------------------------
// Protocol
// ---------------------------------------------------------------------------

/// The feature report I/O the protocol needs.
trait FeatureIo: Send {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl FeatureIo for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

/// What `GET_LED_PARAMS` answers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct LedParams {
    mode: u8,
    speed: u8,
    brightness: u8,
    option: u8,
    color: Rgb,
}

/// OpenRGB `RoyuanKeyboardController`: the keyboard's lighting state and
/// the reports that change it.
struct Royuan {
    io: Box<dyn FeatureIo>,
    profile: Profile,
    read_delay: Duration,
    mode: u8,
    speed: u8,
    brightness: u8,
    dazzle: u8,
    option: u8,
    color: Rgb,
}

impl Royuan {
    fn new(io: Box<dyn FeatureIo>, profile: Profile) -> Royuan {
        Royuan {
            io,
            profile,
            read_delay: READ_DELAY,
            mode: EFFECT_STATIC,
            speed: profile.speed_default,
            brightness: profile.brightness_default,
            dazzle: profile.dazzle_default,
            option: profile.option_default,
            color: Rgb::BLACK,
        }
    }

    /// `CalculateChecksum`.
    fn checksum(&self, data: &[u8]) -> u8 {
        checksum(self.profile.checksum, data)
    }

    /// `ReadState`: asks for the LED parameters and takes the answer.
    fn read_state(&mut self) -> Result<(), Error> {
        let mut request = [0u8; BUFFER_LENGTH];
        request[1] = COMMAND_GET_LED_PARAMS;
        request[8] = self.checksum(&request[1..8]);

        self.io
            .send_feature(&request)
            .map_err(|err| Error::io("royuan GET_LEDPARAM request", err))?;

        for _ in 0..READ_ATTEMPTS {
            thread::sleep(self.read_delay);

            let mut response = [0u8; BUFFER_LENGTH];
            let count = self.io.get_feature(&mut response).unwrap_or(0);

            if let Some(params) =
                parse_led_params(&response[..count.min(BUFFER_LENGTH)], &self.profile)
            {
                self.mode = params.mode;
                self.speed = params.speed;
                self.brightness = params.brightness;
                self.option = params.option;
                self.color = params.color;
                return Ok(());
            }
        }

        Err(Error::protocol("the keyboard did not answer GET_LEDPARAM"))
    }

    /// `SendUpdate`'s report.
    fn update_report(&self) -> [u8; BUFFER_LENGTH] {
        let profile = &self.profile;
        let mut buffer = [0u8; BUFFER_LENGTH];

        buffer[1] = COMMAND_SET_LED_PARAMS;
        buffer[2] = self.mode;
        buffer[3] = if profile.reverse_speed {
            profile.speed_max - self.speed.min(profile.speed_max)
        } else {
            self.speed.min(profile.speed_max)
        };
        buffer[4] = self.brightness.min(profile.brightness_max);
        buffer[5] = if profile.solid_option_overrides_static && self.mode == EFFECT_STATIC {
            profile.solid_option_default
        } else {
            self.option | self.dazzle
        };
        buffer[6] = self.color.r;
        buffer[7] = self.color.g;
        buffer[8] = self.color.b;
        buffer[9] = self.checksum(&buffer[1..9]);
        buffer
    }

    /// `SendUpdate`.
    fn send_update(&mut self) -> Result<(), Error> {
        let report = self.update_report();

        self.io
            .send_feature(&report)
            .map(|_| ())
            .map_err(|err| Error::io("royuan SET_LEDPARAM", err))
    }

    /// `SendDirectColor`'s report.
    fn direct_color_report(&self) -> [u8; BUFFER_LENGTH] {
        let mut buffer = [0u8; BUFFER_LENGTH];

        buffer[1] = COMMAND_SET_DIRECT_COLOR;
        buffer[2] = self.color.r;
        buffer[3] = self.color.g;
        buffer[4] = self.color.b;
        buffer[8] = self.checksum(&buffer[1..8]);
        buffer
    }

    /// `SendDirectColor`.
    fn send_direct_color(&mut self) -> Result<(), Error> {
        let report = self.direct_color_report();

        self.io
            .send_feature(&report)
            .map(|_| ())
            .map_err(|err| Error::io("royuan SET_DIRECT_COLOR", err))
    }

    /// `SetDazzle`: the legacy keyboards' random-colour bit.
    fn set_dazzle(&mut self, is_dazzle: bool) {
        if self.profile.legacy {
            self.dazzle = if is_dazzle { 0x08 } else { 0x07 };
        }
    }

    /// `SetOption`.
    fn set_option(&mut self, option: u8) {
        self.option = option;
    }

    /// `SetMode`: takes the effect, speed and brightness (clamped to the
    /// profile) and sends the report; the GK68HE Pro Direct effect also
    /// gets its colour report.
    fn set_mode_state(&mut self, mode: u8, speed: u8, brightness: u8) -> Result<(), Error> {
        let profile = self.profile;
        let direct = profile.supports_direct_mode && mode == profile.direct_mode_id;

        self.mode = mode;
        self.speed = speed.min(profile.speed_max);
        self.brightness = brightness.min(profile.brightness_max);

        if !profile.legacy && profile.force_option_default {
            self.option = if direct { 0x00 } else { profile.option_default };
        }

        self.send_update()?;

        if direct {
            self.send_direct_color()?;
        }

        Ok(())
    }

    /// `SetColor`.
    fn set_color(&mut self, color: Rgb) -> Result<(), Error> {
        self.color = color;

        if self.profile.supports_direct_mode && self.mode == self.profile.direct_mode_id {
            return self.send_direct_color();
        }

        if !self.profile.legacy && self.profile.force_option_default {
            self.option = self.profile.option_default;
        }

        self.send_update()
    }

    /// The brightness to light with: what the keyboard reported, or the
    /// profile default when that was 0 (off).
    fn lit_brightness(&self) -> u8 {
        if self.brightness == 0 {
            self.profile.brightness_default
        } else {
            self.brightness.min(self.profile.brightness_max)
        }
    }

    /// One colour for the whole keyboard: the Direct effect where the
    /// profile has one, else the Static effect.
    fn apply_uniform(&mut self, color: Rgb) -> Result<(), Error> {
        self.color = color;
        self.brightness = self.lit_brightness();

        if self.profile.supports_direct_mode {
            // SetOption(pattern 1) + SetMode(direct) + SetColor(direct)
            self.option = 0x00;
            self.mode = self.profile.direct_mode_id;
            self.send_update()?;
            self.send_direct_color()
        } else {
            // SetDazzle(false) + SetOption(default) + SetMode(static)
            self.dazzle = self.profile.dazzle_default;
            self.option = self.profile.option_default;
            self.mode = EFFECT_STATIC;
            self.send_update()
        }
    }

    /// Per-LED colours of the GK68HE Pro: the user picture of layer 0, then
    /// the "Custom Static Profile 1" effect (`SendCustomLayer`).
    fn apply_custom_layer(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let slots = userpic_slots(colors);

        self.brightness = self.lit_brightness();
        self.send_user_pic(&slots, GK68HE_PRO_OPTION_PATTERN_1 >> 4)?;
        self.option = GK68HE_PRO_OPTION_PATTERN_1;
        self.mode = GK68HE_PRO_EFFECT_CUSTOM;
        self.send_update()
    }

    /// `SetUserPic`.
    fn send_user_pic(
        &mut self,
        slot_colors: &[u8; GK68HE_PRO_USERPIC_SLOTS * 3],
        layer: u8,
    ) -> Result<(), Error> {
        for report in userpic_reports(self.profile.checksum, slot_colors, layer) {
            self.io
                .send_feature(&report)
                .map_err(|err| Error::io("royuan SET_USERPIC", err))?;
        }

        Ok(())
    }
}

/// `CalculateChecksum` over the bytes after the report id.
fn checksum(kind: Checksum, data: &[u8]) -> u8 {
    let sum: u32 = data.iter().map(|&byte| u32::from(byte)).sum();

    match kind {
        Checksum::OnesComplement => 0xFF - (sum & 0xFF) as u8,
        Checksum::NextPowerOfTwo => {
            let mut next_power_of_two = 1u32;

            while next_power_of_two < sum {
                next_power_of_two <<= 1;
            }

            next_power_of_two.wrapping_sub(sum).wrapping_sub(1) as u8
        }
    }
}

/// Decodes a `GET_LED_PARAMS` answer, as OpenRGB reads it (`response[1]`
/// is the command, more than 8 bytes). An answer without the leading report
/// id byte is accepted too.
fn parse_led_params(response: &[u8], profile: &Profile) -> Option<LedParams> {
    let data = if response.len() > 8 && response[1] == COMMAND_GET_LED_PARAMS {
        &response[1..]
    } else if response.len() > 7 && response[0] == COMMAND_GET_LED_PARAMS {
        response
    } else {
        return None;
    };

    Some(LedParams {
        mode: data[1],
        speed: if data[2] <= profile.speed_max {
            profile.speed_max - data[2]
        } else {
            profile.speed_default
        },
        brightness: data[3].min(profile.brightness_max),
        option: data[4],
        color: Rgb::new(data[5], data[6], data[7]),
    })
}

/// The 128 slot RGB picture for the LED colours.
fn userpic_slots(colors: &[Rgb]) -> [u8; GK68HE_PRO_USERPIC_SLOTS * 3] {
    let mut slots = [0u8; GK68HE_PRO_USERPIC_SLOTS * 3];

    for (color, &slot) in colors.iter().zip(GK68HE_PRO_LED_SLOTS.iter()) {
        let at = usize::from(slot) * 3;
        slots[at..at + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    slots
}

/// The seven `SET_USERPIC` reports (`SetUserPic`). The checksum covers the
/// header bytes only; the last frame announces a length of 0x012A for its
/// 48 data bytes, as OpenRGB sends it.
fn userpic_reports(
    kind: Checksum,
    slot_colors: &[u8; GK68HE_PRO_USERPIC_SLOTS * 3],
    layer: u8,
) -> Vec<[u8; BUFFER_LENGTH]> {
    const FRAME_SIZES: [usize; GK68HE_PRO_USERPIC_FRAMES] = [56, 56, 56, 56, 56, 56, 48];
    const FRAME_LENGTH_LO: [u8; GK68HE_PRO_USERPIC_FRAMES] = [56, 56, 56, 56, 56, 56, 42];
    const FRAME_LENGTH_HI: [u8; GK68HE_PRO_USERPIC_FRAMES] = [0, 0, 0, 0, 0, 0, 1];

    let mut offset = 0;
    let mut reports = Vec::with_capacity(GK68HE_PRO_USERPIC_FRAMES);

    for frame in 0..GK68HE_PRO_USERPIC_FRAMES {
        let mut buffer = [0u8; BUFFER_LENGTH];

        buffer[1] = COMMAND_SET_USERPIC;
        buffer[2] = layer;
        buffer[3] = 0xFF;
        buffer[4] = frame as u8;
        buffer[5] = FRAME_LENGTH_LO[frame];
        buffer[6] = FRAME_LENGTH_HI[frame];
        buffer[7] = 0x00;

        let size = FRAME_SIZES[frame];
        buffer[9..9 + size].copy_from_slice(&slot_colors[offset..offset + size]);
        offset += size;

        buffer[8] = checksum(kind, &buffer[1..8]);
        reports.push(buffer);
    }

    reports
}

// ---------------------------------------------------------------------------
// Lighting modes
// ---------------------------------------------------------------------------

/// How many direction options a mode offers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Directions {
    None,
    LeftRight,
    LeftRightUpDown,
}

impl Directions {
    /// Adds the direction flags to `mode`; every moving effect of these
    /// keyboards starts at `initial`.
    fn apply(self, mode: ModeInfo, initial: Direction) -> ModeInfo {
        match self {
            Directions::None => mode,
            Directions::LeftRight => mode.with_directions(ModeFlags::DIRECTION_LR, initial),
            Directions::LeftRightUpDown => {
                mode.with_directions(ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD, initial)
            }
        }
    }
}

fn byte(value: u32) -> u8 {
    value.min(u32::from(u8::MAX)) as u8
}

/// What the reported state of a keyboard with a readback changes in the
/// mode list (OpenRGB constructors do the same): the active mode, the
/// first one whose effect value equals the reported one (else the first),
/// starts with the reported speed and brightness. A reported brightness of
/// 0 becomes the profile default.
fn seed_active_mode(modes: &mut [ModeInfo], detected: &LedParams, profile: &Profile) {
    let active = modes
        .iter()
        .position(|mode| mode.value == u32::from(detected.mode))
        .unwrap_or(0);

    if let Some(mode) = modes.get_mut(active) {
        if mode.has_brightness() {
            let brightness = if detected.brightness == 0 {
                profile.brightness_default
            } else {
                detected.brightness.min(profile.brightness_max)
            };
            mode.defaults.brightness = u32::from(brightness);
        }

        if mode.has_speed() {
            mode.defaults.speed = u32::from(detected.speed.min(profile.speed_max));
        }
    }
}

// Epomaker TH80 Pro / Attack Shark K86 ("legacy")

const LEGACY_MODE_ALWAYS_ON: u8 = 0x01;
const LEGACY_MODE_DYNAMIC_BREATHING: u8 = 0x02;
const LEGACY_MODE_SPECTRUM_CYCLE: u8 = 0x03;
const LEGACY_MODE_DRIFT: u8 = 0x04;
const LEGACY_MODE_WAVES_RIPPLE: u8 = 0x05;
const LEGACY_MODE_STARS_TWINKLE: u8 = 0x06;
const LEGACY_MODE_STEADY_STREAM: u8 = 0x07;
const LEGACY_MODE_SHADOWING: u8 = 0x08;
const LEGACY_MODE_PEAKS_RISING: u8 = 0x09;
const LEGACY_MODE_SINE_WAVE: u8 = 0x0A;
const LEGACY_MODE_CAISPRING_SURGING: u8 = 0x0B;
const LEGACY_MODE_FLOWERS_BLOOMING: u8 = 0x0C;
const LEGACY_MODE_LASER: u8 = 0x0E;
const LEGACY_MODE_PEAK_TURN: u8 = 0x0F;
const LEGACY_MODE_INCLINED_RAIN: u8 = 0x10;
const LEGACY_MODE_SNOW: u8 = 0x11;
const LEGACY_MODE_METEOR: u8 = 0x12;
const LEGACY_MODE_THROUGH_THE_SNOW: u8 = 0x13;

const LEGACY_SPEED_MIN: u32 = 0x00;
const LEGACY_SPEED_MAX: u32 = 0x05;
const LEGACY_SPEED_MAX_SPECIAL: u32 = 0x04;
const LEGACY_SPEED_DEFAULT: u32 = 0x04;
const LEGACY_BRIGHTNESS_MIN: u32 = 0x00;
const LEGACY_BRIGHTNESS_MAX: u32 = 0x04;
const LEGACY_BRIGHTNESS_DEFAULT: u32 = 0x04;

/// The colour options of a legacy effect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LegacyColors {
    /// `MODE_COLORS_NONE`.
    None,
    /// `MODE_COLORS_PER_LED`.
    PerLed,
    /// `MODE_COLORS_PER_LED | MODE_COLORS_RANDOM`, which OpenRGB's integer
    /// enum turns into 3, `MODE_COLORS_RANDOM`: both options are offered and
    /// the initial colour mode is random.
    PerLedOrRandom,
}

/// One effect of `RGBController_EpomakerController` (after "Off").
struct LegacyEffect {
    name: &'static str,
    value: u8,
    /// The fastest speed, `None` for effects without a speed.
    speed_max: Option<u32>,
    colors: LegacyColors,
    directions: Directions,
    automatic_save: bool,
}

const fn legacy(
    name: &'static str,
    value: u8,
    speed_max: Option<u32>,
    colors: LegacyColors,
    directions: Directions,
    automatic_save: bool,
) -> LegacyEffect {
    LegacyEffect {
        name,
        value,
        speed_max,
        colors,
        directions,
        automatic_save,
    }
}

const LEGACY_EFFECTS: [LegacyEffect; 18] = [
    legacy(
        "Direct",
        LEGACY_MODE_ALWAYS_ON,
        None,
        LegacyColors::PerLedOrRandom,
        Directions::None,
        false,
    ),
    legacy(
        "Breathing",
        LEGACY_MODE_DYNAMIC_BREATHING,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLed,
        Directions::None,
        false,
    ),
    legacy(
        "Spectrum Cycle",
        LEGACY_MODE_SPECTRUM_CYCLE,
        Some(LEGACY_SPEED_MAX_SPECIAL),
        LegacyColors::None,
        Directions::None,
        false,
    ),
    legacy(
        "Drift",
        LEGACY_MODE_DRIFT,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::LeftRightUpDown,
        false,
    ),
    legacy(
        "Waves ripple",
        LEGACY_MODE_WAVES_RIPPLE,
        None,
        LegacyColors::PerLedOrRandom,
        Directions::None,
        false,
    ),
    legacy(
        "Stars twinkle",
        LEGACY_MODE_STARS_TWINKLE,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        false,
    ),
    legacy(
        "Steady stream",
        LEGACY_MODE_STEADY_STREAM,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::LeftRight,
        false,
    ),
    legacy(
        "Reactive",
        LEGACY_MODE_SHADOWING,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Peaks rising one after another",
        LEGACY_MODE_PEAKS_RISING,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Sine wave",
        LEGACY_MODE_SINE_WAVE,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Caispring Surging",
        LEGACY_MODE_CAISPRING_SURGING,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::LeftRight,
        true,
    ),
    legacy(
        "Flowers blooming",
        LEGACY_MODE_FLOWERS_BLOOMING,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::LeftRight,
        true,
    ),
    legacy(
        "Laser",
        LEGACY_MODE_LASER,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Peak turn",
        LEGACY_MODE_PEAK_TURN,
        Some(LEGACY_SPEED_MAX_SPECIAL),
        LegacyColors::PerLedOrRandom,
        Directions::LeftRight,
        true,
    ),
    legacy(
        "Inclined Rain",
        LEGACY_MODE_INCLINED_RAIN,
        Some(LEGACY_SPEED_MAX),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Snow",
        LEGACY_MODE_SNOW,
        Some(LEGACY_SPEED_MAX_SPECIAL),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Meteor",
        LEGACY_MODE_METEOR,
        Some(LEGACY_SPEED_MAX_SPECIAL),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
    legacy(
        "Through the snow (non trace)",
        LEGACY_MODE_THROUGH_THE_SNOW,
        Some(LEGACY_SPEED_MAX_SPECIAL),
        LegacyColors::PerLedOrRandom,
        Directions::None,
        true,
    ),
];

/// The 19 modes of `RGBController_EpomakerController`.
fn legacy_modes() -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Off", 0)];

    for effect in &LEGACY_EFFECTS {
        let mut mode = ModeInfo::new(effect.name, u32::from(effect.value)).with_brightness(
            LEGACY_BRIGHTNESS_MIN,
            LEGACY_BRIGHTNESS_MAX,
            LEGACY_BRIGHTNESS_DEFAULT,
        );

        if let Some(speed_max) = effect.speed_max {
            mode = mode.with_speed(LEGACY_SPEED_MIN, speed_max, LEGACY_SPEED_DEFAULT);
        }

        mode = match effect.colors {
            LegacyColors::None => mode,
            LegacyColors::PerLed => mode.with_per_led_colors(),
            LegacyColors::PerLedOrRandom => mode
                .with_per_led_colors()
                .with_random_colors()
                .with_color_mode(ColorMode::Random),
        };
        mode = effect.directions.apply(mode, Direction::Left);

        if effect.automatic_save {
            mode = mode.with_flags(ModeFlags::AUTOMATIC_SAVE);
        }

        modes.push(mode);
    }

    modes
}

/// The option byte `RGBController_EpomakerController::DeviceUpdateMode`
/// sets for effect `value` and `direction`; `None` leaves the option as it
/// was (a direction the effect does not have).
fn legacy_option(value: u8, direction: Direction) -> Option<u8> {
    match (value, direction) {
        (LEGACY_MODE_DRIFT, Direction::Right) => Some(0x00),
        (LEGACY_MODE_DRIFT, Direction::Left) => Some(0x10),
        (LEGACY_MODE_DRIFT, Direction::Down) => Some(0x20),
        (LEGACY_MODE_DRIFT, Direction::Up) => Some(0x30),
        // zig-zag / return
        (LEGACY_MODE_STEADY_STREAM, Direction::Left) => Some(0x00),
        (LEGACY_MODE_STEADY_STREAM, Direction::Right) => Some(0x10),
        // out / in
        (LEGACY_MODE_CAISPRING_SURGING, Direction::Left) => Some(0x00),
        (LEGACY_MODE_CAISPRING_SURGING, Direction::Right) => Some(0x10),
        // right / left
        (LEGACY_MODE_FLOWERS_BLOOMING, Direction::Right) => Some(0x00),
        (LEGACY_MODE_FLOWERS_BLOOMING, Direction::Left) => Some(0x10),
        // anti-clockwise / clockwise
        (LEGACY_MODE_PEAK_TURN, Direction::Left) => Some(0x00),
        (LEGACY_MODE_PEAK_TURN, Direction::Right) => Some(0x10),
        (
            LEGACY_MODE_DRIFT
            | LEGACY_MODE_STEADY_STREAM
            | LEGACY_MODE_CAISPRING_SURGING
            | LEGACY_MODE_FLOWERS_BLOOMING
            | LEGACY_MODE_PEAK_TURN,
            _,
        ) => None,
        _ => Some(0x00),
    }
}

// Akko 3068B Plus

const AKKO_EFFECT_OFF: u32 = 0x00;
const AKKO_EFFECT_STATIC: u32 = 0x01;
const AKKO_EFFECT_BREATHING: u32 = 0x02;
const AKKO_EFFECT_WAVE: u32 = 0x04;
const AKKO_EFFECT_RIPPLE: u32 = 0x05;
const AKKO_EFFECT_REACTIVE: u32 = 0x08;

const AKKO_SPEED_MIN: u32 = 0x00;
const AKKO_SPEED_MAX: u32 = 0x04;
const AKKO_SPEED_DEFAULT: u32 = 0x00;
const AKKO_BRIGHTNESS_MIN: u32 = 0x00;
const AKKO_BRIGHTNESS_MAX: u32 = 0x04;
const AKKO_BRIGHTNESS_DEFAULT: u32 = 0x03;

/// The 6 modes of `RGBController_AkkoKeyboard`, seeded with the state the
/// keyboard reported at detection.
fn akko_modes(detected: Option<&LedParams>) -> Vec<ModeInfo> {
    let effect = |name: &str, value: u32, speed: bool| {
        let mut mode = ModeInfo::new(name, value)
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
            .with_brightness(
                AKKO_BRIGHTNESS_MIN,
                AKKO_BRIGHTNESS_MAX,
                AKKO_BRIGHTNESS_DEFAULT,
            )
            .with_per_led_colors();

        if speed {
            mode = mode.with_speed(AKKO_SPEED_MIN, AKKO_SPEED_MAX, AKKO_SPEED_DEFAULT);
        }

        mode
    };

    let mut modes = vec![
        ModeInfo::new("Off", AKKO_EFFECT_OFF).with_flags(ModeFlags::AUTOMATIC_SAVE),
        effect("Static", AKKO_EFFECT_STATIC, false),
        effect("Breathing", AKKO_EFFECT_BREATHING, true),
        effect("Wave", AKKO_EFFECT_WAVE, true),
        effect("Ripple", AKKO_EFFECT_RIPPLE, true),
        effect("Reactive", AKKO_EFFECT_REACTIVE, true),
    ];

    if let Some(detected) = detected {
        seed_active_mode(&mut modes, detected, &Profile::akko_b_series());
    }

    modes
}

// Skyloong GK68HE Pro

const SKYLOONG_EFFECT_ALWAYS_ON: u8 = 0x01;
const SKYLOONG_EFFECT_DYNAMIC_BREATHING: u8 = 0x02;
const SKYLOONG_EFFECT_SPECTRUM_CYCLE: u8 = 0x03;
const SKYLOONG_EFFECT_WAVE: u8 = 0x04;
const SKYLOONG_EFFECT_RIPPLE: u8 = 0x05;
const SKYLOONG_EFFECT_STARLIGHT: u8 = 0x06;
const SKYLOONG_EFFECT_STREAM: u8 = 0x07;
const SKYLOONG_EFFECT_SHADOW: u8 = 0x08;
const SKYLOONG_EFFECT_MOUNTAIN_WAVE: u8 = 0x09;
const SKYLOONG_EFFECT_SINE_WAVE: u8 = 0x0A;
const SKYLOONG_EFFECT_COLOR_SPRING: u8 = 0x0B;
const SKYLOONG_EFFECT_FLOWER_WAVE: u8 = 0x0C;
const SKYLOONG_EFFECT_KILL_TWO_BIRDS: u8 = 0x0E;
const SKYLOONG_EFFECT_CIRCLE_WAVE: u8 = 0x0F;
const SKYLOONG_EFFECT_COLORFUL_CROSS: u8 = 0x10;
const SKYLOONG_EFFECT_SNOW_FALL: u8 = 0x11;
const SKYLOONG_EFFECT_METEOR: u8 = 0x12;
const SKYLOONG_EFFECT_TRACELESS_SNOWSTEP: u8 = 0x13;

const SKYLOONG_OPTION_USER_COLOR: u8 = 0x07;
const SKYLOONG_OPTION_RAINBOW: u8 = 0x08;

const SKYLOONG_SPEED_MIN: u32 = 0x00;
const SKYLOONG_SPEED_MAX: u32 = 0x04;
const SKYLOONG_SPEED_DEFAULT: u32 = 0x02;
const SKYLOONG_BRIGHTNESS_MIN: u32 = 0x00;
const SKYLOONG_BRIGHTNESS_MAX: u32 = 0x04;
const SKYLOONG_BRIGHTNESS_DEFAULT: u32 = 0x04;

/// How a GK68HE Pro effect takes its colours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SkyloongKind {
    /// One mode colour, brightness only (Direct, Static).
    Solid,
    /// One mode colour, speed and brightness (Spectrum Cycle).
    Cycle,
    /// A mode colour or the rainbow, speed and brightness.
    Rainbow(Directions),
    /// The per-LED user picture of a layer (Custom Static Profile 1 to 5).
    Custom,
}

/// One entry of `RGBController_SkyloongGK68HEPro`; the `mode_options`
/// value is `option`.
struct SkyloongEffect {
    name: &'static str,
    value: u8,
    kind: SkyloongKind,
    option: u8,
}

const fn skyloong(name: &'static str, value: u8, kind: SkyloongKind, option: u8) -> SkyloongEffect {
    SkyloongEffect {
        name,
        value,
        kind,
        option,
    }
}

const fn rainbow(name: &'static str, value: u8, directions: Directions) -> SkyloongEffect {
    skyloong(
        name,
        value,
        SkyloongKind::Rainbow(directions),
        SKYLOONG_OPTION_RAINBOW,
    )
}

const SKYLOONG_EFFECTS: [SkyloongEffect; 24] = [
    skyloong(
        "Direct",
        GK68HE_PRO_EFFECT_DIRECT,
        SkyloongKind::Solid,
        GK68HE_PRO_OPTION_PATTERN_1,
    ),
    skyloong(
        "Static",
        SKYLOONG_EFFECT_ALWAYS_ON,
        SkyloongKind::Solid,
        SKYLOONG_OPTION_USER_COLOR,
    ),
    rainbow(
        "Breathing",
        SKYLOONG_EFFECT_DYNAMIC_BREATHING,
        Directions::None,
    ),
    skyloong(
        "Spectrum Cycle",
        SKYLOONG_EFFECT_SPECTRUM_CYCLE,
        SkyloongKind::Cycle,
        SKYLOONG_OPTION_USER_COLOR,
    ),
    rainbow("Wave", SKYLOONG_EFFECT_WAVE, Directions::LeftRightUpDown),
    rainbow("Ripple", SKYLOONG_EFFECT_RIPPLE, Directions::None),
    rainbow("Starlight", SKYLOONG_EFFECT_STARLIGHT, Directions::None),
    rainbow("Stream", SKYLOONG_EFFECT_STREAM, Directions::LeftRight),
    rainbow("Reactive", SKYLOONG_EFFECT_SHADOW, Directions::None),
    rainbow(
        "Mountain Wave",
        SKYLOONG_EFFECT_MOUNTAIN_WAVE,
        Directions::None,
    ),
    rainbow("Sine Wave", SKYLOONG_EFFECT_SINE_WAVE, Directions::None),
    rainbow(
        "Color Spring",
        SKYLOONG_EFFECT_COLOR_SPRING,
        Directions::None,
    ),
    rainbow(
        "Flower Wave",
        SKYLOONG_EFFECT_FLOWER_WAVE,
        Directions::LeftRight,
    ),
    skyloong(
        "Custom Static Profile 1",
        GK68HE_PRO_EFFECT_CUSTOM,
        SkyloongKind::Custom,
        0x00,
    ),
    skyloong(
        "Custom Static Profile 2",
        GK68HE_PRO_EFFECT_CUSTOM,
        SkyloongKind::Custom,
        0x10,
    ),
    skyloong(
        "Custom Static Profile 3",
        GK68HE_PRO_EFFECT_CUSTOM,
        SkyloongKind::Custom,
        0x20,
    ),
    skyloong(
        "Custom Static Profile 4",
        GK68HE_PRO_EFFECT_CUSTOM,
        SkyloongKind::Custom,
        0x30,
    ),
    skyloong(
        "Custom Static Profile 5",
        GK68HE_PRO_EFFECT_CUSTOM,
        SkyloongKind::Custom,
        0x40,
    ),
    rainbow(
        "Kill Two Birds",
        SKYLOONG_EFFECT_KILL_TWO_BIRDS,
        Directions::None,
    ),
    rainbow(
        "Circle Wave",
        SKYLOONG_EFFECT_CIRCLE_WAVE,
        Directions::LeftRight,
    ),
    rainbow(
        "Colorful Cross",
        SKYLOONG_EFFECT_COLORFUL_CROSS,
        Directions::None,
    ),
    rainbow("Snow Fall", SKYLOONG_EFFECT_SNOW_FALL, Directions::None),
    rainbow("Meteor", SKYLOONG_EFFECT_METEOR, Directions::None),
    rainbow(
        "Traceless Snowstep",
        SKYLOONG_EFFECT_TRACELESS_SNOWSTEP,
        Directions::None,
    ),
];

/// The 24 modes of `RGBController_SkyloongGK68HEPro`, seeded with the state
/// the keyboard reported at detection (`seed` colours every mode colour).
fn skyloong_modes(detected: Option<&LedParams>) -> Vec<ModeInfo> {
    let seed = detected.map_or(Rgb::BLACK, |params| params.color);
    let mut modes = Vec::with_capacity(SKYLOONG_EFFECTS.len());

    for effect in &SKYLOONG_EFFECTS {
        let mode = ModeInfo::new(effect.name, u32::from(effect.value))
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
            .with_brightness(
                SKYLOONG_BRIGHTNESS_MIN,
                SKYLOONG_BRIGHTNESS_MAX,
                SKYLOONG_BRIGHTNESS_DEFAULT,
            );
        let speed = |mode: ModeInfo| {
            mode.with_speed(
                SKYLOONG_SPEED_MIN,
                SKYLOONG_SPEED_MAX,
                SKYLOONG_SPEED_DEFAULT,
            )
        };

        let mode = match effect.kind {
            SkyloongKind::Solid => mode.with_mode_colors(1, 1, &[seed]),
            SkyloongKind::Cycle => speed(mode).with_mode_colors(1, 1, &[seed]),
            SkyloongKind::Rainbow(directions) => directions.apply(
                speed(mode)
                    .with_random_colors()
                    .with_mode_colors(1, 1, &[seed])
                    .with_color_mode(ColorMode::Random),
                Direction::Right,
            ),
            SkyloongKind::Custom => mode.with_per_led_colors(),
        };

        modes.push(mode);
    }

    if let Some(detected) = detected {
        seed_active_mode(&mut modes, detected, &Profile::gk68he_pro());
    }

    modes
}

/// The mode list of a keyboard family; `detected` is the readback of the
/// families that have one.
fn mode_list(family: Family, detected: Option<&LedParams>) -> Vec<ModeInfo> {
    match family {
        Family::Legacy => legacy_modes(),
        Family::Akko => akko_modes(detected),
        Family::Gk68hePro => skyloong_modes(detected),
    }
}

impl Royuan {
    /// `RGBController_EpomakerController::DeviceUpdateMode` plus, for
    /// per-LED colours, `DeviceUpdateLEDs`.
    fn run_legacy_mode(
        &mut self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let value = byte(mode.value);

        if let Some(option) = legacy_option(value, settings.direction) {
            self.set_option(option);
        }

        self.set_dazzle(settings.color_mode == ColorMode::Random);
        self.set_mode_state(value, byte(settings.speed), byte(settings.brightness))?;

        if settings.color_mode == ColorMode::PerLed {
            self.set_dazzle(false);
            self.set_color(colors[0])?;
        }

        Ok(())
    }

    /// `RGBController_AkkoKeyboard::DeviceUpdateMode`, which ends with
    /// `DeviceUpdateLEDs`.
    fn run_akko_mode(
        &mut self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        self.set_mode_state(
            byte(mode.value),
            byte(settings.speed),
            byte(settings.brightness),
        )?;
        self.set_color(colors[0])
    }

    /// `RGBController_SkyloongGK68HEPro::DeviceUpdateMode` plus, for the
    /// custom profiles, `DeviceUpdateLEDs` (`SendCustomLayer`).
    fn run_skyloong_mode(
        &mut self,
        effect: &SkyloongEffect,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let value = effect.value;
        let speed = byte(settings.speed);
        let brightness = byte(settings.brightness);
        let random = settings.color_mode == ColorMode::Random;
        let mode_specific = settings.color_mode == ColorMode::ModeSpecific;
        let mut option = effect.option;

        match effect.kind {
            SkyloongKind::Rainbow(directions) if directions != Directions::None => {
                // nibble by OpenRGB direction: left, right, up, down
                let nibble: u8 = match settings.direction {
                    Direction::Right => 0,
                    Direction::Up => 3,
                    Direction::Down => 2,
                    _ => 1,
                };

                option = if random {
                    SKYLOONG_OPTION_RAINBOW
                } else {
                    SKYLOONG_OPTION_USER_COLOR
                } | (nibble << 4);
            }
            _ if random => option = SKYLOONG_OPTION_RAINBOW,
            _ if mode_specific => option = SKYLOONG_OPTION_USER_COLOR,
            _ => {}
        }

        self.set_option(option);
        self.set_mode_state(value, speed, brightness)?;

        let color = if mode_specific {
            settings.colors.first().copied().unwrap_or(colors[0])
        } else {
            colors[0]
        };
        self.set_color(color)?;

        if effect.kind == SkyloongKind::Custom {
            // SendCustomLayer: the picture of the layer, then the effect
            let slots = userpic_slots(colors);

            self.send_user_pic(&slots, effect.option >> 4)?;
            self.set_option(effect.option);
            self.set_mode_state(value, speed, brightness)?;
        }

        Ok(())
    }

    /// The reported state, as `GET_LED_PARAMS` answers it.
    fn params(&self) -> LedParams {
        LedParams {
            mode: self.mode,
            speed: self.speed,
            brightness: self.brightness,
            option: self.option,
            color: self.color,
        }
    }
}

// ---------------------------------------------------------------------------
// Driver and device
// ---------------------------------------------------------------------------

/// The product name: the USB manufacturer and product strings joined, as
/// the legacy OpenRGB controller builds it.
fn product_name(node: &HidDeviceInfo, fallback: &str) -> String {
    let manufacturer = node.manufacturer.trim();
    let product = node.product.trim();

    let name = match (manufacturer.is_empty(), product.is_empty()) {
        (true, true) => String::new(),
        (true, false) => product.to_string(),
        (false, true) => manufacturer.to_string(),
        (false, false) if product.starts_with(manufacturer) => product.to_string(),
        (false, false) => format!("{manufacturer} {product}"),
    };

    if name.is_empty() {
        fallback.to_string()
    } else {
        name
    }
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    let (name, led_count) = match model.family {
        Family::Legacy => (product_name(node, model.label), 1),
        Family::Akko | Family::Gk68hePro => {
            let count = if model.family == Family::Akko {
                1
            } else {
                GK68HE_PRO_LED_COUNT
            };
            (model.label.to_string(), count)
        }
    };

    DeviceInfo {
        id: node.stable_id(),
        name,
        vendor: model.vendor.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", led_count)],
    }
}

struct RoyuanKeyboard;

impl Driver for RoyuanKeyboard {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| model_of(node).map(|model| (node.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, model) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };
            let profile = model.family.profile();
            let mut royuan = Royuan::new(Box::new(io), profile);

            if profile.supports_readback {
                if let Err(err) = royuan.read_state() {
                    ctx.log(format!("{path}: {}: {err}", model.label));
                    continue;
                }
            }

            let info = build_info(&node, model);
            ctx.log(format!(
                "{path}: {} (state: mode 0x{:02x}, brightness {})",
                info.name, royuan.mode, royuan.brightness
            ));
            let detected = profile.supports_readback.then(|| royuan.params());
            devices.push(Box::new(RoyuanDevice::new(
                info,
                royuan,
                model.family,
                detected,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller of this family to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let model = model_of(node)?;

    let known_name = match model.family {
        Family::Legacy => true,
        Family::Akko | Family::Gk68hePro => controller.name == model.label,
    };
    // OpenRGB labels the Attack Shark K86 with the Epomaker vendor
    let known_vendor = controller.vendor == model.vendor
        || (model.family == Family::Legacy && controller.vendor == "Epomaker");

    if !known_name || !known_vendor {
        return None;
    }

    let led_count = build_info(node, model).led_count();
    let mut colors = controller.effective_colors();

    if model.family == Family::Gk68hePro {
        // The GK68HE Pro's effects (including Direct) use one mode colour
        if let Some(mode_color) = controller
            .active_mode
            .and_then(|index| controller.modes.get(index))
            .and_then(|mode| mode.colors.first())
        {
            colors = vec![*mode_color; led_count];
        }
    }

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.as_str(),
        colors,
    ))
}

struct RoyuanDevice {
    info: DeviceInfo,
    royuan: Royuan,
    family: Family,
    /// Built once at detection, from the reported state where there is one.
    modes: Vec<ModeInfo>,
}

impl RoyuanDevice {
    fn new(
        info: DeviceInfo,
        royuan: Royuan,
        family: Family,
        detected: Option<LedParams>,
    ) -> RoyuanDevice {
        RoyuanDevice {
            info,
            royuan,
            family,
            modes: mode_list(family, detected.as_ref()),
        }
    }
}

impl Device for RoyuanDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.modes.clone()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let led_count = self.info.led_count();
        let mode = self.modes.get(index).cloned().ok_or_else(|| {
            Error::unsupported(format!("{} has no mode number {index}", self.info.name))
        })?;

        if colors.len() != led_count {
            return Err(Error::config(format!(
                "{} takes {led_count} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        match self.family {
            Family::Legacy => self.royuan.run_legacy_mode(&mode, settings, colors),
            Family::Akko => self.royuan.run_akko_mode(&mode, settings, colors),
            Family::Gk68hePro => {
                self.royuan
                    .run_skyloong_mode(&SKYLOONG_EFFECTS[index], settings, colors)
            }
        }
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let led_count = self.info.led_count();

        if colors.len() != led_count {
            return Err(Error::config(format!(
                "{} takes {led_count} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let uniform = colors.iter().all(|&color| color == colors[0]);

        if self.family == Family::Gk68hePro && !uniform {
            self.royuan.apply_custom_layer(colors)
        } else {
            self.royuan.apply_uniform(colors[0])
        }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::collections::{HashSet, VecDeque};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Wire {
        sent: Vec<Vec<u8>>,
        answers: VecDeque<Vec<u8>>,
    }

    struct MockIo(Arc<Mutex<Wire>>);

    impl FeatureIo for MockIo {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().sent.push(data.to_vec());
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            match self.0.lock().unwrap().answers.pop_front() {
                Some(answer) => {
                    buffer[..answer.len()].copy_from_slice(&answer);
                    Ok(answer.len())
                }
                None => Ok(0),
            }
        }
    }

    fn royuan(profile: Profile) -> (Royuan, Arc<Mutex<Wire>>) {
        let wire = Arc::new(Mutex::new(Wire::default()));
        let mut royuan = Royuan::new(Box::new(MockIo(wire.clone())), profile);
        royuan.read_delay = Duration::ZERO;
        (royuan, wire)
    }

    fn device(family: Family, profile: Profile, leds: usize) -> (RoyuanDevice, Arc<Mutex<Wire>>) {
        device_seen(family, profile, leds, None)
    }

    fn device_seen(
        family: Family,
        profile: Profile,
        leds: usize,
        detected: Option<LedParams>,
    ) -> (RoyuanDevice, Arc<Mutex<Wire>>) {
        let (royuan, wire) = royuan(profile);
        let info = DeviceInfo {
            id: "hid:test".to_string(),
            name: "Test".to_string(),
            vendor: "Test".to_string(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: DRIVER_NAME.to_string(),
            zones: vec![ZoneInfo::fixed("Keyboard", leds)],
        };

        (RoyuanDevice::new(info, royuan, family, detected), wire)
    }

    fn node(product_id: u16, interface: u8) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: ROYUAN_VENDOR_ID,
            product_id,
            interface_number: Some(interface),
            serial: String::new(),
            name: "RongYuan Keyboard".to_string(),
            manufacturer: "RongYuan".to_string(),
            product: "RK Keyboard".to_string(),
            physical_path: "usb-0000:73:00.4-2/input2".to_string(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn checksums() {
        assert_eq!(
            checksum(Checksum::OnesComplement, &[7, 1, 4, 3, 8, 0, 0, 255]),
            0xE9
        );
        assert_eq!(checksum(Checksum::OnesComplement, &[]), 0xFF);
        // sum 278 -> next power of two 512
        assert_eq!(
            checksum(Checksum::NextPowerOfTwo, &[7, 1, 4, 4, 7, 255]),
            233
        );
        // sum 0 -> 1 - 0 - 1
        assert_eq!(checksum(Checksum::NextPowerOfTwo, &[]), 0);
        // exact power of two: 256 - 256 - 1 wraps like the C++ `& 0xFF`
        assert_eq!(checksum(Checksum::NextPowerOfTwo, &[128, 128]), 0xFF);
        // 7 -> 8 - 7 - 1
        assert_eq!(checksum(Checksum::NextPowerOfTwo, &[7]), 0);
    }

    #[test]
    fn legacy_static_report() {
        let (mut device, wire) = device(Family::Legacy, Profile::epomaker_legacy(), 1);
        device.set_colors(&[Rgb::new(255, 0, 0)]).unwrap();

        let wire = wire.lock().unwrap();
        assert_eq!(wire.sent.len(), 1);

        let report = &wire.sent[0];
        assert_eq!(report.len(), 65);
        assert_eq!(
            &report[..10],
            &[0x00, 0x07, 0x01, 0x04, 0x04, 0x07, 255, 0, 0, 233]
        );
        assert!(report[10..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn akko_static_report_uses_reversed_speed_and_option() {
        let (mut device, wire) = device(Family::Akko, Profile::akko_b_series(), 1);
        device.set_colors(&[Rgb::new(0, 0, 255)]).unwrap();

        let wire = wire.lock().unwrap();
        assert_eq!(wire.sent.len(), 1);
        // mode 1, speed byte 4 - 0, brightness 3, option 0x08
        assert_eq!(
            &wire.sent[0][..10],
            &[0x00, 0x07, 0x01, 0x04, 0x03, 0x08, 0, 0, 255, 0xE9]
        );
    }

    #[test]
    fn read_state_parses_the_answer_and_keeps_brightness() {
        let (mut royuan, wire) = royuan(Profile::akko_b_series());
        let mut answer = vec![0u8; 65];
        answer[1] = 0x87;
        answer[2..9].copy_from_slice(&[0x04, 0x01, 0x02, 0x08, 10, 20, 30]);
        wire.lock().unwrap().answers.push_back(answer);

        royuan.read_state().unwrap();
        assert_eq!(royuan.mode, 0x04);
        assert_eq!(royuan.speed, 3);
        assert_eq!(royuan.brightness, 2);
        assert_eq!(royuan.option, 0x08);
        assert_eq!(royuan.color, Rgb::new(10, 20, 30));

        // The request is [0x87, 0 x6, checksum 0x78]
        {
            let wire = wire.lock().unwrap();
            assert_eq!(wire.sent.len(), 1);
            assert_eq!(&wire.sent[0][..10], &[0, 0x87, 0, 0, 0, 0, 0, 0, 0x78, 0]);
        }

        royuan.apply_uniform(Rgb::new(1, 2, 3)).unwrap();
        let wire = wire.lock().unwrap();
        // brightness 2 is kept, speed 3 goes out as 4 - 3
        assert_eq!(
            &wire.sent[1][1..9],
            &[0x07, 0x01, 0x01, 0x02, 0x08, 1, 2, 3]
        );
    }

    #[test]
    fn read_state_accepts_answer_without_report_id_and_clamps() {
        let profile = Profile::gk68he_pro();
        let answer = [0x87, 0x15, 0x09, 0x07, 0x00, 1, 2, 3, 0];

        assert_eq!(
            parse_led_params(&answer, &profile),
            Some(LedParams {
                mode: 0x15,
                // out of range speed falls back to the default
                speed: profile.speed_default,
                brightness: 4,
                option: 0,
                color: Rgb::new(1, 2, 3),
            })
        );
        assert_eq!(
            parse_led_params(&[0, 0x86, 0, 0, 0, 0, 0, 0, 0], &profile),
            None
        );
        assert_eq!(
            parse_led_params(&[0, 0x87, 0, 0, 0, 0, 0, 0], &profile),
            None
        );
    }

    #[test]
    fn read_state_fails_when_the_keyboard_is_silent() {
        let (mut royuan, wire) = royuan(Profile::gk68he_pro());

        assert!(royuan.read_state().is_err());
        assert_eq!(wire.lock().unwrap().sent.len(), 1);
    }

    #[test]
    fn brightness_zero_falls_back_to_default() {
        let (mut royuan, _wire) = royuan(Profile::akko_b_series());
        royuan.brightness = 0;
        assert_eq!(royuan.lit_brightness(), 3);
    }

    #[test]
    fn gk68he_uniform_colour_uses_direct_mode() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        device.set_colors(&[Rgb::new(9, 8, 7); 67]).unwrap();

        let wire = wire.lock().unwrap();
        assert_eq!(wire.sent.len(), 2);

        // SET_LED_PARAMS: direct effect 0x15, speed 4 - 2, brightness 4, option 0
        let params = &wire.sent[0];
        assert_eq!(&params[..9], &[0, 0x07, 0x15, 0x02, 0x04, 0x00, 9, 8, 7]);
        assert_eq!(
            params[9],
            0xFF - ((7 + 0x15 + 2 + 4 + 9 + 8 + 7) & 0xFF) as u8
        );

        // SET_DIRECT_COLOR
        let direct = &wire.sent[1];
        assert_eq!(
            &direct[..9],
            &[0, 0x0E, 9, 8, 7, 0, 0, 0, 0xFF - (0x0E + 24)]
        );
    }

    #[test]
    fn gk68he_different_colours_use_the_user_picture() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let mut colors = vec![Rgb::BLACK; 67];
        colors[0] = Rgb::new(1, 2, 3); // Escape: slot 0
        colors[14] = Rgb::new(4, 5, 6); // Tab: slot 1
        colors[66] = Rgb::new(7, 8, 9); // Right Arrow: slot 88
        device.set_colors(&colors).unwrap();

        let wire = wire.lock().unwrap();
        assert_eq!(wire.sent.len(), 8);

        for (frame, report) in wire.sent[..7].iter().enumerate() {
            assert_eq!(report.len(), 65);
            assert_eq!(
                &report[1..8],
                &[
                    0x0C,
                    0,
                    0xFF,
                    frame as u8,
                    if frame == 6 { 42 } else { 56 },
                    if frame == 6 { 1 } else { 0 },
                    0
                ]
            );
            assert_eq!(
                report[8],
                0xFF - report[1..8].iter().fold(0u8, |a, &b| a.wrapping_add(b))
            );
        }

        // Slot 0 and 1 are in frame 0 (bytes 9..), slot 88 starts at byte
        // 264 = frame 4, offset 40
        assert_eq!(&wire.sent[0][9..15], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(&wire.sent[4][9 + 40..9 + 43], &[7, 8, 9]);
        // The last frame carries 48 bytes only
        assert!(wire.sent[6][9 + 48..].iter().all(|&byte| byte == 0));

        // SET_LED_PARAMS: custom effect 0x0D, option 0
        let params = &wire.sent[7];
        assert_eq!(&params[1..6], &[0x07, 0x0D, 0x02, 0x04, 0x00]);
    }

    #[test]
    fn userpic_slots_fit_and_are_unique() {
        let unique: HashSet<u8> = GK68HE_PRO_LED_SLOTS.iter().copied().collect();

        assert_eq!(unique.len(), GK68HE_PRO_LED_COUNT);
        assert!(GK68HE_PRO_LED_SLOTS
            .iter()
            .all(|&slot| usize::from(slot) < GK68HE_PRO_USERPIC_SLOTS));
        assert_eq!(gk68he_pro_led_names().len(), GK68HE_PRO_LED_COUNT);
        assert_eq!(gk68he_pro_led_names()[0], "Key: Escape");
        assert_eq!(gk68he_pro_led_names()[66], "Key: Right Arrow");
        assert_eq!(
            GK68HE_PRO_USERPIC_FRAMES * 56 - 8,
            GK68HE_PRO_USERPIC_SLOTS * 3
        );
    }

    #[test]
    fn wrong_colour_count_is_an_error() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert!(wire.lock().unwrap().sent.is_empty());
    }

    #[test]
    fn detector_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 5);

        let pairs: Vec<(u16, u8)> = MODELS
            .iter()
            .map(|model| (model.product_id, model.interface))
            .collect();
        assert_eq!(
            pairs,
            [
                (0x4003, 0),
                (0x5029, 2),
                (0x4010, 2),
                (0x4011, 2),
                (0x4015, 2)
            ]
        );

        assert!(model_of(&node(0x4003, 0)).is_some());
        assert!(model_of(&node(0x4003, 2)).is_none());
        assert!(model_of(&node(0x5029, 2)).is_some());
        assert!(model_of(&node(0x5029, 0)).is_none());
        assert!(model_of(&node(0x4011, 2)).is_some());
        assert!(model_of(&node(0x4015, 2)).is_some());
        assert!(model_of(&node(0x4016, 2)).is_none());

        let mut other = node(0x4003, 0);
        other.vendor_id = 0x046D;
        assert!(model_of(&other).is_none());

        let mut no_interface = node(0x4003, 0);
        no_interface.interface_number = None;
        assert!(model_of(&no_interface).is_none());
    }

    #[test]
    fn info_layouts_and_names() {
        let akko = build_info(&node(0x4003, 0), model_of(&node(0x4003, 0)).unwrap());
        assert_eq!(akko.name, "Akko 3068B Plus");
        assert_eq!(akko.vendor, "Akko");
        assert_eq!(akko.led_count(), 1);
        assert_eq!(akko.kind, DeviceKind::Keyboard);
        assert_eq!(akko.location, "HID: /dev/hidraw5");
        assert_eq!(akko.id, "hid:3151:4003:usb-0000:73:00.4-2");

        let skyloong = build_info(&node(0x5029, 2), model_of(&node(0x5029, 2)).unwrap());
        assert_eq!(skyloong.name, "Skyloong GK68HE Pro");
        assert_eq!(skyloong.led_count(), 67);

        let epomaker = build_info(&node(0x4010, 2), model_of(&node(0x4010, 2)).unwrap());
        assert_eq!(epomaker.name, "RongYuan RK Keyboard");
        assert_eq!(epomaker.vendor, "Epomaker");

        let mut blank = node(0x4015, 2);
        blank.manufacturer.clear();
        blank.product.clear();
        let shark = build_info(&blank, model_of(&blank).unwrap());
        assert_eq!(shark.name, "Attack Shark K86 (USB Cable)");
        assert_eq!(shark.vendor, "Attack Shark");
    }

    #[test]
    fn product_name_avoids_repeating_the_manufacturer() {
        let mut hid = node(0x4010, 2);
        hid.manufacturer = "Epomaker".to_string();
        hid.product = "Epomaker TH80 Pro".to_string();
        assert_eq!(product_name(&hid, "x"), "Epomaker TH80 Pro");

        hid.manufacturer.clear();
        assert_eq!(product_name(&hid, "x"), "Epomaker TH80 Pro");
    }

    fn controller(name: &str, vendor: &str, hid_path: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: vendor.to_string(),
            location: format!("HID: {hid_path}"),
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![node(0x4003, 0), {
            let mut other = node(0x5029, 2);
            other.path = PathBuf::from("/dev/hidraw6");
            other
        }];

        let akko = controller(
            "Akko 3068B Plus",
            "Akko",
            "/dev/hidraw5",
            vec![Rgb::new(1, 2, 3)],
        );
        let config = import_with(&akko, &nodes).unwrap();
        assert_eq!(config.id, "hid:3151:4003:usb-0000:73:00.4-2");
        assert_eq!(config.colors, [Rgb::new(1, 2, 3)]);

        // Wrong name or an unknown node is not ours
        let renamed = controller("Other", "Akko", "/dev/hidraw5", vec![Rgb::WHITE]);
        assert!(import_with(&renamed, &nodes).is_none());
        let elsewhere = controller("Akko 3068B Plus", "Akko", "/dev/hidraw9", vec![Rgb::WHITE]);
        assert!(import_with(&elsewhere, &nodes).is_none());

        // The GK68HE Pro takes the active mode's colour for every LED
        let mut skyloong = controller(
            "Skyloong GK68HE Pro",
            "Skyloong",
            "/dev/hidraw6",
            vec![Rgb::BLACK; 67],
        );
        skyloong.active_mode = Some(0);
        skyloong.modes = vec![OpenRgbMode {
            name: "Direct".to_string(),
            colors: vec![Rgb::new(5, 6, 7)],
        }];
        let config = import_with(&skyloong, &nodes).unwrap();
        assert_eq!(config.colors, vec![Rgb::new(5, 6, 7); 67]);
    }

    #[test]
    fn imports_legacy_keyboards_by_node() {
        let mut shark = node(0x4015, 2);
        shark.path = PathBuf::from("/dev/hidraw3");
        let nodes = vec![shark];

        // OpenRGB names the controller after the USB strings and calls the
        // vendor "Epomaker" for all three legacy keyboards
        let controller = controller(
            "RongYuan RK Keyboard",
            "Epomaker",
            "/dev/hidraw3",
            vec![Rgb::new(9, 9, 9)],
        );
        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.name, "RongYuan RK Keyboard");
        assert_eq!(config.colors, [Rgb::new(9, 9, 9)]);
    }

    #[test]
    fn off_mode_imports_as_black() {
        let nodes = vec![node(0x4003, 0)];
        let mut akko = controller("Akko 3068B Plus", "Akko", "/dev/hidraw5", vec![Rgb::WHITE]);
        akko.active_mode = Some(0);
        akko.modes = vec![OpenRgbMode {
            name: "Off".to_string(),
            colors: Vec::new(),
        }];

        assert_eq!(import_with(&akko, &nodes).unwrap().colors, [Rgb::BLACK]);
    }

    // -- lighting modes -----------------------------------------------------

    /// Runs the mode called `name` with `choice`'s settings.
    fn run_mode(device: &mut RoyuanDevice, name: &str, choice: ModeChoice, colors: &[Rgb]) {
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);

        device.set_mode(index, &settings, colors).unwrap();
    }

    fn choice(name: &str) -> ModeChoice {
        ModeChoice::new(name)
    }

    /// The expected 65 byte report: `body` after the report id, then its
    /// checksum.
    fn report(kind: Checksum, body: &[u8]) -> Vec<u8> {
        let mut buffer = vec![0u8; BUFFER_LENGTH];

        buffer[1..1 + body.len()].copy_from_slice(body);
        buffer[1 + body.len()] = checksum(kind, body);
        buffer
    }

    fn reports(wire: &Arc<Mutex<Wire>>) -> Vec<Vec<u8>> {
        wire.lock().unwrap().sent.clone()
    }

    fn seen(mode: u8, speed: u8, brightness: u8, color: Rgb) -> LedParams {
        LedParams {
            mode,
            speed,
            brightness,
            option: 0,
            color,
        }
    }

    #[test]
    fn mode_lists_are_consistent() {
        let legacy = mode_list(Family::Legacy, None);
        assert!(check_modes(&legacy).is_empty());
        assert_eq!(legacy.len(), 19);

        let reported = seen(0x04, 2, 3, Rgb::new(1, 2, 3));
        for detected in [None, Some(&reported)] {
            let akko = mode_list(Family::Akko, detected);
            assert!(check_modes(&akko).is_empty(), "{:?}", check_modes(&akko));
            assert_eq!(akko.len(), 6);

            let skyloong = mode_list(Family::Gk68hePro, detected);
            assert!(
                check_modes(&skyloong).is_empty(),
                "{:?}",
                check_modes(&skyloong)
            );
            assert_eq!(skyloong.len(), 24);
        }

        // 19 + 6 + 24 across the three OpenRGB controllers
        assert_eq!(19 + 6 + 24, 49);
    }

    #[test]
    fn legacy_modes_follow_the_epomaker_controller() {
        let modes = legacy_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Off",
                "Direct",
                "Breathing",
                "Spectrum Cycle",
                "Drift",
                "Waves ripple",
                "Stars twinkle",
                "Steady stream",
                "Reactive",
                "Peaks rising one after another",
                "Sine wave",
                "Caispring Surging",
                "Flowers blooming",
                "Laser",
                "Peak turn",
                "Inclined Rain",
                "Snow",
                "Meteor",
                "Through the snow (non trace)",
            ]
        );

        let off = &modes[0];
        assert_eq!((off.value, off.flags), (0, ModeFlags::NONE));

        // MODE_COLORS_PER_LED | MODE_COLORS_RANDOM is 3: random initially
        let direct = &modes[1];
        assert_eq!(direct.value, 1);
        assert_eq!(direct.defaults.color_mode, ColorMode::Random);
        assert_eq!(direct.color_modes(), [ColorMode::PerLed, ColorMode::Random]);
        assert!(direct.has_brightness() && !direct.has_speed());
        assert_eq!((direct.brightness_min, direct.brightness_max), (0, 4));
        assert_eq!(direct.defaults.brightness, 4);
        assert!(!direct.saves_automatically());

        let breathing = &modes[2];
        assert_eq!(breathing.color_modes(), [ColorMode::PerLed]);
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0, 5, 4)
        );

        let cycle = &modes[3];
        assert_eq!(cycle.color_modes(), [ColorMode::None]);
        assert_eq!(cycle.speed_max, 4);

        let drift = &modes[4];
        assert_eq!(
            drift.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(drift.defaults.direction, Direction::Left);

        assert_eq!(modes[7].directions(), [Direction::Left, Direction::Right]);
        assert!(!modes[7].saves_automatically());
        assert!(modes[8].saves_automatically());
        assert_eq!(modes[8].value, 0x08);
        assert_eq!(modes[12].value, 0x0C);
        // 0x0D is not used; Laser is 0x0E
        assert_eq!(modes[13].value, 0x0E);
        assert_eq!(modes[14].speed_max, 4);
        assert_eq!(modes[18].value, 0x13);
        assert!(modes[5].speed_max == 0 && !modes[5].has_speed());
        assert!(modes.iter().all(|mode| !mode.requires_entire_device()));
    }

    #[test]
    fn akko_modes_take_the_reported_state() {
        let plain = akko_modes(None);
        let names: Vec<&str> = plain.iter().map(|mode| mode.name.as_str()).collect();
        let values: Vec<u32> = plain.iter().map(|mode| mode.value).collect();

        assert_eq!(
            names,
            ["Off", "Static", "Breathing", "Wave", "Ripple", "Reactive"]
        );
        assert_eq!(values, [0, 1, 2, 4, 5, 8]);
        assert!(plain.iter().all(|mode| mode.saves_automatically()));
        assert_eq!(plain[0].color_modes(), [ColorMode::None]);
        assert_eq!(plain[1].color_modes(), [ColorMode::PerLed]);
        assert!(!plain[1].has_speed() && plain[1].has_brightness());
        assert_eq!(
            (
                plain[2].speed_min,
                plain[2].speed_max,
                plain[2].defaults.speed
            ),
            (0, 4, 0)
        );
        assert_eq!(plain[2].defaults.brightness, 3);

        // Breathing is active: it takes speed 3 and brightness 1
        let breathing = akko_modes(Some(&seen(0x02, 3, 1, Rgb::WHITE)));
        assert_eq!(breathing[2].defaults.speed, 3);
        assert_eq!(breathing[2].defaults.brightness, 1);
        assert_eq!(breathing[3].defaults.brightness, 3);

        // A dark keyboard (brightness 0) lights at the default
        let dark = akko_modes(Some(&seen(0x01, 0, 0, Rgb::WHITE)));
        assert_eq!(dark[1].defaults.brightness, 3);

        // An unknown effect leaves the first mode (Off, no parameters)
        let unknown = akko_modes(Some(&seen(0x7F, 2, 1, Rgb::WHITE)));
        assert_eq!(unknown, plain);
    }

    #[test]
    fn skyloong_modes_follow_the_gk68he_controller() {
        let seed = Rgb::new(10, 20, 30);
        let modes = skyloong_modes(Some(&seen(0x15, 1, 2, seed)));
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Breathing",
                "Spectrum Cycle",
                "Wave",
                "Ripple",
                "Starlight",
                "Stream",
                "Reactive",
                "Mountain Wave",
                "Sine Wave",
                "Color Spring",
                "Flower Wave",
                "Custom Static Profile 1",
                "Custom Static Profile 2",
                "Custom Static Profile 3",
                "Custom Static Profile 4",
                "Custom Static Profile 5",
                "Kill Two Birds",
                "Circle Wave",
                "Colorful Cross",
                "Snow Fall",
                "Meteor",
                "Traceless Snowstep",
            ]
        );
        assert!(modes.iter().all(|mode| mode.saves_automatically()));

        // Direct is active: reported brightness 2; every mode colour is the
        // reported colour
        assert_eq!(modes[0].value, 0x15);
        assert_eq!(modes[0].defaults.brightness, 2);
        assert_eq!(modes[1].defaults.brightness, 4);
        assert_eq!(modes[0].defaults.colors, [seed]);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((modes[0].colors_min, modes[0].colors_max), (1, 1));
        assert!(modes[1].defaults.colors == [seed] && !modes[1].has_speed());

        let wave = &modes[4];
        assert_eq!(wave.value, 0x04);
        assert_eq!(wave.defaults.color_mode, ColorMode::Random);
        assert_eq!(
            wave.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(wave.defaults.direction, Direction::Right);
        assert_eq!(wave.directions().len(), 4);
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (0, 4, 2)
        );
        assert_eq!(modes[7].directions(), [Direction::Left, Direction::Right]);
        assert!(modes[3].directions().is_empty() && modes[3].has_speed());
        assert_eq!(modes[3].color_modes(), [ColorMode::ModeSpecific]);
        assert_eq!(modes[8].value, 0x08);

        for custom in &modes[13..18] {
            assert_eq!(custom.value, 0x0D);
            assert_eq!(custom.color_modes(), [ColorMode::PerLed]);
            assert!(custom.has_brightness() && !custom.has_speed());
        }
        assert_eq!(modes[18].value, 0x0E);
        assert_eq!(modes[23].value, 0x13);

        // The custom effect is the first one with value 0x0D: profile 1
        let custom = skyloong_modes(Some(&seen(0x0D, 3, 1, seed)));
        assert_eq!(custom[13].defaults.brightness, 1);
        assert_eq!(custom[14].defaults.brightness, 4);
    }

    #[test]
    fn legacy_drift_with_random_colours_sends_one_report() {
        let (mut device, wire) = device(Family::Legacy, Profile::epomaker_legacy(), 1);
        let mut drift = choice("Drift");
        drift.speed = Some(5);
        drift.brightness = Some(2);
        drift.direction = Some(Direction::Up);
        drift.color_mode = Some(ColorMode::Random);

        run_mode(&mut device, "Drift", drift, &[Rgb::new(9, 9, 9)]);

        // option 0x30 (up) | dazzle 0x08; no colour update for random
        assert_eq!(
            reports(&wire),
            [report(
                Checksum::NextPowerOfTwo,
                &[0x07, 0x04, 5, 2, 0x38, 0, 0, 0]
            )]
        );
    }

    #[test]
    fn legacy_per_led_mode_sends_the_mode_then_the_colour() {
        let (mut device, wire) = device(Family::Legacy, Profile::epomaker_legacy(), 1);
        let mut breathing = choice("Breathing");
        breathing.speed = Some(3);
        breathing.brightness = Some(2);

        run_mode(&mut device, "Breathing", breathing, &[Rgb::new(10, 20, 30)]);

        assert_eq!(
            reports(&wire),
            [
                // SetMode with the colour the controller still holds
                report(Checksum::NextPowerOfTwo, &[0x07, 0x02, 3, 2, 0x07, 0, 0, 0]),
                // DeviceUpdateLEDs: dazzle off, colour
                report(
                    Checksum::NextPowerOfTwo,
                    &[0x07, 0x02, 3, 2, 0x07, 10, 20, 30]
                ),
            ]
        );
    }

    #[test]
    fn legacy_directions_pick_the_option_nibble() {
        let cases = [
            ("Drift", Direction::Right, 0x00),
            ("Drift", Direction::Left, 0x10),
            ("Drift", Direction::Down, 0x20),
            ("Drift", Direction::Up, 0x30),
            ("Steady stream", Direction::Left, 0x00),
            ("Steady stream", Direction::Right, 0x10),
            ("Caispring Surging", Direction::Left, 0x00),
            ("Caispring Surging", Direction::Right, 0x10),
            ("Flowers blooming", Direction::Right, 0x00),
            ("Flowers blooming", Direction::Left, 0x10),
            ("Peak turn", Direction::Left, 0x00),
            ("Peak turn", Direction::Right, 0x10),
            ("Laser", Direction::Left, 0x00),
        ];

        for (name, direction, option) in cases {
            let (mut device, wire) = device(Family::Legacy, Profile::epomaker_legacy(), 1);
            let mut request = choice(name);
            request.direction = Some(direction);
            request.color_mode = Some(ColorMode::Random);

            run_mode(&mut device, name, request, &[Rgb::BLACK]);

            let sent = reports(&wire);
            assert_eq!(sent.len(), 1, "{name}");
            // option nibble | dazzle 0x08
            assert_eq!(sent[0][5], option | 0x08, "{name} {direction}");
        }

        assert_eq!(legacy_option(LEGACY_MODE_DRIFT, Direction::UpLeft), None);
        assert_eq!(legacy_option(LEGACY_MODE_SNOW, Direction::Right), Some(0));
    }

    #[test]
    fn legacy_off_and_colourless_modes() {
        let (mut device, wire) = device(Family::Legacy, Profile::epomaker_legacy(), 1);

        run_mode(&mut device, "Off", choice("Off"), &[Rgb::WHITE]);
        run_mode(
            &mut device,
            "Spectrum Cycle",
            choice("Spectrum Cycle"),
            &[Rgb::WHITE],
        );

        // Off: mode 0, no speed, no brightness; Spectrum Cycle: default
        // speed 4 and brightness 4
        assert_eq!(
            reports(&wire),
            [
                report(Checksum::NextPowerOfTwo, &[0x07, 0x00, 0, 0, 0x07, 0, 0, 0]),
                report(Checksum::NextPowerOfTwo, &[0x07, 0x03, 4, 4, 0x07, 0, 0, 0]),
            ]
        );
    }

    #[test]
    fn legacy_out_of_range_choices_are_clamped_by_the_mode() {
        let (mut device, wire) = device(Family::Legacy, Profile::epomaker_legacy(), 1);
        let mut peak = choice("Peak turn");
        peak.speed = Some(9);
        peak.brightness = Some(9);
        peak.color_mode = Some(ColorMode::Random);

        run_mode(&mut device, "Peak turn", peak, &[Rgb::BLACK]);

        // speed 4 (this effect's fastest), brightness 4
        assert_eq!(&reports(&wire)[0][2..5], &[0x0F, 4, 4]);
    }

    #[test]
    fn akko_mode_sends_the_mode_then_the_colour() {
        let (mut device, wire) = device(Family::Akko, Profile::akko_b_series(), 1);
        let mut breathing = choice("Breathing");
        breathing.speed = Some(1);
        breathing.brightness = Some(2);

        run_mode(&mut device, "Breathing", breathing, &[Rgb::new(1, 2, 3)]);
        run_mode(&mut device, "Off", choice("Off"), &[Rgb::new(4, 5, 6)]);

        assert_eq!(
            reports(&wire),
            [
                // speed byte counts backwards: 4 - 1
                report(Checksum::OnesComplement, &[0x07, 0x02, 3, 2, 0x08, 0, 0, 0]),
                report(Checksum::OnesComplement, &[0x07, 0x02, 3, 2, 0x08, 1, 2, 3]),
                // Off: mode 0, speed 0 (byte 4), brightness 0
                report(Checksum::OnesComplement, &[0x07, 0x00, 4, 0, 0x08, 1, 2, 3]),
                report(Checksum::OnesComplement, &[0x07, 0x00, 4, 0, 0x08, 4, 5, 6]),
            ]
        );
    }

    #[test]
    fn akko_static_uses_the_default_brightness() {
        let (mut device, wire) = device(Family::Akko, Profile::akko_b_series(), 1);

        run_mode(
            &mut device,
            "Static",
            choice("Static"),
            &[Rgb::new(0, 0, 255)],
        );

        let sent = reports(&wire);
        assert_eq!(sent.len(), 2);
        assert_eq!(
            sent[1],
            report(
                Checksum::OnesComplement,
                &[0x07, 0x01, 4, 3, 0x08, 0, 0, 255]
            )
        );
        assert_eq!(
            &sent[1][..10],
            &[0x00, 0x07, 0x01, 0x04, 0x03, 0x08, 0, 0, 255, 0xE9]
        );
    }

    #[test]
    fn skyloong_rainbow_wave_sends_option_with_direction() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let mut wave = choice("Wave");
        wave.direction = Some(Direction::Left);
        wave.brightness = Some(3);

        // Random is the initial colour mode; the colour sent is colors[0]
        let mut colors = vec![Rgb::BLACK; 67];
        colors[0] = Rgb::new(5, 6, 7);
        run_mode(&mut device, "Wave", wave, &colors);

        assert_eq!(
            reports(&wire),
            [
                // rainbow 0x08 | left nibble 1 << 4; speed 4 - 2
                report(Checksum::OnesComplement, &[0x07, 0x04, 2, 3, 0x18, 0, 0, 0]),
                report(Checksum::OnesComplement, &[0x07, 0x04, 2, 3, 0x18, 5, 6, 7]),
            ]
        );
    }

    #[test]
    fn skyloong_mode_colour_and_vertical_direction() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let mut wave = choice("Wave");
        wave.direction = Some(Direction::Up);
        wave.color_mode = Some(ColorMode::ModeSpecific);
        wave.colors = Some(vec![Rgb::new(9, 8, 7)]);
        wave.speed = Some(4);

        run_mode(&mut device, "Wave", wave, &[Rgb::new(1, 1, 1); 67]);

        assert_eq!(
            reports(&wire),
            [
                // user colour 0x07 | up nibble 3 << 4; speed 4 - 4
                report(Checksum::OnesComplement, &[0x07, 0x04, 0, 4, 0x37, 0, 0, 0]),
                report(Checksum::OnesComplement, &[0x07, 0x04, 0, 4, 0x37, 9, 8, 7]),
            ]
        );

        // Right and down nibbles
        for (direction, option) in [(Direction::Right, 0x07), (Direction::Down, 0x27)] {
            let (mut device, wire) =
                device_seen(Family::Gk68hePro, Profile::gk68he_pro(), 67, None);
            let mut other = choice("Wave");
            other.direction = Some(direction);
            other.color_mode = Some(ColorMode::ModeSpecific);

            run_mode(&mut device, "Wave", other, &[Rgb::BLACK; 67]);

            assert_eq!(reports(&wire)[0][5], option);
        }
    }

    #[test]
    fn skyloong_direct_runs_the_direct_effect_with_its_mode_colour() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let mut direct = choice("Direct");
        direct.brightness = Some(2);
        direct.colors = Some(vec![Rgb::new(3, 2, 1)]);

        run_mode(&mut device, "Direct", direct, &[Rgb::new(9, 9, 9); 67]);

        assert_eq!(
            reports(&wire),
            [
                // user colour option 0x07, speed 4 - 0
                report(Checksum::OnesComplement, &[0x07, 0x15, 4, 2, 0x07, 0, 0, 0]),
                // SetMode's direct colour (the previous one), then SetColor's
                report(Checksum::OnesComplement, &[0x0E, 0, 0, 0, 0, 0, 0]),
                report(Checksum::OnesComplement, &[0x0E, 3, 2, 1, 0, 0, 0]),
            ]
        );
    }

    #[test]
    fn skyloong_static_overrides_the_option() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let mut solid = choice("Static");
        solid.colors = Some(vec![Rgb::new(0, 9, 0)]);

        run_mode(&mut device, "Static", solid, &[Rgb::BLACK; 67]);

        assert_eq!(
            reports(&wire),
            [
                report(Checksum::OnesComplement, &[0x07, 0x01, 4, 4, 0x07, 0, 0, 0]),
                report(Checksum::OnesComplement, &[0x07, 0x01, 4, 4, 0x07, 0, 9, 0]),
            ]
        );
    }

    #[test]
    fn skyloong_custom_profile_writes_the_layer() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let mut colors = vec![Rgb::BLACK; 67];
        colors[0] = Rgb::new(1, 2, 3); // Escape: slot 0
        colors[14] = Rgb::new(4, 5, 6); // Tab: slot 1

        run_mode(
            &mut device,
            "Custom Static Profile 3",
            choice("Custom Static Profile 3"),
            &colors,
        );

        let sent = reports(&wire);
        assert_eq!(sent.len(), 10);

        // DeviceUpdateMode: SetMode, SetColor(colors[0]), pattern 3 option
        assert_eq!(
            sent[0],
            report(Checksum::OnesComplement, &[0x07, 0x0D, 4, 4, 0x20, 0, 0, 0])
        );
        assert_eq!(
            sent[1],
            report(Checksum::OnesComplement, &[0x07, 0x0D, 4, 4, 0x20, 1, 2, 3])
        );

        // DeviceUpdateLEDs: the picture of layer 2, then the effect again
        for (frame, user_pic) in sent[2..9].iter().enumerate() {
            assert_eq!(
                &user_pic[1..8],
                &[
                    0x0C,
                    2,
                    0xFF,
                    frame as u8,
                    if frame == 6 { 42 } else { 56 },
                    if frame == 6 { 1 } else { 0 },
                    0
                ]
            );
        }
        assert_eq!(&sent[2][9..15], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(
            sent[9],
            report(Checksum::OnesComplement, &[0x07, 0x0D, 4, 4, 0x20, 1, 2, 3])
        );

        // Profile 5 uses layer 4
        let (mut device, wire) = device_seen(Family::Gk68hePro, Profile::gk68he_pro(), 67, None);
        run_mode(
            &mut device,
            "Custom Static Profile 5",
            choice("Custom Static Profile 5"),
            &colors,
        );
        assert_eq!(reports(&wire)[2][2], 4);
        assert_eq!(reports(&wire)[9][5], 0x40);
    }

    /// `SET_LED_PARAMS` reports without the fields that follow the last
    /// mode: speed, brightness and the checksum over them (the keyboard
    /// keeps those itself, so a new process reads them back at detection),
    /// and without the colour of the custom layer effect, which ignores it.
    fn colour_path_of(wire: &Arc<Mutex<Wire>>) -> Vec<Vec<u8>> {
        reports(wire)
            .into_iter()
            .map(|mut report| {
                if report[1] == COMMAND_SET_LED_PARAMS {
                    report[3] = 0;
                    report[4] = 0;
                    if report[2] == GK68HE_PRO_EFFECT_CUSTOM {
                        report[6..9].fill(0);
                    }
                    report[9] = 0;
                }
                report
            })
            .collect()
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let families = [
            (Family::Legacy, Profile::epomaker_legacy(), 1),
            (Family::Akko, Profile::akko_b_series(), 1),
            (Family::Gk68hePro, Profile::gk68he_pro(), 67),
        ];
        let mut checked = 0;

        for (family, profile, leds) in families {
            let uniform = vec![Rgb::new(10, 20, 30); leds];
            // Different colours take the GK68HE Pro's user picture path
            let mixed: Vec<Rgb> = (0..leds).map(|led| Rgb::new(led as u8, 7, 9)).collect();
            let (probe, _) = device(family, profile, leds);
            let modes = probe.modes();

            for colors in [&uniform, &mixed] {
                let (mut fresh, fresh_wire) = device(family, profile, leds);
                fresh.set_colors(colors).unwrap();
                let expected = colour_path_of(&fresh_wire);

                for (index, mode) in modes.iter().enumerate() {
                    let (mut device, wire) = device(family, profile, leds);
                    let settings = mode.settings(&choice(&mode.name));

                    device.set_mode(index, &settings, colors).unwrap();
                    wire.lock().unwrap().sent.clear();
                    device.set_colors(colors).unwrap();

                    assert_eq!(
                        colour_path_of(&wire),
                        expected,
                        "{family:?} / {}",
                        mode.name
                    );
                    checked += 1;
                }
            }
        }

        // 19 + 6 + 24 modes, two colour sets each
        assert_eq!(checked, 2 * 49);
    }

    #[test]
    fn mode_errors_send_nothing() {
        let (mut device, wire) = device(Family::Gk68hePro, Profile::gk68he_pro(), 67);
        let settings = device.modes()[0].settings(&choice("Direct"));

        assert!(device.set_mode(99, &settings, &[Rgb::BLACK; 67]).is_err());
        assert!(device.set_mode(0, &settings, &[Rgb::BLACK]).is_err());
        assert!(reports(&wire).is_empty());

        assert!(device.zone_modes(0).is_empty());
        assert!(device
            .set_zone_mode(0, 0, &settings, &[Rgb::BLACK; 67])
            .is_err());
    }

    #[test]
    fn detected_state_reaches_the_device_modes() {
        let (device, _wire) = device_seen(
            Family::Akko,
            Profile::akko_b_series(),
            1,
            Some(seen(0x08, 2, 1, Rgb::WHITE)),
        );
        let modes = device.modes();

        assert_eq!(modes, device.modes());
        assert_eq!(modes[5].name, "Reactive");
        assert_eq!(modes[5].defaults.speed, 2);
        assert_eq!(modes[5].defaults.brightness, 1);
    }
}
