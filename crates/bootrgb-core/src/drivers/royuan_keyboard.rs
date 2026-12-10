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
//!   selected. The keyboard stores the user picture; see the risks of the
//!   bundle report.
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

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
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
}

impl Profile {
    /// `RoyuanKeyboardProfile::EpomakerLegacy()`.
    const fn epomaker_legacy() -> Profile {
        Profile {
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
        }
    }

    /// `RoyuanKeyboardProfile::AkkoBSeries()`.
    const fn akko_b_series() -> Profile {
        Profile {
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
        }
    }

    /// `RoyuanKeyboardProfile::GK68HEPro()`.
    const fn gk68he_pro() -> Profile {
        Profile {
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
            devices.push(Box::new(RoyuanDevice {
                info,
                royuan,
                family: model.family,
            }));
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
}

impl Device for RoyuanDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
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

        (
            RoyuanDevice {
                info,
                royuan,
                family,
            },
            wire,
        )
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
}
