// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HyperX (Kingston and HP) keyboards over hidraw: Alloy Elite, Alloy
//! Elite 2, Alloy FPS RGB, Alloy Origins, Alloy Origins 60/65, Alloy
//! Origins Core, Eve 1800 and Origins 2 65.
//!
//! Ported from OpenRGB release 1.1, `Controllers/HyperXKeyboardController`
//! (eight controller families). The per-LED names are in
//! `hyperx_keyboard/layouts.rs`; the lighting modes (Direct for every
//! family, plus the Alloy Elite's Static, Wave and Breathing and the Origins
//! Core and Eve 1800 brightness) are in `hyperx_keyboard/effects.rs`.
//!
//! # Detection
//!
//! The Linux registrations of OpenRGB (the `#else` branches; the Windows
//! branches only use other interface numbers or usage pages):
//!
//! | Product | VID:PID | Interface | Usage page |
//! |---|---|---|---|
//! | HyperX Alloy Elite 2 | 0951:1711 | 0 | any |
//! | HyperX Alloy Elite 2 (HP) | 03F0:058F | 0 | any |
//! | HyperX Alloy Elite RGB | 0951:16BE | 2 | 0xFF01 |
//! | HyperX Alloy FPS RGB | 0951:16DC | 2 | 0xFF01 |
//! | HyperX Alloy Origins 60 | 0951:1734 | 0 | any |
//! | HyperX Alloy Origins 60 (HP) | 03F0:0C8E | 0 | any |
//! | HyperX Alloy Origins 65 (HP) | 03F0:038F | 0 | any |
//! | HyperX Alloy Origins | 0951:16E5 | 0 | any |
//! | HyperX Alloy Origins (HP) | 03F0:0591 | 0 | any |
//! | HyperX Alloy Origins Core | 0951:16E6 | 2 | any |
//! | HyperX Alloy Origins Core (HP) | 03F0:098F | 2 | any |
//! | HyperX Eve 1800 (HP) | 03F0:08C2 | 2 | any |
//! | HyperX Origins 2 65 (HP) | 03F0:0CC2 | 3 | any |
//!
//! Detection writes nothing, except for the Alloy Origins Core, where
//! OpenRGB's constructor asks for the keyboard information to pick the
//! regional layout (`GetVariant()`): output report `00 10 00 ...` (65
//! bytes), then one input report is read and byte 56 is the layout (0x10 =
//! ABNT2, anything else = ANSI). The request only reads, so it is also sent
//! in a dry run. OpenRGB waits for the answer without a time limit; here
//! the read gives up after one second and falls back to ANSI, which is what
//! OpenRGB does when the read fails.
//!
//! # Colour writes (`set_colors`)
//!
//! Every call sends the complete frame of OpenRGB's `SetLEDsDirect()` (and
//! `SendRGBToDevice()` for the Origins Core):
//!
//! - Alloy Elite / Alloy FPS: three 264-byte feature reports `07 16 <channel>
//!   A0` with the red, green and blue channel of the 106 keys scattered over
//!   fixed offsets (5 ms / 10 ms apart); the Alloy Elite adds a fourth one
//!   (channel 4) with the 18 light-bar LEDs and the 4 media keys.
//! - Alloy Elite 2 / Alloy Origins / Alloy Origins 60 and 65: a 65-byte
//!   feature report `00 04 F2` (byte 9 = 0x09 for the Origins, 0x05 for the
//!   60/65), then 9 (60/65: 5) 65-byte feature reports of up to 16
//!   `81 R G B` slots, with blank slots at the positions OpenRGB skips.
//! - Alloy Origins Core: 380 bytes of colour data (G, R, B planes per group
//!   of 12 LED indices) in seven output reports `00 A2 <seq> 00 <len>`.
//! - Eve 1800 / Origins 2 65: output report `44 01 04 00`, then `44 02 <seq>
//!   00` reports of up to 20 R G B triplets.
//!
//! Byte order is R, G, B except for the Origins Core planes (G, R, B).
//!
//! # Differences from OpenRGB
//!
//! - `set_colors` is the Direct path only. The Alloy Elite's
//!   Static/Wave/Breathing modes write the keyboard's onboard profile 1
//!   (packets 0x02 and 0x06, flagged `MODE_FLAG_AUTOMATIC_SAVE` by
//!   OpenRGB), which is a persistent write; they are only sent by
//!   `set_mode`, see `effects.rs`.
//! - `set_colors` sends no brightness command (Origins Core `A7`, Eve 1800
//!   `40 01`): OpenRGB only sends it when the mode is applied, and the
//!   Direct brightness defaults to the maximum. `set_mode` sends it.
//! - No keepalive. OpenRGB resends the frame every 50 ms (Alloy Elite 2:
//!   every second) from a thread, because these keyboards fall back to
//!   their onboard profile a few seconds after the last direct frame. A
//!   one-shot `bootrgb apply` therefore only shows its colours briefly on
//!   these keyboards; see [`keepalive_interval`] for the interval a
//!   long-running caller has to resend at.
//! - An Alloy Elite effect (Wave, Breathing, Static) lives in the onboard
//!   profile, which `bootrgb` never rewrites from `set_colors`: the next
//!   `set_colors` shows its colours with live direct frames in place of the
//!   effect, but the keyboard falls back to the effect a few seconds after
//!   the last frame (see the keepalive note above). Ending the effect for
//!   good would mean rewriting the stored profile, which only `set_mode`
//!   does (`MODE_FLAG_AUTOMATIC_SAVE`), so it is not done at boot.
//! - The Alloy Elite's light-bar report is built from a zeroed buffer;
//!   OpenRGB leaves the unused bytes of that buffer uninitialised.

mod effects;
mod layouts;

use std::path::Path;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "HyperX";

const HYPERX_VID: u16 = 0x0951;
const HP_VID: u16 = 0x03F0;

/// The keyboard families of OpenRGB's `HyperXKeyboardController`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    AlloyElite,
    AlloyElite2,
    AlloyFps,
    AlloyOrigins,
    AlloyOrigins60,
    AlloyOrigins65,
    AlloyOriginsCore,
    Eve1800,
    Origins2_65,
}

/// Regional layout of the Alloy Origins Core (OpenRGB `GetVariant()`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CoreLayout {
    Ansi,
    Abnt2,
}

/// Layout variant byte the Alloy Origins Core reports for ABNT2.
const CORE_VARIANT_ABNT2: u8 = 0x10;

/// One OpenRGB `REGISTER_HID_DETECTOR_I`/`_IP` entry (Linux branch).
struct Registration {
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    interface: u8,
    usage_page: Option<u16>,
    model: Model,
}

const fn reg(
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    interface: u8,
    usage_page: Option<u16>,
    model: Model,
) -> Registration {
    Registration {
        name,
        vendor_id,
        product_id,
        interface,
        usage_page,
        model,
    }
}

const REGISTRATIONS: [Registration; 13] = [
    reg(
        "HyperX Alloy Elite 2",
        HYPERX_VID,
        0x1711,
        0,
        None,
        Model::AlloyElite2,
    ),
    reg(
        "HyperX Alloy Elite 2 (HP)",
        HP_VID,
        0x058F,
        0,
        None,
        Model::AlloyElite2,
    ),
    reg(
        "HyperX Alloy Elite RGB",
        HYPERX_VID,
        0x16BE,
        2,
        Some(0xFF01),
        Model::AlloyElite,
    ),
    reg(
        "HyperX Alloy FPS RGB",
        HYPERX_VID,
        0x16DC,
        2,
        Some(0xFF01),
        Model::AlloyFps,
    ),
    reg(
        "HyperX Alloy Origins 60",
        HYPERX_VID,
        0x1734,
        0,
        None,
        Model::AlloyOrigins60,
    ),
    reg(
        "HyperX Alloy Origins 60 (HP)",
        HP_VID,
        0x0C8E,
        0,
        None,
        Model::AlloyOrigins60,
    ),
    reg(
        "HyperX Alloy Origins 65 (HP)",
        HP_VID,
        0x038F,
        0,
        None,
        Model::AlloyOrigins65,
    ),
    reg(
        "HyperX Alloy Origins",
        HYPERX_VID,
        0x16E5,
        0,
        None,
        Model::AlloyOrigins,
    ),
    reg(
        "HyperX Alloy Origins (HP)",
        HP_VID,
        0x0591,
        0,
        None,
        Model::AlloyOrigins,
    ),
    reg(
        "HyperX Alloy Origins Core",
        HYPERX_VID,
        0x16E6,
        2,
        None,
        Model::AlloyOriginsCore,
    ),
    reg(
        "HyperX Alloy Origins Core (HP)",
        HP_VID,
        0x098F,
        2,
        None,
        Model::AlloyOriginsCore,
    ),
    reg(
        "HyperX Eve 1800 (HP)",
        HP_VID,
        0x08C2,
        2,
        None,
        Model::Eve1800,
    ),
    reg(
        "HyperX Origins 2 65 (HP)",
        HP_VID,
        0x0CC2,
        3,
        None,
        Model::Origins2_65,
    ),
];

impl Registration {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(self.vendor_id, self.product_id)
            && info.interface_number == Some(self.interface)
            && self.usage_page.is_none_or(|page| info.has_usage_page(page))
    }
}

fn registration_for(info: &HidDeviceInfo) -> Option<&'static Registration> {
    REGISTRATIONS.iter().find(|entry| entry.matches(info))
}

impl Model {
    /// The zones in OpenRGB's order, for the Origins Core with `layout`.
    pub fn zones(self, layout: CoreLayout) -> Vec<ZoneInfo> {
        match self {
            Model::AlloyElite => vec![
                ZoneInfo::fixed("Keyboard", ELITE_KEY_COUNT),
                ZoneInfo::fixed("RGB Strip", 18),
                ZoneInfo::fixed("Media Keys", 4),
            ],
            _ => vec![ZoneInfo::fixed("Keyboard", self.led_names(layout).len())],
        }
    }

    /// Per-LED names, zones concatenated (empty = position OpenRGB marks
    /// as unused).
    pub fn led_names(self, layout: CoreLayout) -> Vec<&'static str> {
        match self {
            Model::AlloyElite => layouts::ALLOY_ELITE.to_vec(),
            Model::AlloyElite2 => layouts::ALLOY_ELITE_2.to_vec(),
            Model::AlloyFps => layouts::ALLOY_FPS.to_vec(),
            Model::AlloyOrigins => layouts::ALLOY_ORIGINS.to_vec(),
            Model::AlloyOrigins60 => layouts::ALLOY_ORIGINS_60.to_vec(),
            Model::AlloyOrigins65 => layouts::ALLOY_ORIGINS_65.to_vec(),
            Model::AlloyOriginsCore => core_table(layout).iter().map(|(_, name)| *name).collect(),
            Model::Eve1800 => EVE_1800_ZONES.to_vec(),
            Model::Origins2_65 => layouts::ORIGINS_2_65.to_vec(),
        }
    }

    /// OpenRGB's description string of the family.
    pub fn description(self) -> &'static str {
        match self {
            Model::AlloyElite => "HyperX Alloy Elite Device",
            Model::AlloyElite2 => "HyperX Alloy Elite 2 Keyboard Device",
            Model::AlloyFps => "HyperX Alloy FPS Device",
            Model::AlloyOrigins => "HyperX Alloy Origins Keyboard Device",
            Model::AlloyOrigins60 => "HyperX Alloy Origins 60 Keyboard Device",
            Model::AlloyOrigins65 => "HyperX Alloy Origins 65 Keyboard Device",
            Model::AlloyOriginsCore => "HyperX Alloy Origins Core Keyboard Device",
            Model::Eve1800 => "HyperX Eve 1800 Keyboard Device",
            Model::Origins2_65 => "",
        }
    }
}

/// How often OpenRGB resends the direct frame so that the keyboard does not
/// fall back to its onboard profile. All of these keyboards need it.
pub fn keepalive_interval(model: Model) -> Duration {
    match model {
        Model::AlloyElite2 => Duration::from_millis(1000),
        _ => Duration::from_millis(50),
    }
}

fn core_table(layout: CoreLayout) -> &'static [(u8, &'static str)] {
    match layout {
        CoreLayout::Ansi => &layouts::ALLOY_ORIGINS_CORE_ANSI,
        CoreLayout::Abnt2 => &layouts::ALLOY_ORIGINS_CORE_ABNT2,
    }
}

const EVE_1800_ZONES: [&str; 10] = [
    "Zone 1", "Zone 2", "Zone 3", "Zone 4", "Zone 5", "Zone 6", "Zone 7", "Zone 8", "Zone 9",
    "Zone 10",
];

// ---------------------------------------------------------------------------
// Protocol tables
// ---------------------------------------------------------------------------

/// Keys of the Alloy Elite and Alloy FPS (one channel byte each).
const ELITE_KEY_COUNT: usize = 106;

/// Report offsets of the 106 keys in the Alloy Elite / FPS channel reports.
const ELITE_KEY_OFFSETS: [usize; ELITE_KEY_COUNT] = [
    0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
    0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x20, 0x21, 0x22, 0x23, 0x24, 0x26, 0x27, 0x28, 0x29,
    0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x31, 0x32, 0x33, 0x34, 0x37, 0x38, 0x39, 0x3A, 0x3B,
    0x3C, 0x3E, 0x3F, 0x41, 0x44, 0x45, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x51, 0x54,
    0x55, 0x58, 0x59, 0x5A, 0x5B, 0x5C, 0x5E, 0x5F, 0x61, 0x64, 0x65, 0x68, 0x69, 0x6A, 0x6B, 0x6C,
    0x6E, 0x6F, 0x74, 0x75, 0x78, 0x79, 0x7A, 0x7B, 0x7C, 0x7D, 0x7E, 0x7F, 0x81, 0x84, 0x85, 0x88,
    0x89, 0x8A, 0x8B, 0x8C, 0x8D, 0x8E, 0x8F, 0x91, 0x94, 0x95,
];

/// LEDs in the Alloy Elite's extended report (18 light-bar LEDs, 4 media
/// keys).
const ELITE_EXTENDED_COUNT: usize = 22;

/// Report offsets of the red, green and blue bytes of the extended LEDs.
const ELITE_EXTENDED_RED: [usize; ELITE_EXTENDED_COUNT] = [
    0x08, 0x48, 0x88, 0x09, 0x89, 0x0A, 0x8A, 0x0B, 0x8B, 0x0C, 0x8C, 0x0D, 0x8D, 0x0E, 0x8F, 0x8E,
    0x0F, 0x4F, 0x92, 0x13, 0x93, 0x12,
];
const ELITE_EXTENDED_GREEN: [usize; ELITE_EXTENDED_COUNT] = [
    0x29, 0x28, 0x78, 0x19, 0x79, 0x1A, 0x7A, 0x1B, 0x7B, 0x1C, 0x7C, 0x1D, 0x7D, 0x1E, 0x6E, 0x7E,
    0x1F, 0x6F, 0x82, 0x23, 0x83, 0x22,
];
const ELITE_EXTENDED_BLUE: [usize; ELITE_EXTENDED_COUNT] = [
    0x39, 0x38, 0x68, 0x3A, 0x69, 0x2A, 0x6A, 0x2B, 0x6B, 0x2C, 0x6C, 0x2D, 0x6D, 0x2E, 0x5E, 0x5D,
    0x2F, 0x5F, 0x72, 0x33, 0x73, 0x32,
];

const ELITE_REPORT_ID: u8 = 0x07;
const ELITE_REPORT_LEN: usize = 264;
const ELITE_PACKET_DIRECT: u8 = 0x16;
const ELITE_CHANNEL_RED: u8 = 0x01;
const ELITE_CHANNEL_GREEN: u8 = 0x02;
const ELITE_CHANNEL_BLUE: u8 = 0x03;
const ELITE_CHANNEL_EXTENDED: u8 = 0x04;

/// Blank slot positions of the Alloy Elite 2 stream.
const ELITE_2_SKIP: [usize; 16] = [
    23, 29, 41, 47, 70, 71, 76, 77, 87, 88, 93, 99, 100, 102, 108, 113,
];

/// Blank slot positions of the Alloy Origins stream.
const ORIGINS_SKIP: [usize; 19] = [
    23, 29, 41, 47, 59, 70, 71, 87, 88, 93, 99, 100, 102, 108, 113, 114, 120, 123, 124,
];

/// Length of the 65-byte reports (report id 0 plus 64 data bytes).
const REPORT_65: usize = 65;
const SLOTS_PER_REPORT: usize = 16;

const CORE_BUFFER_LEN: usize = 380;
const CORE_MAX_COLORS: usize = 94;
const CORE_PAYLOAD_LEN: usize = 60;

const EVE_REPORT_ID: u8 = 0x44;
const TRIPLETS_PER_REPORT: usize = 20;

/// Answer read window of the Origins Core layout query.
const CORE_QUERY_TIMEOUT: Duration = Duration::from_millis(1000);

// ---------------------------------------------------------------------------
// Frame building (pure)
// ---------------------------------------------------------------------------

/// One step of a colour frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Step {
    /// `hid_send_feature_report`, report id first.
    Feature(Vec<u8>),
    /// `hid_write`, report id first.
    Output(Vec<u8>),
    /// A pause OpenRGB makes between two reports.
    Pause(Duration),
}

/// The complete direct frame for `colors` (one per LED in OpenRGB's order;
/// missing colours are black).
pub fn build_frame(model: Model, layout: CoreLayout, colors: &[Rgb]) -> Vec<Step> {
    let count = model.zones(layout).iter().map(|zone| zone.led_count).sum();
    let mut colors = colors.to_vec();
    colors.resize(count, Rgb::BLACK);

    match model {
        Model::AlloyElite => {
            elite_frame(EliteTarget::Direct, &colors, true, Duration::from_millis(5))
        }
        Model::AlloyFps => elite_frame(
            EliteTarget::Direct,
            &colors,
            false,
            Duration::from_millis(10),
        ),
        Model::AlloyElite2 => elite_2_frame(&colors),
        Model::AlloyOrigins => origins_frame(&colors, &ORIGINS_SKIP, 0x09, 9),
        Model::AlloyOrigins60 | Model::AlloyOrigins65 => origins_frame(&colors, &[], 0x05, 5),
        Model::AlloyOriginsCore => core_frame(layout, &colors),
        Model::Eve1800 => eve_frame(&colors, 1, false),
        Model::Origins2_65 => eve_frame(&colors, 4, true),
    }
}

/// Where an Alloy Elite colour report goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EliteTarget {
    /// The direct (live) colour packet `07 16 <channel> A0`.
    Direct,
    /// The colours of onboard profile 1 (`07 06 01 <channel>`), which the
    /// Static mode writes (see `effects`).
    Profile,
}

fn elite_header(target: EliteTarget, channel: u8) -> Vec<u8> {
    let mut report = vec![0u8; ELITE_REPORT_LEN];
    report[0] = ELITE_REPORT_ID;

    match target {
        EliteTarget::Direct => {
            report[1] = ELITE_PACKET_DIRECT;
            report[2] = channel;
            report[3] = 0xA0;
        }
        EliteTarget::Profile => {
            report[1] = effects::ELITE_PACKET_SET_COLOR;
            report[2] = effects::ELITE_PROFILE;
            report[3] = channel;
        }
    }

    report
}

/// Alloy Elite / FPS `SendDirect` for the three channels, plus the Elite's
/// `SendDirectExtended` (or, for [`EliteTarget::Profile`], `SendColor` and
/// `SendExtendedColor`).
fn elite_frame(target: EliteTarget, colors: &[Rgb], extended: bool, pause: Duration) -> Vec<Step> {
    type Channel = (u8, fn(&Rgb) -> u8);
    let channels: [Channel; 3] = [
        (ELITE_CHANNEL_RED, |c| c.r),
        (ELITE_CHANNEL_GREEN, |c| c.g),
        (ELITE_CHANNEL_BLUE, |c| c.b),
    ];
    let mut steps = Vec::new();

    for (index, (channel, value)) in channels.iter().enumerate() {
        if index > 0 {
            steps.push(Step::Pause(pause));
        }

        let mut report = elite_header(target, *channel);
        for (offset, color) in ELITE_KEY_OFFSETS.iter().zip(colors) {
            report[*offset] = value(color);
        }
        steps.push(Step::Feature(report));
    }

    if extended {
        let mut report = elite_header(target, ELITE_CHANNEL_EXTENDED);
        let extra = colors
            .iter()
            .skip(ELITE_KEY_COUNT)
            .take(ELITE_EXTENDED_COUNT);

        for (i, color) in extra.enumerate() {
            report[ELITE_EXTENDED_RED[i]] = color.r;
            report[ELITE_EXTENDED_GREEN[i]] = color.g;
            report[ELITE_EXTENDED_BLUE[i]] = color.b;
        }

        steps.push(Step::Pause(pause));
        steps.push(Step::Feature(report));
    }

    steps
}

/// The `00 04 F2` direct initialisation report (`byte9` = 0 for the Elite 2).
fn slot_init(byte9: u8) -> Vec<u8> {
    let mut report = vec![0u8; REPORT_65];
    report[1] = 0x04;
    report[2] = 0xF2;
    report[9] = byte9;
    report
}

/// A 65-byte report of `81 R G B` slots.
fn slot_report(slots: &[Rgb]) -> Vec<u8> {
    let mut report = vec![0u8; REPORT_65];

    for (i, color) in slots.iter().take(SLOTS_PER_REPORT).enumerate() {
        let base = 1 + i * 4;
        report[base] = 0x81;
        report[base + 1] = color.r;
        report[base + 2] = color.g;
        report[base + 3] = color.b;
    }

    report
}

/// `colors` with a black slot at every position of `skip` (ascending) that
/// is reached while colours remain.
fn with_blanks(colors: &[Rgb], skip: &[usize]) -> Vec<Rgb> {
    let mut slots = Vec::with_capacity(colors.len() + skip.len());
    let mut remaining = colors.iter();
    let mut next = remaining.next();

    while let Some(color) = next {
        if skip.contains(&slots.len()) {
            slots.push(Rgb::BLACK);
        } else {
            slots.push(*color);
            next = remaining.next();
        }
    }

    slots
}

/// Alloy Elite 2 `SetLEDsDirect`: the slot stream with blanks, then
/// all-zero reports until 9 have been sent.
fn elite_2_frame(colors: &[Rgb]) -> Vec<Step> {
    let mut steps = vec![Step::Feature(slot_init(0x00))];
    let slots = with_blanks(colors, &ELITE_2_SKIP);
    let mut sent = 0;

    for chunk in slots.chunks(SLOTS_PER_REPORT) {
        steps.push(Step::Feature(slot_report(chunk)));
        sent += 1;
    }

    while sent < 9 {
        steps.push(Step::Feature(vec![0u8; REPORT_65]));
        sent += 1;
    }

    steps
}

/// Alloy Origins / Origins 60 and 65 `SetLEDsDirect`: `packets` reports of
/// up to 16 slots; once the colours are used up a report carries a single
/// black slot.
fn origins_frame(colors: &[Rgb], skip: &[usize], byte9: u8, packets: usize) -> Vec<Step> {
    let mut steps = vec![Step::Feature(slot_init(byte9))];
    let slots = with_blanks(colors, skip);
    let mut chunks = slots.chunks(SLOTS_PER_REPORT);

    for _ in 0..packets {
        let report = match chunks.next() {
            Some(chunk) => slot_report(chunk),
            None => slot_report(&[Rgb::BLACK]),
        };
        steps.push(Step::Feature(report));
    }

    steps
}

/// Origins Core `SetLEDsDirect`: the 380-byte colour buffer. Each group of
/// 12 LED indices takes 48 bytes: two sectors of 6, each with a green, a
/// red and a blue plane 16 bytes apart.
pub fn core_buffer(layout: CoreLayout, colors: &[Rgb]) -> [u8; CORE_BUFFER_LEN] {
    let mut buffer = [0u8; CORE_BUFFER_LEN];

    for ((index, _), color) in core_table(layout).iter().zip(colors).take(CORE_MAX_COLORS) {
        let index = usize::from(*index);
        let pos = (index / 12) * 48 + ((index / 6) & 1) * 8 + index % 6;
        buffer[pos] = color.g;
        buffer[pos + 16] = color.r;
        buffer[pos + 32] = color.b;
    }

    buffer
}

/// Origins Core `SendRGBToDevice`: the buffer in 60-byte pieces.
fn core_frame(layout: CoreLayout, colors: &[Rgb]) -> Vec<Step> {
    let buffer = core_buffer(layout, colors);

    buffer
        .chunks(CORE_PAYLOAD_LEN)
        .enumerate()
        .map(|(seq, chunk)| {
            let mut report = vec![0u8; REPORT_65];
            report[1] = 0xA2;
            report[2] = seq as u8;
            report[4] = chunk.len() as u8;
            report[5..5 + chunk.len()].copy_from_slice(chunk);
            report.truncate(5 + chunk.len());
            Step::Output(report)
        })
        .collect()
}

/// Eve 1800 / Origins 2 65: `44 01 04 00`, then `packets` reports of up to
/// 20 triplets (`numbered`: byte 2 is the report sequence number; the Eve
/// 1800 sends a single report with 0 there).
fn eve_frame(colors: &[Rgb], packets: usize, numbered: bool) -> Vec<Step> {
    let mut init = vec![0u8; REPORT_65];
    init[0] = EVE_REPORT_ID;
    init[1] = 0x01;
    init[2] = 0x04;

    let mut steps = vec![Step::Output(init)];
    let mut chunks = colors.chunks(TRIPLETS_PER_REPORT);

    for seq in 0..packets {
        let mut report = vec![0u8; REPORT_65];
        report[0] = EVE_REPORT_ID;
        report[1] = 0x02;
        report[2] = if numbered { seq as u8 } else { 0 };

        // An exhausted stream sends one black triplet, i.e. zeros.
        for (i, color) in chunks.next().unwrap_or(&[]).iter().enumerate() {
            report[4 + i * 3] = color.r;
            report[5 + i * 3] = color.g;
            report[6 + i * 3] = color.b;
        }

        steps.push(Step::Output(report));
    }

    steps
}

/// The Origins Core layout query (`GetVariant()`).
fn core_query() -> Vec<u8> {
    let mut report = vec![0u8; REPORT_65];
    report[1] = 0x10;
    report
}

/// The layout from the query answer (byte 56; 0 when it is too short).
fn core_layout_from_answer(answer: &[u8]) -> CoreLayout {
    match answer.get(56) {
        Some(&CORE_VARIANT_ABNT2) => CoreLayout::Abnt2,
        _ => CoreLayout::Ansi,
    }
}

// ---------------------------------------------------------------------------
// Device and driver
// ---------------------------------------------------------------------------

struct HyperxKeyboard {
    info: DeviceInfo,
    model: Model,
    layout: CoreLayout,
    device: HidDevice,
}

impl HyperxKeyboard {
    /// Sends `steps` in order.
    fn run(&mut self, steps: Vec<Step>) -> Result<(), Error> {
        for step in steps {
            match step {
                Step::Feature(report) => {
                    self.device.send_feature_report(&report).map_err(|err| {
                        Error::io(format!("{}: send feature report", self.info.name), err)
                    })?;
                }
                Step::Output(report) => {
                    self.device.write(&report).map_err(|err| {
                        Error::io(format!("{}: write report", self.info.name), err)
                    })?;
                }
                Step::Pause(duration) => thread::sleep(duration),
            }
        }

        Ok(())
    }
}

impl Device for HyperxKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.run(build_frame(self.model, self.layout, colors))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        effects::mode_list(self.model)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = effects::mode_list(self.model)
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;
        let steps = effects::mode_steps(self.model, self.layout, &mode, settings, colors)?;

        self.run(steps)
    }
}

/// Asks an Origins Core for its regional layout.
fn query_core_layout(device: &mut HidDevice) -> Result<CoreLayout, String> {
    device
        .write(&core_query())
        .map_err(|err| format!("layout query failed: {err}"))?;

    let mut answer = [0u8; REPORT_65];
    let len = device
        .read_timeout(&mut answer, CORE_QUERY_TIMEOUT)
        .map_err(|err| format!("layout answer failed: {err}"))?;

    if len == 0 {
        return Err("no answer to the layout query".into());
    }

    Ok(core_layout_from_answer(&answer[..len]))
}

struct HyperxKeyboardDriver;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyperxKeyboardDriver)]
}

impl Driver for HyperxKeyboardDriver {
    fn name(&self) -> &'static str {
        "hyperx_keyboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut found: Vec<Box<dyn Device>> = Vec::new();
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();

        for node in &nodes {
            let Some(entry) = registration_for(node) else {
                continue;
            };

            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let mut device = match node.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!(
                        "{}: cannot open {}: {err}",
                        entry.name,
                        node.path.display()
                    ));
                    continue;
                }
            };

            let layout = if entry.model == Model::AlloyOriginsCore {
                query_core_layout(&mut device).unwrap_or_else(|reason| {
                    ctx.log(format!("{}: {reason}, assuming ANSI", entry.name));
                    CoreLayout::Ansi
                })
            } else {
                CoreLayout::Ansi
            };

            found.push(Box::new(HyperxKeyboard {
                info: device_info(entry, node, layout, self.name()),
                model: entry.model,
                layout,
                device,
            }));
        }

        found
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn device_info(
    entry: &Registration,
    node: &HidDeviceInfo,
    layout: CoreLayout,
    driver: &str,
) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: entry.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: driver.to_string(),
        zones: entry.model.zones(layout),
    }
}

/// Maps an OpenRGB HyperX keyboard controller (named after its detector
/// registration) to the node its location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let entry = REGISTRATIONS
        .iter()
        .find(|entry| entry.name == controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path == Path::new(path) && entry.matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::collections::HashSet;
    use std::path::PathBuf;

    fn node(vid: u16, pid: u16, interface: u8, pages: &[u16]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input2".into(),
            usages: pages
                .iter()
                .map(|&page| HidUsage { page, usage: 1 })
                .collect(),
        }
    }

    fn features(steps: &[Step]) -> Vec<&Vec<u8>> {
        steps
            .iter()
            .filter_map(|step| match step {
                Step::Feature(report) => Some(report),
                _ => None,
            })
            .collect()
    }

    fn outputs(steps: &[Step]) -> Vec<&Vec<u8>> {
        steps
            .iter()
            .filter_map(|step| match step {
                Step::Output(report) => Some(report),
                _ => None,
            })
            .collect()
    }

    fn ramp(count: usize) -> Vec<Rgb> {
        (0..count)
            .map(|i| Rgb::new(i as u8, (i as u8).wrapping_add(100), 255 - i as u8))
            .collect()
    }

    #[test]
    fn detection_table() {
        let elite = node(0x0951, 0x16BE, 2, &[0xFF01]);
        assert_eq!(registration_for(&elite).unwrap().model, Model::AlloyElite);
        assert!(registration_for(&node(0x0951, 0x16BE, 2, &[0x0001])).is_none());
        assert!(registration_for(&node(0x0951, 0x16BE, 0, &[0xFF01])).is_none());

        let core = node(0x03F0, 0x098F, 2, &[0x0001]);
        assert_eq!(
            registration_for(&core).unwrap().name,
            "HyperX Alloy Origins Core (HP)"
        );
        assert!(registration_for(&node(0x03F0, 0x098F, 0, &[])).is_none());

        let o265 = node(0x03F0, 0x0CC2, 3, &[]);
        assert_eq!(registration_for(&o265).unwrap().model, Model::Origins2_65);
        assert_eq!(
            registration_for(&node(0x03F0, 0x038F, 0, &[]))
                .unwrap()
                .model,
            Model::AlloyOrigins65
        );

        let ids: HashSet<(u16, u16)> = REGISTRATIONS
            .iter()
            .map(|entry| (entry.vendor_id, entry.product_id))
            .collect();
        assert_eq!(ids.len(), REGISTRATIONS.len());
    }

    #[test]
    fn layouts_match_openrgb_sizes() {
        let ansi = CoreLayout::Ansi;
        let count = |model: Model| model.zones(ansi).iter().map(|z| z.led_count).sum::<usize>();
        assert_eq!(count(Model::AlloyElite), 128);
        assert_eq!(Model::AlloyElite.led_names(ansi).len(), 128);
        assert_eq!(count(Model::AlloyElite2), 128);
        assert_eq!(count(Model::AlloyFps), 106);
        assert_eq!(count(Model::AlloyOrigins), 107);
        assert_eq!(count(Model::AlloyOrigins60), 71);
        assert_eq!(count(Model::AlloyOrigins65), 77);
        assert_eq!(count(Model::AlloyOriginsCore), 87);
        assert_eq!(
            Model::AlloyOriginsCore.zones(CoreLayout::Abnt2)[0].led_count,
            89
        );
        assert_eq!(count(Model::Eve1800), 10);
        assert_eq!(count(Model::Origins2_65), 74);
        assert_eq!(Model::AlloyElite.led_names(ansi)[106], "RGB Strip 1");
        assert_eq!(Model::AlloyElite.led_names(ansi)[127], "Key: Media Mute");
    }

    #[test]
    fn elite_offsets_do_not_collide() {
        let mut extended: Vec<usize> = ELITE_EXTENDED_RED
            .iter()
            .chain(&ELITE_EXTENDED_GREEN)
            .chain(&ELITE_EXTENDED_BLUE)
            .copied()
            .collect();
        extended.sort_unstable();
        extended.dedup();
        assert_eq!(extended.len(), 3 * ELITE_EXTENDED_COUNT);
        assert!(extended
            .iter()
            .all(|&offset| (0x08..0x94).contains(&offset)));
        assert!(ELITE_KEY_OFFSETS.windows(2).all(|pair| pair[0] < pair[1]));
    }

    #[test]
    fn elite_frame_layout() {
        let colors = ramp(128);
        let steps = build_frame(Model::AlloyElite, CoreLayout::Ansi, &colors);
        let reports = features(&steps);
        assert_eq!(reports.len(), 4);
        assert_eq!(steps.len(), 7);
        assert_eq!(steps[1], Step::Pause(Duration::from_millis(5)));

        for report in &reports {
            assert_eq!(report.len(), 264);
        }

        assert_eq!(&reports[0][..4], &[0x07, 0x16, 0x01, 0xA0]);
        assert_eq!(reports[0][0x08], colors[0].r);
        assert_eq!(reports[1][0x09], colors[1].g);
        assert_eq!(reports[2][0x95], colors[105].b);
        assert_eq!(reports[0][0x1F], 0);

        assert_eq!(&reports[3][..4], &[0x07, 0x16, 0x04, 0xA0]);
        assert_eq!(reports[3][0x08], colors[106].r);
        assert_eq!(reports[3][0x29], colors[106].g);
        assert_eq!(reports[3][0x39], colors[106].b);
        assert_eq!(reports[3][0x12], colors[127].r);
        assert_eq!(reports[3][0x32], colors[127].b);
    }

    #[test]
    fn fps_frame_layout() {
        let steps = build_frame(Model::AlloyFps, CoreLayout::Ansi, &ramp(106));
        assert_eq!(features(&steps).len(), 3);
        assert_eq!(steps[1], Step::Pause(Duration::from_millis(10)));
    }

    #[test]
    fn elite_2_frame_layout() {
        let colors = ramp(128);
        let steps = build_frame(Model::AlloyElite2, CoreLayout::Ansi, &colors);
        let reports = features(&steps);
        assert_eq!(reports.len(), 10);
        assert_eq!(&reports[0][..3], &[0x00, 0x04, 0xF2]);
        assert_eq!(reports[0][9], 0);

        // Slot 23 (packet 2, slot 7) is blank; colour 23 follows in slot 24.
        assert_eq!(&reports[2][1 + 7 * 4..1 + 8 * 4], &[0x81, 0, 0, 0]);
        let c = colors[23];
        assert_eq!(&reports[2][1 + 8 * 4..1 + 9 * 4], &[0x81, c.r, c.g, c.b]);

        // 128 colours + 16 blanks = 144 slots = exactly 9 full reports.
        let last = colors[127];
        assert_eq!(&reports[9][61..65], &[0x81, last.r, last.g, last.b]);
    }

    #[test]
    fn elite_2_pads_with_zero_reports() {
        let colors = ramp(30);
        let slots = with_blanks(&colors, &ELITE_2_SKIP);
        assert_eq!(slots.len(), 32);
        assert_eq!(slots[23], Rgb::BLACK);
        assert_eq!(slots[29], Rgb::BLACK);
        assert_eq!(slots[31], colors[29]);

        let steps = elite_2_frame(&colors);
        let reports = features(&steps);
        assert_eq!(reports.len(), 10);
        assert!(reports[3..]
            .iter()
            .all(|report| report.iter().all(|&b| b == 0)));
    }

    #[test]
    fn origins_frame_layout() {
        let colors = ramp(107);
        let steps = build_frame(Model::AlloyOrigins, CoreLayout::Ansi, &colors);
        let reports = features(&steps);
        assert_eq!(reports.len(), 10);
        assert_eq!(reports[0][9], 0x09);

        let slots = with_blanks(&colors, &ORIGINS_SKIP);
        assert_eq!(slots.len(), 126);
        assert_eq!(slots[124], Rgb::BLACK);
        assert_eq!(slots[125], colors[106]);

        // 126 slots: 7 full reports, one with 14 slots, one single black slot.
        assert_eq!(&reports[8][49..53], &[0x81, 0, 0, 0]);
        assert!(reports[8][57..].iter().all(|&byte| byte == 0));
        let last = colors[106];
        assert_eq!(&reports[8][53..57], &[0x81, last.r, last.g, last.b]);
        assert_eq!(&reports[9][1..5], &[0x81, 0, 0, 0]);
        assert!(reports[9][5..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn origins_60_and_65_frames() {
        let steps = build_frame(Model::AlloyOrigins60, CoreLayout::Ansi, &ramp(71));
        let reports = features(&steps);
        assert_eq!(reports.len(), 6);
        assert_eq!(reports[0][9], 0x05);
        assert_eq!(reports[5][1 + 6 * 4], 0x81);
        assert_eq!(reports[5][1 + 7 * 4], 0x00);

        let steps = build_frame(Model::AlloyOrigins65, CoreLayout::Ansi, &ramp(77));
        assert_eq!(features(&steps).len(), 6);
    }

    #[test]
    fn core_buffer_planes() {
        let colors = ramp(87);
        let buffer = core_buffer(CoreLayout::Ansi, &colors);
        // LED 0 is index 0: green at 0, red at 16, blue at 32.
        assert_eq!(buffer[0], colors[0].g);
        assert_eq!(buffer[16], colors[0].r);
        assert_eq!(buffer[32], colors[0].b);
        // LED 8 (F8) is index 48: group 4, sector 0, position 0.
        assert_eq!(buffer[192], colors[8].g);
        // The last LED (Right Arrow) is index 92: 336 + 8 + 2.
        assert_eq!(buffer[346], colors[86].g);
        assert_eq!(buffer[378], colors[86].b);
    }

    #[test]
    fn core_frame_layout() {
        let steps = build_frame(Model::AlloyOriginsCore, CoreLayout::Ansi, &ramp(87));
        let reports = outputs(&steps);
        assert_eq!(reports.len(), 7);
        assert_eq!(&reports[0][..5], &[0x00, 0xA2, 0x00, 0x00, 60]);
        assert_eq!(reports[0].len(), 65);
        assert_eq!(&reports[6][..5], &[0x00, 0xA2, 0x06, 0x00, 20]);
        assert_eq!(reports[6].len(), 25);
    }

    #[test]
    fn core_layout_query() {
        assert_eq!(&core_query()[..2], &[0x00, 0x10]);
        let mut answer = [0u8; 64];
        assert_eq!(core_layout_from_answer(&answer), CoreLayout::Ansi);
        answer[56] = 0x10;
        assert_eq!(core_layout_from_answer(&answer), CoreLayout::Abnt2);
        assert_eq!(core_layout_from_answer(&answer[..40]), CoreLayout::Ansi);
    }

    #[test]
    fn eve_and_origins_2_frames() {
        let colors = ramp(10);
        let steps = build_frame(Model::Eve1800, CoreLayout::Ansi, &colors);
        let reports = outputs(&steps);
        assert_eq!(reports.len(), 2);
        assert_eq!(&reports[0][..4], &[0x44, 0x01, 0x04, 0x00]);
        assert_eq!(&reports[1][..4], &[0x44, 0x02, 0x00, 0x00]);
        assert_eq!(&reports[1][4..7], &[colors[0].r, colors[0].g, colors[0].b]);
        assert_eq!(reports[1][4 + 9 * 3 + 2], colors[9].b);
        assert_eq!(reports[1][4 + 10 * 3], 0);

        let colors = ramp(74);
        let steps = build_frame(Model::Origins2_65, CoreLayout::Ansi, &colors);
        let reports = outputs(&steps);
        assert_eq!(reports.len(), 5);
        assert_eq!(&reports[4][..4], &[0x44, 0x02, 0x03, 0x00]);
        assert_eq!(reports[4][4], colors[60].r);
        assert!(reports.iter().all(|report| report.len() == 65));
    }

    #[test]
    fn import_resolves_node() {
        let mut keyboard = node(0x0951, 0x16E5, 0, &[]);
        keyboard.path = PathBuf::from("/dev/hidraw5");
        let controller = OpenRgbController {
            name: "HyperX Alloy Origins".into(),
            vendor: "HyperX".into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 2, 3); 107],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &[keyboard.clone()]).unwrap();
        assert_eq!(config.id, keyboard.stable_id());
        assert_eq!(config.colors.len(), 107);

        let other = OpenRgbController {
            name: "HyperX Alloy Elite 2".into(),
            ..controller
        };
        assert!(import_with(&other, &[keyboard]).is_none());
    }
}
