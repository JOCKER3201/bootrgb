// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI gaming monitors with the "MSI Gaming Controller" USB interface
//! (rear LEDs of the MAG, MPG and Optix families).
//!
//! Ported from OpenRGB release 1.1 `Controllers/MSIMonitorController`
//! (Andy Herbert, Ken Sanislo, GPL-2.0-or-later): the detector, the
//! version query, the legacy 0x71 controller and the 0x72 controller.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU`: vendor 0x1462, product 0x3FA4,
//! interface 0, usage page 0x01, usage 0. The node is opened and the
//! layout version asked for, exactly like OpenRGB's
//! `GetLayoutVersion()`:
//!
//! 1. queued input reports are drained,
//! 2. output report `01 B0 00 ...` (64 bytes) is written (a read-only
//!    query, so it is also sent in a dry run),
//! 3. one input report is read (500 ms): `01 5A <x> <version>`.
//!
//! A version in the 0x72 table below selects the 168-byte feature report
//! with that model's LED count and fill direction; every other version
//! (and a monitor that does not answer) keeps the legacy 0x71 controller
//! with nine LEDs, as in OpenRGB.
//!
//! # Writing (`set_colors`)
//!
//! One feature report in OpenRGB's Direct mode, never saved to the monitor:
//!
//! * legacy 0x71 (78 bytes): `71 01 00 00 00 01 64 00 x5 <mode 01> 00 00
//!   00 01 64 00 x5`, nine placeholder entries `FF 00 00`, nine RGB
//!   triples, store flag `00`;
//! * 0x72 (168 bytes): `72`, two identical control blocks at bytes 1 and
//!   12 (static mode, first LED's colour, speed 0, brightness 100,
//!   user-palette flag 0x80), the per-LED colours as the second array at
//!   byte 95 (right-to-left models are mirrored so that LED 0 is always
//!   the left end), store flag `00` in byte 167.
//!
//! Each report is followed by a 5 ms pause, because the panel holds the
//! control pipe for tens of milliseconds per report.
//!
//! # Lighting modes
//!
//! The mode lists are OpenRGB's, chosen from the report format found at
//! detection: ten modes for the legacy 0x71 controller
//! (`RGBController_MSIMonitor`: Direct, Static, Breathing, Flashing,
//! Lightning, Marquee, Meteor, Rainbow, Random, Off) and 28 for the 0x72
//! controller (`RGBController_MSIMonitor72`). The 0x72 modes are sent
//! exactly like OpenRGB's `ApplyMode(false)`: volatile, store byte 0.
//!
//! The legacy controller sends every mode update with its last byte
//! (`last_bit`) set to 1, which OpenRGB's comment describes as "probably
//! a write to device bit - 0x01 saves to device". bootrgb never stores to
//! a device, so the legacy modes are sent with that byte 0 (as Direct
//! mode is). Whether a legacy monitor then runs the effect without the
//! byte is unverified; the 0x72 modes (store byte 0 in OpenRGB, too) are
//! not affected. OpenRGB's `MODE_FLAG_AUTOMATIC_SAVE` flags of the legacy
//! Marquee, Meteor, Rainbow, Random and Off modes are kept. The
//! `MODE_FLAG_MANUAL_SAVE` flags of the 0x72 modes and
//! `DeviceSaveMode()` are not ported. Dual-block monitors stay disabled
//! (see below), so the 0x72 modes never fill the first colour array.
//!
//! # Not ported
//!
//! * The monitor's brightness/speed settings outside the modes and "Save
//!   To Device" (never written).
//! * The dual-block versions 11, 13 and 15 (MPG273CQR, MPG343CQR,
//!   MPG323CQR): OpenRGB stubs them out but keeps them disabled because
//!   the per-LED split is unconfirmed. The "advanced" 0x82 versions 31
//!   and 47 (MEG342CQD, MEG X) need a 0x30 bulk report OpenRGB does not
//!   implement either.
//! * The circle (version 8) and C-type (version 42) shapes are driven as
//!   plain lines like in OpenRGB.

use std::io;
use std::path::Path;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "msi_monitor";
const VENDOR: &str = "MSI";
const DEVICE_NAME: &str = "MSI Monitor (Gaming Controller)";

const VID: u16 = 0x1462;
const PID: u16 = 0x3FA4;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0x01;
const USAGE: u16 = 0;

const QUERY_PACKET_SIZE: usize = 64;
const QUERY_REPORT_ID: u8 = 0x01;
const QUERY_ACK: u8 = 0x5A;
const OPCODE_GET_VERSION: u8 = 0xB0;
const QUERY_TIMEOUT: Duration = Duration::from_millis(500);
/// Reports drained before the query, at most.
const DRAIN_BUDGET: usize = 64;

/// Idle time after each feature report (`MSI_MONITOR_PIPE_IDLE_MS`).
const PIPE_IDLE: Duration = Duration::from_millis(5);

const LEGACY_LEDS: usize = 9;
const LEGACY_PACKET_SIZE: usize = 78;
const MODE_STATIC: u8 = 0x01;

const PACKET_72_SIZE: usize = 168;
const PACKET_72_STORE_INDEX: usize = 167;
const PACKET_72_ARRAY_A_INDEX: usize = 23;
const PACKET_72_ARRAY_B_INDEX: usize = 95;
const PACKET_72_ARRAY_SLOTS: usize = 24;
const BRIGHTNESS_FULL: u8 = 100;

// Mode values (`MSIMonitorController.h`).
const LEGACY_MODE_OFF: u32 = 0x00;
const LEGACY_MODE_BREATHING: u32 = 0x02;
const LEGACY_MODE_FLASHING: u32 = 0x03;
const LEGACY_MODE_LIGHTNING: u32 = 0x05;
const LEGACY_MODE_MARQUEE: u32 = 0x06;
const LEGACY_MODE_METEOR: u32 = 0x08;
const LEGACY_MODE_RAINBOW: u32 = 0x1A;
const LEGACY_MODE_RANDOM: u32 = 0x1F;

const SPEED_LOW: u32 = 0;
const SPEED_MEDIUM: u32 = 1;
const SPEED_HIGH: u32 = 2;
const BRIGHTNESS_MAX: u32 = 100;

/// Fill order of the firmware (vendor `Direction`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Direction {
    RightToLeft,
    LeftToRight,
    /// The circle and C-type shapes, driven as lines.
    Shape,
}

/// One row of OpenRGB's `msi_monitor_72_layouts`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Layout72 {
    version: u8,
    leds: usize,
    direction: Direction,
    model: &'static str,
}

const fn layout(version: u8, leds: usize, direction: Direction, model: &'static str) -> Layout72 {
    Layout72 {
        version,
        leds,
        direction,
        model,
    }
}

/// The enabled 0x72 layouts. Version 34 (MPG 322URX) is the one OpenRGB
/// verified on hardware.
const LAYOUTS_72: [Layout72; 27] = [
    layout(34, 9, Direction::LeftToRight, "MPG271QRXQD_OLED"),
    layout(5, 12, Direction::RightToLeft, "MAG272R"),
    layout(8, 24, Direction::Shape, "MAG301CR"),
    layout(10, 9, Direction::LeftToRight, "MAG273R"),
    layout(12, 9, Direction::LeftToRight, "MAG271VCR"),
    layout(14, 14, Direction::LeftToRight, "NXG253R"),
    layout(17, 8, Direction::RightToLeft, "MAG2x5R"),
    layout(20, 12, Direction::LeftToRight, "MAG301RF"),
    layout(21, 18, Direction::LeftToRight, "MPG341QR"),
    layout(22, 24, Direction::LeftToRight, "MPG321QRF"),
    layout(24, 12, Direction::LeftToRight, "MAG321QR"),
    layout(25, 24, Direction::LeftToRight, "MPG321UR"),
    layout(28, 9, Direction::LeftToRight, "MAG273CQR"),
    layout(29, 24, Direction::RightToLeft, "MAG401QR"),
    layout(30, 21, Direction::RightToLeft, "MAG325CQRF"),
    layout(32, 7, Direction::LeftToRight, "MAG274QRF"),
    layout(33, 7, Direction::LeftToRight, "MPG274URFQD"),
    layout(36, 9, Direction::LeftToRight, "MPG275CQRXF"),
    layout(37, 22, Direction::LeftToRight, "MPG345CQRD"),
    layout(38, 20, Direction::LeftToRight, "MAG325CQRFQDE2"),
    layout(39, 8, Direction::RightToLeft, "MPG321CURX_QD_OLED"),
    layout(40, 12, Direction::LeftToRight, "MAG322URDFE16"),
    layout(41, 14, Direction::RightToLeft, "MPG242RX60N"),
    layout(42, 22, Direction::Shape, "MPG274URDFWE16"),
    layout(43, 21, Direction::LeftToRight, "MPG346CQRFX24"),
    layout(44, 9, Direction::LeftToRight, "MPG271QRQD_OLEDX50"),
    layout(46, 9, Direction::LeftToRight, "MPG341CQRQD_OLEDX36"),
];

fn layout_for_version(version: u8) -> Option<Layout72> {
    LAYOUTS_72
        .iter()
        .copied()
        .find(|layout| layout.version == version)
}

/// Which report format a monitor uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Format {
    /// 78-byte report, nine LEDs.
    Legacy71,
    /// 168-byte report with a model-specific LED count.
    Packet72 { leds: usize, reverse: bool },
}

impl Format {
    fn leds(self) -> usize {
        match self {
            Format::Legacy71 => LEGACY_LEDS,
            Format::Packet72 { leds, .. } => leds,
        }
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VID, PID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

// ---------------------------------------------------------------------------
// Report building
// ---------------------------------------------------------------------------

/// The query for the layout version.
fn version_query() -> [u8; QUERY_PACKET_SIZE] {
    let mut request = [0u8; QUERY_PACKET_SIZE];
    request[0] = QUERY_REPORT_ID;
    request[1] = OPCODE_GET_VERSION;
    request
}

/// The version of an answer; `None` when it is not an answer to the query.
fn parse_version(reply: &[u8]) -> Option<u8> {
    (reply.len() > 3 && reply[1] == QUERY_ACK).then(|| reply[3])
}

/// `MSIMonitorController::Set`: the legacy 0x71 report.
fn build_legacy_packet(mode: u8, colors: &[Rgb], store: bool) -> [u8; LEGACY_PACKET_SIZE] {
    let mut data = [0u8; LEGACY_PACKET_SIZE];
    data[0] = 0x71;
    data[1] = 0x01;
    data[5] = 0x01;
    data[6] = 0x64;
    data[12] = mode;
    data[16] = 0x01;
    data[17] = 0x64;

    // Placeholder entries for the additional LEDs of other monitors.
    for slot in 0..LEGACY_LEDS {
        data[23 + slot * 3] = 0xFF;
    }

    for (slot, color) in colors.iter().take(LEGACY_LEDS).enumerate() {
        let at = 50 + slot * 3;
        data[at..at + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    data[LEGACY_PACKET_SIZE - 1] = u8::from(store);
    data
}

/// Everything `SetMode72` takes.
struct Mode72<'a> {
    mode: u8,
    speed: u8,
    brightness: u8,
    color1: Rgb,
    color2: Rgb,
    user_palette: bool,
    store: bool,
    led_colors: &'a [Rgb],
    fill_both_arrays: bool,
}

/// `MSIMonitorController::SetMode72`: the 0x72 report.
fn build_packet_72(mode: &Mode72) -> [u8; PACKET_72_SIZE] {
    let mut data = [0u8; PACKET_72_SIZE];
    data[0] = 0x72;

    // Two identical 11-byte control blocks, at bytes 1 and 12.
    for base in [1, 12] {
        data[base] = mode.mode;
        data[base + 1..base + 4].copy_from_slice(&[mode.color1.r, mode.color1.g, mode.color1.b]);
        data[base + 4] = mode.speed;
        data[base + 5] = mode.brightness;
        data[base + 6..base + 9].copy_from_slice(&[mode.color2.r, mode.color2.g, mode.color2.b]);
        data[base + 9] = if mode.user_palette { 0x80 } else { 0x00 };
    }

    if mode.user_palette {
        for (slot, color) in mode
            .led_colors
            .iter()
            .take(PACKET_72_ARRAY_SLOTS)
            .enumerate()
        {
            let rgb = [color.r, color.g, color.b];
            let at_b = PACKET_72_ARRAY_B_INDEX + slot * 3;
            data[at_b..at_b + 3].copy_from_slice(&rgb);

            if mode.fill_both_arrays {
                let at_a = PACKET_72_ARRAY_A_INDEX + slot * 3;
                data[at_a..at_a + 3].copy_from_slice(&rgb);
            }
        }
    }

    data[PACKET_72_STORE_INDEX] = u8::from(mode.store);
    data
}

/// The 0x72 report for Direct mode (`RGBController_MSIMonitor72`): static
/// mode, per-LED colours, mirrored for right-to-left models, volatile.
fn build_direct_72(colors: &[Rgb], reverse: bool) -> [u8; PACKET_72_SIZE] {
    let mut led_colors = colors.to_vec();
    let color1 = led_colors.first().copied().unwrap_or(Rgb::BLACK);

    if reverse {
        led_colors.reverse();
    }

    build_packet_72(&Mode72 {
        mode: MODE_STATIC,
        speed: 0,
        brightness: BRIGHTNESS_FULL,
        color1,
        color2: Rgb::BLACK,
        user_palette: true,
        store: false,
        led_colors: &led_colors,
        fill_both_arrays: false,
    })
}

// ---------------------------------------------------------------------------
// Lighting modes
// ---------------------------------------------------------------------------

/// `RGBController_MSIMonitor`: the legacy controller's ten modes.
fn legacy_modes() -> Vec<ModeInfo> {
    let per_led = |name: &str, value: u32| ModeInfo::new(name, value).with_per_led_colors();
    let automatic =
        |name: &str, value: u32| ModeInfo::new(name, value).with_flags(ModeFlags::AUTOMATIC_SAVE);

    vec![
        per_led("Direct", u32::from(MODE_STATIC)),
        per_led("Static", u32::from(MODE_STATIC)),
        per_led("Breathing", LEGACY_MODE_BREATHING),
        per_led("Flashing", LEGACY_MODE_FLASHING),
        per_led("Lightning", LEGACY_MODE_LIGHTNING),
        automatic("Marquee", LEGACY_MODE_MARQUEE),
        automatic("Meteor", LEGACY_MODE_METEOR),
        automatic("Rainbow", LEGACY_MODE_RAINBOW),
        automatic("Random", LEGACY_MODE_RANDOM).with_random_colors(),
        automatic("Off", LEGACY_MODE_OFF),
    ]
}

/// How the colours of a 0x72 effect are chosen.
#[derive(Clone, Copy)]
enum Palette {
    /// `MODE_COLORS_NONE`.
    None,
    /// `MODE_COLORS_MODE_SPECIFIC` with the given number of colours and
    /// `MODE_FLAG_HAS_RANDOM_COLOR`.
    Colors(usize),
}

/// `RGBController_MSIMonitor72`: the 0x72 controller's 28 modes.
fn modes_72() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u32, palette: Palette| {
        let info = ModeInfo::new(name, value)
            .with_speed(SPEED_LOW, SPEED_HIGH, SPEED_MEDIUM)
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
        match palette {
            Palette::None => info,
            Palette::Colors(count) => info
                .with_mode_colors(count, count, &vec![Rgb::BLACK; count])
                .with_random_colors(),
        }
    };

    vec![
        ModeInfo::new("Direct", 1)
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_per_led_colors(),
        ModeInfo::new("Static", 1)
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_mode_colors(1, 1, &[Rgb::BLACK]),
        effect("Breathing", 2, Palette::Colors(1)),
        effect("Flashing", 3, Palette::Colors(2)),
        effect("Double Flashing", 4, Palette::Colors(2)),
        effect("Lightning", 5, Palette::Colors(1)),
        effect("Scanner", 6, Palette::Colors(1)),
        effect("Meteor", 7, Palette::Colors(1)),
        effect("Water Drop", 8, Palette::Colors(1)),
        effect("Rainbow", 9, Palette::None),
        effect("Color Ring", 15, Palette::Colors(1)),
        effect("Planetary", 16, Palette::Colors(1)),
        effect("Double Meteor", 17, Palette::Colors(1)),
        effect("Energy", 18, Palette::Colors(1)),
        effect("Blink", 19, Palette::Colors(1)),
        effect("Clock", 20, Palette::Colors(1)),
        effect("Color Pulse", 21, Palette::Colors(1)),
        effect("Color Shift", 22, Palette::Colors(2)),
        effect("Color Wave", 23, Palette::Colors(2)),
        effect("Marquee", 24, Palette::Colors(1)),
        effect("Spectrum Cycle", 25, Palette::None),
        effect("Rainbow Wave", 26, Palette::None),
        effect("Visor", 27, Palette::Colors(1)),
        effect("JRainbow", 28, Palette::None),
        effect("Rainbow Flashing", 29, Palette::None),
        effect("Rainbow Double Flashing", 30, Palette::None),
        effect("Rainbow Line", 33, Palette::None),
        ModeInfo::new("Off", 0),
    ]
}

/// `RGBController_MSIMonitor72::ApplyMode(false)`: the 0x72 report of one
/// mode. Per-LED modes paint `colors`, mode-specific colours paint the
/// first mode colour on every LED, other modes leave the palette clear.
fn build_mode_72(
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
    led_count: usize,
    reverse: bool,
) -> [u8; PACKET_72_SIZE] {
    let mut color1 = Rgb::BLACK;
    let mut color2 = Rgb::BLACK;
    let mut user_palette = false;
    let mut led_colors: Vec<Rgb> = Vec::new();

    match settings.color_mode {
        ColorMode::PerLed => {
            user_palette = true;
            led_colors = colors.to_vec();
            color1 = led_colors.first().copied().unwrap_or(Rgb::BLACK);
        }
        ColorMode::ModeSpecific => {
            user_palette = true;
            color1 = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
            color2 = settings.colors.get(1).copied().unwrap_or(Rgb::BLACK);
            led_colors = vec![color1; led_count];
        }
        ColorMode::None | ColorMode::Random => {}
    }

    if reverse {
        led_colors.reverse();
    }

    build_packet_72(&Mode72 {
        mode: mode.value as u8,
        speed: settings.speed as u8,
        brightness: settings.brightness as u8,
        color1,
        color2,
        user_palette,
        store: false,
        led_colors: &led_colors,
        fill_both_arrays: false,
    })
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// The operations the protocol needs from the node; a trait so tests can
/// script a monitor.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// One input report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize>;
    fn pause(&mut self, duration: Duration);
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }

    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
        self.send_feature_report(report)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// `GetLayoutVersion()`: `None` when the monitor does not answer.
fn query_version<T: Transport>(io: &mut T) -> Option<u8> {
    let mut reply = [0u8; QUERY_PACKET_SIZE];

    // Unimplemented opcodes never answer, so a reply left queued by an
    // earlier exchange would be taken for this query's answer.
    for _ in 0..DRAIN_BUDGET {
        match io.read_report(&mut reply, Duration::ZERO) {
            Ok(n) if n > 0 => continue,
            _ => break,
        }
    }

    io.write_report(&version_query()).ok()?;

    reply.fill(0);
    let len = io.read_report(&mut reply, QUERY_TIMEOUT).ok()?;

    if len == 0 {
        return None;
    }

    parse_version(&reply)
}

struct MsiMonitor<T: Transport> {
    info: DeviceInfo,
    format: Format,
    io: T,
}

impl<T: Transport> MsiMonitor<T> {
    /// One feature report, followed by the pause the panel needs.
    fn send_report(&mut self, report: &[u8], what: &str) -> Result<(), Error> {
        let written = self
            .io
            .send_feature(report)
            .map_err(|err| Error::io(format!("{}: {what}", self.info.name), err))?;
        self.io.pause(PIPE_IDLE);

        if written != report.len() {
            return Err(Error::protocol(format!(
                "{}: short feature report ({written} of {} bytes)",
                self.info.name,
                report.len()
            )));
        }

        Ok(())
    }
}

impl<T: Transport> Device for MsiMonitor<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.format.leds() {
            return Err(Error::protocol(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                self.format.leds(),
                colors.len()
            )));
        }

        let report: Vec<u8> = match self.format {
            Format::Legacy71 => build_legacy_packet(MODE_STATIC, colors, false).to_vec(),
            Format::Packet72 { reverse, .. } => build_direct_72(colors, reverse).to_vec(),
        };

        self.send_report(&report, "writing colours")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        match self.format {
            Format::Legacy71 => legacy_modes(),
            Format::Packet72 { .. } => modes_72(),
        }
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.modes().get(index).cloned().ok_or_else(|| {
                Error::unsupported(format!("{}: no mode {index}", self.info.name))
            })?;

        if mode.name == "Direct" {
            return self.set_colors(colors);
        }

        let report: Vec<u8> = match self.format {
            // OpenRGB sends the store byte 1 here; never store to the device.
            Format::Legacy71 => build_legacy_packet(mode.value as u8, colors, false).to_vec(),
            Format::Packet72 { leds, reverse } => {
                build_mode_72(&mode, settings, colors, leds, reverse).to_vec()
            }
        };

        self.send_report(&report, "writing a mode")
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

struct MsiMonitorDriver;

/// The report format for the version the monitor reported.
fn format_for(version: Option<u8>) -> (Format, Option<Layout72>) {
    match version.and_then(layout_for_version) {
        Some(layout) => (
            Format::Packet72 {
                leds: layout.leds,
                reverse: layout.direction == Direction::RightToLeft,
            },
            Some(layout),
        ),
        None => (Format::Legacy71, None),
    }
}

fn device_info(
    info: &HidDeviceInfo,
    id: String,
    format: Format,
    version: Option<u8>,
    layout: Option<Layout72>,
) -> DeviceInfo {
    let mut location = info.location();

    match (version, layout) {
        (Some(version), Some(layout)) => location.push_str(&format!(
            ", layout version {version} ({}), 0x72 report",
            layout.model
        )),
        (Some(version), None) => location.push_str(&format!(
            ", layout version {version} (unknown), legacy 0x71 report"
        )),
        _ => location.push_str(", no layout version, legacy 0x71 report"),
    }

    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Rear", format.leds())],
    }
}

/// `base_id`, or `base_id#N` when a device of this driver already has it.
fn unique_id(devices: &[Box<dyn Device>], base_id: String) -> String {
    let prefix = format!("{base_id}#");
    let taken = devices
        .iter()
        .filter(|device| device.info().id == base_id || device.info().id.starts_with(&prefix))
        .count();

    if taken == 0 {
        base_id
    } else {
        format!("{base_id}#{}", taken + 1)
    }
}

impl Driver for MsiMonitorDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let version = query_version(&mut hid);
            let (format, layout) = format_for(version);

            match (version, layout) {
                (Some(version), Some(layout)) => ctx.log(format!(
                    "{path}: layout version {version} ({}), {} LEDs",
                    layout.model, layout.leds
                )),
                (Some(version), None) => ctx.log(format!(
                    "{path}: layout version {version} is not in the 0x72 table, using the legacy 0x71 report"
                )),
                _ => ctx.log(format!(
                    "{path}: no answer to the version query, using the legacy 0x71 report"
                )),
            }

            let id = unique_id(&devices, info.stable_id());
            devices.push(Box::new(MsiMonitor {
                info: device_info(&info, id, format, version, layout),
                format,
                io: hid,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our monitors.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(&Path::new("/sys/class/hidraw").join(node), path.into())?;

        if !is_supported(&info) {
            return None;
        }

        import_colors(controller)
            .map(|colors| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

/// The colours OpenRGB shows: the mode colour on every LED in Static mode
/// of the 0x72 controller, otherwise the per-LED colours (all black when
/// the mode is "Off").
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let leds: usize = controller.zones.iter().map(|zone| zone.leds_count).sum();
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; leds]
        }
        _ => controller.effective_colors(),
    };

    (!colors.is_empty()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiMonitorDriver)]
}

#[cfg(test)]
mod tests {
    use std::collections::{HashSet, VecDeque};
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    #[derive(Default)]
    struct Script {
        /// Input reports waiting to be read.
        incoming: VecDeque<Vec<u8>>,
        /// Reports that appear only after the query was written.
        answer: Option<Vec<u8>>,
        written: Vec<Vec<u8>>,
        features: Vec<Vec<u8>>,
        pauses: Vec<Duration>,
    }

    impl Transport for Script {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.push(report.to_vec());

            if let Some(answer) = self.answer.take() {
                self.incoming.push_back(answer);
            }

            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.incoming.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }

        fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
            self.features.push(report.to_vec());
            Ok(report.len())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn answer(version: u8) -> Vec<u8> {
        let mut reply = vec![0u8; QUERY_PACKET_SIZE];
        reply[0] = QUERY_REPORT_ID;
        reply[1] = QUERY_ACK;
        reply[3] = version;
        reply
    }

    fn hid_info(interface: Option<u8>, pages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VID,
            product_id: PID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".to_string(),
            usages: pages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    fn monitor(format: Format) -> MsiMonitor<Script> {
        let info = DeviceInfo {
            id: "hid:1462:3fa4:test".into(),
            name: DEVICE_NAME.into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Other,
            location: String::new(),
            driver: DRIVER_NAME.into(),
            zones: vec![ZoneInfo::fixed("Rear", format.leds())],
        };

        MsiMonitor {
            info,
            format,
            io: Script::default(),
        }
    }

    fn ramp(count: usize) -> Vec<Rgb> {
        (0..count)
            .map(|i| Rgb::new(10 + i as u8, 100 + i as u8, 200 + i as u8))
            .collect()
    }

    #[test]
    fn detector_matches_the_registration() {
        let usage = [(0x01, 0)];

        assert!(is_supported(&hid_info(Some(0), &usage)));
        assert!(!is_supported(&hid_info(Some(1), &usage)));
        assert!(!is_supported(&hid_info(None, &usage)));
        assert!(!is_supported(&hid_info(Some(0), &[(0x01, 6)])));
        assert!(!is_supported(&hid_info(Some(0), &[(0xFF00, 0)])));
    }

    #[test]
    fn layout_table_is_complete() {
        let versions: HashSet<u8> = LAYOUTS_72.iter().map(|layout| layout.version).collect();

        assert_eq!(versions.len(), 27, "27 distinct versions");

        // Dual-block and advanced versions are not ported.
        for version in [11, 13, 15, 31, 47, 1, 2, 3, 4, 6, 7] {
            assert!(layout_for_version(version).is_none(), "version {version}");
        }

        let mpg_322urx = layout_for_version(34).unwrap();
        assert_eq!(
            (mpg_322urx.leds, mpg_322urx.direction),
            (9, Direction::LeftToRight)
        );
        assert_eq!(
            layout_for_version(5).unwrap().direction,
            Direction::RightToLeft
        );
        assert_eq!(layout_for_version(42).unwrap().leds, 22);
        assert_eq!(layout_for_version(46).unwrap().leds, 9);
        assert!(LAYOUTS_72
            .iter()
            .all(|layout| layout.leds <= PACKET_72_ARRAY_SLOTS));
    }

    #[test]
    fn version_query_is_a_64_byte_report_with_id_1() {
        let request = version_query();

        assert_eq!(request.len(), 64);
        assert_eq!(&request[..3], &[0x01, 0xB0, 0x00]);
        assert!(request[2..].iter().all(|&byte| byte == 0));
        assert_eq!(parse_version(&answer(34)), Some(34));

        let mut nack = answer(34);
        nack[1] = 0x00;
        assert_eq!(parse_version(&nack), None);
        assert_eq!(parse_version(&[1, 0x5A]), None);
    }

    #[test]
    fn query_drains_stale_reports_first() {
        let mut script = Script::default();
        // A stale answer that would otherwise be taken for ours.
        script.incoming.push_back(answer(5));
        script.answer = Some(answer(34));

        assert_eq!(query_version(&mut script), Some(34));
        assert_eq!(script.written.len(), 1);
        assert_eq!(script.written[0][..2], [0x01, 0xB0]);
    }

    #[test]
    fn silent_monitor_has_no_version() {
        let mut script = Script::default();

        assert_eq!(query_version(&mut script), None);
        assert_eq!(format_for(None), (Format::Legacy71, None));
    }

    #[test]
    fn unknown_and_disabled_versions_use_the_legacy_report() {
        for version in [Some(6), Some(11), Some(47), Some(0)] {
            assert_eq!(format_for(version).0, Format::Legacy71);
        }

        let (format, layout) = format_for(Some(34));
        assert_eq!(
            format,
            Format::Packet72 {
                leds: 9,
                reverse: false
            }
        );
        assert_eq!(layout.unwrap().model, "MPG271QRXQD_OLED");

        let (format, _) = format_for(Some(17));
        assert_eq!(
            format,
            Format::Packet72 {
                leds: 8,
                reverse: true
            }
        );
    }

    #[test]
    fn legacy_packet_matches_openrgb() {
        let colors = ramp(9);
        let packet = build_legacy_packet(MODE_STATIC, &colors, false);

        assert_eq!(packet.len(), 78);
        assert_eq!(
            &packet[..23],
            &[
                0x71, 0x01, 0, 0, 0, 0x01, 0x64, 0, 0, 0, 0, 0, 0x01, 0, 0, 0, 0x01, 0x64, 0, 0, 0,
                0, 0
            ]
        );

        for slot in 0..9 {
            assert_eq!(&packet[23 + slot * 3..26 + slot * 3], &[0xFF, 0, 0]);
        }

        assert_eq!(&packet[50..53], &[10, 100, 200]);
        assert_eq!(&packet[74..77], &[18, 108, 208]);
        assert_eq!(packet[77], 0);
        assert_eq!(build_legacy_packet(MODE_STATIC, &colors, true)[77], 1);
    }

    #[test]
    fn direct_packet_72_uses_the_second_array() {
        let colors = ramp(9);
        let packet = build_direct_72(&colors, false);

        assert_eq!(packet.len(), 168);
        assert_eq!(packet[0], 0x72);

        for base in [1, 12] {
            assert_eq!(
                &packet[base..base + 11],
                &[1, 10, 100, 200, 0, 100, 0, 0, 0, 0x80, 0]
            );
        }

        // First array stays clear, second holds the colours.
        assert!(packet[23..95].iter().all(|&byte| byte == 0));
        assert_eq!(&packet[95..98], &[10, 100, 200]);
        assert_eq!(&packet[119..122], &[18, 108, 208]);
        assert!(packet[122..167].iter().all(|&byte| byte == 0));
        assert_eq!(packet[167], 0, "never stored to the monitor");
    }

    #[test]
    fn right_to_left_models_are_mirrored() {
        let colors = ramp(8);
        let packet = build_direct_72(&colors, true);

        // The control blocks keep the first LED's colour...
        assert_eq!(&packet[2..5], &[10, 100, 200]);
        // ...while the array starts with the last LED.
        assert_eq!(&packet[95..98], &[17, 107, 207]);
        assert_eq!(&packet[116..119], &[10, 100, 200]);
    }

    #[test]
    fn both_arrays_can_be_filled_for_dual_block_versions() {
        let colors = ramp(3);
        let packet = build_packet_72(&Mode72 {
            mode: 1,
            speed: 0,
            brightness: 100,
            color1: colors[0],
            color2: Rgb::BLACK,
            user_palette: true,
            store: true,
            led_colors: &colors,
            fill_both_arrays: true,
        });

        assert_eq!(&packet[23..26], &[10, 100, 200]);
        assert_eq!(&packet[95..98], &[10, 100, 200]);
        assert_eq!(packet[167], 1);
    }

    #[test]
    fn set_colors_sends_one_feature_report_and_idles() {
        let mut legacy = monitor(Format::Legacy71);
        legacy.set_colors(&ramp(9)).unwrap();

        assert_eq!(legacy.io.features.len(), 1);
        assert_eq!(legacy.io.features[0].len(), 78);
        assert_eq!(legacy.io.pauses, vec![Duration::from_millis(5)]);

        let mut modern = monitor(Format::Packet72 {
            leds: 24,
            reverse: false,
        });
        modern.set_colors(&ramp(24)).unwrap();

        assert_eq!(modern.io.features[0].len(), 168);
        assert_eq!(&modern.io.features[0][164..167], &[33, 123, 223]);
        assert!(
            modern.io.written.is_empty(),
            "no output reports when colouring"
        );
    }

    #[test]
    fn wrong_colour_count_is_rejected() {
        let mut device = monitor(Format::Packet72 {
            leds: 9,
            reverse: false,
        });

        assert!(device.set_colors(&ramp(8)).is_err());
        assert!(device.io.features.is_empty());
    }

    #[test]
    fn openrgb_static_mode_colour_fills_all_leds() {
        let mut controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: VENDOR.into(),
            zones: vec![OpenRgbZone {
                name: "Rear".into(),
                leds_count: 3,
                leds_min: 3,
                leds_max: 3,
            }],
            colors: vec![Rgb::BLACK; 3],
            modes: vec![
                OpenRgbMode {
                    name: "Direct".into(),
                    colors: vec![],
                },
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![Rgb::new(1, 2, 3)],
                },
            ],
            active_mode: Some(1),
            ..OpenRgbController::default()
        };

        assert_eq!(import_colors(&controller), Some(vec![Rgb::new(1, 2, 3); 3]));

        controller.active_mode = Some(0);
        controller.colors = vec![Rgb::WHITE; 3];
        assert_eq!(import_colors(&controller), Some(vec![Rgb::WHITE; 3]));
    }

    fn settings_of(modes: &[ModeInfo], name: &str) -> (usize, ModeSettings) {
        let index = crate::mode::find_mode(modes, name).unwrap();
        (
            index,
            modes[index].settings(&crate::mode::ModeChoice::new(name)),
        )
    }

    fn modern(leds: usize, reverse: bool) -> MsiMonitor<Script> {
        monitor(Format::Packet72 { leds, reverse })
    }

    #[test]
    fn mode_lists_are_consistent_and_complete() {
        let legacy = legacy_modes();
        let modern = modes_72();

        assert!(check_modes(&legacy).is_empty());
        assert!(check_modes(&modern).is_empty());
        assert_eq!(legacy.len(), 10);
        assert_eq!(modern.len(), 28);

        let names: Vec<&str> = legacy.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Lightning",
                "Marquee",
                "Meteor",
                "Rainbow",
                "Random",
                "Off"
            ]
        );
        assert!(legacy[5..].iter().all(ModeInfo::saves_automatically));
        assert!(legacy[..5].iter().all(|mode| !mode.saves_automatically()));
        assert_eq!(legacy[8].defaults.color_mode, ColorMode::Random);
        assert_eq!(legacy[0].defaults.color_mode, ColorMode::PerLed);

        assert!(modern.iter().all(|mode| !mode.saves_automatically()));
        let flashing = &modern[3];
        assert_eq!(flashing.name, "Flashing");
        assert_eq!((flashing.colors_min, flashing.colors_max), (2, 2));
        assert_eq!(
            (
                flashing.speed_min,
                flashing.speed_max,
                flashing.defaults.speed
            ),
            (0, 2, 1)
        );
        assert_eq!(flashing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            flashing.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(modern[1].color_modes(), [ColorMode::ModeSpecific]);
        assert_eq!(modern[9].name, "Rainbow");
        assert_eq!(modern[9].color_modes(), [ColorMode::None]);
        assert_eq!(modern[27].name, "Off");
        assert!(!modern[27].has_brightness());
    }

    #[test]
    fn modes_follow_the_report_format() {
        assert_eq!(monitor(Format::Legacy71).modes().len(), 10);
        assert_eq!(modern(9, false).modes().len(), 28);
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let mut device = modern(9, false);
        let modes = device.modes();
        let (index, settings) = settings_of(&modes, "Direct");
        device.set_mode(index, &settings, &ramp(9)).unwrap();

        assert_eq!(device.io.features.len(), 1);
        assert_eq!(device.io.features[0], build_direct_72(&ramp(9), false));

        let mut legacy = monitor(Format::Legacy71);
        let modes = legacy.modes();
        let (index, settings) = settings_of(&modes, "Direct");
        legacy.set_mode(index, &settings, &ramp(9)).unwrap();
        assert_eq!(
            legacy.io.features[0],
            build_legacy_packet(MODE_STATIC, &ramp(9), false)
        );
    }

    #[test]
    fn breathing_72_carries_speed_brightness_and_colour() {
        let mut device = modern(9, false);
        let modes = device.modes();
        let (index, mut settings) = settings_of(&modes, "Breathing");
        settings.speed = 2;
        settings.brightness = 40;
        settings.colors = vec![Rgb::new(1, 2, 3)];
        device.set_mode(index, &settings, &ramp(9)).unwrap();

        let packet = &device.io.features[0];
        assert_eq!(packet.len(), 168);
        assert_eq!(packet[0], 0x72);
        for base in [1, 12] {
            assert_eq!(
                &packet[base..base + 11],
                &[2, 1, 2, 3, 2, 40, 0, 0, 0, 0x80, 0]
            );
        }
        // The mode colour paints every LED of the second array.
        assert!(packet[23..95].iter().all(|&byte| byte == 0));
        for slot in 0..9 {
            assert_eq!(&packet[95 + slot * 3..98 + slot * 3], &[1, 2, 3]);
        }
        assert!(packet[122..167].iter().all(|&byte| byte == 0));
        assert_eq!(packet[167], 0, "volatile");
        assert_eq!(device.io.pauses, vec![Duration::from_millis(5)]);
    }

    #[test]
    fn two_colour_mode_72_fills_the_second_colour() {
        let mut device = modern(8, true);
        let modes = device.modes();
        let (index, mut settings) = settings_of(&modes, "Color Wave");
        settings.colors = vec![Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];
        device.set_mode(index, &settings, &ramp(8)).unwrap();

        let packet = &device.io.features[0];
        assert_eq!(&packet[1..12], &[23, 9, 8, 7, 1, 100, 6, 5, 4, 0x80, 0]);
        assert_eq!(&packet[95..98], &[9, 8, 7]);
        assert_eq!(&packet[116..119], &[9, 8, 7]);
        assert!(packet[119..167].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn random_colours_72_clear_the_palette() {
        let mut device = modern(9, false);
        let modes = device.modes();
        let (index, mut settings) = settings_of(&modes, "Meteor");
        settings.color_mode = ColorMode::Random;
        settings.colors = vec![Rgb::new(1, 2, 3)];
        device.set_mode(index, &settings, &ramp(9)).unwrap();

        let packet = &device.io.features[0];
        assert_eq!(&packet[1..12], &[7, 0, 0, 0, 1, 100, 0, 0, 0, 0, 0]);
        assert!(packet[12 + 11..167].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn rainbow_and_off_72_send_no_palette() {
        let mut device = modern(9, false);
        let modes = device.modes();
        let (index, mut settings) = settings_of(&modes, "Rainbow Wave");
        settings.speed = 0;
        settings.brightness = 100;
        device.set_mode(index, &settings, &ramp(9)).unwrap();
        let (index, settings) = settings_of(&modes, "Off");
        device.set_mode(index, &settings, &ramp(9)).unwrap();

        assert_eq!(
            &device.io.features[0][1..12],
            &[26, 0, 0, 0, 0, 100, 0, 0, 0, 0, 0]
        );
        assert_eq!(&device.io.features[1][1..12], &[0; 11]);
        assert!(device.io.features[1][12..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn static_72_paints_the_mode_colour_mirrored_models_alike() {
        let mut device = modern(8, true);
        let modes = device.modes();
        let (index, mut settings) = settings_of(&modes, "Static");
        settings.colors = vec![Rgb::new(200, 100, 50)];
        settings.brightness = 70;
        device.set_mode(index, &settings, &ramp(8)).unwrap();

        let packet = &device.io.features[0];
        assert_eq!(&packet[1..12], &[1, 200, 100, 50, 0, 70, 0, 0, 0, 0x80, 0]);
        assert_eq!(&packet[95..98], &[200, 100, 50]);
        assert_eq!(&packet[116..119], &[200, 100, 50]);
    }

    #[test]
    fn per_led_colours_in_a_mode_are_mirrored_for_right_to_left_models() {
        let mut device = modern(8, true);
        let mode = modes_72()[0].clone();
        let mut settings = mode.settings(&crate::mode::ModeChoice::new("Direct"));
        settings.color_mode = ColorMode::PerLed;
        let packet = build_mode_72(&mode, &settings, &ramp(8), 8, true);

        assert_eq!(&packet[2..5], &[10, 100, 200]);
        assert_eq!(&packet[95..98], &[17, 107, 207]);
        device.set_mode(0, &settings, &ramp(8)).unwrap();
    }

    #[test]
    fn legacy_modes_use_the_volatile_report_with_the_mode_value() {
        let mut device = monitor(Format::Legacy71);
        let modes = device.modes();

        for (name, value) in [
            ("Static", 1u8),
            ("Breathing", 2),
            ("Flashing", 3),
            ("Lightning", 5),
            ("Marquee", 6),
            ("Meteor", 8),
            ("Rainbow", 0x1A),
            ("Random", 0x1F),
            ("Off", 0),
        ] {
            let (index, settings) = settings_of(&modes, name);
            device.set_mode(index, &settings, &ramp(9)).unwrap();
            let packet = device.io.features.last().unwrap();

            assert_eq!(packet.len(), 78, "{name}");
            assert_eq!(
                packet,
                &build_legacy_packet(value, &ramp(9), false),
                "{name}"
            );
            assert_eq!(packet[12], value, "{name}");
            assert_eq!(packet[0], 0x71, "{name}");
            assert_eq!(packet[77], 0, "{name}: never stored");
            assert_eq!(&packet[50..53], &[10, 100, 200], "{name}");
        }
    }

    #[test]
    fn unknown_mode_index_is_rejected_without_writing() {
        let mut device = modern(9, false);
        let settings = ModeSettings::default();

        assert!(device.set_mode(99, &settings, &ramp(9)).is_err());
        assert!(device.io.features.is_empty());
    }

    #[test]
    fn driver_is_registered() {
        let drivers = drivers();

        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "msi_monitor");
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // Both report formats put the mode in every colour report (legacy
        // 0x71: mode byte 1, 0x72: static mode), so nothing is cached.
        for format in [
            Format::Legacy71,
            Format::Packet72 {
                leds: 9,
                reverse: false,
            },
            Format::Packet72 {
                leds: 8,
                reverse: true,
            },
        ] {
            let colors = ramp(format.leds());
            let mut fresh = monitor(format);
            fresh.set_colors(&colors).unwrap();

            let mut device = monitor(format);
            let modes = device.modes();
            let (index, settings) = settings_of(&modes, "Breathing");
            device.set_mode(index, &settings, &colors).unwrap();
            let after_mode = device.io.features.len();
            device.set_colors(&colors).unwrap();
            assert_eq!(device.io.features[after_mode..], fresh.io.features);
        }
    }
}
