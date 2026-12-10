// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Razer Chroma devices: keyboards, laptops, mice, keypads, mouse mats,
//! headsets, speakers, docks, the Chroma Addressable RGB Controller, the
//! Kraken headset families and the Hanbo Chroma AIO cooler.
//!
//! Ported from OpenRGB 1.1 `Controllers/RazerController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB), itself based on OpenRazer:
//! `RazerController` (90-byte feature reports with an XOR checksum, the
//! standard/extended/linear/custom matrix variants), the addressable
//! controller's 320-byte frames, `RazerKrakenController`,
//! `RazerKrakenV3Controller`, `RazerKrakenV4Controller` and
//! `RazerHanboController`. The device table (`RazerDevices.cpp`) and every
//! `REGISTER_HID_DETECTOR_*` line are generated into `razer/devices.rs`.
//!
//! Drivers (one per OpenRGB detector function):
//! - `razer`: `DetectRazerControllers` (187 registrations) including the
//!   devices paired to a wireless receiver (Mouse Dock Pro, HyperSpeed
//!   dongles);
//! - `razer_argb`: `DetectRazerARGBControllers`, Chroma Addressable RGB
//!   Controller (six resizable channels of up to 80 LEDs);
//! - `razer_kraken`, `razer_kraken_v3`, `razer_kraken_v4`, `razer_hanbo`.
//!
//! Matching is OpenRGB's: vendor 0x1532, product id, interface number and
//! usage page/usage per registration (`_IPU`, `_PU`, `_I`).
//!
//! Detection writes, as in OpenRGB:
//! - `razer`: one "get wireless connections" query (class 0x00, command
//!   0xBF) per matched node, a read-only request receivers answer with
//!   their pairing slots and other devices reject. Sent in dry runs too,
//!   since it changes nothing.
//! - Nothing else. OpenRGB's constructors also query firmware, serial,
//!   keyboard layout and the supported effect list, switch the Charging Pad
//!   Chroma, Chroma Mug Holder and Firefly Hyperflux to software mode and
//!   put the Hanbo into direct mode; bootrgb skips the queries and does the
//!   mode switches only when colours are written.
//!
//! Writing colours (`set_colors`) is OpenRGB's "Direct" mode:
//! - standard protocol: brightness at the maximum (volatile, storage byte
//!   0x00 "no save"), one custom-frame report per matrix row, then the
//!   "custom frame" effect, again without saving;
//! - addressable controller: six channel frames on interface 1 and the six
//!   per-channel brightness reports;
//! - Kraken: the custom colour and the static effect byte in RAM
//!   (destination 0x40); Kraken V3/V4 and Hanbo: their direct-mode reports.
//!
//! Differences from OpenRGB, all on the safe side or cosmetic:
//! - Keyboard zones keep the device's row-major matrix (rows x columns
//!   LEDs, the same count and order as OpenRGB's layout-managed zones);
//!   OpenRGB's per-key names from `KeyboardLayoutManager` are not used.
//! - Resizing an addressable channel only changes the frame length on our
//!   side; OpenRGB's "set channel sizes" report (class 0x0F command 0x08) is
//!   not sent because it is unclear whether the controller stores it.
//! - The Blade 14 (2021/2022) keep-alive thread is not run (bootrgb sets the
//!   colours once); the lighting of those laptops may time out.
//! - The addressable controller pairs interface 1 with the interface 0 node
//!   of the same USB port; OpenRGB takes the first unused node of each.
//! - The Kraken 7.1 (0x0501, 0x0506) has no table entry in OpenRGB, which
//!   then shows the first entry (a BlackWidow keyboard); bootrgb shows one
//!   "Headset" LED. Colours on the wire are the same (only the first LED
//!   counts).
//! - A node matched by two registrations (Nommo Chroma/Pro list two
//!   interfaces) yields one device, from the first registration.
//! - The Orbweaver Chroma's unused hardware cell in row 4 is sent black;
//!   OpenRGB sends uninitialised memory there.
//!
//! Lighting modes (`modes`/`set_mode`) are those of `RGBController_Razer`,
//! `RGBController_RazerAddressable`, `RGBController_RazerKraken`,
//! `RGBController_RazerKrakenV3`, `RGBController_RazerKrakenV4` and
//! `RGBController_RazerHanbo`, sending what their `DeviceUpdateMode` sends,
//! every effect with storage byte 0x00 ("no save") where the report has
//! one. Breathing and Wave on the standard protocol follow OpenRGB's
//! product id lists. Not ported:
//! - Reactive, Starlight, Ripple and Fire (standard protocol) and Reactive
//!   (addressable controller): OpenRGB offers them only when the firmware
//!   lists them in its supported-effect query (class 0x0F commands 0x80 and
//!   0x81), which bootrgb does not send during detection; without that list
//!   OpenRGB does not offer them either.
//! - Standard-protocol devices without a matrix (no table entry with one)
//!   have no modes: OpenRGB lists modes for them but sends nothing.
//!
//! Colours after a mode: a standard-protocol `set_colors` always ends with
//! the "custom frame" effect (the custom matrix devices send their LED
//! effect 0 reports) and starts with the maximum brightness, so it replaces
//! any effect and restores the brightness, also in a new process. The
//! addressable controller's Direct mode is only the six channel frames and
//! the brightness reports, as in OpenRGB (its `razer_set_mode_custom` sends
//! nothing for this matrix type), so no mode switch is sent there; that the
//! frames replace a running effect is OpenRGB's assumption, not verified
//! here.
//!
//! Skipped: `RazerDeviceGuard` (a Windows-only named mutex shared with
//! Synapse); the Bluetooth registrations, which OpenRGB 1.1 has commented
//! out.

mod devices;
mod hanbo;
mod kraken;

use std::collections::HashSet;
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

use devices::*;

// ---------------------------------------------------------------------------
// Tables
// ---------------------------------------------------------------------------

/// OpenRGB `RAZER_MATRIX_TYPE_*`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MatrixType {
    None,
    Standard,
    Extended,
    Linear,
    ExtendedArgb,
    Custom,
}

/// OpenRGB `razer_zone` (the zone type only matters for the matrix UI).
#[derive(Debug)]
struct RazerZone {
    name: &'static str,
    rows: usize,
    cols: usize,
}

/// OpenRGB `razer_device` (the keyboard layout overlay is not used).
#[derive(Debug)]
struct RazerDeviceSpec {
    name: &'static str,
    pid: u16,
    kind: DeviceKind,
    matrix: MatrixType,
    transaction_id: u8,
    rows: usize,
    cols: usize,
    zones: &'static [RazerZone],
}

impl RazerDeviceSpec {
    fn zone_infos(&self) -> Vec<ZoneInfo> {
        self.zones
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.rows * zone.cols))
            .collect()
    }
}

/// The OpenRGB detector function a registration calls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Detector {
    Standard,
    Argb,
    Kraken,
    KrakenV3,
    KrakenV4,
    Hanbo,
}

/// One `REGISTER_HID_DETECTOR_*` line.
#[derive(Debug)]
struct Registration {
    name: &'static str,
    detector: Detector,
    vid: u16,
    pid: u16,
    interface: Option<u8>,
    usage: Option<(u16, u16)>,
}

impl Registration {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(self.vid, self.pid)
            && self
                .interface
                .is_none_or(|interface| info.interface_number == Some(interface))
            && self
                .usage
                .is_none_or(|(page, usage)| info.has_usage(page, usage))
    }
}

/// The table entry `RazerController` uses for a product id: the last one,
/// because its lookup loop does not stop at the first match.
fn spec_for(pid: u16) -> Option<&'static RazerDeviceSpec> {
    DEVICES.iter().rev().find(|spec| spec.pid == pid)
}

/// The first registration of `detector` that matches the node.
fn registration_for(info: &HidDeviceInfo, detector: Detector) -> Option<&'static Registration> {
    REGISTRATIONS
        .iter()
        .find(|reg| reg.detector == detector && reg.matches(info))
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

/// The hidraw calls the Razer protocols use; a trait so tests can record
/// the reports.
trait Port: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        HidDevice::read_timeout(self, buffer, timeout)
    }

    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

fn io_error(name: &str, what: &str, err: io::Error) -> Error {
    Error::io(format!("{what} on {name}"), err)
}

fn check_count(info: &DeviceInfo, colors: &[Rgb]) -> Result<(), Error> {
    if colors.len() == info.led_count() {
        Ok(())
    } else {
        Err(Error::config(format!(
            "{} takes {} colours, got {}",
            info.name,
            info.led_count(),
            colors.len()
        )))
    }
}

/// `modes[index]`, or an error naming the device.
fn mode_at(info: &DeviceInfo, modes: Vec<ModeInfo>, index: usize) -> Result<ModeInfo, Error> {
    modes
        .into_iter()
        .nth(index)
        .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", info.name)))
}

/// A brightness setting as the protocol byte.
fn brightness_byte(brightness: u32) -> u8 {
    u8::try_from(brightness).unwrap_or(u8::MAX)
}

/// `mode` with OpenRGB's initial `direction` set although the mode offers
/// no direction (the Kraken V3/V4 "Wave").
fn with_initial_direction(mut mode: ModeInfo, direction: Direction) -> ModeInfo {
    mode.defaults.direction = direction;
    mode
}

/// `R, G, B` bytes of `count` colours starting at `start`, black where
/// `colors` ends.
fn rgb_bytes(colors: &[Rgb], start: usize, count: usize) -> Vec<u8> {
    (start..start + count)
        .flat_map(|index| {
            let color = colors.get(index).copied().unwrap_or(Rgb::BLACK);
            [color.r, color.g, color.b]
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Standard protocol (RazerController)
// ---------------------------------------------------------------------------

/// `razer_report`: report id, status, transaction id, remaining packets
/// (2), protocol type, data size, command class, command id, 80 argument
/// bytes, CRC, reserved.
const REPORT_LEN: usize = 91;
const ARGS: usize = 9;
const ARGS_LEN: usize = 80;
const CRC: usize = 89;

const STATUS_NEW: u8 = 0x00;
const STATUS_BUSY: u8 = 0x01;
const STATUS_SUCCESS: u8 = 0x02;

const STORAGE_NO_SAVE: u8 = 0x00;
const DEVICE_MODE_SOFTWARE: u8 = 0x03;

const LED_ID_ZERO: u8 = 0x00;
const LED_ID_SCROLL_WHEEL: u8 = 0x01;
const LED_ID_LOGO: u8 = 0x04;
const LED_ID_BACKLIGHT: u8 = 0x05;
const LED_ID_ARGB_CHANNELS: [u8; 6] = [0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F];

const COMMAND_GET_WIRELESS_CONNECTIONS: u8 = 0xBF;
const MAX_PAIRED_DEVICES: usize = 8;

/// Addressing of one standard-protocol device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Proto {
    report_id: u8,
    transaction_id: u8,
}

impl Proto {
    fn for_pid(pid: u16, transaction_id: u8) -> Proto {
        let report_id = match pid {
            LEVIATHAN_V2_PID | LEVIATHAN_V2X_PID => 0x07,
            _ => 0x00,
        };
        Proto {
            report_id,
            transaction_id,
        }
    }

    /// `razer_create_report` with the arguments filled in and the checksum
    /// set (OpenRGB sets it in `razer_usb_send`).
    fn report(self, class: u8, command: u8, data_size: u8, args: &[u8]) -> [u8; REPORT_LEN] {
        let mut report = [0u8; REPORT_LEN];
        report[0] = self.report_id;
        report[2] = self.transaction_id;
        report[6] = data_size;
        report[7] = class;
        report[8] = command;
        let len = args.len().min(ARGS_LEN);
        report[ARGS..ARGS + len].copy_from_slice(&args[..len]);
        report[CRC] = crc(&report);
        report
    }

    /// `razer_create_response`.
    fn response(self) -> [u8; REPORT_LEN] {
        let mut report = [0u8; REPORT_LEN];
        report[0] = self.report_id;
        report[2] = self.transaction_id;
        report
    }

    fn custom_frame_standard(self, row: u8, start: u8, stop: u8, rgb: &[u8]) -> [u8; REPORT_LEN] {
        let mut args = vec![0xFF, row, start, stop];
        args.extend_from_slice(rgb);
        self.report(0x03, 0x0B, (rgb.len() + 4) as u8, &args)
    }

    fn custom_frame_extended(self, row: u8, start: u8, stop: u8, rgb: &[u8]) -> [u8; REPORT_LEN] {
        let mut args = vec![0x00, 0x00, row, start, stop];
        args.extend_from_slice(rgb);
        self.report(0x0F, 0x03, (rgb.len() + 5) as u8, &args)
    }

    fn custom_frame_linear(self, start: u8, stop: u8, rgb: &[u8]) -> [u8; REPORT_LEN] {
        let mut args = vec![start, stop];
        args.extend_from_slice(rgb);
        self.report(0x03, 0x0C, 0x32, &args)
    }

    fn mode_custom_standard(self) -> [u8; REPORT_LEN] {
        self.report(0x03, 0x0A, 0x02, &[0x05, STORAGE_NO_SAVE])
    }

    fn mode_custom_extended(self) -> [u8; REPORT_LEN] {
        self.report(0x0F, 0x02, 0x0C, &[STORAGE_NO_SAVE, 0x00, 0x08])
    }

    fn brightness_standard(self, led_id: u8, brightness: u8) -> [u8; REPORT_LEN] {
        self.report(0x03, 0x03, 0x03, &[STORAGE_NO_SAVE, led_id, brightness])
    }

    fn brightness_extended(self, led_id: u8, brightness: u8) -> [u8; REPORT_LEN] {
        self.report(0x0F, 0x04, 0x03, &[STORAGE_NO_SAVE, led_id, brightness])
    }

    fn set_led_rgb(self, led_id: u8, rgb: &[u8]) -> [u8; REPORT_LEN] {
        self.report(
            0x03,
            0x01,
            0x05,
            &[STORAGE_NO_SAVE, led_id, rgb[0], rgb[1], rgb[2]],
        )
    }

    fn set_led_effect(self, led_id: u8, effect: u8) -> [u8; REPORT_LEN] {
        self.report(0x03, 0x02, 0x03, &[STORAGE_NO_SAVE, led_id, effect.min(5)])
    }

    fn device_mode(self, mode: u8) -> [u8; REPORT_LEN] {
        self.report(0x00, 0x04, 0x02, &[mode, 0x00])
    }

    fn get_wireless_connections(self) -> [u8; REPORT_LEN] {
        self.report(0x00, COMMAND_GET_WIRELESS_CONNECTIONS, 0x50, &[])
    }

    /// `razer_create_mode_*_standard_matrix_report` (class 0x03 command
    /// 0x0A, which has no storage byte).
    fn effect_standard(self, effect: Effect) -> [u8; REPORT_LEN] {
        match effect {
            Effect::None => self.report(0x03, 0x0A, 0x01, &[0x00]),
            Effect::Static(c) => self.report(0x03, 0x0A, 0x04, &[0x06, c.r, c.g, c.b]),
            Effect::BreathingOne(c) => self.report(0x03, 0x0A, 0x08, &[0x03, 0x01, c.r, c.g, c.b]),
            Effect::BreathingRandom => self.report(0x03, 0x0A, 0x08, &[0x03, 0x03]),
            Effect::BreathingTwo(a, b) => self.report(
                0x03,
                0x0A,
                0x08,
                &[0x03, 0x02, a.r, a.g, a.b, b.r, b.g, b.b],
            ),
            Effect::SpectrumCycle => self.report(0x03, 0x0A, 0x01, &[0x04]),
            Effect::Wave(direction) => self.report(0x03, 0x0A, 0x02, &[0x01, direction]),
        }
    }

    /// `razer_create_mode_*_extended_matrix_report` (class 0x0F command
    /// 0x02), always with storage byte 0x00.
    fn effect_extended(self, led_id: u8, effect: Effect) -> [u8; REPORT_LEN] {
        const NO_SAVE: u8 = STORAGE_NO_SAVE;

        match effect {
            Effect::None => self.report(0x0F, 0x02, 0x06, &[NO_SAVE, led_id, 0x00]),
            Effect::Static(c) => self.report(
                0x0F,
                0x02,
                0x09,
                &[NO_SAVE, led_id, 0x01, 0x00, 0x00, 0x01, c.r, c.g, c.b],
            ),
            Effect::BreathingOne(c) => self.report(
                0x0F,
                0x02,
                0x09,
                &[NO_SAVE, led_id, 0x02, 0x01, 0x00, 0x01, c.r, c.g, c.b],
            ),
            Effect::BreathingRandom => self.report(0x0F, 0x02, 0x06, &[NO_SAVE, led_id, 0x02]),
            Effect::BreathingTwo(a, b) => self.report(
                0x0F,
                0x02,
                0x0C,
                &[
                    NO_SAVE, led_id, 0x02, 0x02, 0x00, 0x02, a.r, a.g, a.b, b.r, b.g, b.b,
                ],
            ),
            Effect::SpectrumCycle => self.report(0x0F, 0x02, 0x06, &[NO_SAVE, led_id, 0x03]),
            Effect::Wave(direction) => {
                self.report(0x0F, 0x02, 0x06, &[NO_SAVE, led_id, 0x04, direction, 0x28])
            }
        }
    }
}

// Mode values (`RAZER_MODE_*`; `RAZER_ADDRESSABLE_MODE_*` are the same up
// to Wave)
const MODE_DIRECT: u32 = 0;
const MODE_OFF: u32 = 1;
const MODE_STATIC: u32 = 2;
const MODE_BREATHING: u32 = 3;
const MODE_SPECTRUM_CYCLE: u32 = 4;
const MODE_WAVE: u32 = 5;

/// One `razer_set_mode_*` call of `DeviceUpdateMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Effect {
    None,
    Static(Rgb),
    BreathingOne(Rgb),
    BreathingRandom,
    BreathingTwo(Rgb, Rgb),
    SpectrumCycle,
    /// 1 = right, 2 = left.
    Wave(u8),
}

impl Effect {
    /// The effect `DeviceUpdateMode` sends for mode `value`; `None` for
    /// "Direct" and where OpenRGB sends no effect (a colour count it does
    /// not handle).
    fn for_mode(value: u32, settings: &ModeSettings) -> Option<Effect> {
        match (value, settings.colors.as_slice()) {
            (MODE_OFF, _) => Some(Effect::None),
            (MODE_STATIC, &[color]) => Some(Effect::Static(color)),
            (MODE_BREATHING, colors) => match (settings.color_mode, colors) {
                (ColorMode::Random, _) => Some(Effect::BreathingRandom),
                (ColorMode::ModeSpecific, &[color]) => Some(Effect::BreathingOne(color)),
                (ColorMode::ModeSpecific, &[first, second]) => {
                    Some(Effect::BreathingTwo(first, second))
                }
                _ => None,
            },
            (MODE_SPECTRUM_CYCLE, _) => Some(Effect::SpectrumCycle),
            (MODE_WAVE, _) => Some(Effect::Wave(if settings.direction == Direction::Left {
                2
            } else {
                1
            })),
            _ => None,
        }
    }
}

/// `RGBController_Razer`'s mode list: `SupportsBreathing` and
/// `SupportsWave` by product id (the firmware effect list is not queried).
fn standard_modes(pid: u16, max_brightness: u8) -> Vec<ModeInfo> {
    let max = u32::from(max_brightness);
    let mut modes = vec![
        ModeInfo::new("Direct", MODE_DIRECT)
            .with_per_led_colors()
            .with_brightness(0, max, max),
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(0, max, max),
    ];

    if supports_breathing(pid) {
        modes.push(
            ModeInfo::new("Breathing", MODE_BREATHING)
                .with_mode_colors(1, 2, &[Rgb::BLACK])
                .with_random_colors()
                .with_brightness(0, max, max),
        );
    }

    modes.push(ModeInfo::new("Spectrum Cycle", MODE_SPECTRUM_CYCLE).with_brightness(0, max, max));

    if supports_wave(pid) {
        modes.push(
            ModeInfo::new("Wave", MODE_WAVE)
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
                .with_brightness(0, max, max),
        );
    }

    modes
}

/// `RGBController_RazerAddressable`'s mode list: the standard list with
/// brightness up to 255 (Reactive needs the firmware effect list and has
/// no `DeviceUpdateMode` branch).
fn argb_modes() -> Vec<ModeInfo> {
    standard_modes(CHROMA_ADDRESSABLE_RGB_CONTROLLER_PID, u8::MAX)
}

/// `SupportsBreathing` without a firmware effect list.
fn supports_breathing(pid: u16) -> bool {
    !matches!(
        pid,
        BASILISK_V3_PID
            | BASILISK_V3_35K_PID
            | BASILISK_V3_PRO_WIRED_PID
            | BASILISK_V3_PRO_WIRELESS_PID
            | BASILISK_V3_PRO_35K_WIRED_PID
            | BASILISK_V3_PRO_35K_WIRELESS_PID
            | BASILISK_V3_PRO_35K_PG_WIRED_PID
            | BASILISK_V3_PRO_35K_PG_WIRELESS_PID
            | BASILISK_V3_PRO_35K_PG_BLUETOOTH_PID
            | BASILISK_V3_PRO_BLUETOOTH_PID
    )
}

/// `SupportsWave` without a firmware effect list.
fn supports_wave(pid: u16) -> bool {
    matches!(
        pid,
        // Keyboards, keypads and laptops
        BLACKWIDOW_CHROMA_PID
            | BLACKWIDOW_CHROMA_TE_PID
            | BLACKWIDOW_CHROMA_V2_PID
            | BLACKWIDOW_OVERWATCH_PID
            | BLACKWIDOW_V3_PID
            | BLACKWIDOW_V3_PRO_WIRED_PID
            | BLACKWIDOW_V3_PRO_BLUETOOTH_PID
            | BLACKWIDOW_V3_PRO_WIRELESS_PID
            | BLACKWIDOW_V3_TKL_PID
            | BLACKWIDOW_V3_MINI_WIRED_PID
            | BLACKWIDOW_V3_MINI_WIRELESS_PID
            | BLACKWIDOW_V4_PID
            | BLACKWIDOW_V4_PRO_PID
            | BLACKWIDOW_V4_PRO_75_WIRED_PID
            | BLACKWIDOW_V4_PRO_75_WIRELESS_PID
            | BLACKWIDOW_V4_75_WIRED_PID
            | BLACKWIDOW_V4_X_PID
            | BLACKWIDOW_V4_TKL_WIRED_PID
            | BLACKWIDOW_V4_TKL_WIRELESS_PID
            | BLACKWIDOW_V4_LOWPROFILE_TKL_WIRED_PID
            | BLACKWIDOW_V4_LOWPROFILE_TKL_WIRELESS_PID
            | BLACKWIDOW_X_CHROMA_PID
            | BLACKWIDOW_X_CHROMA_TE_PID
            | BLADE_2016_PID
            | BLADE_LATE_2016_PID
            | BLADE_2018_ADVANCED_PID
            | BLADE_2018_MERCURY_PID
            | BLADE_2019_ADVANCED_PID
            | BLADE_2019_BASE_PID
            | BLADE_2019_MERCURY_PID
            | BLADE_2019_STUDIO_PID
            | BLADE_2020_ADVANCED_PID
            | BLADE_LATE_2020_PID
            | BLADE_2020_BASE_PID
            | BLADE_2021_ADVANCED_PID
            | BLADE_2021_BASE_PID
            | BLADE_2021_BASE_V2_PID
            | BLADE_LATE_2021_ADVANCED_PID
            | BLADE_14_2021_PID
            | BLADE_14_2022_PID
            | BLADE_14_2023_PID
            | BLADE_15_2022_PID
            | BLADE_PRO_2016_PID
            | BLADE_PRO_2017_PID
            | BLADE_PRO_2017_FULLHD_PID
            | BLADE_PRO_2019_PID
            | BLADE_PRO_LATE_2019_PID
            | BLADE_PRO_17_2020_PID
            | BLADE_PRO_17_2021_PID
            | BLADE_STEALTH_2016_PID
            | BLADE_STEALTH_LATE_2016_PID
            | BLADE_STEALTH_2017_PID
            | BLADE_STEALTH_LATE_2017_PID
            | BOOK_13_2020_PID
            | CYNOSA_CHROMA_PID
            | CYNOSA_V2_PID
            | DEATHSTALKER_CHROMA_PID
            | DEATHSTALKER_V2_PID
            | DEATHSTALKER_V2_PRO_TKL_WIRED_PID
            | DEATHSTALKER_V2_PRO_TKL_WIRELESS_PID
            | DEATHSTALKER_V2_PRO_WIRED_PID
            | DEATHSTALKER_V2_PRO_WIRELESS_PID
            | ORNATA_CHROMA_PID
            | ORNATA_CHROMA_V2_PID
            | ORNATA_V3_PID
            | ORNATA_V3_REV2_PID
            | ORNATA_V3_TKL_PID
            | ORNATA_V3_X_PID
            | HUNTSMAN_PID
            | HUNTSMAN_ELITE_PID
            | HUNTSMAN_MINI_PID
            | HUNTSMAN_MINI_ANALOG_PID
            | HUNTSMAN_TE_PID
            | HUNTSMAN_V2_ANALOG_PID
            | HUNTSMAN_V2_TKL_PID
            | HUNTSMAN_V2_PID
            | HUNTSMAN_V3_PRO_PID
            | HUNTSMAN_V3_PRO_TKL_WHITE_PID
            | ORBWEAVER_CHROMA_PID
            | TARTARUS_PRO_PID
            | TARTARUS_V2_PID
            // Mice
            | BASILISK_ULTIMATE_WIRED_PID
            | BASILISK_ULTIMATE_WIRELESS_PID
            | BASILISK_V3_PID
            | BASILISK_V3_35K_PID
            | BASILISK_V3_PRO_WIRED_PID
            | BASILISK_V3_PRO_WIRELESS_PID
            | BASILISK_V3_PRO_35K_WIRED_PID
            | BASILISK_V3_PRO_35K_WIRELESS_PID
            | BASILISK_V3_PRO_35K_PG_WIRED_PID
            | BASILISK_V3_PRO_35K_PG_WIRELESS_PID
            | BASILISK_V3_PRO_35K_PG_BLUETOOTH_PID
            | BASILISK_V3_PRO_BLUETOOTH_PID
            | COBRA_PRO_WIRED_PID
            | COBRA_PRO_WIRELESS_PID
            | DIAMONDBACK_CHROMA_PID
            | MAMBA_2015_WIRED_PID
            | MAMBA_2015_WIRELESS_PID
            | MAMBA_ELITE_PID
            | MAMBA_TE_PID
            | NAGA_LEFT_HANDED_PID
            // Headsets
            | TIAMAT_71_V2_PID
            // Accessories
            | BASE_STATION_CHROMA_PID
            | BASE_STATION_V2_CHROMA_PID
            | CHARGING_PAD_CHROMA_PID
            | CHROMA_ADDRESSABLE_RGB_CONTROLLER_PID
            | CHROMA_MUG_PID
            | CHROMA_HDK_PID
            | CHROMA_PC_CASE_LIGHTING_KIT_PID
            | CORE_PID
            | CORE_X_PID
            | FIREFLY_PID
            | FIREFLY_V2_PID
            | FIREFLY_V2_PRO_PID
            | FIREFLY_HYPERFLUX_PID
            | LAPTOP_STAND_CHROMA_PID
            | LAPTOP_STAND_CHROMA_V2_PID
            | LEVIATHAN_V2_PID
            | LEVIATHAN_V2X_PID
            | MOUSE_BUNGEE_V3_CHROMA_PID
            | MOUSE_DOCK_PRO_PID
            | NOMMO_CHROMA_PID
            | NOMMO_PRO_PID
            | O11_DYNAMIC_PID
            | STRIDER_CHROMA_PID
            | THUNDERBOLT_4_DOCK_CHROMA_PID
            | THUNDERBOLT_5_DOCK_CHROMA_PID
    )
}

/// The LEDs a custom-matrix device drives with single-LED reports
/// (`razer_create_set_led_rgb_report`/`_effect_report`), in OpenRGB's
/// order; empty for the Orbweaver, which takes standard-matrix reports.
fn custom_leds(pid: u16) -> &'static [u8] {
    match pid {
        TARTARUS_CHROMA_PID => &[LED_ID_BACKLIGHT],
        DEATHADDER_CHROMA_PID => &[LED_ID_SCROLL_WHEEL, LED_ID_LOGO],
        NAGA_EPIC_CHROMA_PID => &[LED_ID_SCROLL_WHEEL, LED_ID_BACKLIGHT],
        MAMBA_2012_WIRED_PID | MAMBA_2012_WIRELESS_PID => &[LED_ID_SCROLL_WHEEL],
        _ => &[],
    }
}

/// The single-LED reports of `razer_set_mode_*` on a custom-matrix device:
/// a colour (when the effect has one) and an effect number per LED.
fn custom_effect_reports(proto: Proto, leds: &[u8], effect: Effect) -> Vec<[u8; REPORT_LEN]> {
    let (color, effect_id) = match effect {
        Effect::None => (Some(Rgb::BLACK), 0),
        Effect::Static(color) => (Some(color), 0),
        Effect::BreathingOne(color) => (Some(color), 2),
        Effect::SpectrumCycle => (None, 4),
        Effect::BreathingRandom | Effect::BreathingTwo(..) | Effect::Wave(_) => return Vec::new(),
    };
    let mut reports = Vec::new();

    for &led_id in leds {
        if let Some(color) = color {
            reports.push(proto.set_led_rgb(led_id, &[color.r, color.g, color.b]));
        }
        reports.push(proto.set_led_effect(led_id, effect_id));
    }

    reports
}

/// `razer_calculate_crc`: XOR of bytes 3..89.
fn crc(report: &[u8; REPORT_LEN]) -> u8 {
    report[3..CRC].iter().fold(0, |crc, byte| crc ^ byte)
}

/// True when `response` answers `request` and is no longer pending.
fn is_answer(request: &[u8; REPORT_LEN], response: &[u8; REPORT_LEN]) -> bool {
    response[2] == request[2]
        && response[7] == request[7]
        && response[8] == request[8]
        && response[1] != STATUS_NEW
        && response[1] != STATUS_BUSY
}

/// `GetPairedDevicePIDs`: slot count, then per slot a status byte and a
/// big-endian product id (0x0000/0xFFFF = empty).
fn parse_paired_pids(response: &[u8; REPORT_LEN]) -> Vec<u16> {
    let args = &response[ARGS..ARGS + ARGS_LEN];
    let slots = usize::from(args[0]);
    let mut pids = Vec::new();

    for slot in 0..slots {
        if slot * 3 + 3 >= ARGS_LEN {
            break;
        }

        let pid = u16::from_be_bytes([args[slot * 3 + 2], args[slot * 3 + 3]]);

        if pid != 0x0000 && pid != 0xFFFF && pids.len() < MAX_PAIRED_DEVICES {
            pids.push(pid);
        }
    }

    pids
}

/// OpenRGB's LED id choice in the `RazerController` constructor.
fn led_id_for(pid: u16) -> u8 {
    match pid {
        BASILISK_ULTIMATE_WIRED_PID
        | BASILISK_ULTIMATE_WIRELESS_PID
        | BASILISK_V3_PID
        | BASILISK_V3_35K_PID
        | BASILISK_V3_X_HYPERSPEED_PID
        | BASILISK_V3_PRO_WIRED_PID
        | BASILISK_V3_PRO_WIRELESS_PID
        | BASILISK_V3_PRO_35K_WIRED_PID
        | BASILISK_V3_PRO_35K_WIRELESS_PID
        | BASILISK_V3_PRO_BLUETOOTH_PID
        | BASILISK_V3_PRO_35K_PG_WIRED_PID
        | BASILISK_V3_PRO_35K_PG_WIRELESS_PID
        | BASILISK_V3_PRO_35K_PG_BLUETOOTH_PID
        | BASE_STATION_CHROMA_PID
        | BASE_STATION_V2_CHROMA_PID
        | BLADE_14_2022_PID
        | BLADE_14_2023_PID
        | BLADE_15_2022_PID
        | CHARGING_PAD_CHROMA_PID
        | CHROMA_HDK_PID
        | COBRA_PRO_WIRED_PID
        | COBRA_PRO_WIRELESS_PID
        | CORE_X_PID
        | DEATHADDER_ELITE_PID
        | DEATHADDER_V2_PID
        | DEATHADDER_V2_MINI_PID
        | DEATHADDER_ESSENTIAL_V2_PID
        | DEATHSTALKER_V2_PRO_TKL_WIRED_PID
        | DEATHSTALKER_V2_PRO_TKL_WIRELESS_PID
        | DEATHSTALKER_V2_PRO_WIRED_PID
        | DEATHSTALKER_V2_PRO_WIRELESS_PID
        | FIREFLY_V2_PID
        | FIREFLY_V2_PRO_PID
        | FIREFLY_HYPERFLUX_PID
        | GOLIATHUS_CHROMA_EXTENDED_PID
        | GOLIATHUS_CHROMA_PID
        | GOLIATHUS_CHROMA_3XL_PID
        | LAPTOP_STAND_CHROMA_PID
        | LAPTOP_STAND_CHROMA_V2_PID
        | LEVIATHAN_V2_PID
        | LEVIATHAN_V2X_PID
        | MAMBA_ELITE_PID
        | MAMBA_HYPERFLUX_PID
        | MOUSE_BUNGEE_V3_CHROMA_PID
        | MOUSE_DOCK_PRO_PID
        | NAGA_CLASSIC_PID
        | NAGA_LEFT_HANDED_PID
        | NAGA_PRO_V2_WIRED_PID
        | NAGA_PRO_V2_WIRELESS_PID
        | NAGA_PRO_V3_WIRED_PID
        | NAGA_PRO_V3_WIRELESS_PID
        | O11_DYNAMIC_PID
        | STRIDER_CHROMA_PID
        | TARTARUS_PRO_PID
        | TARTARUS_V2_PID => LED_ID_ZERO,
        _ => LED_ID_BACKLIGHT,
    }
}

/// `GetMaxBrightness`.
fn max_brightness_for(pid: u16) -> u8 {
    match pid {
        DEATHADDER_ESSENTIAL_V2_PID => 100,
        _ => 255,
    }
}

/// Devices OpenRGB switches to software mode in the constructor.
fn needs_software_mode(pid: u16) -> bool {
    matches!(
        pid,
        CHARGING_PAD_CHROMA_PID | CHROMA_MUG_PID | FIREFLY_HYPERFLUX_PID
    )
}

/// One standard-protocol device, possibly a device behind a receiver.
struct StandardDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    proto: Proto,
    spec: &'static RazerDeviceSpec,
    pid: u16,
    led_id: u8,
    max_brightness: u8,
    /// Commands relayed by a receiver: poll until each one completes.
    wait_for_response: bool,
    software_mode_pending: bool,
}

impl<P: Port> StandardDevice<P> {
    fn new(
        info: DeviceInfo,
        port: P,
        pid: u16,
        spec: &'static RazerDeviceSpec,
        wait_for_response: bool,
    ) -> StandardDevice<P> {
        StandardDevice {
            info,
            port,
            proto: Proto::for_pid(pid, spec.transaction_id),
            spec,
            pid,
            led_id: led_id_for(pid),
            max_brightness: max_brightness_for(pid),
            wait_for_response,
            software_mode_pending: needs_software_mode(pid),
        }
    }

    /// `razer_usb_send`.
    fn send(&mut self, report: &[u8; REPORT_LEN]) -> Result<(), Error> {
        self.port
            .send_feature(report)
            .map_err(|err| io_error(&self.info.name, "sending a report", err))?;

        if self.wait_for_response {
            for _ in 0..50 {
                let mut response = self.proto.response();
                thread::sleep(Duration::from_millis(2));

                if self.port.get_feature(&mut response).is_err() {
                    break;
                }

                if is_answer(report, &response) {
                    break;
                }
            }
        }

        Ok(())
    }

    fn sleep_ms(ms: u64) {
        thread::sleep(Duration::from_millis(ms));
    }

    /// `razer_set_brightness`.
    fn set_brightness(&mut self, brightness: u8) -> Result<(), Error> {
        let proto = self.proto;

        match self.spec.matrix {
            MatrixType::Standard | MatrixType::Linear => {
                self.send(&proto.brightness_standard(self.led_id, brightness))
            }
            MatrixType::Extended => self.send(&proto.brightness_extended(self.led_id, brightness)),
            MatrixType::Custom if self.pid == ORBWEAVER_CHROMA_PID => {
                self.send(&proto.brightness_standard(self.led_id, brightness))
            }
            _ => Ok(()),
        }
    }

    /// `razer_set_custom_frame` for one row.
    fn set_custom_frame(&mut self, row: u8, stop: u8, rgb: &[u8]) -> Result<(), Error> {
        let proto = self.proto;

        match self.spec.matrix {
            MatrixType::Standard => self.send(&proto.custom_frame_standard(row, 0, stop, rgb)),
            MatrixType::Extended => self.send(&proto.custom_frame_extended(row, 0, stop, rgb)),
            MatrixType::Linear => self.send(&proto.custom_frame_linear(0, stop, rgb)),
            MatrixType::Custom => match self.pid {
                TARTARUS_CHROMA_PID => self.send(&proto.set_led_rgb(LED_ID_BACKLIGHT, rgb)),
                DEATHADDER_CHROMA_PID => {
                    self.send(&proto.set_led_rgb(LED_ID_SCROLL_WHEEL, rgb))?;
                    self.send(&proto.set_led_rgb(LED_ID_LOGO, &rgb[3..]))
                }
                NAGA_EPIC_CHROMA_PID => {
                    self.send(&proto.set_led_rgb(LED_ID_SCROLL_WHEEL, rgb))?;
                    Self::sleep_ms(1);
                    self.send(&proto.set_led_rgb(LED_ID_BACKLIGHT, &rgb[3..]))
                }
                MAMBA_2012_WIRED_PID | MAMBA_2012_WIRELESS_PID => {
                    self.send(&proto.set_led_rgb(LED_ID_SCROLL_WHEEL, rgb))
                }
                ORBWEAVER_CHROMA_PID => {
                    if row != 3 {
                        self.send(&proto.custom_frame_standard(row + 1, 1, stop + 1, rgb))
                    } else {
                        self.send(&proto.custom_frame_standard(
                            row + 1,
                            1,
                            stop + 2,
                            &orbweaver_last_row(rgb),
                        ))
                    }
                }
                _ => Ok(()),
            },
            MatrixType::None | MatrixType::ExtendedArgb => Ok(()),
        }
    }

    /// `razer_set_mode_custom`.
    fn set_mode_custom(&mut self) -> Result<(), Error> {
        let proto = self.proto;

        match self.spec.matrix {
            MatrixType::Standard | MatrixType::Linear => self.send(&proto.mode_custom_standard()),
            MatrixType::Extended => self.send(&proto.mode_custom_extended()),
            MatrixType::Custom => match self.pid {
                TARTARUS_CHROMA_PID => self.send(&proto.set_led_effect(LED_ID_BACKLIGHT, 0)),
                DEATHADDER_CHROMA_PID => {
                    self.send(&proto.set_led_effect(LED_ID_SCROLL_WHEEL, 0))?;
                    self.send(&proto.set_led_effect(LED_ID_LOGO, 0))
                }
                NAGA_EPIC_CHROMA_PID => {
                    self.send(&proto.set_led_effect(LED_ID_SCROLL_WHEEL, 0))?;
                    Self::sleep_ms(1);
                    self.send(&proto.set_led_effect(LED_ID_BACKLIGHT, 0))
                }
                MAMBA_2012_WIRED_PID | MAMBA_2012_WIRELESS_PID => {
                    self.send(&proto.set_led_effect(LED_ID_SCROLL_WHEEL, 0))
                }
                ORBWEAVER_CHROMA_PID => self.send(&proto.mode_custom_standard()),
                _ => Ok(()),
            },
            MatrixType::None | MatrixType::ExtendedArgb => Ok(()),
        }
    }

    /// The software-mode switch OpenRGB's constructor sends to a few
    /// devices, sent before the first colours or mode.
    fn ensure_software_mode(&mut self) -> Result<(), Error> {
        if self.software_mode_pending {
            let report = self.proto.device_mode(DEVICE_MODE_SOFTWARE);
            self.send(&report)?;
            self.software_mode_pending = false;
        }

        Ok(())
    }

    /// The reports of one `razer_set_mode_*` call.
    fn effect_reports(&self, effect: Effect) -> Vec<[u8; REPORT_LEN]> {
        let proto = self.proto;

        match self.spec.matrix {
            MatrixType::Standard | MatrixType::Linear => vec![proto.effect_standard(effect)],
            MatrixType::Extended | MatrixType::ExtendedArgb => {
                vec![proto.effect_extended(self.led_id, effect)]
            }
            MatrixType::Custom if self.pid == ORBWEAVER_CHROMA_PID => {
                vec![proto.effect_standard(effect)]
            }
            MatrixType::Custom => custom_effect_reports(proto, custom_leds(self.pid), effect),
            MatrixType::None => Vec::new(),
        }
    }

    /// Sends one effect; the Naga Epic Chroma gets 1 ms between reports.
    fn send_effect(&mut self, effect: Effect) -> Result<(), Error> {
        for (index, report) in self.effect_reports(effect).iter().enumerate() {
            if index > 0 && self.pid == NAGA_EPIC_CHROMA_PID {
                Self::sleep_ms(1);
            }
            self.send(report)?;
        }

        Ok(())
    }

    /// OpenRGB "Direct": the brightness, then `SetLEDs` (one custom frame
    /// per matrix row and the custom-frame effect).
    fn write_direct(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        check_count(&self.info, colors)?;

        if self.spec.matrix == MatrixType::None {
            return Err(Error::unsupported(format!(
                "{} has no direct mode",
                self.info.name
            )));
        }

        self.ensure_software_mode()?;
        self.set_brightness(brightness)?;

        // `SetLEDs`: the device matrix, row by row, from the flat colours
        let rows = self.spec.rows;
        let cols = self.spec.cols;
        let stop = u8::try_from(cols.saturating_sub(1)).unwrap_or(u8::MAX);

        for row in 0..rows {
            let rgb = rgb_bytes(colors, row * cols, cols);
            Self::sleep_ms(1);
            self.set_custom_frame(row as u8, stop, &rgb)?;
        }

        Self::sleep_ms(1);
        self.set_mode_custom()
    }
}

/// The Orbweaver Chroma's fourth row: one key, a hole, then four keys.
fn orbweaver_last_row(rgb: &[u8]) -> Vec<u8> {
    let mut adjusted = vec![0u8; 6 * 3];
    adjusted[0..3].copy_from_slice(&rgb[0..3]);
    adjusted[6..18].copy_from_slice(&rgb[3..15]);
    adjusted
}

impl<P: Port> Device for StandardDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.write_direct(colors, self.max_brightness)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        if self.spec.matrix == MatrixType::None {
            return Vec::new();
        }

        standard_modes(self.pid, self.max_brightness)
    }

    /// `RGBController_Razer::DeviceUpdateMode`: the effect, then the
    /// mode's brightness (255 for modes without one).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let brightness = if mode.has_brightness() {
            brightness_byte(settings.brightness)
        } else {
            u8::MAX
        };

        if mode.value == MODE_DIRECT {
            return self.write_direct(colors, brightness);
        }

        self.ensure_software_mode()?;

        if let Some(effect) = Effect::for_mode(mode.value, settings) {
            self.send_effect(effect)?;
        }

        self.set_brightness(brightness)
    }
}

/// Sends the wireless-connections query (`razer_usb_query`) and returns
/// the paired product ids, or nothing when the device rejects it.
fn query_paired_pids<P: Port>(port: &mut P, proto: Proto) -> Vec<u16> {
    let request = proto.get_wireless_connections();

    for _ in 0..3 {
        thread::sleep(Duration::from_millis(2));

        if port.send_feature(&request).is_err() {
            return Vec::new();
        }

        for _ in 0..25 {
            let mut response = proto.response();
            thread::sleep(Duration::from_millis(2));

            if port.get_feature(&mut response).is_err() {
                continue;
            }

            if is_answer(&request, &response) {
                if response[1] != STATUS_SUCCESS {
                    return Vec::new();
                }
                return parse_paired_pids(&response);
            }
        }
    }

    Vec::new()
}

// ---------------------------------------------------------------------------
// Addressable RGB controller
// ---------------------------------------------------------------------------

/// `razer_argb_report`: hidraw report id 0, report id, channel twice, pad,
/// last LED index, 315 colour bytes.
const ARGB_REPORT_LEN: usize = 321;
const ARGB_CHANNELS: usize = 6;
const ARGB_MAX_LEDS: usize = 80;

/// `razer_create_custom_frame_argb_report`.
fn argb_frame(row: u8, stop: u8, rgb: &[u8]) -> [u8; ARGB_REPORT_LEN] {
    let mut report = [0u8; ARGB_REPORT_LEN];
    report[1] = if row < 5 { 0x04 } else { 0x84 };
    report[2] = row;
    report[3] = row;
    report[5] = stop;
    let len = (usize::from(stop) + 1) * 3;
    let len = len.min(rgb.len()).min(ARGB_REPORT_LEN - 6);
    report[6..6 + len].copy_from_slice(&rgb[..len]);
    report
}

struct ArgbDevice<P: Port> {
    info: DeviceInfo,
    control: P,
    frames: P,
    proto: Proto,
    /// The LED id of the effect reports (`dev_led_id`).
    led_id: u8,
}

impl<P: Port> ArgbDevice<P> {
    fn send(&mut self, report: &[u8; REPORT_LEN]) -> Result<(), Error> {
        self.control
            .send_feature(report)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, "sending a report", err))
    }

    /// `razer_set_brightness` for the extended ARGB matrix: one report per
    /// channel.
    fn set_brightness(&mut self, brightness: u8) -> Result<(), Error> {
        for led_id in LED_ID_ARGB_CHANNELS {
            let report = self.proto.brightness_extended(led_id, brightness);
            self.send(&report)?;
        }

        Ok(())
    }

    /// OpenRGB "Direct": `DeviceUpdateLEDs`, then the brightness.
    fn write_direct(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        check_count(&self.info, colors)?;

        // `DeviceUpdateLEDs`: every channel padded to 80 LEDs
        let mut offset = 0;

        for channel in 0..ARGB_CHANNELS {
            let count = self
                .info
                .zones
                .get(channel)
                .map_or(0, |zone| zone.led_count);
            let mut rgb = rgb_bytes(&colors[offset..offset + count], 0, count);
            rgb.resize(ARGB_MAX_LEDS * 3, 0);
            offset += count;

            thread::sleep(Duration::from_millis(1));
            let report = argb_frame(channel as u8, (ARGB_MAX_LEDS - 1) as u8, &rgb);
            self.frames
                .send_feature(&report)
                .map_err(|err| io_error(&self.info.name, "sending a channel frame", err))?;
        }

        self.set_brightness(brightness)
    }
}

impl<P: Port> Device for ArgbDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// Direct mode at full brightness.
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.write_direct(colors, u8::MAX)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        argb_modes()
    }

    /// `RGBController_RazerAddressable::DeviceUpdateMode`: the effect on
    /// interface 0, then the six channel brightness reports.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let brightness = if mode.has_brightness() {
            brightness_byte(settings.brightness)
        } else {
            u8::MAX
        };

        if mode.value == MODE_DIRECT {
            return self.write_direct(colors, brightness);
        }

        if let Some(effect) = Effect::for_mode(mode.value, settings) {
            let report = self.proto.effect_extended(self.led_id, effect);
            self.send(&report)?;
        }

        self.set_brightness(brightness)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get_mut(zone) else {
            return Err(Error::config(format!(
                "{} has no zone {zone}",
                self.info.name
            )));
        };

        if leds > ARGB_MAX_LEDS {
            return Err(Error::config(format!(
                "{} takes at most {ARGB_MAX_LEDS} LEDs, got {leds}",
                info.name
            )));
        }

        info.led_count = leds;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Drivers
// ---------------------------------------------------------------------------

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(RazerDriver {
            name: "razer",
            detector: Detector::Standard,
        }),
        Box::new(RazerDriver {
            name: "razer_argb",
            detector: Detector::Argb,
        }),
        Box::new(RazerDriver {
            name: "razer_kraken",
            detector: Detector::Kraken,
        }),
        Box::new(RazerDriver {
            name: "razer_kraken_v3",
            detector: Detector::KrakenV3,
        }),
        Box::new(RazerDriver {
            name: "razer_kraken_v4",
            detector: Detector::KrakenV4,
        }),
        Box::new(RazerDriver {
            name: "razer_hanbo",
            detector: Detector::Hanbo,
        }),
    ]
}

struct RazerDriver {
    name: &'static str,
    detector: Detector,
}

/// A table entry for product ids OpenRGB has none for (Kraken 7.1).
static FALLBACK_HEADSET: RazerDeviceSpec = RazerDeviceSpec {
    name: "Razer Kraken",
    pid: 0x0000,
    kind: DeviceKind::Headset,
    matrix: MatrixType::None,
    transaction_id: 0x00,
    rows: 1,
    cols: 1,
    zones: &[RazerZone {
        name: "Headset",
        rows: 1,
        cols: 1,
    }],
};

impl RazerDriver {
    fn info_for(
        &self,
        id: String,
        name: &str,
        node: &HidDeviceInfo,
        spec: &RazerDeviceSpec,
    ) -> DeviceInfo {
        DeviceInfo {
            id,
            name: name.to_string(),
            vendor: "Razer".to_string(),
            kind: spec.kind,
            location: node.location(),
            driver: self.name.to_string(),
            zones: spec.zone_infos(),
        }
    }

    fn detect_node(
        &self,
        ctx: &mut DetectContext,
        reg: &Registration,
        node: &HidDeviceInfo,
        nodes: &[HidDeviceInfo],
    ) -> Vec<Box<dyn Device>> {
        let path = node.path.display().to_string();

        if self.detector == Detector::Argb {
            return self.detect_argb(ctx, reg, node, nodes);
        }

        if !ctx.claim(path.clone()) {
            return Vec::new();
        }

        let port = match node.open() {
            Ok(port) => port,
            Err(err) => {
                ctx.log(format!("cannot open {path}: {err}"));
                return Vec::new();
            }
        };
        let spec = spec_for(node.product_id).unwrap_or(&FALLBACK_HEADSET);
        let info = self.info_for(node.stable_id(), reg.name, node, spec);
        ctx.log(format!("{path}: {}", reg.name));

        match self.detector {
            Detector::Standard => self.standard_with_paired(ctx, node, info, port, spec),
            Detector::Kraken => vec![Box::new(kraken::KrakenDevice::new(
                info,
                port,
                node.product_id,
            ))],
            Detector::KrakenV3 => {
                vec![Box::new(kraken::KrakenV3Device::new(
                    info,
                    port,
                    node.product_id,
                    spec.cols,
                ))]
            }
            Detector::KrakenV4 => vec![Box::new(kraken::KrakenV4Device::new(
                info,
                port,
                node.product_id,
                spec.transaction_id,
                spec.cols,
            ))],
            Detector::Hanbo => vec![Box::new(hanbo::HanboDevice::new(info, port))],
            Detector::Argb => Vec::new(),
        }
    }

    /// `DetectRazerControllers`: the device, plus one device per known
    /// product paired to it when it is a wireless receiver.
    fn standard_with_paired(
        &self,
        ctx: &mut DetectContext,
        node: &HidDeviceInfo,
        info: DeviceInfo,
        mut port: HidDevice,
        spec: &'static RazerDeviceSpec,
    ) -> Vec<Box<dyn Device>> {
        let proto = Proto::for_pid(node.product_id, spec.transaction_id);
        let paired = query_paired_pids(&mut port, proto);
        let mut found: Vec<Box<dyn Device>> = vec![Box::new(StandardDevice::new(
            info,
            port,
            node.product_id,
            spec,
            false,
        ))];

        for pid in paired {
            if pid == node.product_id {
                continue;
            }

            let Some(paired_spec) = DEVICES.iter().find(|entry| entry.pid == pid) else {
                continue;
            };
            let Ok(paired_port) = node.open() else {
                continue;
            };
            let name = paired_name(paired_spec, spec);
            ctx.log(format!("{}: paired {name}", node.path.display()));
            // `RazerController` looks the paired product up again itself,
            // taking the last table entry
            let paired_spec = spec_for(pid).unwrap_or(paired_spec);
            let paired_info = self.info_for(paired_id(node, pid), &name, node, paired_spec);
            found.push(Box::new(StandardDevice::new(
                paired_info,
                paired_port,
                pid,
                paired_spec,
                true,
            )));
        }

        found
    }

    /// `DetectRazerARGBControllers`: interface 0 for 90-byte reports and
    /// interface 1 of the same USB device for the 320-byte frames.
    fn detect_argb(
        &self,
        ctx: &mut DetectContext,
        reg: &Registration,
        node: &HidDeviceInfo,
        nodes: &[HidDeviceInfo],
    ) -> Vec<Box<dyn Device>> {
        let Some(frames_node) = nodes.iter().find(|other| {
            other.matches(node.vendor_id, node.product_id)
                && other.interface_number == Some(1)
                && other.port_path() == node.port_path()
        }) else {
            ctx.log(format!("{}: interface 1 not found", node.path.display()));
            return Vec::new();
        };
        let control_path = node.path.display().to_string();
        let frames_path = frames_node.path.display().to_string();

        if !ctx.claim(control_path.clone()) || !ctx.claim(frames_path.clone()) {
            return Vec::new();
        }

        let (control, frames) = match (node.open(), frames_node.open()) {
            (Ok(control), Ok(frames)) => (control, frames),
            (Err(err), _) | (_, Err(err)) => {
                ctx.log(format!("cannot open {control_path} / {frames_path}: {err}"));
                return Vec::new();
            }
        };
        let spec = spec_for(node.product_id).unwrap_or(&FALLBACK_HEADSET);
        let mut info = self.info_for(node.stable_id(), reg.name, node, spec);
        info.zones = argb_zones(spec);
        ctx.log(format!("{control_path}: {}", reg.name));

        vec![Box::new(ArgbDevice {
            info,
            control,
            frames,
            proto: Proto::for_pid(node.product_id, spec.transaction_id),
            led_id: led_id_for(node.product_id),
        })]
    }
}

/// The addressable channels start empty, like in OpenRGB, and can grow to
/// the table size.
fn argb_zones(spec: &RazerDeviceSpec) -> Vec<ZoneInfo> {
    spec.zones
        .iter()
        .map(|zone| ZoneInfo::resizable(zone.name, 0, 0, zone.rows * zone.cols))
        .collect()
}

/// `<paired product> (<receiver>)`, from the table names like OpenRGB.
fn paired_name(paired: &RazerDeviceSpec, receiver: &RazerDeviceSpec) -> String {
    format!("{} ({})", paired.name, receiver.name)
}

/// The receiver's id with the paired product id appended, so the boot
/// service waits for the receiver's node.
fn paired_id(receiver: &HidDeviceInfo, pid: u16) -> String {
    format!("{}#paired-{pid:04x}", receiver.stable_id())
}

impl Driver for RazerDriver {
    fn name(&self) -> &'static str {
        self.name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| info.vendor_id == RAZER_VID)
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut seen_paths = HashSet::new();
        let mut seen_ids = HashSet::new();

        for reg in REGISTRATIONS
            .iter()
            .filter(|reg| reg.detector == self.detector)
        {
            for node in nodes.iter().filter(|node| reg.matches(node)) {
                if !seen_paths.insert(node.path.clone()) || seen_ids.contains(&node.stable_id()) {
                    continue;
                }

                for device in self.detect_node(ctx, reg, node, &nodes) {
                    seen_ids.insert(node.stable_id());
                    devices.push(device);
                }
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.detector, controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Razer controller to the id `detect()` builds for the
/// node at its location.
fn import_with(
    detector: Detector,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.vendor != "Razer" || !controller.description.starts_with("Razer ") {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && node.vendor_id == RAZER_VID)?;
    let reg = registration_for(node, detector)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let id = if controller.name == reg.name {
        node.stable_id()
    } else {
        // A device paired to a receiver: "<product> (<receiver>)"
        let receiver = spec_for(node.product_id)?;
        let suffix = format!(" ({})", receiver.name);
        let product = controller.name.strip_suffix(&suffix)?;
        let paired = DEVICES.iter().find(|spec| spec.name == product)?;
        paired_id(node, paired.pid)
    };

    let mut config = DeviceConfig::new(id, controller.name.clone(), colors);

    if detector == Detector::Argb {
        config.zone_sizes = controller.zone_sizes();
    }

    Some(config)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    /// Runs `choice` through `set_mode` like `config::apply` does, with
    /// `colors` as the per-LED colours.
    pub(super) fn apply_with(device: &mut dyn Device, choice: &ModeChoice, colors: &[Rgb]) {
        let modes = device.modes();
        let index = find_mode(&modes, &choice.name)
            .unwrap_or_else(|| panic!("{} has no mode {}", device.info().name, choice.name));
        let settings = modes[index].settings(choice);
        device.set_mode(index, &settings, colors).unwrap();
    }

    /// [`apply_with`] with black per-LED colours.
    pub(super) fn apply(device: &mut dyn Device, choice: &ModeChoice) {
        let colors = vec![Rgb::BLACK; device.info().led_count()];
        apply_with(device, choice, &colors);
    }

    pub(super) fn choice(name: &str) -> ModeChoice {
        ModeChoice::new(name)
    }

    pub(super) fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    /// What a fake port saw: (kind, bytes) with kind `w` (write), `s`
    /// (send feature), `g` (get feature).
    pub(super) type Log = Arc<Mutex<Vec<(char, Vec<u8>)>>>;

    /// Builds the feature report a device answers to the last one sent.
    pub(super) type Answer = fn(&[u8]) -> Vec<u8>;

    /// A scripted hidraw node.
    pub(super) struct FakePort {
        pub log: Log,
        pub feature_answer: Option<Answer>,
        pub last_sent: Vec<u8>,
    }

    impl FakePort {
        pub fn new() -> (FakePort, Log) {
            let log: Log = Arc::default();
            (
                FakePort {
                    log: log.clone(),
                    feature_answer: None,
                    last_sent: Vec::new(),
                },
                log,
            )
        }
    }

    impl Port for FakePort {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(('w', data.to_vec()));
            Ok(data.len())
        }

        fn read_timeout(&mut self, _buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            Ok(0)
        }

        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(('s', data.to_vec()));
            self.last_sent = data.to_vec();
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(('g', buffer.to_vec()));
            match self.feature_answer {
                Some(answer) => {
                    let reply = answer(&self.last_sent);
                    buffer[..reply.len()].copy_from_slice(&reply);
                    Ok(reply.len())
                }
                None => Err(io::Error::from(io::ErrorKind::BrokenPipe)),
            }
        }
    }

    fn sent_reports(log: &Log) -> Vec<Vec<u8>> {
        log.lock()
            .unwrap()
            .iter()
            .filter(|(kind, _)| *kind == 's' || *kind == 'w')
            .map(|(_, bytes)| bytes.clone())
            .collect()
    }

    pub(super) fn node(pid: u16, interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(format!("/dev/hidraw{interface}")),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: RAZER_VID,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: "Razer".to_string(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-3/input{interface}"),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    fn standard(pid: u16) -> (StandardDevice<FakePort>, Log) {
        let spec = spec_for(pid).unwrap();
        let (port, log) = FakePort::new();
        let info = DeviceInfo {
            id: "hid:test".to_string(),
            name: spec.name.to_string(),
            vendor: "Razer".to_string(),
            kind: spec.kind,
            location: String::new(),
            driver: "razer".to_string(),
            zones: spec.zone_infos(),
        };
        (StandardDevice::new(info, port, pid, spec, false), log)
    }

    #[test]
    fn tables_are_complete() {
        assert_eq!(DEVICES.len(), 199);
        assert_eq!(REGISTRATIONS.len(), 203);

        let count = |detector| {
            REGISTRATIONS
                .iter()
                .filter(|reg| reg.detector == detector)
                .count()
        };
        assert_eq!(count(Detector::Standard), 187);
        assert_eq!(count(Detector::Argb), 1);
        assert_eq!(count(Detector::Kraken), 6);
        assert_eq!(count(Detector::KrakenV3), 4);
        assert_eq!(count(Detector::KrakenV4), 4);
        assert_eq!(count(Detector::Hanbo), 1);

        // Every standard registration has a table entry whose rows fit a
        // report
        for reg in REGISTRATIONS
            .iter()
            .filter(|reg| reg.detector == Detector::Standard)
        {
            let spec = spec_for(reg.pid).unwrap_or_else(|| panic!("no entry for {}", reg.name));
            let row_bytes = spec.cols * 3;
            let limit = match spec.matrix {
                MatrixType::Standard => ARGS_LEN - 4,
                MatrixType::Extended => ARGS_LEN - 5,
                MatrixType::Linear => ARGS_LEN - 2,
                _ => ARGS_LEN,
            };
            assert!(row_bytes <= limit, "{} row too long", spec.name);
        }
    }

    #[test]
    fn matches_registrations_like_openrgb() {
        // Blackwidow V3: interface 3, usage page 0x0C usage 1
        let keyboard = node(BLACKWIDOW_V3_PID, 3, &[(0x000C, 0x0001)]);
        let reg = registration_for(&keyboard, Detector::Standard).unwrap();
        assert_eq!(reg.name, "Razer Blackwidow V3");
        let wrong_interface = node(BLACKWIDOW_V3_PID, 2, &[(0x000C, 1)]);
        assert!(registration_for(&wrong_interface, Detector::Standard).is_none());

        // `_PU`: any interface
        let dock = node(THUNDERBOLT_5_DOCK_CHROMA_PID, 4, &[(0x000C, 0x0001)]);
        assert!(registration_for(&dock, Detector::Standard).is_some());

        // `_I`: any usage
        let argb = node(CHROMA_ADDRESSABLE_RGB_CONTROLLER_PID, 0, &[]);
        assert!(registration_for(&argb, Detector::Argb).is_some());
        assert!(registration_for(&argb, Detector::Standard).is_none());

        // The last table entry wins for shared product ids
        assert_eq!(
            spec_for(KRAKEN_KITTY_BLACK_EDITION_PID).unwrap().name,
            "Razer Thunderbolt 4 Dock Chroma"
        );
    }

    #[test]
    fn builds_reports_with_checksums() {
        let proto = Proto::for_pid(BLACKWIDOW_V3_PID, 0x1F);
        let report = proto.custom_frame_extended(2, 0, 21, &[0xAA; 66]);

        assert_eq!(report.len(), 91);
        assert_eq!(&report[..9], &[0x00, 0x00, 0x1F, 0, 0, 0, 71, 0x0F, 0x03]);
        assert_eq!(&report[8 + 1..8 + 6], &[0x00, 0x00, 2, 0, 21]);
        assert_eq!(report[89], crc(&report));
        assert_ne!(report[89], 0);

        let custom = proto.mode_custom_extended();
        assert_eq!(&custom[6..12], &[0x0C, 0x0F, 0x02, 0x00, 0x00, 0x08]);
        let x = custom[3..89].iter().fold(0u8, |a, b| a ^ b);
        assert_eq!(custom[89], x);

        let leviathan = Proto::for_pid(LEVIATHAN_V2_PID, 0x1F);
        assert_eq!(leviathan.device_mode(3)[0], 0x07);

        let standard = proto.custom_frame_standard(1, 0, 1, &[1, 2, 3, 4, 5, 6]);
        assert_eq!(
            &standard[6..18],
            &[10, 0x03, 0x0B, 0xFF, 1, 0, 1, 1, 2, 3, 4, 5]
        );

        let linear = proto.custom_frame_linear(0, 1, &[9, 8, 7, 6, 5, 4]);
        assert_eq!(&linear[6..16], &[0x32, 0x03, 0x0C, 0, 1, 9, 8, 7, 6, 5]);

        assert_eq!(
            &proto.set_led_effect(1, 9)[8..12],
            &[0x02, 0x00, 0x01, 0x05]
        );
        // Every set command stores nothing
        assert_eq!(proto.brightness_extended(5, 255)[9], STORAGE_NO_SAVE);
        assert_eq!(proto.brightness_standard(5, 255)[9], STORAGE_NO_SAVE);
        assert_eq!(proto.mode_custom_standard()[10], STORAGE_NO_SAVE);
    }

    #[test]
    fn parses_paired_devices() {
        let proto = Proto::for_pid(MOUSE_DOCK_PRO_PID, 0x1F);
        let mut response = proto.response();
        response[1] = STATUS_SUCCESS;
        response[ARGS..ARGS + 10]
            .copy_from_slice(&[3, 1, 0x00, 0xAB, 0, 0xFF, 0xFF, 0, 0x00, 0xA4]);

        assert_eq!(parse_paired_pids(&response), vec![0x00AB, 0x00A4]);
        assert!(is_answer(&proto.get_wireless_connections(), &{
            let mut r = proto.response();
            r[1] = STATUS_SUCCESS;
            r[7] = 0x00;
            r[8] = COMMAND_GET_WIRELESS_CONNECTIONS;
            r
        }));
    }

    #[test]
    fn queries_paired_devices_through_the_port() {
        let (mut port, log) = FakePort::new();
        port.feature_answer = Some(|request| {
            let mut reply = request.to_vec();
            reply[1] = STATUS_SUCCESS;
            reply[ARGS] = 1;
            reply[ARGS + 1] = 1;
            reply[ARGS + 2] = 0x00;
            reply[ARGS + 3] = 0xAB;
            reply
        });
        let proto = Proto::for_pid(MOUSE_DOCK_PRO_PID, 0x1F);

        assert_eq!(query_paired_pids(&mut port, proto), vec![0x00AB]);
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0][8], 0xBF);

        // A device that rejects the query
        let (mut silent, _) = FakePort::new();
        assert!(query_paired_pids(&mut silent, proto).is_empty());
    }

    #[test]
    fn writes_an_extended_keyboard_frame() {
        let (mut device, log) = standard(BLACKWIDOW_V3_PID);
        let leds = device.info().led_count();
        assert_eq!(leds, 6 * 22);
        let mut colors = vec![Rgb::BLACK; leds];
        colors[22] = Rgb::new(1, 2, 3);
        device.set_colors(&colors).unwrap();

        let sent = sent_reports(&log);
        // brightness, six rows, custom mode
        assert_eq!(sent.len(), 8);
        assert_eq!(&sent[0][7..12], &[0x0F, 0x04, 0x00, LED_ID_BACKLIGHT, 255]);
        assert_eq!(&sent[2][7..9], &[0x0F, 0x03]);
        assert_eq!(&sent[2][11..14], &[1, 0, 21]);
        assert_eq!(&sent[2][14..17], &[1, 2, 3]);
        assert_eq!(&sent[7][7..11], &[0x0F, 0x02, 0x00, 0x00]);
        assert_eq!(sent[7][11], 0x08);

        assert!(device.set_colors(&colors[1..]).is_err());
    }

    #[test]
    fn writes_custom_matrix_devices() {
        let (mut device, log) = standard(DEATHADDER_CHROMA_PID);
        let colors = [Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)];
        device
            .set_colors(&colors[..device.info().led_count()])
            .unwrap();
        let sent = sent_reports(&log);
        // no brightness, two LED reports, two effect reports
        assert_eq!(sent.len(), 4);
        assert_eq!(
            &sent[0][7..14],
            &[0x03, 0x01, 0x00, LED_ID_SCROLL_WHEEL, 10, 20, 30]
        );
        assert_eq!(
            &sent[1][7..14],
            &[0x03, 0x01, 0x00, LED_ID_LOGO, 40, 50, 60]
        );
        assert_eq!(&sent[2][7..11], &[0x03, 0x02, 0x00, LED_ID_SCROLL_WHEEL]);

        let (mut orbweaver, log) = standard(ORBWEAVER_CHROMA_PID);
        let colors: Vec<Rgb> = (0..20).map(|i| Rgb::new(i, 0, 0)).collect();
        orbweaver.set_colors(&colors).unwrap();
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 1 + 4 + 1);
        // row 4: one key, a hole, four keys
        assert_eq!(&sent[4][8..13], &[0x0B, 0xFF, 4, 1, 6]);
        assert_eq!(&sent[4][13..16], &[15, 0, 0]);
        assert_eq!(&sent[4][16..19], &[0, 0, 0]);
        assert_eq!(&sent[4][19..22], &[16, 0, 0]);
    }

    #[test]
    fn switches_to_software_mode_once() {
        let (mut device, log) = standard(CHARGING_PAD_CHROMA_PID);
        let colors = vec![Rgb::WHITE; device.info().led_count()];
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        let modes = sent_reports(&log)
            .iter()
            .filter(|report| report[7] == 0x00 && report[8] == 0x04)
            .count();
        assert_eq!(modes, 1);
        assert_eq!(
            &sent_reports(&log)[0][7..11],
            &[0x00, 0x04, DEVICE_MODE_SOFTWARE, 0x00]
        );
    }

    #[test]
    fn writes_addressable_frames() {
        let spec = spec_for(CHROMA_ADDRESSABLE_RGB_CONTROLLER_PID).unwrap();
        let (control, control_log) = FakePort::new();
        let (frames, frame_log) = FakePort::new();
        let mut device = ArgbDevice {
            info: DeviceInfo {
                id: "hid:test".to_string(),
                name: "argb".to_string(),
                vendor: "Razer".to_string(),
                kind: spec.kind,
                location: String::new(),
                driver: "razer_argb".to_string(),
                zones: argb_zones(spec),
            },
            control,
            frames,
            proto: Proto::for_pid(spec.pid, spec.transaction_id),
            led_id: led_id_for(spec.pid),
        };
        assert_eq!(device.info().led_count(), 0);
        device.resize_zone(5, 2).unwrap();
        assert!(device.resize_zone(0, 81).is_err());
        device
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)])
            .unwrap();

        let frames = sent_reports(&frame_log);
        assert_eq!(frames.len(), 6);
        assert_eq!(frames[0].len(), 321);
        assert_eq!(&frames[0][..6], &[0, 0x04, 0, 0, 0, 79]);
        assert_eq!(&frames[5][..6], &[0, 0x84, 5, 5, 0, 79]);
        assert_eq!(&frames[5][6..12], &[1, 2, 3, 4, 5, 6]);

        let control = sent_reports(&control_log);
        assert_eq!(control.len(), 6);
        assert_eq!(&control[0][7..12], &[0x0F, 0x04, 0x00, 0x1A, 255]);
    }

    #[test]
    fn standard_mode_lists() {
        for reg in REGISTRATIONS
            .iter()
            .filter(|reg| reg.detector == Detector::Standard)
        {
            let modes = standard_modes(reg.pid, max_brightness_for(reg.pid));
            assert!(check_modes(&modes).is_empty(), "{}", reg.name);
        }
        assert!(check_modes(&argb_modes()).is_empty());

        let all = [
            "Direct",
            "Off",
            "Static",
            "Breathing",
            "Spectrum Cycle",
            "Wave",
        ];
        let (keyboard, _) = standard(BLACKWIDOW_V3_PID);
        assert_eq!(names(&keyboard.modes()), all);
        assert_eq!(names(&argb_modes()), all);

        // No hardware breathing on the Basilisk V3
        let (basilisk, _) = standard(BASILISK_V3_PID);
        assert_eq!(
            names(&basilisk.modes()),
            ["Direct", "Off", "Static", "Spectrum Cycle", "Wave"]
        );

        // Brightness up to 100, no wave
        let (deathadder, _) = standard(DEATHADDER_ESSENTIAL_V2_PID);
        let modes = deathadder.modes();
        assert_eq!(
            names(&modes),
            ["Direct", "Off", "Static", "Breathing", "Spectrum Cycle"]
        );
        assert_eq!(
            (modes[0].brightness_max, modes[0].defaults.brightness),
            (100, 100)
        );

        let breathing = &keyboard.modes()[3];
        assert_eq!(breathing.value, MODE_BREATHING);
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 2));
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(breathing.defaults.colors, [Rgb::BLACK]);
        assert_eq!(breathing.flags.bits(), (1 << 4) | (1 << 6) | (1 << 7));
        let wave = &keyboard.modes()[5];
        assert_eq!(wave.defaults.direction, Direction::Right);
        assert_eq!(wave.flags.bits(), (1 << 1) | (1 << 4));

        // A table entry without a matrix has no modes
        let (headset, _) = standard(KRAKEN_V3_PID);
        assert!(headset.modes().is_empty());
    }

    #[test]
    fn extended_matrix_mode_reports() {
        let (mut device, log) = standard(BLACKWIDOW_V3_PID);
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);

        let mut static_red = choice("Static");
        static_red.colors = Some(vec![red]);
        static_red.brightness = Some(128);
        apply(&mut device, &static_red);
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 2);
        assert_eq!(
            &sent[0][6..18],
            &[0x09, 0x0F, 0x02, 0x00, 0x05, 0x01, 0x00, 0x00, 0x01, 255, 0, 0]
        );
        assert_eq!(&sent[1][6..12], &[0x03, 0x0F, 0x04, 0x00, 0x05, 128]);

        let mut random = choice("Breathing");
        random.color_mode = Some(ColorMode::Random);
        apply(&mut device, &random);
        let mut two = choice("Breathing");
        two.colors = Some(vec![red, blue]);
        apply(&mut device, &two);
        let mut left = choice("Wave");
        left.direction = Some(Direction::Left);
        apply(&mut device, &left);
        apply(&mut device, &choice("Off"));
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 2 + 4 * 2);
        assert_eq!(&sent[2][6..12], &[0x06, 0x0F, 0x02, 0x00, 0x05, 0x02]);
        assert_eq!(sent[3][11], 255);
        assert_eq!(
            &sent[4][6..21],
            &[0x0C, 0x0F, 0x02, 0x00, 0x05, 0x02, 0x02, 0x00, 0x02, 255, 0, 0, 0, 0, 255]
        );
        assert_eq!(
            &sent[6][6..14],
            &[0x06, 0x0F, 0x02, 0x00, 0x05, 0x04, 0x02, 0x28]
        );
        assert_eq!(&sent[8][6..12], &[0x06, 0x0F, 0x02, 0x00, 0x05, 0x00]);
        // Off has no brightness: OpenRGB sends 255
        assert_eq!(&sent[9][7..12], &[0x0F, 0x04, 0x00, 0x05, 255]);
        for report in &sent {
            assert_eq!(report[89], report[3..89].iter().fold(0, |a, b| a ^ b));
            assert_eq!(
                report[2],
                spec_for(BLACKWIDOW_V3_PID).unwrap().transaction_id
            );
        }

        // Direct: brightness, six rows, custom frame effect
        let (mut device, log) = standard(BLACKWIDOW_V3_PID);
        let mut colors = vec![Rgb::BLACK; device.info().led_count()];
        colors[0] = Rgb::new(7, 8, 9);
        let mut direct = choice("Direct");
        direct.brightness = Some(100);
        apply_with(&mut device, &direct, &colors);
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 8);
        assert_eq!(&sent[0][7..12], &[0x0F, 0x04, 0x00, 0x05, 100]);
        assert_eq!(&sent[1][14..17], &[7, 8, 9]);
        assert_eq!(&sent[7][7..12], &[0x0F, 0x02, 0x00, 0x00, 0x08]);
    }

    #[test]
    fn standard_matrix_mode_reports() {
        let (mut device, log) = standard(BLACKWIDOW_CHROMA_PID);
        let mut breathing = choice("Breathing");
        breathing.colors = Some(vec![Rgb::new(1, 2, 3)]);
        breathing.brightness = Some(9);
        apply(&mut device, &breathing);
        apply(&mut device, &choice("Spectrum Cycle"));
        apply(&mut device, &choice("Wave"));
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 6);
        assert_eq!(&sent[0][6..14], &[0x08, 0x03, 0x0A, 0x03, 0x01, 1, 2, 3]);
        assert_eq!(&sent[1][6..12], &[0x03, 0x03, 0x03, 0x00, 0x05, 9]);
        assert_eq!(&sent[2][6..10], &[0x01, 0x03, 0x0A, 0x04]);
        assert_eq!(&sent[4][6..11], &[0x02, 0x03, 0x0A, 0x01, 0x01]);
        assert_eq!(sent[5][11], 255);

        // The Orbweaver takes standard reports
        let (mut orbweaver, log) = standard(ORBWEAVER_CHROMA_PID);
        let mut left = choice("Wave");
        left.direction = Some(Direction::Left);
        apply(&mut orbweaver, &left);
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 2);
        assert_eq!(&sent[0][6..11], &[0x02, 0x03, 0x0A, 0x01, 0x02]);
        assert_eq!(&sent[1][7..9], &[0x03, 0x03]);
    }

    #[test]
    fn custom_matrix_mode_reports() {
        let (mut device, log) = standard(DEATHADDER_CHROMA_PID);
        let mut static_color = choice("Static");
        static_color.colors = Some(vec![Rgb::new(4, 5, 6)]);
        apply(&mut device, &static_color);
        let sent = sent_reports(&log);
        // colour and effect per LED, no brightness report
        assert_eq!(sent.len(), 4);
        assert_eq!(
            &sent[0][7..14],
            &[0x03, 0x01, 0x00, LED_ID_SCROLL_WHEEL, 4, 5, 6]
        );
        assert_eq!(&sent[1][7..12], &[0x03, 0x02, 0x00, LED_ID_SCROLL_WHEEL, 0]);
        assert_eq!(&sent[2][7..14], &[0x03, 0x01, 0x00, LED_ID_LOGO, 4, 5, 6]);
        assert_eq!(&sent[3][7..12], &[0x03, 0x02, 0x00, LED_ID_LOGO, 0]);

        // Spectrum cycle: effect 4 only; random breathing: nothing
        apply(&mut device, &choice("Spectrum Cycle"));
        let mut random = choice("Breathing");
        random.color_mode = Some(ColorMode::Random);
        apply(&mut device, &random);
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 6);
        assert_eq!(&sent[4][7..12], &[0x03, 0x02, 0x00, LED_ID_SCROLL_WHEEL, 4]);
        assert_eq!(&sent[5][7..12], &[0x03, 0x02, 0x00, LED_ID_LOGO, 4]);
    }

    #[test]
    fn modes_switch_to_software_mode_first() {
        let (mut device, log) = standard(CHARGING_PAD_CHROMA_PID);
        apply(&mut device, &choice("Spectrum Cycle"));
        apply(&mut device, &choice("Spectrum Cycle"));
        let sent = sent_reports(&log);
        assert_eq!(sent.len(), 1 + 2 + 2);
        assert_eq!(&sent[0][7..11], &[0x00, 0x04, DEVICE_MODE_SOFTWARE, 0x00]);
        assert_eq!(&sent[1][7..12], &[0x0F, 0x02, 0x00, LED_ID_ZERO, 0x03]);
    }

    #[test]
    fn addressable_mode_reports() {
        let spec = spec_for(CHROMA_ADDRESSABLE_RGB_CONTROLLER_PID).unwrap();
        let (control, control_log) = FakePort::new();
        let (frames, frame_log) = FakePort::new();
        let mut device = ArgbDevice {
            info: DeviceInfo {
                id: "hid:test".to_string(),
                name: "argb".to_string(),
                vendor: "Razer".to_string(),
                kind: spec.kind,
                location: String::new(),
                driver: "razer_argb".to_string(),
                zones: argb_zones(spec),
            },
            control,
            frames,
            proto: Proto::for_pid(spec.pid, spec.transaction_id),
            led_id: led_id_for(spec.pid),
        };
        let mut static_color = choice("Static");
        static_color.colors = Some(vec![Rgb::new(1, 2, 3)]);
        static_color.brightness = Some(50);
        apply(&mut device, &static_color);
        let control = sent_reports(&control_log);
        assert_eq!(control.len(), 1 + 6);
        assert_eq!(
            &control[0][6..18],
            &[0x09, 0x0F, 0x02, 0x00, 0x05, 0x01, 0x00, 0x00, 0x01, 1, 2, 3]
        );
        assert_eq!(&control[1][7..12], &[0x0F, 0x04, 0x00, 0x1A, 50]);
        assert_eq!(&control[6][7..12], &[0x0F, 0x04, 0x00, 0x1F, 50]);
        assert!(sent_reports(&frame_log).is_empty());

        // Direct: six frames on interface 1, then the brightness
        device.resize_zone(0, 1).unwrap();
        let mut direct = choice("Direct");
        direct.brightness = Some(10);
        apply_with(&mut device, &direct, &[Rgb::new(9, 9, 9)]);
        let frames = sent_reports(&frame_log);
        assert_eq!(frames.len(), 6);
        assert_eq!(&frames[0][6..9], &[9, 9, 9]);
        let control = sent_reports(&control_log);
        assert_eq!(control.len(), 7 + 6);
        assert_eq!(control[12][11], 10);
    }

    fn clear(log: &Log) {
        log.lock().unwrap().clear();
    }

    #[test]
    fn standard_set_colors_after_mode_matches_a_fresh_device() {
        for pid in [
            BLACKWIDOW_V3_PID,
            BLACKWIDOW_CHROMA_PID,
            DEATHADDER_CHROMA_PID,
            ORBWEAVER_CHROMA_PID,
            BASILISK_V3_PID,
        ] {
            let (mut fresh, fresh_log) = standard(pid);
            let colors: Vec<Rgb> = (0..fresh.info().led_count())
                .map(|i| Rgb::new(i as u8, 20, 30))
                .collect();
            fresh.set_colors(&colors).unwrap();
            let expected = sent_reports(&fresh_log);
            assert!(!expected.is_empty());

            let (mut device, log) = standard(pid);
            let mode_names = names(&device.modes())
                .into_iter()
                .map(String::from)
                .collect::<Vec<_>>();

            for name in mode_names {
                // A dim effect, then the colours: the colour path switches
                // the device to its custom frame again at full brightness
                let mut dim = choice(&name);
                dim.brightness = Some(3);
                apply_with(&mut device, &dim, &colors);
                clear(&log);

                device.set_colors(&colors).unwrap();
                assert_eq!(sent_reports(&log), expected, "{pid:04x} {name}");
                clear(&log);
            }
        }
    }

    #[test]
    fn software_mode_devices_stay_in_software_mode_after_a_mode() {
        let (mut fresh, fresh_log) = standard(CHARGING_PAD_CHROMA_PID);
        let colors = vec![Rgb::new(1, 2, 3); fresh.info().led_count()];
        fresh.set_colors(&colors).unwrap();
        let expected = sent_reports(&fresh_log);

        let (mut device, log) = standard(CHARGING_PAD_CHROMA_PID);
        apply(&mut device, &choice("Spectrum Cycle"));
        clear(&log);
        device.set_colors(&colors).unwrap();

        // The mode already switched the pad to software mode
        assert_eq!(sent_reports(&log), expected[1..]);
        assert_eq!(
            &expected[0][7..11],
            &[0x00, 0x04, DEVICE_MODE_SOFTWARE, 0x00]
        );
    }

    #[test]
    fn addressable_set_colors_after_mode_sends_the_frames_and_full_brightness() {
        let spec = spec_for(CHROMA_ADDRESSABLE_RGB_CONTROLLER_PID).unwrap();
        let build = || {
            let (control, control_log) = FakePort::new();
            let (frames, frame_log) = FakePort::new();
            let mut device = ArgbDevice {
                info: DeviceInfo {
                    id: "hid:test".to_string(),
                    name: "argb".to_string(),
                    vendor: "Razer".to_string(),
                    kind: spec.kind,
                    location: String::new(),
                    driver: "razer_argb".to_string(),
                    zones: argb_zones(spec),
                },
                control,
                frames,
                proto: Proto::for_pid(spec.pid, spec.transaction_id),
                led_id: led_id_for(spec.pid),
            };
            device.resize_zone(0, 2).unwrap();
            (device, control_log, frame_log)
        };
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        let (mut fresh, fresh_control, fresh_frames) = build();
        fresh.set_colors(&colors).unwrap();
        let expected = (sent_reports(&fresh_control), sent_reports(&fresh_frames));

        let (mut device, control_log, frame_log) = build();
        let mode_names = names(&device.modes())
            .into_iter()
            .map(String::from)
            .collect::<Vec<_>>();

        for name in mode_names {
            let mut dim = choice(&name);
            dim.brightness = Some(3);
            apply_with(&mut device, &dim, &colors);
            clear(&control_log);
            clear(&frame_log);

            device.set_colors(&colors).unwrap();
            let sent = (sent_reports(&control_log), sent_reports(&frame_log));
            assert_eq!(sent, expected, "{name}");
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let receiver = node(MOUSE_DOCK_PRO_PID, 0, &[(0x0001, 0x0002)]);
        let nodes = vec![receiver.clone()];
        let controller = |name: &str| OpenRgbController {
            name: name.to_string(),
            vendor: "Razer".to_string(),
            description: "Razer Device".to_string(),
            version: String::new(),
            serial: String::new(),
            location: "HID: /dev/hidraw0".to_string(),
            device_type: 0,
            active_mode: None,
            modes: Vec::new(),
            zones: Vec::new(),
            colors: vec![Rgb::new(9, 9, 9)],
        };

        let dock_controller = controller("Razer Mouse Dock Pro");
        let dock = import_with(Detector::Standard, &dock_controller, &nodes).unwrap();
        assert_eq!(dock.id, receiver.stable_id());

        let paired_name = format!(
            "{} ({})",
            spec_for(BASILISK_V3_PRO_WIRELESS_PID).unwrap().name,
            spec_for(MOUSE_DOCK_PRO_PID).unwrap().name
        );
        let mouse = import_with(Detector::Standard, &controller(&paired_name), &nodes).unwrap();
        assert_eq!(
            mouse.id,
            format!(
                "{}#paired-{:04x}",
                receiver.stable_id(),
                BASILISK_V3_PRO_WIRELESS_PID
            )
        );

        assert!(import_with(Detector::Kraken, &dock_controller, &nodes).is_none());
    }
}
