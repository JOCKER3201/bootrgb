// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Roccat (and Turtle Beach branded Roccat) mice, keyboards, mouse mats
//! and headsets over USB HID.
//!
//! Ported from OpenRGB 1.1 `Controllers/RoccatController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `RoccatControllerDetect.cpp` and the Burst, Burst Pro Air, Elo, Horde
//! Aimo, Kone Aimo, Kone Pro, Kone Pro Air, Kone XP, Kova, Sense Aimo and
//! Vulcan keyboard controllers. The Vulcan family (Vulcan, Pyro, Magma and
//! the Turtle Beach Vulcan II models) lives in `roccat/vulcan.rs`, its LED
//! tables in `roccat/vulcan_layouts.rs`.
//!
//! Matching is OpenRGB's `REGISTER_HID_DETECTOR_IPU` / `_IP` list (28
//! registrations, [`REGISTRATIONS`]): vendor/product id, USB interface and
//! usage page, plus the usage where OpenRGB gives one.
//!
//! Detection is read-only:
//! - Vulcan family: two `GET_FEATURE` reads of the firmware info report
//!   (0x0F or 0x09) on the control interface for the firmware version
//!   (which decides the byte order of the frame length) and the layout,
//!   exactly OpenRGB's `InitDeviceInfo`.
//! - Sense Aimo: one `GET_FEATURE` read of the mode report 0x02 (OpenRGB
//!   `GetMode`), only to log the stored mode.
//!
//! Every write OpenRGB sends from its controller constructors (Burst, Kone
//! Pro, Kone Aimo: software-control switch; Elo: init sequence; Horde Aimo:
//! init packet) is moved to the first `set_colors` of a device, so
//! `bootrgb list` never writes. The Kova's init packet (feature `04 00 80`)
//! is never sent (no Kova device is created, see below).
//!
//! Colours always go through the volatile direct path:
//! - Burst Core/Pro, Kone Pro: switch `0E 06 01 01 00 FF` (feature), then
//!   feature report 0x0D `0B` + RGB per LED.
//! - Kone Aimo: `GET_FEATURE` report 0 (3 bytes), the same switch, then
//!   feature report 0x0D `2E` with 4 bytes per LED, then a 3-byte
//!   `GET_FEATURE` of report 0x0D, like OpenRGB.
//! - Kone XP: the same switch plus OpenRGB's ready poll (report 0x04),
//!   then feature report 0x0D `7A` with 6 bytes per LED.
//! - Kone Pro Air: output report `00 10 10 0B 00 09 64 64 64 0B` + RGB.
//! - Burst Pro Air: feature report 0x06 `01 4C 06 06` mode Direct (once),
//!   then `01 4C 06 14` with `index, FF, R, G, B` per LED.
//! - Sense Aimo: feature report 0x03 with RGBA per LED.
//! - Elo 7.1: OpenRGB's init sequence (once), then output report 0xFF
//!   `04 00 00 R G B`.
//! - Horde Aimo: feature `13 08 01` (once), then feature report 0x18 with
//!   six RGB triplets and a 16-bit additive checksum, then a 3-byte ready
//!   read.
//! - Vulcan family: the direct-mode switch (feature `15 00 01` or
//!   `0E 05 01 00 00`) and the ready poll (once), then 65-byte colour
//!   frames on the LED interface (see `vulcan.rs`).
//!
//! Lighting modes (`modes`/`set_mode`) are OpenRGB's, per model, with the
//! same names, values, flags, ranges and initial settings:
//! - Burst Core/Pro (6), Kone Pro (6): Direct plus five effects. An effect
//!   reads the stored profile (feature report 0x06), patches mode, speed,
//!   brightness and colours, writes it back with its checksum, waits 10 ms
//!   and hands the LEDs back to the firmware (`0E 06 01 00 00 FF`).
//! - Burst Pro Air (4): the mode report `01 4C 06 06` with speed and
//!   brightness, then the colour report (every mode uses per-LED colours).
//! - Kone Pro Air (8): settings request `90 00 04 00 18 25 51 32`, the
//!   settings answer (input report `90 .. 26`) written back as `10 50 14`
//!   (select profile), then the RGB report `10 50 0B 01` with the mode.
//! - Kone XP (9): select the active profile for reading (once), read the
//!   profile report 0x06 (0xAE bytes), write it back with mode, speed,
//!   brightness and the 20 LED colours, then hand back control.
//! - Sense Aimo (6): read the mode report 0x02 for the profile, write it
//!   with mode, speed, brightness and the two colours.
//! - Vulcan family (4): see `vulcan.rs`.
//! - Elo 7.1, Horde Aimo, Kone Aimo: Direct only.
//!
//! Every effect except the Burst Pro Air's is `AUTOMATIC_SAVE` in OpenRGB:
//! the profile/mode report it writes is the device's stored profile, so
//! the firmware keeps it. "Direct" always takes the volatile `set_colors`
//! path (OpenRGB's Kone XP, Sense Aimo and Vulcan "Direct" also rewrite the
//! profile; bootrgb does not). After an effect, the next `set_colors`
//! sends the software-control switch again (the Burst Pro Air's Direct
//! report, which is the switch there, also after a Direct with another
//! brightness; the Kone Pro Air's direct report carries the mode itself).
//! A new process starts unprepared, so its first `set_colors` always
//! takes control back from an effect a previous process left running.
//!
//! Known limitation, Sense Aimo: its direct report (feature 0x03) has no
//! software-control switch, and the only way OpenRGB ends a stored effect
//! is writing the stored mode report (0x02) with the Direct value, which
//! is a profile write bootrgb never does. After an effect, `set_colors`
//! therefore sends the direct report and relies on the firmware to show
//! it (untested on hardware); "Static" through `set_mode` is the sure way
//! to get colours back.
//!
//! Differences from OpenRGB, all on the safe side:
//! - `set_colors` and detection never write a profile or mode report
//!   (Kone XP report 0x06, Sense Aimo report 0x02, Vulcan report 0x0D/0x11,
//!   Burst/Kone Pro report 0x06, Kone Pro Air settings report 0x10 0x50,
//!   Kova report 0x06); only an explicitly chosen effect mode does. On the
//!   Kone XP, Sense Aimo and Vulcan family the direct colours therefore
//!   rely on the switch alone (untested on hardware). The Vulcan "Direct"
//!   brightness (OpenRGB sends it in the stored mode report) is listed but
//!   not sent.
//! - An effect that patches a stored profile (Burst, Kone Pro, Kone XP,
//!   Sense Aimo, Kone Pro Air) writes nothing when the profile cannot be
//!   read in full; OpenRGB then writes a zeroed or default profile. The
//!   Kone Pro reads report 0x06 (OpenRGB asks for report 0 and overwrites
//!   the id), and the Kone Pro Air waits at most
//!   [`KONE_PRO_AIR_SETTINGS_READS`] reports for the settings answer
//!   instead of forever.
//! - The Roccat Kova has no direct mode: its only colour path rewrites the
//!   onboard profile (report 0x06). It is recognised and logged, but no
//!   device is created, so its five OpenRGB modes (Static, Color Flow,
//!   Flashing, Breathing, Off) are not offered either.
//! - Vulcan: the control and LED interfaces must belong to the same USB
//!   device (same port path); OpenRGB pairs the first unused ones. When
//!   OpenRGB has no table for the layout the keyboard reports (it then
//!   shows zero LEDs), the first table of the model is used.
//! - Kone Aimo: every colour report starts with `0D 2E`; OpenRGB reuses its
//!   buffer after the read-back, which overwrites byte 1 with the answer.
//! - Horde Aimo: the read after a colour report uses report id 0x04 (the
//!   Roccat ready report); OpenRGB passes an uninitialised buffer.
//!
//! Windows/macOS-only code: none in this family.

mod vulcan;
mod vulcan_layouts;

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "roccat";
const VENDOR: &str = "Roccat";

pub const ROCCAT_VID: u16 = 0x1E7D;
pub const TURTLE_BEACH_VID: u16 = 0x10F5;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RoccatDriver)]
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

/// The hidraw operations the protocols need; a trait so tests can record
/// the traffic.
trait Io: Send {
    /// Output report; `data[0]` is the report id.
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    /// Feature report; `data[0]` is the report id.
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    /// Feature report read; `buffer[0]` holds the report id.
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
    /// Input report; 0 when nothing arrived within `timeout`.
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Io for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// Polls the Roccat ready report 0x04 until byte 1 reads 1, at most 100
/// times (OpenRGB `WaitUntilReady`). Returns whether the device reported
/// ready; a device that never does is still written to, like in OpenRGB.
fn wait_until_ready(io: &mut dyn Io, length: usize, interval: Duration) -> bool {
    let mut buffer = vec![0u8; length.max(2)];
    buffer[0] = READY_REPORT_ID;

    for attempt in 0..READY_ATTEMPTS {
        if attempt > 0 {
            thread::sleep(interval);
        }

        // Errors count as "not ready yet", like hidapi's ignored result
        if io.get_feature(&mut buffer).is_ok() && buffer[1] == 1 {
            return true;
        }

        buffer[0] = READY_REPORT_ID;
    }

    false
}

const READY_REPORT_ID: u8 = 0x04;
const READY_ATTEMPTS: usize = 100;

fn io_error(name: &str, what: &str, err: io::Error) -> Error {
    Error::io(format!("{what} on {name}"), err)
}

// ---------------------------------------------------------------------------
// Models and registrations
// ---------------------------------------------------------------------------

/// The OpenRGB controller class a registration creates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    BurstCore,
    BurstPro,
    BurstProAir,
    KoneAimo,
    KonePro,
    KoneProAir,
    KoneXp,
    Kova,
    SenseAimo,
    Elo,
    HordeAimo,
    /// Vulcan, Pyro, Magma and Turtle Beach Vulcan II keyboards.
    Vulcan,
}

/// One OpenRGB detector registration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registration {
    /// OpenRGB's device name, used as the product name.
    pub name: &'static str,
    pub vendor_id: u16,
    pub product_id: u16,
    pub interface: u8,
    pub usage_page: u16,
    /// `None` for `REGISTER_HID_DETECTOR_IP` (any usage on the page).
    pub usage: Option<u16>,
    pub model: Model,
}

impl Registration {
    pub fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(self.vendor_id, self.product_id)
            && node.interface_number == Some(self.interface)
            && match self.usage {
                Some(usage) => node.has_usage(self.usage_page, usage),
                None => node.has_usage_page(self.usage_page),
            }
    }
}

const fn ipu(
    name: &'static str,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: u16,
    model: Model,
) -> Registration {
    Registration {
        name,
        vendor_id: ROCCAT_VID,
        product_id,
        interface,
        usage_page,
        usage: Some(usage),
        model,
    }
}

const fn vulcan(
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    usage_page: u16,
) -> Registration {
    Registration {
        name,
        vendor_id,
        product_id,
        interface: 1,
        usage_page,
        usage: None,
        model: Model::Vulcan,
    }
}

pub use vulcan::pids as vulcan_pids;
use vulcan::pids::*;

pub const HORDE_AIMO_PID: u16 = 0x303E;
pub const BURST_CORE_PID: u16 = 0x2DE6;
pub const BURST_PRO_PID: u16 = 0x2DE1;
pub const BURST_PRO_AIR_PID: u16 = 0x2CA6;
pub const KONE_AIMO_PID: u16 = 0x2E27;
pub const KONE_AIMO_16K_PID: u16 = 0x2E2C;
pub const KONE_PRO_PID: u16 = 0x2C88;
pub const KONE_PRO_AIR_PID: u16 = 0x2C8E;
pub const KONE_PRO_AIR_WIRED_PID: u16 = 0x2C92;
pub const KONE_XP_PID: u16 = 0x2C8B;
pub const KOVA_PID: u16 = 0x2CEE;
pub const SENSE_AIMO_MID_PID: u16 = 0x343A;
pub const SENSE_AIMO_XXL_PID: u16 = 0x343B;
pub const ELO_PID: u16 = 0x3A34;

/// Every OpenRGB 1.1 Roccat registration, in OpenRGB's order.
pub const REGISTRATIONS: [Registration; 28] = [
    // Keyboards
    ipu(
        "Roccat Horde Aimo",
        HORDE_AIMO_PID,
        1,
        0x0B,
        0,
        Model::HordeAimo,
    ),
    vulcan("Roccat Magma", ROCCAT_VID, MAGMA, 0xFF01),
    vulcan("Roccat Magma Mini", ROCCAT_VID, MAGMA_MINI, 0xFF01),
    vulcan("Roccat Pyro", ROCCAT_VID, PYRO, 0xFF01),
    vulcan("Roccat Vulcan 100 Aimo", ROCCAT_VID, VULCAN_100_AIMO, 11),
    vulcan(
        "Roccat Vulcan 120-Series Aimo",
        ROCCAT_VID,
        VULCAN_120_AIMO,
        11,
    ),
    vulcan("Roccat Vulcan TKL", ROCCAT_VID, VULCAN_TKL, 11),
    vulcan("Roccat Vulcan Pro", ROCCAT_VID, VULCAN_PRO, 0xFF01),
    vulcan("Roccat Vulcan TKL Pro", ROCCAT_VID, VULCAN_TKL_PRO, 0xFF01),
    vulcan("Roccat Vulcan II", ROCCAT_VID, VULCAN_II, 0xFF01),
    vulcan("Roccat Vulcan II Max", ROCCAT_VID, VULCAN_II_MAX, 0xFF01),
    vulcan("Roccat Vulcan II Mini", ROCCAT_VID, VULCAN_II_MINI, 0xFF01),
    vulcan(
        "Turtle Beach Vulcan II",
        TURTLE_BEACH_VID,
        TB_VULCAN_II,
        0xFF01,
    ),
    vulcan(
        "Turtle Beach Vulcan II TKL",
        TURTLE_BEACH_VID,
        TB_VULCAN_II_TKL,
        11,
    ),
    vulcan(
        "Turtle Beach Vulcan II TKL Pro",
        TURTLE_BEACH_VID,
        TB_VULCAN_II_TKL_PRO,
        0x0001,
    ),
    // Mice
    ipu(
        "Roccat Burst Core",
        BURST_CORE_PID,
        3,
        0xFF01,
        1,
        Model::BurstCore,
    ),
    ipu(
        "Roccat Burst Pro",
        BURST_PRO_PID,
        3,
        0xFF01,
        1,
        Model::BurstPro,
    ),
    ipu(
        "Roccat Burst Pro Air",
        BURST_PRO_AIR_PID,
        0,
        0x01,
        2,
        Model::BurstProAir,
    ),
    ipu(
        "Roccat Kone Aimo",
        KONE_AIMO_PID,
        0,
        0x0B,
        0,
        Model::KoneAimo,
    ),
    ipu(
        "Roccat Kone Aimo 16K",
        KONE_AIMO_16K_PID,
        0,
        0x0B,
        0,
        Model::KoneAimo,
    ),
    ipu(
        "Roccat Kone Pro",
        KONE_PRO_PID,
        3,
        0xFF01,
        1,
        Model::KonePro,
    ),
    ipu(
        "Roccat Kone Pro Air",
        KONE_PRO_AIR_PID,
        2,
        0xFF00,
        1,
        Model::KoneProAir,
    ),
    ipu(
        "Roccat Kone Pro Air (Wired)",
        KONE_PRO_AIR_WIRED_PID,
        1,
        0xFF13,
        1,
        Model::KoneProAir,
    ),
    ipu("Roccat Kone XP", KONE_XP_PID, 3, 0xFF01, 1, Model::KoneXp),
    ipu("Roccat Kova", KOVA_PID, 0, 0x0B, 0, Model::Kova),
    // Mouse mats
    ipu(
        "Roccat Sense Aimo Mid",
        SENSE_AIMO_MID_PID,
        0,
        0xFF01,
        1,
        Model::SenseAimo,
    ),
    ipu(
        "Roccat Sense Aimo XXL",
        SENSE_AIMO_XXL_PID,
        0,
        0xFF01,
        1,
        Model::SenseAimo,
    ),
    // Headsets
    ipu("Roccat Elo 7.1", ELO_PID, 3, 0x0C, 1, Model::Elo),
];

/// The first registration a node matches.
pub fn registration_for(node: &HidDeviceInfo) -> Option<&'static Registration> {
    REGISTRATIONS
        .iter()
        .find(|registration| registration.matches(node))
}

// ---------------------------------------------------------------------------
// Packets of the simple (single-interface) devices
// ---------------------------------------------------------------------------

/// Software-control switch of the Burst, Kone Aimo, Kone Pro and Kone XP
/// (OpenRGB `SwitchControl(true)` / `EnableDirect(true)` / `SendInit`).
pub const SWITCH_TO_DIRECT: [u8; 6] = [0x0E, 0x06, 0x01, 0x01, 0x00, 0xFF];

/// Burst Core/Pro and Kone Pro direct report (OpenRGB `SendDirect`).
pub fn burst_direct_packet(colors: &[Rgb]) -> [u8; 11] {
    let mut packet = [0u8; 11];
    packet[0] = 0x0D;
    packet[1] = 0x0B;

    for (i, color) in colors.iter().take(3).enumerate() {
        packet[2 + 3 * i] = color.r;
        packet[3 + 3 * i] = color.g;
        packet[4 + 3 * i] = color.b;
    }

    packet
}

const BURST_PRO_AIR_REPORT_LEN: usize = 30;
const BURST_PRO_AIR_MODE_DIRECT: u8 = 0x01;
const BURST_PRO_AIR_BRIGHTNESS_MAX: u8 = 0xFF;

/// Burst Pro Air mode report (OpenRGB `SetModeValues`).
pub fn burst_pro_air_mode_packet(
    mode: u8,
    speed: u8,
    brightness: u8,
) -> [u8; BURST_PRO_AIR_REPORT_LEN] {
    let mut packet = [0u8; BURST_PRO_AIR_REPORT_LEN];
    packet[..5].copy_from_slice(&[0x06, 0x01, 0x4C, 0x06, 0x06]);
    packet[5] = mode;
    packet[6] = speed;
    packet[7] = brightness;
    packet[8] = 0x0F;
    packet
}

/// Burst Pro Air colour report (OpenRGB `SetColors`).
pub fn burst_pro_air_color_packet(colors: &[Rgb]) -> [u8; BURST_PRO_AIR_REPORT_LEN] {
    let mut packet = [0u8; BURST_PRO_AIR_REPORT_LEN];
    packet[..5].copy_from_slice(&[0x06, 0x01, 0x4C, 0x06, 0x14]);

    for (i, color) in colors.iter().take(4).enumerate() {
        packet[5 + 5 * i] = i as u8 + 1;
        packet[6 + 5 * i] = 0xFF;
        packet[7 + 5 * i] = color.r;
        packet[8 + 5 * i] = color.g;
        packet[9 + 5 * i] = color.b;
    }

    packet
}

const KONE_AIMO_PACKET_LEN: usize = 46;
const KONE_AIMO_LEDS: usize = 11;

/// Kone Aimo colour report: LED `i` is channel `i` (wheel, left strip
/// 1-4, right strip 5-8, lower left 9, lower right 10).
pub fn kone_aimo_packet(colors: &[Rgb]) -> [u8; KONE_AIMO_PACKET_LEN] {
    let mut packet = [0u8; KONE_AIMO_PACKET_LEN];
    packet[0] = 0x0D;
    packet[1] = 0x2E;

    for (channel, color) in colors.iter().take(KONE_AIMO_LEDS).enumerate() {
        packet[2 + 4 * channel] = color.r;
        packet[3 + 4 * channel] = color.g;
        packet[4 + 4 * channel] = color.b;
    }

    packet
}

const KONE_PRO_AIR_PACKET_LEN: usize = 16;
const KONE_PRO_AIR_MODE_DIRECT: u8 = 0x09;
const KONE_PRO_AIR_BRIGHTNESS_MAX: u8 = 0x64;
const KONE_PRO_AIR_SPEED_MAX: u8 = 0x0B;

/// Kone Pro Air direct output report (OpenRGB `SendRGB(true, ...)`).
pub fn kone_pro_air_direct_packet(colors: &[Rgb]) -> [u8; KONE_PRO_AIR_PACKET_LEN] {
    kone_pro_air_rgb_packet(
        true,
        colors,
        KONE_PRO_AIR_MODE_DIRECT,
        KONE_PRO_AIR_SPEED_MAX,
        KONE_PRO_AIR_BRIGHTNESS_MAX,
    )
}

/// Kone Pro Air RGB output report (OpenRGB `SendRGB`): `direct` for the
/// volatile direct colours, otherwise the stored mode.
pub fn kone_pro_air_rgb_packet(
    direct: bool,
    colors: &[Rgb],
    mode: u8,
    speed: u8,
    brightness: u8,
) -> [u8; KONE_PRO_AIR_PACKET_LEN] {
    let mut packet = [0u8; KONE_PRO_AIR_PACKET_LEN];
    packet[1] = 0x10;
    packet[2] = if direct { 0x10 } else { 0x50 };
    packet[3] = 0x0B;
    packet[4] = u8::from(!direct);
    packet[5] = mode;
    packet[6] = KONE_PRO_AIR_BRIGHTNESS_MAX;
    packet[7] = KONE_PRO_AIR_BRIGHTNESS_MAX;
    packet[8] = brightness;
    packet[9] = speed;

    for (i, color) in colors.iter().take(2).enumerate() {
        packet[10 + 3 * i] = color.r;
        packet[11 + 3 * i] = color.g;
        packet[12 + 3 * i] = color.b;
    }

    packet
}

/// Kone Pro Air settings request (OpenRGB `SetMode` step 1), output report.
pub const KONE_PRO_AIR_SETTINGS_REQUEST: [u8; 9] =
    [0x00, 0x90, 0x00, 0x04, 0x00, 0x18, 0x25, 0x51, 0x32];
const KONE_PRO_AIR_SETTINGS_ANSWER_LEN: usize = 42;
const KONE_PRO_AIR_SETTINGS_WRITE_LEN: usize = 25;
/// Most input reports read while waiting for the settings answer.
pub const KONE_PRO_AIR_SETTINGS_READS: usize = 32;
const KONE_PRO_AIR_SETTINGS_TIMEOUT: Duration = Duration::from_millis(1000);

/// Whether an input report is the settings answer OpenRGB waits for.
fn is_kone_pro_air_settings(report: &[u8]) -> bool {
    report.len() > 2 && report[0] == 0x90 && report[2] == 0x26
}

/// Kone Pro Air settings write that selects the profile (OpenRGB `SetMode`
/// step 2), built from the settings answer.
pub fn kone_pro_air_settings_packet(
    answer: &[u8; KONE_PRO_AIR_SETTINGS_ANSWER_LEN],
) -> [u8; KONE_PRO_AIR_SETTINGS_WRITE_LEN] {
    let mut packet = [0u8; KONE_PRO_AIR_SETTINGS_WRITE_LEN];
    packet[1] = 0x10;
    packet[2] = 0x50;
    packet[3] = 0x14;
    packet[5..24].copy_from_slice(&answer[10..29]);
    packet[24] = answer[41];
    packet
}

const KONE_XP_PACKET_LEN: usize = 0x7A;
const KONE_XP_LEDS: usize = 20;

/// Kone XP direct report (OpenRGB `SendDirect`).
pub fn kone_xp_packet(colors: &[Rgb]) -> [u8; KONE_XP_PACKET_LEN] {
    let mut packet = [0u8; KONE_XP_PACKET_LEN];
    packet[0] = 0x0D;
    packet[1] = 0x7A;

    for (i, color) in colors.iter().take(KONE_XP_LEDS).enumerate() {
        packet[2 + 6 * i] = color.r;
        packet[3 + 6 * i] = color.g;
        packet[4 + 6 * i] = color.b;
        packet[5 + 6 * i] = 0xFF;
        packet[6 + 6 * i] = 0xFF;
        packet[7 + 6 * i] = 0xFF;
    }

    packet
}

/// Sense Aimo direct report, RGBA per LED (OpenRGB `SendDirect`).
pub fn sense_aimo_packet(colors: &[Rgb]) -> [u8; 9] {
    let mut packet = [0u8; 9];
    packet[0] = 0x03;

    for (i, color) in colors.iter().take(2).enumerate() {
        packet[1 + 4 * i] = color.r;
        packet[2 + 4 * i] = color.g;
        packet[3 + 4 * i] = color.b;
        packet[4 + 4 * i] = 0xFF;
    }

    packet
}

const SENSE_AIMO_MODE_REPORT_LEN: usize = 19;

/// Name of a Sense Aimo / Kone XP / Vulcan mode value.
fn stored_mode_name(mode: u8) -> &'static str {
    match mode {
        0x00 => "Off",
        0x01 => "Static",
        0x03 => "Breathing",
        0x04 => "Heartbeat",
        0x09 => "Default",
        0x0A => "Rainbow",
        0x0B => "Direct",
        _ => "unknown",
    }
}

const ELO_REPORT_LEN: usize = 16;
const ELO_REPORT_ID: u8 = 0xFF;

/// Elo 7.1 direct output report (OpenRGB `SendDirect`).
pub fn elo_direct_packet(color: Rgb) -> [u8; ELO_REPORT_LEN] {
    let mut packet = [0u8; ELO_REPORT_LEN];
    packet[0] = ELO_REPORT_ID;
    packet[1] = 0x04;
    packet[4] = color.r;
    packet[5] = color.g;
    packet[6] = color.b;
    packet
}

/// The Elo 7.1 init sequence (OpenRGB `SendInit`), all output reports.
pub fn elo_init_packets() -> Vec<[u8; ELO_REPORT_LEN]> {
    let mut packet = [0u8; ELO_REPORT_LEN];
    packet[0] = ELO_REPORT_ID;
    let mut packets = Vec::with_capacity(5);

    packet[1] = 0x01;
    packets.push(packet);
    packet[1] = 0x02;
    packets.push(packet);
    packet[1] = 0x03;
    packet[3] = 0x01;
    packets.push(packet);
    packets.push(elo_direct_packet(Rgb::BLACK));

    let mut last = [0u8; ELO_REPORT_LEN];
    last[0] = ELO_REPORT_ID;
    last[1] = 0x01;
    packets.push(last);
    packets
}

const HORDE_AIMO_PACKET_LEN: usize = 24;
const HORDE_AIMO_LEDS: usize = 6;
const HORDE_AIMO_READ_LEN: usize = 3;

/// Horde Aimo init feature report (OpenRGB `InitialPacket`).
pub const HORDE_AIMO_INIT: [u8; 8] = [0x13, 0x08, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00];

/// Horde Aimo colour report with its additive checksum (OpenRGB
/// `SetColors`).
pub fn horde_aimo_packet(colors: &[Rgb]) -> [u8; HORDE_AIMO_PACKET_LEN] {
    let mut packet = [0u8; HORDE_AIMO_PACKET_LEN];
    packet[0] = 0x18;
    packet[1] = HORDE_AIMO_PACKET_LEN as u8;
    packet[2] = 0xFF;
    packet[3] = 0xFF;

    for (i, color) in colors.iter().take(HORDE_AIMO_LEDS).enumerate() {
        packet[4 + 3 * i] = color.r;
        packet[5 + 3 * i] = color.g;
        packet[6 + 3 * i] = color.b;
    }

    let sum = additive_checksum(&packet[..HORDE_AIMO_PACKET_LEN - 2]);
    packet[HORDE_AIMO_PACKET_LEN - 2..].copy_from_slice(&sum.to_le_bytes());
    packet
}

/// Sum of all bytes, modulo 2^16 (the Roccat report checksum).
pub fn additive_checksum(bytes: &[u8]) -> u16 {
    bytes
        .iter()
        .fold(0u16, |sum, &byte| sum.wrapping_add(u16::from(byte)))
}

/// Stores the additive checksum of all bytes but the last two in the last
/// two, little endian.
fn seal(packet: &mut [u8]) {
    let end = packet.len() - 2;
    let sum = additive_checksum(&packet[..end]);
    packet[end..].copy_from_slice(&sum.to_le_bytes());
}

// ---------------------------------------------------------------------------
// Mode packets
// ---------------------------------------------------------------------------

/// The stored-profile feature report of the Burst, Kone Pro and Kone XP.
const PROFILE_REPORT_ID: u8 = 0x06;
pub const BURST_PROFILE_LEN: usize = 63;
pub const KONE_PRO_PROFILE_LEN: usize = 69;
pub const KONE_XP_PROFILE_LEN: usize = 0xAE;

/// Hands the LEDs back to the firmware's stored mode (OpenRGB
/// `SwitchControl(false)` / `EnableDirect(false)`).
pub const SWITCH_TO_FIRMWARE: [u8; 6] = [0x0E, 0x06, 0x01, 0x00, 0x00, 0xFF];

/// What an effect mode writes into a stored profile.
#[derive(Clone, Copy, Debug)]
pub struct Effect<'a> {
    pub mode: u8,
    /// `None` when the mode has no speed (OpenRGB then sends 0xFF on the
    /// Burst and Kone Pro).
    pub speed: Option<u8>,
    pub brightness: u8,
    /// The mode's own colours when its colour mode is mode-specific.
    pub colors: Option<&'a [Rgb]>,
}

/// Burst Core/Pro profile write (OpenRGB `RoccatBurstController::SetMode`),
/// patched into the profile read before.
pub fn burst_profile_packet(stored: &[u8], effect: &Effect) -> [u8; BURST_PROFILE_LEN] {
    let mut packet = [0u8; BURST_PROFILE_LEN];
    let len = stored.len().min(BURST_PROFILE_LEN);
    packet[..len].copy_from_slice(&stored[..len]);
    packet[0] = PROFILE_REPORT_ID;
    packet[1] = 0x3F;
    packet[3] = 0x06;
    packet[4] = 0x06;
    packet[5] = 0x1F;
    packet[30] = effect.mode;
    packet[31] = effect.speed.unwrap_or(0xFF);
    packet[32] = effect.brightness;
    packet[34] = 0xFF;

    if let Some(colors) = effect.colors {
        packet[36] = 0x14;
        packet[37] = 0xFF;

        for (i, color) in colors.iter().take(2).enumerate() {
            packet[38 + 10 * i] = color.r;
            packet[39 + 10 * i] = color.g;
            packet[40 + 10 * i] = color.b;
        }
    }

    seal(&mut packet);
    packet
}

/// Kone Pro profile write (OpenRGB `RoccatKoneProController::SetMode`),
/// patched into the profile read before.
pub fn kone_pro_profile_packet(stored: &[u8], effect: &Effect) -> [u8; KONE_PRO_PROFILE_LEN] {
    let mut packet = [0u8; KONE_PRO_PROFILE_LEN];
    let len = stored.len().min(KONE_PRO_PROFILE_LEN);
    packet[..len].copy_from_slice(&stored[..len]);
    packet[0] = PROFILE_REPORT_ID;
    packet[1] = 0x45;
    packet[3] = 0x06;
    packet[4] = 0x06;
    packet[5] = 0x1F;
    packet[0x1E] = effect.mode;
    packet[0x1F] = effect.speed.unwrap_or(0xFF);
    packet[0x20] = effect.brightness;

    if let Some(colors) = effect.colors {
        for (i, color) in colors.iter().take(2).enumerate() {
            packet[0x24 + 5 * i] = 0x14;
            packet[0x25 + 5 * i] = 0xFF;
            packet[0x26 + 5 * i] = color.r;
            packet[0x27 + 5 * i] = color.g;
            packet[0x28 + 5 * i] = color.b;
        }
    }

    packet[0x2E] = 0x14;
    packet[0x2F] = 0xFF;
    seal(&mut packet);
    packet
}

/// Kone XP active-profile report (OpenRGB `GetActiveProfile`).
const KONE_XP_ACTIVE_PROFILE: (u8, usize) = (0x05, 4);

/// Kone XP "read this profile" request (OpenRGB `SetReadProfile`).
pub fn kone_xp_read_profile_packet(profile: u8) -> [u8; 4] {
    [0x04, profile, 0x80, 0xFF]
}

/// Kone XP profile write (OpenRGB `GetMode` + `SetMode`): the stored
/// profile with mode, speed, brightness and the 20 LED colours replaced,
/// the colour entries rebuilt as `14 FF R G B 64` and the custom-theme flag
/// cleared, like OpenRGB's struct round trip.
pub fn kone_xp_profile_packet(
    stored: &[u8; KONE_XP_PROFILE_LEN],
    mode: u8,
    speed: u8,
    brightness: u8,
    colors: &[Rgb],
) -> [u8; KONE_XP_PROFILE_LEN] {
    let mut packet = [0u8; KONE_XP_PROFILE_LEN];
    packet[0] = PROFILE_REPORT_ID;
    packet[1] = KONE_XP_PROFILE_LEN as u8;
    // Profile, unknown bytes, DPI flag, DPI table
    packet[0x02..=0x1A].copy_from_slice(&stored[0x02..=0x1A]);
    packet[0x1B] = u8::from(stored[0x1B] != 0);
    packet[0x1C] = stored[0x1C];
    packet[0x1D] = stored[0x1D];
    packet[0x1E] = mode;
    packet[0x1F] = speed;
    packet[0x20] = brightness;
    packet[0x21..=0x23].copy_from_slice(&stored[0x21..=0x23]);

    for i in 0..KONE_XP_LEDS {
        let color = colors.get(i).copied().unwrap_or(Rgb::BLACK);
        let entry = 0x24 + 6 * i;
        packet[entry..entry + 6].copy_from_slice(&[0x14, 0xFF, color.r, color.g, color.b, 0x64]);
    }

    packet[0x9C..=0xA2].copy_from_slice(&stored[0x9C..=0xA2]);
    packet[0xA3] = stored[0xA3] & !0x80;
    packet[0xA4..=0xAB].copy_from_slice(&stored[0xA4..=0xAB]);
    seal(&mut packet);
    packet
}

/// Sense Aimo mode report (OpenRGB `SetMode`): the same mode for both
/// LEDs, colours as RGBA.
pub fn sense_aimo_mode_packet(
    profile: u8,
    mode: u8,
    speed: u8,
    brightness: u8,
    colors: &[Rgb],
) -> [u8; SENSE_AIMO_MODE_REPORT_LEN] {
    let mut packet = [0u8; SENSE_AIMO_MODE_REPORT_LEN];
    packet[0] = 0x02;
    packet[1] = profile;

    for i in 0..2 {
        let color = colors.get(i).copied().unwrap_or(Rgb::BLACK);
        packet[2 + 8 * i..10 + 8 * i].copy_from_slice(&[
            mode, speed, brightness, 0x00, color.r, color.g, color.b, 0xFF,
        ]);
    }

    packet
}

// ---------------------------------------------------------------------------
// Mode lists (OpenRGB `RGBController_Roccat*` constructors)
// ---------------------------------------------------------------------------

const DIRECT: &str = "Direct";
const AUTO_SAVE: ModeFlags = ModeFlags::AUTOMATIC_SAVE;

/// Burst Core/Pro (`heartbeat` = "HeartBeat", speed starts at 1) and Kone
/// Pro ("Heartbeat", speed starts at 5). OpenRGB sizes the mode colours to
/// the LED count (all black) and lets neither more nor fewer be chosen.
fn profile_modes(leds: usize, heartbeat: &str, speed_default: u32) -> Vec<ModeInfo> {
    const SPEED_MIN: u32 = 0x01;
    const SPEED_MAX: u32 = 0x0B;
    let black = vec![Rgb::BLACK; leds];
    let effect = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_flags(AUTO_SAVE)
            .with_brightness(0x00, 0xFF, 0xFF)
    };
    let colored = |mode: ModeInfo| mode.with_mode_colors(leds, leds, &black);
    let timed = |mode: ModeInfo| mode.with_speed(SPEED_MIN, SPEED_MAX, speed_default);

    vec![
        ModeInfo::new(DIRECT, 0x00).with_per_led_colors(),
        colored(effect("Static", 0x01)),
        timed(effect("Rainbow", 0x0A)),
        timed(colored(effect(heartbeat, 0x04))),
        timed(colored(effect("Breathing", 0x03))),
        timed(colored(effect("Blinking", 0x02))),
    ]
}

fn burst_pro_air_modes() -> Vec<ModeInfo> {
    let mode = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_per_led_colors()
            .with_brightness(0x00, u32::from(BURST_PRO_AIR_BRIGHTNESS_MAX), 0xFF)
    };
    let timed = |name: &str, value: u32| mode(name, value).with_speed(0x00, 0x0B, 0x00);

    vec![
        mode(DIRECT, u32::from(BURST_PRO_AIR_MODE_DIRECT)),
        timed("Blink", 0x02),
        timed("Breathing", 0x03),
        timed("Wave", 0x04),
    ]
}

fn kone_pro_air_modes() -> Vec<ModeInfo> {
    let max = u32::from(KONE_PRO_AIR_BRIGHTNESS_MAX);
    let speed_max = u32::from(KONE_PRO_AIR_SPEED_MAX);
    let speed_mid = (speed_max - 1) / 2;
    let bright = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_flags(AUTO_SAVE)
            .with_brightness(0, max, max)
    };
    let effect = |name: &str, value: u32| {
        bright(name, value)
            .with_per_led_colors()
            .with_speed(1, speed_max, speed_mid)
    };

    vec![
        ModeInfo::new(DIRECT, u32::from(KONE_PRO_AIR_MODE_DIRECT)).with_per_led_colors(),
        ModeInfo::new("Off", 0x00).with_flags(AUTO_SAVE),
        bright("Static", 0x01).with_per_led_colors(),
        bright("Rainbow Wave", 0x06).with_speed(1, speed_max, speed_mid),
        effect("Heartbeat", 0x05),
        effect("Breathing", 0x02),
        effect("Flashing", 0x08),
        ModeInfo::new("Battery", 0x0A).with_flags(AUTO_SAVE),
    ]
}

const KONE_XP_MODE_DIRECT: u32 = 0x0B;

fn kone_xp_modes() -> Vec<ModeInfo> {
    let bright = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_flags(AUTO_SAVE)
            .with_brightness(0x00, 0xFF, 0xFF)
    };
    // Speed runs from 0x0B (slowest) to 0x01 (fastest)
    let effect = |name: &str, value: u32| {
        bright(name, value)
            .with_per_led_colors()
            .with_speed(0x0B, 0x01, 0x06)
    };

    vec![
        ModeInfo::new(DIRECT, KONE_XP_MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Off", 0x00).with_flags(AUTO_SAVE),
        bright("Static", 0x01).with_per_led_colors(),
        bright("Rainbow", 0x0A).with_speed(0x0B, 0x01, 0x06),
        effect("Blinking", 0x02),
        effect("Breathing", 0x03),
        effect("Heartbeat", 0x04),
        bright("Photon FX", 0x05),
        bright("Default", 0x09),
    ]
}

fn sense_aimo_modes() -> Vec<ModeInfo> {
    let bright = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_flags(AUTO_SAVE)
            .with_brightness(0x00, 0xFF, 0xFF)
    };
    // Speed runs from 0xFF (slowest) to 0x00 (fastest)
    let effect = |name: &str, value: u32| {
        bright(name, value)
            .with_per_led_colors()
            .with_speed(0xFF, 0x00, 0x07)
    };

    vec![
        ModeInfo::new(DIRECT, 0x0B).with_per_led_colors(),
        bright("Static", 0x01).with_per_led_colors(),
        bright("Rainbow", 0x0A).with_speed(0xFF, 0x00, 0x07),
        effect("Breathing", 0x03),
        effect("Heartbeat", 0x04),
        bright("Default", 0x09),
    ]
}

/// The modes of a single-interface model (Kova: none, no device exists).
fn simple_modes(model: Model) -> Vec<ModeInfo> {
    match model {
        Model::BurstCore => profile_modes(1, "HeartBeat", 0x01),
        Model::BurstPro => profile_modes(2, "HeartBeat", 0x01),
        Model::KonePro => profile_modes(2, "Heartbeat", 0x05),
        Model::BurstProAir => burst_pro_air_modes(),
        Model::KoneProAir => kone_pro_air_modes(),
        Model::KoneXp => kone_xp_modes(),
        Model::SenseAimo => sense_aimo_modes(),
        Model::Elo | Model::HordeAimo | Model::KoneAimo => {
            vec![ModeInfo::new(DIRECT, 0).with_per_led_colors()]
        }
        Model::Kova | Model::Vulcan => Vec::new(),
    }
}

/// A mode parameter as the protocol byte; settings are already inside the
/// mode's range, which never exceeds a byte here.
fn byte(value: u32) -> u8 {
    u8::try_from(value).unwrap_or(u8::MAX)
}

// ---------------------------------------------------------------------------
// Device layouts
// ---------------------------------------------------------------------------

/// Kind and zones of a single-interface model; LED names as in OpenRGB.
fn simple_layout(model: Model) -> (DeviceKind, Vec<(&'static str, &'static [&'static str])>) {
    match model {
        Model::BurstCore => (DeviceKind::Mouse, vec![("Mouse", &["Scroll Wheel"])]),
        Model::BurstPro => (
            DeviceKind::Mouse,
            vec![("Mouse", &["Scroll Wheel", "Logo"])],
        ),
        Model::BurstProAir => (
            DeviceKind::Mouse,
            vec![(
                "Mouse",
                &["Scroll Wheel", "Logo", "Left button", "Right button"],
            )],
        ),
        Model::KoneAimo => (
            DeviceKind::Mouse,
            vec![
                ("Scroll Wheel", &["Wheel LED"]),
                (
                    "Strip left",
                    &[
                        "Strip left LED 1",
                        "Strip left LED 2",
                        "Strip left LED 3",
                        "Strip left LED 4",
                    ],
                ),
                (
                    "Strip right",
                    &[
                        "Strip right LED 1",
                        "Strip right LED 2",
                        "Strip right LED 3",
                        "Strip right LED 4",
                    ],
                ),
                ("Lower left", &["Lower left LED"]),
                ("Lower right", &["Lower right LED"]),
            ],
        ),
        Model::KonePro | Model::KoneProAir => (
            DeviceKind::Mouse,
            vec![("Mouse", &["Left Button", "Right Button"])],
        ),
        Model::KoneXp => (
            DeviceKind::Mouse,
            vec![
                ("Left", &KONE_XP_LEFT),
                ("Right", &KONE_XP_RIGHT),
                ("Scrollwheel", &["Scrollwheel LED"]),
                ("DPI button", &["DPI button LED"]),
            ],
        ),
        Model::Kova => (
            DeviceKind::Mouse,
            vec![("Mouse", &["Wheel LED", "Stripe LED"])],
        ),
        Model::SenseAimo => (
            DeviceKind::Other,
            vec![("Mousepad", &["Mousepad left led", "Mousepad right led"])],
        ),
        Model::Elo => (DeviceKind::Headset, vec![("Headset", &["Headset"])]),
        Model::HordeAimo => (
            DeviceKind::Keyboard,
            vec![(
                "Keyboard",
                &["LED 1", "LED 2", "LED 3", "LED 4", "LED 5", "LED 6"],
            )],
        ),
        Model::Vulcan => (DeviceKind::Keyboard, Vec::new()),
    }
}

const KONE_XP_LEFT: [&str; 9] = [
    "Left LED 1",
    "Left LED 2",
    "Left LED 3",
    "Left LED 4",
    "Left LED 5",
    "Left LED 6",
    "Left LED 7",
    "Left LED 8",
    "Left LED 9",
];

const KONE_XP_RIGHT: [&str; 9] = [
    "Right LED 1",
    "Right LED 2",
    "Right LED 3",
    "Right LED 4",
    "Right LED 5",
    "Right LED 6",
    "Right LED 7",
    "Right LED 8",
    "Right LED 9",
];

/// LED names of a single-interface model, in colour order (the core has
/// no per-LED names yet).
pub fn led_names(model: Model) -> Vec<&'static str> {
    simple_layout(model)
        .1
        .into_iter()
        .flat_map(|(_, leds)| leds.iter().copied())
        .collect()
}

fn simple_info(node: &HidDeviceInfo, registration: &Registration) -> DeviceInfo {
    let (kind, zones) = simple_layout(registration.model);

    DeviceInfo {
        id: node.stable_id(),
        name: registration.name.to_string(),
        vendor: VENDOR.to_string(),
        kind,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: zones
            .into_iter()
            .map(|(name, leds)| ZoneInfo::fixed(name, leds.len()))
            .collect(),
    }
}

// ---------------------------------------------------------------------------
// Single-interface device
// ---------------------------------------------------------------------------

struct SimpleDevice {
    info: DeviceInfo,
    model: Model,
    io: Box<dyn Io>,
    /// The direct-colour preparation (OpenRGB's constructor writes) has
    /// been sent and no effect mode has been chosen since.
    prepared: bool,
    /// Kone XP: the active profile has been selected for reading (OpenRGB
    /// does it in its constructor).
    profile_selected: bool,
    /// The modes, built once from the model.
    modes: Vec<ModeInfo>,
}

impl SimpleDevice {
    fn new(info: DeviceInfo, model: Model, io: Box<dyn Io>) -> SimpleDevice {
        SimpleDevice {
            info,
            model,
            io,
            prepared: false,
            profile_selected: false,
            modes: simple_modes(model),
        }
    }

    fn send_feature(&mut self, data: &[u8], what: &str) -> Result<(), Error> {
        self.io
            .send_feature(data)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, what, err))
    }

    fn write(&mut self, data: &[u8], what: &str) -> Result<(), Error> {
        self.io
            .write(data)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, what, err))
    }

    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() == expected {
            Ok(())
        } else {
            Err(Error::config(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )))
        }
    }

    /// Reads feature report `id` in full; a short or failed read is an
    /// error, so no profile is ever written from a partial copy.
    fn read_feature(&mut self, id: u8, length: usize) -> Result<Vec<u8>, Error> {
        let mut buffer = vec![0u8; length];
        buffer[0] = id;
        let read = self
            .io
            .get_feature(&mut buffer)
            .map_err(|err| io_error(&self.info.name, "reading the stored profile", err))?;

        if read < length {
            return Err(Error::protocol(format!(
                "{}: stored profile report 0x{id:02x} returned {read} of {length} bytes; \
                 nothing written",
                self.info.name
            )));
        }

        Ok(buffer)
    }

    /// Burst and Kone Pro: profile write, 10 ms, firmware control.
    fn send_profile_and_release(&mut self, packet: &[u8]) -> Result<(), Error> {
        self.send_feature(packet, "writing the stored profile")?;
        thread::sleep(Duration::from_millis(10));
        self.prepared = false;
        self.send_feature(&SWITCH_TO_FIRMWARE, "handing control to the firmware")
    }

    /// OpenRGB `DeviceUpdateMode` (`SetModeValues`) and, as every mode has
    /// per-LED colours, `DeviceUpdateLEDs` (`SetColors`).
    fn set_burst_pro_air_mode(
        &mut self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        self.check_colors(colors)?;
        let packet = burst_pro_air_mode_packet(
            byte(mode.value),
            byte(settings.speed),
            byte(settings.brightness),
        );
        self.send_feature(&packet, "selecting the mode")?;
        // `set_colors` relies on the Direct report of `prepare` (speed 0,
        // full brightness): any other mode, and Direct with another speed
        // or brightness, has to be switched back first.
        self.prepared = packet
            == burst_pro_air_mode_packet(
                BURST_PRO_AIR_MODE_DIRECT,
                0,
                BURST_PRO_AIR_BRIGHTNESS_MAX,
            );
        self.send_feature(&burst_pro_air_color_packet(colors), "sending colours")
    }

    /// OpenRGB `SetMode`: settings request, settings answer written back
    /// (profile select), then the RGB report with the mode.
    fn set_kone_pro_air_mode(
        &mut self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        self.write(&KONE_PRO_AIR_SETTINGS_REQUEST, "requesting the settings")?;

        let mut answer = [0u8; KONE_PRO_AIR_SETTINGS_ANSWER_LEN];
        let mut found = false;

        for _ in 0..KONE_PRO_AIR_SETTINGS_READS {
            answer.fill(0);
            let read = self
                .io
                .read(&mut answer, KONE_PRO_AIR_SETTINGS_TIMEOUT)
                .map_err(|err| io_error(&self.info.name, "reading the settings", err))?;

            if read == 0 {
                break;
            }

            if is_kone_pro_air_settings(&answer) {
                found = true;
                break;
            }
        }

        if !found {
            return Err(Error::protocol(format!(
                "{}: no settings answer; nothing written",
                self.info.name
            )));
        }

        let speed = if mode.has_speed() {
            byte(settings.speed)
        } else {
            KONE_PRO_AIR_SPEED_MAX
        };
        let brightness = if mode.has_brightness() {
            byte(settings.brightness)
        } else {
            KONE_PRO_AIR_BRIGHTNESS_MAX
        };

        self.write(
            &kone_pro_air_settings_packet(&answer),
            "selecting the profile",
        )?;
        self.write(
            &kone_pro_air_rgb_packet(false, colors, byte(mode.value), speed, brightness),
            "writing the stored mode",
        )
    }

    /// OpenRGB's constructor profile selection (once), then
    /// `DeviceUpdateMode`: read the profile, write it with the mode, wait,
    /// hand control to the firmware, wait.
    fn set_kone_xp_mode(
        &mut self,
        effect: &Effect,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        const INTERVAL: Duration = Duration::from_millis(200);

        if !self.profile_selected {
            let (id, length) = KONE_XP_ACTIVE_PROFILE;
            let mut buffer = vec![0u8; length];
            buffer[0] = id;
            // OpenRGB falls back to profile 0 when the read fails
            let profile = match self.io.get_feature(&mut buffer) {
                Ok(_) => buffer[2],
                Err(_) => 0,
            };
            self.send_feature(
                &kone_xp_read_profile_packet(profile),
                "selecting the profile to read",
            )?;
            wait_until_ready(self.io.as_mut(), 4, INTERVAL);
            self.profile_selected = true;
        }

        let stored = self.read_feature(PROFILE_REPORT_ID, KONE_XP_PROFILE_LEN)?;
        let mut profile = [0u8; KONE_XP_PROFILE_LEN];
        profile.copy_from_slice(&stored);
        let packet = kone_xp_profile_packet(
            &profile,
            effect.mode,
            byte(settings.speed),
            effect.brightness,
            colors,
        );

        self.send_feature(&packet, "writing the stored profile")?;
        wait_until_ready(self.io.as_mut(), 4, INTERVAL);
        self.prepared = false;
        self.send_feature(&SWITCH_TO_FIRMWARE, "handing control to the firmware")?;
        wait_until_ready(self.io.as_mut(), 4, INTERVAL);
        Ok(())
    }

    /// OpenRGB's constructor writes, sent before the first colours.
    fn prepare(&mut self) -> Result<(), Error> {
        match self.model {
            Model::BurstCore | Model::BurstPro | Model::KonePro => {
                self.send_feature(&SWITCH_TO_DIRECT, "switching to direct mode")?;
            }
            Model::KoneAimo => {
                // SendInit: a read of report 0, then the switch
                let mut buffer = [0u8; 3];
                let _ = self.io.get_feature(&mut buffer);
                self.send_feature(&SWITCH_TO_DIRECT, "switching to direct mode")?;
            }
            Model::KoneXp => {
                self.send_feature(&SWITCH_TO_DIRECT, "switching to direct mode")?;
                wait_until_ready(self.io.as_mut(), 4, Duration::from_millis(200));
            }
            Model::BurstProAir => {
                let packet = burst_pro_air_mode_packet(
                    BURST_PRO_AIR_MODE_DIRECT,
                    0,
                    BURST_PRO_AIR_BRIGHTNESS_MAX,
                );
                self.send_feature(&packet, "selecting direct mode")?;
            }
            Model::Elo => {
                for packet in elo_init_packets() {
                    self.write(&packet, "initialising")?;
                }
            }
            Model::HordeAimo => self.send_feature(&HORDE_AIMO_INIT, "initialising")?,
            Model::KoneProAir | Model::SenseAimo | Model::Kova | Model::Vulcan => {}
        }

        self.prepared = true;
        Ok(())
    }
}

impl Device for SimpleDevice {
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

        if !self.prepared {
            self.prepare()?;
        }

        const WHAT: &str = "sending colours";

        match self.model {
            Model::BurstCore | Model::BurstPro | Model::KonePro => {
                self.send_feature(&burst_direct_packet(colors), WHAT)
            }
            Model::BurstProAir => self.send_feature(&burst_pro_air_color_packet(colors), WHAT),
            Model::KoneAimo => {
                self.send_feature(&kone_aimo_packet(colors), WHAT)?;
                let mut answer = [0u8; 3];
                answer[0] = 0x0D;
                let _ = self.io.get_feature(&mut answer);
                Ok(())
            }
            Model::KoneProAir => self.write(&kone_pro_air_direct_packet(colors), WHAT),
            Model::KoneXp => self.send_feature(&kone_xp_packet(colors), WHAT),
            Model::SenseAimo => self.send_feature(&sense_aimo_packet(colors), WHAT),
            Model::Elo => self.write(&elo_direct_packet(colors[0]), WHAT),
            Model::HordeAimo => {
                self.send_feature(&horde_aimo_packet(colors), WHAT)?;
                let mut answer = [0u8; HORDE_AIMO_READ_LEN];
                answer[0] = READY_REPORT_ID;
                let _ = self.io.get_feature(&mut answer);
                Ok(())
            }
            Model::Kova | Model::Vulcan => Err(Error::unsupported(format!(
                "{} has no direct colour path",
                self.info.name
            ))),
        }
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
        let mode =
            self.modes.get(index).cloned().ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;

        if self.model == Model::BurstProAir {
            return self.set_burst_pro_air_mode(&mode, settings, colors);
        }

        if mode.name == DIRECT {
            return self.set_colors(colors);
        }

        // Every remaining effect takes the LED colours (per-LED modes) or
        // sends them along like OpenRGB does; check them before any write.
        self.check_colors(colors)?;
        let effect = Effect {
            mode: byte(mode.value),
            speed: mode.has_speed().then_some(byte(settings.speed)),
            brightness: byte(settings.brightness),
            colors: (settings.color_mode == ColorMode::ModeSpecific)
                .then_some(settings.colors.as_slice()),
        };

        match self.model {
            Model::BurstCore | Model::BurstPro => {
                let stored = self.read_feature(PROFILE_REPORT_ID, BURST_PROFILE_LEN)?;
                let packet = burst_profile_packet(&stored, &effect);
                self.send_profile_and_release(&packet)
            }
            Model::KonePro => {
                let stored = self.read_feature(PROFILE_REPORT_ID, KONE_PRO_PROFILE_LEN)?;
                let packet = kone_pro_profile_packet(&stored, &effect);
                self.send_profile_and_release(&packet)
            }
            Model::KoneProAir => self.set_kone_pro_air_mode(&mode, settings, colors),
            Model::KoneXp => self.set_kone_xp_mode(&effect, settings, colors),
            Model::SenseAimo => {
                let stored = self.read_feature(0x02, SENSE_AIMO_MODE_REPORT_LEN)?;
                let packet = sense_aimo_mode_packet(
                    stored[1],
                    effect.mode,
                    byte(settings.speed),
                    effect.brightness,
                    colors,
                );
                self.send_feature(&packet, "writing the stored mode")
            }
            _ => Err(Error::unsupported(format!(
                "{} has no mode {}",
                self.info.name, mode.name
            ))),
        }
    }
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

struct RoccatDriver;

impl Driver for RoccatDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let all: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in &all {
            let Some(registration) = registration_for(node) else {
                continue;
            };
            let id = node.stable_id();

            // One device can expose the matching collection more than once
            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            match registration.model {
                Model::Kova => {
                    ctx.log(format!(
                        "{path}: {} found; its only colour path rewrites the onboard profile, \
                         which bootrgb never does",
                        registration.name
                    ));
                    found_ids.insert(id);
                }
                Model::Vulcan => {
                    if let Some(device) = vulcan::detect(ctx, registration, node, &all) {
                        found_ids.insert(id);
                        devices.push(device);
                    }
                }
                model => {
                    if !ctx.claim(path.clone()) {
                        continue;
                    }

                    let mut io = match node.open() {
                        Ok(io) => io,
                        Err(err) => {
                            ctx.log(format!("cannot open {path}: {err}"));
                            continue;
                        }
                    };

                    if model == Model::SenseAimo {
                        log_sense_aimo_mode(ctx, &path, &mut io);
                    }

                    let info = simple_info(node, registration);
                    ctx.log(format!("{path}: {}", info.name));
                    found_ids.insert(id);
                    devices.push(Box::new(SimpleDevice::new(info, model, Box::new(io))));
                }
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Reads the stored Sense Aimo mode (OpenRGB `GetMode`, read-only) and
/// says when the direct report may not show.
fn log_sense_aimo_mode(ctx: &mut DetectContext, path: &str, io: &mut dyn Io) {
    let mut buffer = [0u8; SENSE_AIMO_MODE_REPORT_LEN];
    buffer[0] = 0x02;

    if io.get_feature(&mut buffer).is_ok() && buffer[2] != 0x0B {
        ctx.log(format!(
            "{path}: stored mode is 0x{:02x} ({}); bootrgb never writes the profile, so the \
             direct colours may need Direct selected once in OpenRGB or Swarm",
            buffer[2],
            stored_mode_name(buffer[2])
        ));
    }
}

/// Maps an OpenRGB Roccat controller to the id `detect()` builds for the
/// node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let registration = REGISTRATIONS
        .iter()
        .find(|registration| registration.name == controller.name)?;

    if registration.model == Model::Kova {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && registration.matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        registration.name,
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ModeChoice};
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    /// What a fake node saw: `(kind, bytes)` with kind `w` (write), `s`
    /// (send feature), `g` (get feature).
    pub(super) type Log = Arc<Mutex<Vec<(char, Vec<u8>)>>>;

    /// A fake hidraw node that records traffic and reports "ready".
    pub(super) struct FakeIo {
        pub log: Log,
        /// Feature reads answered with these bytes, by report id.
        pub features: Vec<(u8, Vec<u8>)>,
        /// Input reports `read` returns in turn; then nothing arrives.
        pub inputs: VecDeque<Vec<u8>>,
    }

    impl FakeIo {
        pub fn new(log: Log) -> FakeIo {
            FakeIo {
                log,
                features: Vec::new(),
                inputs: VecDeque::new(),
            }
        }
    }

    impl Io for FakeIo {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(('w', data.to_vec()));
            Ok(data.len())
        }

        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(('s', data.to_vec()));
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(('g', buffer.to_vec()));

            if let Some((_, answer)) = self.features.iter().find(|(id, _)| *id == buffer[0]) {
                let len = answer.len().min(buffer.len());
                buffer[..len].copy_from_slice(&answer[..len]);
                return Ok(len);
            }

            if buffer[0] == READY_REPORT_ID && buffer.len() > 1 {
                buffer[1] = 1;
            }

            Ok(buffer.len())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            let Some(report) = self.inputs.pop_front() else {
                return Ok(0);
            };
            let len = report.len().min(buffer.len());
            buffer[..len].copy_from_slice(&report[..len]);
            Ok(len)
        }
    }

    pub(super) fn node(vid: u16, pid: u16, interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(format!("/dev/hidraw{interface}")),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:00:14.0-3/input{interface}"),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    fn device(model: Model) -> (SimpleDevice, Log) {
        device_with(model, FakeIo::new)
    }

    /// A device whose fake node `io` builds from the shared log.
    fn device_with(model: Model, io: impl FnOnce(Log) -> FakeIo) -> (SimpleDevice, Log) {
        let registration = REGISTRATIONS
            .iter()
            .find(|registration| registration.model == model)
            .unwrap();
        let log: Log = Arc::default();
        let node = node(
            ROCCAT_VID,
            registration.product_id,
            registration.interface,
            &[],
        );
        let info = simple_info(&node, registration);
        let io = io(log.clone());
        (SimpleDevice::new(info, model, Box::new(io)), log)
    }

    #[test]
    fn registration_table_matches_openrgb() {
        assert_eq!(REGISTRATIONS.len(), 28);

        let names: HashSet<&str> = REGISTRATIONS.iter().map(|r| r.name).collect();
        assert_eq!(names.len(), REGISTRATIONS.len());

        let vulcans = REGISTRATIONS
            .iter()
            .filter(|r| r.model == Model::Vulcan)
            .count();
        assert_eq!(vulcans, 14);

        let kone_xp = node(ROCCAT_VID, KONE_XP_PID, 3, &[(0xFF01, 1)]);
        assert_eq!(registration_for(&kone_xp).unwrap().name, "Roccat Kone XP");

        // Wrong interface or usage: no match
        assert!(registration_for(&node(ROCCAT_VID, KONE_XP_PID, 2, &[(0xFF01, 1)])).is_none());
        assert!(registration_for(&node(ROCCAT_VID, KONE_XP_PID, 3, &[(0xFF01, 2)])).is_none());

        // _IP registrations take any usage on the page
        let tkl = node(TURTLE_BEACH_VID, TB_VULCAN_II_TKL, 1, &[(0x000B, 7)]);
        assert_eq!(
            registration_for(&tkl).unwrap().name,
            "Turtle Beach Vulcan II TKL"
        );
    }

    #[test]
    fn zone_layouts() {
        for registration in &REGISTRATIONS {
            if registration.model == Model::Vulcan {
                continue;
            }

            let node = node(ROCCAT_VID, registration.product_id, 0, &[]);
            let info = simple_info(&node, registration);
            let expected = match registration.model {
                Model::BurstCore | Model::Elo => 1,
                Model::BurstPro | Model::KonePro | Model::KoneProAir => 2,
                Model::Kova | Model::SenseAimo => 2,
                Model::BurstProAir => 4,
                Model::HordeAimo => 6,
                Model::KoneAimo => 11,
                Model::KoneXp => 20,
                Model::Vulcan => unreachable!(),
            };
            assert_eq!(info.led_count(), expected, "{}", registration.name);
            assert_eq!(led_names(registration.model).len(), expected);
        }
    }

    #[test]
    fn burst_and_kone_pro_packets() {
        let packet = burst_direct_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(packet, [0x0D, 0x0B, 1, 2, 3, 4, 5, 6, 0, 0, 0]);

        let (mut dev, log) = device(Model::KonePro);
        dev.set_colors(&[Rgb::new(0xFF, 0, 0), Rgb::new(0, 0, 0xFF)])
            .unwrap();
        dev.set_colors(&[Rgb::new(0, 0xFF, 0), Rgb::new(0, 0, 0)])
            .unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.len(), 3, "switch only once");
        assert_eq!(log[0], ('s', SWITCH_TO_DIRECT.to_vec()));
        assert_eq!(log[1].1[..8], [0x0D, 0x0B, 0xFF, 0, 0, 0, 0, 0xFF]);
        assert_eq!(log[2].1[..5], [0x0D, 0x0B, 0, 0xFF, 0]);
    }

    #[test]
    fn burst_pro_air_packets() {
        let mode = burst_pro_air_mode_packet(1, 0, 0xFF);
        assert_eq!(
            mode[..9],
            [0x06, 0x01, 0x4C, 0x06, 0x06, 0x01, 0x00, 0xFF, 0x0F]
        );
        assert!(mode[9..].iter().all(|&b| b == 0));

        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let packet = burst_pro_air_color_packet(&colors);
        assert_eq!(
            packet[..10],
            [0x06, 0x01, 0x4C, 0x06, 0x14, 1, 0xFF, 1, 2, 3]
        );
        assert_eq!(packet[20..25], [4, 0xFF, 10, 11, 12]);
        assert_eq!(packet.len(), 30);
    }

    #[test]
    fn kone_aimo_traffic() {
        let colors: Vec<Rgb> = (0..11u8).map(|i| Rgb::new(i, i + 100, i + 200)).collect();
        let packet = kone_aimo_packet(&colors);
        assert_eq!(packet[..6], [0x0D, 0x2E, 0, 100, 200, 0]);
        assert_eq!(packet[42..46], [10, 110, 210, 0]);

        let (mut dev, log) = device(Model::KoneAimo);
        dev.set_colors(&colors).unwrap();
        let log = log.lock().unwrap();
        assert_eq!(log[0], ('g', vec![0, 0, 0]));
        assert_eq!(log[1], ('s', SWITCH_TO_DIRECT.to_vec()));
        assert_eq!(log[2], ('s', packet.to_vec()));
        assert_eq!(log[3], ('g', vec![0x0D, 0, 0]));
    }

    #[test]
    fn kone_pro_air_packet() {
        let packet = kone_pro_air_direct_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(
            packet,
            [0x00, 0x10, 0x10, 0x0B, 0x00, 0x09, 0x64, 0x64, 0x64, 0x0B, 1, 2, 3, 4, 5, 6]
        );
    }

    #[test]
    fn kone_xp_traffic() {
        let colors: Vec<Rgb> = (0..20u8).map(|i| Rgb::new(i, 0, 0)).collect();
        let packet = kone_xp_packet(&colors);
        assert_eq!(packet.len(), 0x7A);
        assert_eq!(packet[..8], [0x0D, 0x7A, 0, 0, 0, 0xFF, 0xFF, 0xFF]);
        assert_eq!(packet[2 + 6 * 19], 19);
        assert_eq!(packet[0x79], 0xFF);

        let (mut dev, log) = device(Model::KoneXp);
        dev.set_colors(&colors).unwrap();
        let log = log.lock().unwrap();
        assert_eq!(log[0], ('s', SWITCH_TO_DIRECT.to_vec()));
        assert_eq!(log[1], ('g', vec![0x04, 0, 0, 0]));
        assert_eq!(log[2], ('s', packet.to_vec()));
        assert_eq!(log.len(), 3);
    }

    #[test]
    fn sense_aimo_packet_is_rgba() {
        let packet = sense_aimo_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(packet, [0x03, 1, 2, 3, 0xFF, 4, 5, 6, 0xFF]);
    }

    #[test]
    fn elo_traffic() {
        let (mut dev, log) = device(Model::Elo);
        dev.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        dev.set_colors(&[Rgb::new(1, 1, 1)]).unwrap();

        let log = log.lock().unwrap();
        let firsts: Vec<(char, u8, u8)> = log.iter().map(|(k, p)| (*k, p[0], p[1])).collect();
        assert_eq!(
            firsts,
            [
                ('w', 0xFF, 0x01),
                ('w', 0xFF, 0x02),
                ('w', 0xFF, 0x03),
                ('w', 0xFF, 0x04),
                ('w', 0xFF, 0x01),
                ('w', 0xFF, 0x04),
                ('w', 0xFF, 0x04),
            ]
        );
        assert_eq!(log[2].1[3], 0x01);
        assert_eq!(log[3].1[4..7], [0, 0, 0]);
        assert_eq!(log[5].1[..7], [0xFF, 0x04, 0, 0, 9, 8, 7]);
        assert!(log.iter().all(|(_, p)| p.len() == 16));
    }

    #[test]
    fn horde_aimo_checksum() {
        let colors = [Rgb::new(0xFF, 0xFF, 0xFF); 6];
        let packet = horde_aimo_packet(&colors);
        assert_eq!(packet[..4], [0x18, 0x18, 0xFF, 0xFF]);
        // 0x18 + 0x18 + 0xFF * 20 = 0x141C
        assert_eq!(packet[22..], [0x1C, 0x14]);
        assert_eq!(
            additive_checksum(&[0xFF; 300]),
            (0xFF * 300 % 0x10000) as u16
        );

        let (mut dev, log) = device(Model::HordeAimo);
        dev.set_colors(&colors).unwrap();
        let log = log.lock().unwrap();
        assert_eq!(log[0], ('s', HORDE_AIMO_INIT.to_vec()));
        assert_eq!(log[1], ('s', packet.to_vec()));
        assert_eq!(log[2], ('g', vec![0x04, 0, 0]));
    }

    #[test]
    fn wrong_colour_count_is_refused() {
        let (mut dev, log) = device(Model::BurstPro);
        assert!(dev.set_colors(&[Rgb::WHITE]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile_node = node(ROCCAT_VID, KONE_PRO_PID, 3, &[(0xFF01, 1)]);
        let controller = OpenRgbController {
            name: "Roccat Kone Pro".to_string(),
            vendor: "Roccat".to_string(),
            description: "Roccat Kone Pro Mouse Device".to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            colors: vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, std::slice::from_ref(&profile_node)).unwrap();
        assert_eq!(config.id, profile_node.stable_id());
        assert_eq!(config.name, "Roccat Kone Pro");
        assert_eq!(config.colors, controller.colors);

        let mut other = controller.clone();
        other.vendor = "Logitech".to_string();
        assert!(import_with(&other, &[profile_node]).is_none());
    }

    // -----------------------------------------------------------------------
    // Modes
    // -----------------------------------------------------------------------

    const RED: Rgb = Rgb::new(0xFF, 0x00, 0x00);
    const BLUE: Rgb = Rgb::new(0x00, 0x00, 0xFF);

    /// Settings for mode `name` of `dev`, as the configuration builds them.
    fn settings(dev: &SimpleDevice, choice: ModeChoice) -> (usize, ModeSettings) {
        let modes = dev.modes();
        let index = crate::mode::find_mode(&modes, &choice.name).unwrap();
        (index, modes[index].settings(&choice))
    }

    /// A stored profile report whose bytes count up from the report id.
    fn stored_profile(id: u8, len: usize) -> Vec<u8> {
        let mut stored: Vec<u8> = (0..len).map(|i| i as u8).collect();
        stored[0] = id;
        stored
    }

    fn sealed(mut packet: Vec<u8>) -> Vec<u8> {
        let end = packet.len() - 2;
        let sum: u32 = packet[..end].iter().map(|&b| u32::from(b)).sum();
        packet[end] = sum as u8;
        packet[end + 1] = (sum >> 8) as u8;
        packet
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let expected: [(Model, &[&str]); 10] = [
            (
                Model::BurstCore,
                &[
                    "Direct",
                    "Static",
                    "Rainbow",
                    "HeartBeat",
                    "Breathing",
                    "Blinking",
                ],
            ),
            (
                Model::BurstPro,
                &[
                    "Direct",
                    "Static",
                    "Rainbow",
                    "HeartBeat",
                    "Breathing",
                    "Blinking",
                ],
            ),
            (
                Model::KonePro,
                &[
                    "Direct",
                    "Static",
                    "Rainbow",
                    "Heartbeat",
                    "Breathing",
                    "Blinking",
                ],
            ),
            (
                Model::BurstProAir,
                &["Direct", "Blink", "Breathing", "Wave"],
            ),
            (
                Model::KoneProAir,
                &[
                    "Direct",
                    "Off",
                    "Static",
                    "Rainbow Wave",
                    "Heartbeat",
                    "Breathing",
                    "Flashing",
                    "Battery",
                ],
            ),
            (
                Model::KoneXp,
                &[
                    "Direct",
                    "Off",
                    "Static",
                    "Rainbow",
                    "Blinking",
                    "Breathing",
                    "Heartbeat",
                    "Photon FX",
                    "Default",
                ],
            ),
            (
                Model::SenseAimo,
                &[
                    "Direct",
                    "Static",
                    "Rainbow",
                    "Breathing",
                    "Heartbeat",
                    "Default",
                ],
            ),
            (Model::Elo, &["Direct"]),
            (Model::HordeAimo, &["Direct"]),
            (Model::KoneAimo, &["Direct"]),
        ];

        for (model, names) in expected {
            let modes = simple_modes(model);
            assert!(check_modes(&modes).is_empty(), "{model:?}");
            let actual: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
            assert_eq!(actual, names, "{model:?}");

            // Every effect but the Burst Pro Air's saves itself
            for mode in &modes[1..] {
                assert_eq!(
                    mode.saves_automatically(),
                    model != Model::BurstProAir,
                    "{model:?} {}",
                    mode.name
                );
            }
            assert!(!modes[0].saves_automatically());
        }

        assert!(simple_modes(Model::Kova).is_empty());

        let burst = simple_modes(Model::BurstCore);
        assert_eq!((burst[1].colors_min, burst[1].colors_max), (1, 1));
        assert_eq!(burst[3].defaults.colors, [Rgb::BLACK]);
        assert_eq!((burst[2].speed_min, burst[2].speed_max), (1, 11));
        assert_eq!(burst[2].defaults.speed, 1);
        assert_eq!(simple_modes(Model::KonePro)[3].defaults.speed, 5);
        assert_eq!(simple_modes(Model::KonePro)[1].defaults.colors.len(), 2);

        let xp = simple_modes(Model::KoneXp);
        assert_eq!(
            (xp[3].speed_min, xp[3].speed_max, xp[3].defaults.speed),
            (11, 1, 6)
        );
        assert_eq!(xp[2].defaults.color_mode, ColorMode::PerLed);
        let sense = simple_modes(Model::SenseAimo);
        assert_eq!((sense[2].speed_min, sense[2].speed_max), (0xFF, 0x00));
        let air = simple_modes(Model::KoneProAir);
        assert_eq!((air[3].defaults.speed, air[3].brightness_max), (5, 0x64));
        let pro_air = simple_modes(Model::BurstProAir);
        assert!(pro_air[0].has_brightness() && !pro_air[0].has_speed());
        assert_eq!(pro_air[1].speed_max, 0x0B);
    }

    #[test]
    fn burst_effect_patches_the_profile() {
        let stored = stored_profile(0x06, BURST_PROFILE_LEN);
        let answer = stored.clone();
        let (mut dev, log) = device_with(Model::BurstPro, |log| FakeIo {
            features: vec![(0x06, answer)],
            ..FakeIo::new(log)
        });

        let (index, mode) = settings(
            &dev,
            ModeChoice {
                speed: Some(7),
                brightness: Some(0x80),
                colors: Some(vec![RED, BLUE]),
                ..ModeChoice::new("Breathing")
            },
        );
        dev.set_mode(index, &mode, &[Rgb::WHITE; 2]).unwrap();

        let mut expected = stored.clone();
        expected[1] = 0x3F;
        expected[3..6].copy_from_slice(&[0x06, 0x06, 0x1F]);
        expected[30..33].copy_from_slice(&[0x03, 7, 0x80]);
        expected[34] = 0xFF;
        expected[36..41].copy_from_slice(&[0x14, 0xFF, 0xFF, 0x00, 0x00]);
        expected[48..51].copy_from_slice(&[0x00, 0x00, 0xFF]);
        let expected = sealed(expected);

        {
            let log = log.lock().unwrap();
            let mut read = vec![0u8; BURST_PROFILE_LEN];
            read[0] = 0x06;
            assert_eq!(log[0], ('g', read));
            assert_eq!(log[1], ('s', expected));
            assert_eq!(log[2], ('s', SWITCH_TO_FIRMWARE.to_vec()));
            assert_eq!(log.len(), 3);
        }

        // Rainbow: no colours, speed; Static: no speed (0xFF)
        let (index, mode) = settings(&dev, ModeChoice::new("Rainbow"));
        dev.set_mode(index, &mode, &[Rgb::WHITE; 2]).unwrap();
        let (index, mode) = settings(&dev, ModeChoice::new("Static"));
        dev.set_mode(index, &mode, &[Rgb::WHITE; 2]).unwrap();

        // The next colours take control back
        dev.set_colors(&[RED, BLUE]).unwrap();

        let log = log.lock().unwrap();
        let rainbow = &log[4].1;
        assert_eq!(rainbow[30..33], [0x0A, 0x01, 0xFF]);
        assert_eq!(rainbow[36..41], stored[36..41]);
        let stat = &log[7].1;
        assert_eq!(stat[30..33], [0x01, 0xFF, 0xFF]);
        assert_eq!(stat[38..41], [0, 0, 0]);
        assert_eq!(log[9], ('s', SWITCH_TO_DIRECT.to_vec()));
        assert_eq!(log[10].1[..5], [0x0D, 0x0B, 0xFF, 0x00, 0x00]);
    }

    #[test]
    fn kone_pro_effect_patches_the_profile() {
        let stored = stored_profile(0x06, KONE_PRO_PROFILE_LEN);
        let answer = stored.clone();
        let (mut dev, log) = device_with(Model::KonePro, |log| FakeIo {
            features: vec![(0x06, answer)],
            ..FakeIo::new(log)
        });

        let (index, mode) = settings(
            &dev,
            ModeChoice {
                speed: Some(2),
                brightness: Some(0x40),
                colors: Some(vec![RED, BLUE]),
                ..ModeChoice::new("Heartbeat")
            },
        );
        dev.set_mode(index, &mode, &[Rgb::WHITE; 2]).unwrap();

        let mut expected = stored.clone();
        expected[1] = 0x45;
        expected[3..6].copy_from_slice(&[0x06, 0x06, 0x1F]);
        expected[0x1E..0x21].copy_from_slice(&[0x04, 2, 0x40]);
        expected[0x24..0x2E]
            .copy_from_slice(&[0x14, 0xFF, 0xFF, 0x00, 0x00, 0x14, 0xFF, 0x00, 0x00, 0xFF]);
        expected[0x2E..0x30].copy_from_slice(&[0x14, 0xFF]);
        let expected = sealed(expected);

        let log = log.lock().unwrap();
        assert_eq!(log[0].1.len(), KONE_PRO_PROFILE_LEN);
        assert_eq!(log[0].1[0], 0x06);
        assert_eq!(log[1], ('s', expected));
        assert_eq!(log[2], ('s', SWITCH_TO_FIRMWARE.to_vec()));
    }

    #[test]
    fn unreadable_profile_writes_nothing() {
        let (mut dev, log) = device_with(Model::BurstCore, |log| FakeIo {
            features: vec![(0x06, vec![0x06, 0x01, 0x02])],
            ..FakeIo::new(log)
        });
        let (index, mode) = settings(&dev, ModeChoice::new("Static"));
        assert!(dev.set_mode(index, &mode, &[RED]).is_err());
        assert!(log.lock().unwrap().iter().all(|(kind, _)| *kind == 'g'));

        assert!(dev.set_mode(17, &mode, &[RED]).is_err());
        assert!(dev.set_mode(1, &mode, &[RED, RED]).is_err());
    }

    #[test]
    fn burst_pro_air_modes_send_mode_then_colours() {
        let (mut dev, log) = device(Model::BurstProAir);
        let colors = [RED, BLUE, Rgb::WHITE, Rgb::BLACK];

        let (index, wave) = settings(
            &dev,
            ModeChoice {
                speed: Some(5),
                brightness: Some(0x40),
                ..ModeChoice::new("Wave")
            },
        );
        dev.set_mode(index, &wave, &colors).unwrap();
        dev.set_colors(&colors).unwrap();

        let (index, direct) = settings(
            &dev,
            ModeChoice {
                brightness: Some(0x20),
                ..ModeChoice::new("Direct")
            },
        );
        dev.set_mode(index, &direct, &colors).unwrap();
        dev.set_colors(&colors).unwrap();

        let log = log.lock().unwrap();
        let firsts: Vec<&[u8]> = log.iter().map(|(_, packet)| &packet[..9]).collect();
        assert_eq!(
            firsts,
            [
                &[0x06, 0x01, 0x4C, 0x06, 0x06, 0x04, 0x05, 0x40, 0x0F][..],
                &burst_pro_air_color_packet(&colors)[..9],
                // set_colors after an effect selects Direct again
                &[0x06, 0x01, 0x4C, 0x06, 0x06, 0x01, 0x00, 0xFF, 0x0F],
                &burst_pro_air_color_packet(&colors)[..9],
                &[0x06, 0x01, 0x4C, 0x06, 0x06, 0x01, 0x00, 0x20, 0x0F],
                &burst_pro_air_color_packet(&colors)[..9],
                // Direct with a dimmed brightness is not what set_colors
                // sends: it selects full-brightness Direct again
                &[0x06, 0x01, 0x4C, 0x06, 0x06, 0x01, 0x00, 0xFF, 0x0F],
                &burst_pro_air_color_packet(&colors)[..9],
            ]
        );
        assert_eq!(log[1].1, burst_pro_air_color_packet(&colors).to_vec());
    }

    #[test]
    fn kone_pro_air_mode_selects_profile_then_rgb() {
        let mut answer = vec![0u8; KONE_PRO_AIR_SETTINGS_ANSWER_LEN];
        answer[0] = 0x90;
        answer[2] = 0x26;
        for (i, byte) in answer.iter_mut().enumerate().skip(10) {
            *byte = i as u8;
        }
        let inputs = VecDeque::from([vec![0x01, 0x02, 0x03], answer.clone()]);
        let (mut dev, log) = device_with(Model::KoneProAir, |log| FakeIo {
            inputs,
            ..FakeIo::new(log)
        });

        let (index, mode) = settings(
            &dev,
            ModeChoice {
                speed: Some(3),
                brightness: Some(0x30),
                ..ModeChoice::new("Breathing")
            },
        );
        dev.set_mode(index, &mode, &[RED, BLUE]).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log[0], ('w', KONE_PRO_AIR_SETTINGS_REQUEST.to_vec()));
        let mut settings_write = vec![0x00, 0x10, 0x50, 0x14, 0x00];
        settings_write.extend(10u8..29);
        settings_write.push(41);
        assert_eq!(log[1], ('w', settings_write));
        assert_eq!(
            log[2],
            (
                'w',
                vec![
                    0x00, 0x10, 0x50, 0x0B, 0x01, 0x02, 0x64, 0x64, 0x30, 0x03, 0xFF, 0x00, 0x00,
                    0x00, 0x00, 0xFF
                ]
            )
        );
        assert_eq!(log.len(), 3);
    }

    #[test]
    fn kone_pro_air_without_answer_writes_no_settings() {
        let (mut dev, log) = device(Model::KoneProAir);
        let (index, off) = settings(&dev, ModeChoice::new("Off"));
        assert!(dev.set_mode(index, &off, &[RED, BLUE]).is_err());
        let log = log.lock().unwrap();
        assert_eq!(log.len(), 1, "only the request");

        // Off has neither speed nor brightness: OpenRGB sends the maxima
        let packet = kone_pro_air_rgb_packet(false, &[RED, BLUE], 0x00, 0x0B, 0x64);
        assert_eq!(
            packet[..10],
            [0, 0x10, 0x50, 0x0B, 0x01, 0x00, 0x64, 0x64, 0x64, 0x0B]
        );
    }

    #[test]
    fn kone_xp_effect_round_trips_the_profile() {
        let mut stored = stored_profile(0x06, KONE_XP_PROFILE_LEN);
        stored[0x1B] = 7;
        stored[0xA3] = 0x85;
        let answer = stored.clone();
        let (mut dev, log) = device_with(Model::KoneXp, |log| FakeIo {
            features: vec![(0x05, vec![0x05, 0x00, 0x03, 0x00]), (0x06, answer)],
            ..FakeIo::new(log)
        });
        let colors: Vec<Rgb> = (0..20u8).map(|i| Rgb::new(i, 0x80, 0xFF - i)).collect();

        let (index, mode) = settings(
            &dev,
            ModeChoice {
                speed: Some(4),
                brightness: Some(0x90),
                ..ModeChoice::new("Breathing")
            },
        );
        dev.set_mode(index, &mode, &colors).unwrap();
        let (index, rainbow) = settings(&dev, ModeChoice::new("Rainbow"));
        dev.set_mode(index, &rainbow, &colors).unwrap();

        let mut expected = stored.clone();
        expected[1] = 0xAE;
        expected[0x1B] = 1;
        expected[0x1E..0x21].copy_from_slice(&[0x03, 4, 0x90]);
        for (i, color) in colors.iter().enumerate() {
            expected[0x24 + 6 * i..0x2A + 6 * i]
                .copy_from_slice(&[0x14, 0xFF, color.r, color.g, color.b, 0x64]);
        }
        expected[0xA3] = 0x05;
        let expected = sealed(expected);

        let log = log.lock().unwrap();
        let ready = ('g', vec![0x04, 0, 0, 0]);
        assert_eq!(log[0], ('g', vec![0x05, 0, 0, 0]));
        assert_eq!(log[1], ('s', vec![0x04, 0x03, 0x80, 0xFF]));
        assert_eq!(log[2], ready);
        assert_eq!(log[3].1[..2], [0x06, 0x00]);
        assert_eq!(log[4], ('s', expected));
        assert_eq!(log[5], ready);
        assert_eq!(log[6], ('s', SWITCH_TO_FIRMWARE.to_vec()));
        assert_eq!(log[7], ready);
        // The profile is selected once; Rainbow keeps its default speed 6
        assert_eq!(log[8].1[0], 0x06);
        assert_eq!(log[9].1[0x1E..0x21], [0x0A, 0x06, 0xFF]);
        assert_eq!(log.len(), 13);
    }

    #[test]
    fn kone_xp_direct_is_the_direct_path() {
        let (mut dev, log) = device(Model::KoneXp);
        let colors = vec![RED; 20];
        let (index, direct) = settings(&dev, ModeChoice::new("Direct"));
        dev.set_mode(index, &direct, &colors).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log[0], ('s', SWITCH_TO_DIRECT.to_vec()));
        assert_eq!(log[2], ('s', kone_xp_packet(&colors).to_vec()));
        assert_eq!(log.len(), 3);
    }

    #[test]
    fn sense_aimo_mode_report() {
        let mut stored = vec![0u8; SENSE_AIMO_MODE_REPORT_LEN];
        stored[..3].copy_from_slice(&[0x02, 0x04, 0x0B]);
        let (mut dev, log) = device_with(Model::SenseAimo, |log| FakeIo {
            features: vec![(0x02, stored)],
            ..FakeIo::new(log)
        });

        let (index, mode) = settings(
            &dev,
            ModeChoice {
                speed: Some(0x20),
                brightness: Some(0x10),
                ..ModeChoice::new("Heartbeat")
            },
        );
        dev.set_mode(index, &mode, &[RED, BLUE]).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log[0].1[0], 0x02);
        assert_eq!(
            log[1],
            (
                's',
                vec![
                    0x02, 0x04, 0x04, 0x20, 0x10, 0x00, 0xFF, 0x00, 0x00, 0xFF, 0x04, 0x20, 0x10,
                    0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00
                ]
            )
        );
        assert_eq!(log.len(), 2);
    }

    /// A device whose fake node answers the reads an effect needs.
    fn effect_device(model: Model) -> (SimpleDevice, Log) {
        match model {
            Model::BurstCore | Model::BurstPro => device_with(model, |log| FakeIo {
                features: vec![(0x06, stored_profile(0x06, BURST_PROFILE_LEN))],
                ..FakeIo::new(log)
            }),
            Model::KonePro => device_with(model, |log| FakeIo {
                features: vec![(0x06, stored_profile(0x06, KONE_PRO_PROFILE_LEN))],
                ..FakeIo::new(log)
            }),
            Model::KoneXp => device_with(model, |log| FakeIo {
                features: vec![
                    (0x05, vec![0x05, 0x00, 0x03, 0x00]),
                    (0x06, stored_profile(0x06, KONE_XP_PROFILE_LEN)),
                ],
                ..FakeIo::new(log)
            }),
            Model::KoneProAir => device_with(model, |log| {
                let mut answer = vec![0u8; KONE_PRO_AIR_SETTINGS_ANSWER_LEN];
                answer[0] = 0x90;
                answer[2] = 0x26;
                FakeIo {
                    inputs: VecDeque::from([answer]),
                    ..FakeIo::new(log)
                }
            }),
            Model::SenseAimo => device_with(model, |log| {
                let mut stored = vec![0u8; SENSE_AIMO_MODE_REPORT_LEN];
                stored[..3].copy_from_slice(&[0x02, 0x04, 0x0B]);
                FakeIo {
                    features: vec![(0x02, stored)],
                    ..FakeIo::new(log)
                }
            }),
            _ => device(model),
        }
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        // Sense Aimo: the direct report (0x03) carries no mode, so the
        // traffic is the same as on a fresh device but only the firmware
        // knows whether it ends a stored effect (see the module header).
        for model in [
            Model::BurstCore,
            Model::BurstPro,
            Model::BurstProAir,
            Model::KonePro,
            Model::KoneProAir,
            Model::KoneXp,
            Model::SenseAimo,
        ] {
            let (mut fresh, fresh_log) = effect_device(model);
            let (mut dev, log) = effect_device(model);
            let colors = vec![RED; dev.info.led_count()];

            fresh.set_colors(&colors).unwrap();
            // The colour path has run, so its preparation is cached
            dev.set_colors(&colors).unwrap();

            // The first effect that is neither Direct nor Off
            let modes = dev.modes();
            let effect = modes
                .iter()
                .find(|mode| mode.name != DIRECT && mode.name != "Off")
                .unwrap();
            let (index, mode) = settings(&dev, ModeChoice::new(&effect.name));
            dev.set_mode(index, &mode, &colors).unwrap();

            let before = log.lock().unwrap().len();
            dev.set_colors(&colors).unwrap();

            let log = log.lock().unwrap();
            assert_eq!(
                log[before..],
                fresh_log.lock().unwrap()[..],
                "{model:?} after {}",
                effect.name
            );
        }
    }

    #[test]
    fn set_colors_after_mode_selects_direct_again_on_the_burst_pro_air() {
        let (mut dev, log) = device(Model::BurstProAir);
        let colors = [RED, BLUE, Rgb::WHITE, Rgb::BLACK];

        // Direct at full brightness is the state set_colors needs
        let (index, direct) = settings(&dev, ModeChoice::new("Direct"));
        dev.set_mode(index, &direct, &colors).unwrap();
        let before = log.lock().unwrap().len();
        dev.set_colors(&colors).unwrap();
        assert_eq!(log.lock().unwrap().len() - before, 1);

        // Any other brightness is not
        let (index, dimmed) = settings(
            &dev,
            ModeChoice {
                brightness: Some(0x20),
                ..ModeChoice::new("Direct")
            },
        );
        dev.set_mode(index, &dimmed, &colors).unwrap();
        let before = log.lock().unwrap().len();
        dev.set_colors(&colors).unwrap();
        let log = log.lock().unwrap();
        assert_eq!(
            log[before..],
            [
                (
                    's',
                    burst_pro_air_mode_packet(
                        BURST_PRO_AIR_MODE_DIRECT,
                        0,
                        BURST_PRO_AIR_BRIGHTNESS_MAX
                    )
                    .to_vec()
                ),
                ('s', burst_pro_air_color_packet(&colors).to_vec()),
            ]
        );
    }

    #[test]
    fn direct_only_models_use_set_colors() {
        for model in [Model::Elo, Model::HordeAimo, Model::KoneAimo] {
            let (mut dev, log) = device(model);
            let (mut reference, reference_log) = device(model);
            let colors = vec![RED; dev.info.led_count()];
            let (index, direct) = settings(&dev, ModeChoice::new("Direct"));
            dev.set_mode(index, &direct, &colors).unwrap();
            reference.set_colors(&colors).unwrap();
            assert_eq!(*log.lock().unwrap(), *reference_log.lock().unwrap());
        }
    }
}
