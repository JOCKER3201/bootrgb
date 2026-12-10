// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cooler Master USB lighting over hidraw: ARGB and RGB LED controllers
//! (ARGB, ARGB Gen 2 A1 / A1 V2 / A1 Mini, Small ARGB, RGB), MasterMouse
//! mice (MM530, MM711, MM712, MM720, MM730), MP750 mouse pads, AMD Radeon
//! RX 6000 reference cards with Cooler Master lighting, the GM27-FQS and
//! GM34-CWQ ARGB monitors, the GD160 desk and the MasterKeys / SK / CK / MK
//! keyboards.
//!
//! Ported from OpenRGB release 1.1, `Controllers/CoolerMasterController`
//! (GPL-2.0-or-later). Every `REGISTER_HID_DETECTOR*` line of
//! `CoolerMasterControllerDetect.cpp` is in [`REGISTRATIONS`] (vendor id
//! 0x2516, 37 entries); the commented-out MM531 registration stays out.
//!
//! # Detection
//!
//! Detection reads nothing from and writes nothing to the devices except
//! where noted; identification uses the enumeration data:
//!
//! - ARGB (0x1011) and Small ARGB (0x1000): OpenRGB's `GetVersion()` only
//!   compares the USB serial string with firmware dates (ARGB:
//!   `A202011171238`, `A202105291658`; Small ARGB: `A202104052336`) and
//!   skips other firmware. The serial comes from the hidraw uevent here.
//!   OpenRGB's Small ARGB constructor also sends a status query
//!   (`80 01 01 FF 01`, `80 0B 01 01`), which is not sent.
//! - ARGB Gen 2 A1: the topology is read like OpenRGB's `RefreshTopology()`
//!   with read requests only (`80 0B 01 <port>` generation, `80 06 01
//!   <port>` Gen1 geometry, `80 07 01 <port>` Gen2 topology). These do not
//!   change device state and are also sent in a dry run.
//! - Keyboards: OpenRGB's constructors switch the keyboard to firmware
//!   control (`41 00`) to read the firmware version, which only picks a
//!   regional key layout; not sent. The LED tables cover every key of a
//!   model, ANSI and ISO.
//! - OpenRGB registers MK850, SK620 White and SK620 Black, but its V2
//!   detector creates no controller for them; they are logged and skipped.
//! - The MasterMouse, MM711 and MM712 constructors send an init packet and
//!   status queries, MP750 a status query, and the GD160 constructor a
//!   reset sequence (`80 11`, `80 0B 01 02`, `80 18 01 02`). None of these
//!   is sent; whatever setup the direct path needs is part of the first
//!   [`Device::set_colors`] call (see the submodules).
//!
//! # Colours
//!
//! Every device shows the colours in OpenRGB's direct (per-LED) mode; the
//! exact packets are documented in the submodules. Never sent: the save
//! packets (`50 55` on MasterMouse/MM711/keyboards, `54 81 01` on MM712,
//! `80 B0 02` on Gen 2 A1), resets (`80 B1`, GD160 `80 11`), UID writes,
//! LED-count writes of the ARGB/Small ARGB controllers (their size class
//! may be stored by the firmware), and the hardware effect modes.
//!
//! The CM RGB controller (0x004F) is special: OpenRGB ends every direct
//! update with `50 55`, which the MasterMouse and keyboard protocols of the
//! same vendor name "save profile". It is left out here, so the colours on
//! that controller may need OpenRGB's apply step on some firmware.
//!
//! # Not ported
//!
//! - ARGB Gen 2 A1 "Direct": OpenRGB streams it from a 40 ms realtime
//!   thread; a one-shot boot tool cannot keep that up. The controller's
//!   per-LED "Custom" mode (colours held by the controller, not saved)
//!   is used instead.
//! - Effect modes, multilayer and overlay configuration, Gen 2 port
//!   generation switching and sub-port remapping, flash saves.

mod argb;
mod argb_gen2_a1;
mod keyboard;
mod keyboard_layouts;
mod simple;

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

/// Cooler Master's USB vendor id.
pub const COOLER_MASTER_VID: u16 = 0x2516;

/// hidraw output report length: report id 0 plus 64 bytes.
pub(crate) const PACKET_LEN: usize = 65;

/// How long OpenRGB waits for an answer after a write.
pub(crate) const READ_TIMEOUT: Duration = Duration::from_millis(250);

const VENDOR: &str = "Cooler Master";

/// The device families, one driver each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Family {
    Argb,
    ArgbGen2A1,
    Rgb,
    SmallArgb,
    MasterMouse,
    Mm711,
    Mm712,
    Mp750,
    Gpu,
    Monitor,
    Gd160,
    KeyboardV1,
    KeyboardV2,
}

impl Family {
    const ALL: [Family; 13] = [
        Family::KeyboardV1,
        Family::KeyboardV2,
        Family::Argb,
        Family::ArgbGen2A1,
        Family::Rgb,
        Family::SmallArgb,
        Family::MasterMouse,
        Family::Mm711,
        Family::Mm712,
        Family::Mp750,
        Family::Gpu,
        Family::Monitor,
        Family::Gd160,
    ];

    fn driver_name(self) -> &'static str {
        match self {
            Family::Argb => "cooler_master_argb",
            Family::ArgbGen2A1 => "cooler_master_argb_gen2_a1",
            Family::Rgb => "cooler_master_rgb",
            Family::SmallArgb => "cooler_master_small_argb",
            Family::MasterMouse => "cooler_master_mouse",
            Family::Mm711 => "cooler_master_mm711",
            Family::Mm712 => "cooler_master_mm712",
            Family::Mp750 => "cooler_master_mp750",
            Family::Gpu => "cooler_master_gpu",
            Family::Monitor => "cooler_master_monitor",
            Family::Gd160 => "cooler_master_gd160",
            Family::KeyboardV1 => "cooler_master_keyboard_v1",
            Family::KeyboardV2 => "cooler_master_keyboard_v2",
        }
    }

    fn kind(self) -> DeviceKind {
        match self {
            Family::Argb | Family::ArgbGen2A1 | Family::Rgb | Family::SmallArgb => {
                DeviceKind::LedStrip
            }
            Family::MasterMouse | Family::Mm711 | Family::Mm712 => DeviceKind::Mouse,
            Family::Gpu => DeviceKind::Gpu,
            Family::KeyboardV1 | Family::KeyboardV2 => DeviceKind::Keyboard,
            Family::Mp750 | Family::Monitor | Family::Gd160 => DeviceKind::Other,
        }
    }
}

/// One OpenRGB `REGISTER_HID_DETECTOR*` line.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Registration {
    pub name: &'static str,
    pub product_id: u16,
    /// `None` for `_PU` registrations.
    pub interface: Option<u8>,
    /// `None` for `_I` registrations.
    pub usage: Option<(u16, u16)>,
    pub family: Family,
}

const fn ipu(
    name: &'static str,
    family: Family,
    pid: u16,
    interface: u8,
    page: u16,
    usage: u16,
) -> Registration {
    Registration {
        name,
        product_id: pid,
        interface: Some(interface),
        usage: Some((page, usage)),
        family,
    }
}

const fn pu(name: &'static str, family: Family, pid: u16, page: u16, usage: u16) -> Registration {
    Registration {
        name,
        product_id: pid,
        interface: None,
        usage: Some((page, usage)),
        family,
    }
}

const fn i(name: &'static str, family: Family, pid: u16, interface: u8) -> Registration {
    Registration {
        name,
        product_id: pid,
        interface: Some(interface),
        usage: None,
        family,
    }
}

// Keyboard product ids (OpenRGB `CMKeyboardDevices.h`).
pub(crate) const PID_PRO_S: u16 = 0x003C;
pub(crate) const PID_PRO_L: u16 = 0x003B;
pub(crate) const PID_PRO_L_WHITE: u16 = 0x0047;
pub(crate) const PID_MK850: u16 = 0x0069;
pub(crate) const PID_SK620W: u16 = 0x0159;
pub(crate) const PID_SK620B: u16 = 0x0157;
pub(crate) const PID_SK622W: u16 = 0x014B;
pub(crate) const PID_SK622B: u16 = 0x0149;
pub(crate) const PID_SK630: u16 = 0x0089;
pub(crate) const PID_SK650: u16 = 0x008D;
pub(crate) const PID_SK652: u16 = 0x015D;
pub(crate) const PID_SK653: u16 = 0x01AB;
pub(crate) const PID_MK730: u16 = 0x008F;
pub(crate) const PID_MK750: u16 = 0x0067;
pub(crate) const PID_CK530: u16 = 0x009F;
pub(crate) const PID_CK530_V2: u16 = 0x0147;
pub(crate) const PID_CK550_V2: u16 = 0x0145;
pub(crate) const PID_CK552_V2: u16 = 0x007F;

// LED controllers, mice, mouse pads, monitors, desk, GPUs.
pub(crate) const PID_ARGB: u16 = 0x1011;
pub(crate) const PID_ARGB_GEN2_A1: u16 = 0x0173;
pub(crate) const PID_ARGB_GEN2_A1_V2: u16 = 0x01C9;
pub(crate) const PID_ARGB_GEN2_A1_MINI: u16 = 0x01CB;
pub(crate) const PID_SMALL_ARGB: u16 = 0x1000;
pub(crate) const PID_RGB: u16 = 0x004F;
pub(crate) const PID_MM530: u16 = 0x0065;
pub(crate) const PID_MM531: u16 = 0x0097;
pub(crate) const PID_MM711: u16 = 0x0101;
pub(crate) const PID_MM712: u16 = 0x0169;
pub(crate) const PID_MM720: u16 = 0x0141;
pub(crate) const PID_MM730: u16 = 0x0165;
pub(crate) const PID_MP750_XL: u16 = 0x0109;
pub(crate) const PID_MP750_L: u16 = 0x0107;
pub(crate) const PID_MP750_MEDIUM: u16 = 0x0105;
pub(crate) const PID_RADEON_6000: u16 = 0x014D;
pub(crate) const PID_RADEON_6900: u16 = 0x015B;
pub(crate) const PID_GM27_FQS: u16 = 0x01BB;
pub(crate) const PID_GM34_CWQ: u16 = 0x01BF;
pub(crate) const PID_GD160: u16 = 0x01A9;

/// Every OpenRGB registration, in OpenRGB's order.
pub(crate) const REGISTRATIONS: [Registration; 37] = [
    ipu(
        "Cooler Master MasterKeys Pro S",
        Family::KeyboardV1,
        PID_PRO_S,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MasterKeys Pro L",
        Family::KeyboardV1,
        PID_PRO_L,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MasterKeys Pro L White",
        Family::KeyboardV1,
        PID_PRO_L_WHITE,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MK850",
        Family::KeyboardV2,
        PID_MK850,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK620 White",
        Family::KeyboardV2,
        PID_SK620W,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK620 Black",
        Family::KeyboardV2,
        PID_SK620B,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK622 White",
        Family::KeyboardV2,
        PID_SK622W,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK622 Black",
        Family::KeyboardV2,
        PID_SK622B,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK630",
        Family::KeyboardV2,
        PID_SK630,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK650",
        Family::KeyboardV2,
        PID_SK650,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK652",
        Family::KeyboardV2,
        PID_SK652,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master SK653",
        Family::KeyboardV2,
        PID_SK653,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MK730",
        Family::KeyboardV2,
        PID_MK730,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MK750",
        Family::KeyboardV2,
        PID_MK750,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master CK530",
        Family::KeyboardV2,
        PID_CK530,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master CK530 V2",
        Family::KeyboardV2,
        PID_CK530_V2,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master CK550 V2",
        Family::KeyboardV2,
        PID_CK550_V2,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master CK550 V1 / CK552",
        Family::KeyboardV2,
        PID_CK552_V2,
        1,
        0xFF00,
        1,
    ),
    ipu("Cooler Master ARGB", Family::Argb, PID_ARGB, 0, 0xFF00, 1),
    ipu(
        "Cooler Master ARGB Gen 2 A1",
        Family::ArgbGen2A1,
        PID_ARGB_GEN2_A1,
        1,
        0xFF01,
        1,
    ),
    ipu(
        "Cooler Master ARGB Gen 2 A1 V2",
        Family::ArgbGen2A1,
        PID_ARGB_GEN2_A1_V2,
        1,
        0xFF01,
        1,
    ),
    ipu(
        "Cooler Master ARGB Gen 2 A1 Mini",
        Family::ArgbGen2A1,
        PID_ARGB_GEN2_A1_MINI,
        1,
        0xFF01,
        1,
    ),
    ipu("Cooler Master RGB", Family::Rgb, PID_RGB, 1, 0xFF00, 1),
    ipu(
        "Cooler Master Small ARGB",
        Family::SmallArgb,
        PID_SMALL_ARGB,
        0,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MM530",
        Family::MasterMouse,
        PID_MM530,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MM711",
        Family::Mm711,
        PID_MM711,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MM712",
        Family::Mm712,
        PID_MM712,
        3,
        0xFF0A,
        2,
    ),
    ipu(
        "Cooler Master MM720",
        Family::MasterMouse,
        PID_MM720,
        1,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master MM730",
        Family::MasterMouse,
        PID_MM730,
        1,
        0xFF00,
        1,
    ),
    pu(
        "Cooler Master MP750 XL",
        Family::Mp750,
        PID_MP750_XL,
        0xFF00,
        1,
    ),
    pu(
        "Cooler Master MP750 Large",
        Family::Mp750,
        PID_MP750_L,
        0xFF00,
        1,
    ),
    pu(
        "Cooler Master MP750 Medium",
        Family::Mp750,
        PID_MP750_MEDIUM,
        0xFF00,
        1,
    ),
    i(
        "Cooler Master Radeon RX 6000 GPU",
        Family::Gpu,
        PID_RADEON_6000,
        1,
    ),
    i(
        "Cooler Master Radeon RX 6900 GPU",
        Family::Gpu,
        PID_RADEON_6900,
        1,
    ),
    ipu(
        "Cooler Master GM27-FQS ARGB Monitor",
        Family::Monitor,
        PID_GM27_FQS,
        0,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master GM34-CWQ ARGB Monitor",
        Family::Monitor,
        PID_GM34_CWQ,
        0,
        0xFF00,
        1,
    ),
    ipu(
        "Cooler Master GD160 ARGB Gaming Desk",
        Family::Gd160,
        PID_GD160,
        0,
        0xFF00,
        1,
    ),
];

impl Registration {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(COOLER_MASTER_VID, self.product_id)
            && self
                .interface
                .is_none_or(|interface| node.interface_number == Some(interface))
            && self
                .usage
                .is_none_or(|(page, usage)| node.has_usage(page, usage))
    }
}

/// The registration a node matches for `family`, if any.
fn registration_for(family: Family, node: &HidDeviceInfo) -> Option<&'static Registration> {
    REGISTRATIONS
        .iter()
        .find(|registration| registration.family == family && registration.matches(node))
}

// ---------------------------------------------------------------------------
// Transport and packet plans
// ---------------------------------------------------------------------------

/// The two hidraw operations the protocols need; a trait so tests can
/// record what a device would receive.
pub(crate) trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// One transfer of a packet plan.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Step {
    /// `hid_write` only.
    Write(Vec<u8>),
    /// `hid_write` followed by one `hid_read_timeout` whose data is unused.
    WriteRead(Vec<u8>),
}

impl Step {
    pub(crate) fn report(&self) -> &[u8] {
        match self {
            Step::Write(report) | Step::WriteRead(report) => report,
        }
    }
}

/// A zeroed 65-byte report (report id 0) starting with `bytes` at index 1.
pub(crate) fn report(bytes: &[u8]) -> Vec<u8> {
    report_filled(bytes, 0x00)
}

/// Like [`report`], with the bytes after `bytes` set to `fill`.
pub(crate) fn report_filled(bytes: &[u8], fill: u8) -> Vec<u8> {
    let mut buffer = vec![fill; PACKET_LEN];
    buffer[0] = 0x00;
    let len = bytes.len().min(PACKET_LEN - 1);
    buffer[1..1 + len].copy_from_slice(&bytes[..len]);
    buffer
}

pub(crate) fn run_steps(io: &mut dyn Transport, steps: &[Step]) -> Result<(), Error> {
    let mut buffer = [0u8; PACKET_LEN];

    for step in steps {
        io.write_report(step.report())
            .map_err(|err| Error::io("writing HID report", err))?;

        if let Step::WriteRead(_) = step {
            io.read_report(&mut buffer, READ_TIMEOUT)
                .map_err(|err| Error::io("reading HID report", err))?;
        }
    }

    Ok(())
}

/// A family's packet builder.
pub(crate) trait Protocol: Send {
    /// What to send for `colors` (one per LED, zones in order). `first` is
    /// true on the first call after the device was opened.
    fn plan(&self, zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step>;

    /// Accepts a new size for a resizable zone; the default refuses.
    fn resize(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let _ = (zone, leds);
        Err(Error::unsupported("zone cannot be resized"))
    }
}

struct CoolerMasterDevice {
    info: DeviceInfo,
    io: Box<dyn Transport>,
    protocol: Box<dyn Protocol>,
    opened: bool,
}

impl Device for CoolerMasterDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;
        let steps = self.protocol.plan(&self.info.zones, colors, !self.opened);
        run_steps(self.io.as_mut(), &steps)?;
        self.opened = true;
        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize_info(&mut self.info, zone, leds)?;
        self.protocol.resize(zone, leds)
    }
}

pub(crate) fn check_color_count(info: &DeviceInfo, colors: &[Rgb]) -> Result<(), Error> {
    if colors.len() == info.led_count() {
        Ok(())
    } else {
        Err(Error::protocol(format!(
            "{}: {} colours for {} LEDs",
            info.name,
            colors.len(),
            info.led_count()
        )))
    }
}

/// Validates a resize against the zone's range and stores the new size.
pub(crate) fn resize_info(info: &mut DeviceInfo, zone: usize, leds: usize) -> Result<(), Error> {
    let Some(zone_info) = info.zones.get_mut(zone) else {
        return Err(Error::NotFound(format!("zone {zone}")));
    };

    match zone_info.resizable {
        Some((min, max)) if (min..=max).contains(&leds) => {
            zone_info.led_count = leds;
            Ok(())
        }
        Some((min, max)) => Err(Error::unsupported(format!(
            "{}: {leds} LEDs (allowed {min}-{max})",
            zone_info.name
        ))),
        None => Err(Error::unsupported(format!(
            "{} has a fixed size",
            zone_info.name
        ))),
    }
}

/// The colours of one zone out of the concatenated list.
pub(crate) fn zone_colors<'a>(zones: &[ZoneInfo], colors: &'a [Rgb], zone: usize) -> &'a [Rgb] {
    let start: usize = zones[..zone].iter().map(|z| z.led_count).sum();
    let end = (start + zones[zone].led_count).min(colors.len());
    &colors[start.min(end)..end]
}

/// `R G B` triplets.
pub(crate) fn rgb_bytes(colors: &[Rgb]) -> Vec<u8> {
    colors.iter().flat_map(|c| [c.r, c.g, c.b]).collect()
}

pub(crate) fn sleep_ms(ms: u64) {
    thread::sleep(Duration::from_millis(ms));
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// "Manufacturer Product" from the USB strings, like OpenRGB's
/// `hid_get_manufacturer_string` + `hid_get_product_string`.
fn usb_name(node: &HidDeviceInfo, fallback: &str) -> String {
    let name = format!("{} {}", node.manufacturer.trim(), node.product.trim());
    let name = name.trim();

    if name.is_empty() {
        fallback.to_string()
    } else {
        name.to_string()
    }
}

/// The id of a node. The ARGB and Small ARGB controllers report a firmware
/// date as their serial number, so they are told apart by USB port.
fn device_id(family: Family, node: &HidDeviceInfo) -> String {
    match family {
        Family::Argb | Family::SmallArgb => format!(
            "hid:{:04x}:{:04x}:{}",
            node.vendor_id,
            node.product_id,
            node.port_path()
        ),
        _ => node.stable_id(),
    }
}

/// Identification without I/O; `Err` explains why a node is skipped.
fn identify(family: Family, node: &HidDeviceInfo) -> Result<(), String> {
    match family {
        Family::Argb => match node.serial.as_str() {
            argb::ARGB_FW0023 | argb::ARGB_FW0028 => Ok(()),
            serial => Err(format!("unsupported ARGB firmware (serial {serial:?})")),
        },
        Family::SmallArgb => match node.serial.as_str() {
            argb::SMALL_ARGB_FW0012 => Ok(()),
            serial => Err(format!(
                "unsupported Small ARGB firmware (serial {serial:?})"
            )),
        },
        Family::KeyboardV2 if keyboard::model(node.product_id).is_none() => {
            Err("OpenRGB 1.1 creates no controller for this keyboard".to_string())
        }
        _ => Ok(()),
    }
}

/// Name, zones and protocol of an identified node.
fn describe(
    family: Family,
    registration: &Registration,
    node: &HidDeviceInfo,
) -> Option<(String, Vec<ZoneInfo>, Box<dyn Protocol>)> {
    let pid = node.product_id;

    let described: (String, Vec<ZoneInfo>, Box<dyn Protocol>) = match family {
        Family::Argb => (
            usb_name(node, registration.name),
            argb::argb_zones(),
            Box::new(argb::ArgbProtocol),
        ),
        Family::SmallArgb => (
            usb_name(node, registration.name),
            argb::small_argb_zones(),
            Box::new(argb::SmallArgbProtocol),
        ),
        Family::Rgb => (
            "Cooler Master RGB Controller".to_string(),
            vec![ZoneInfo::fixed("Controller", simple::RGB_LED_COUNT)],
            Box::new(simple::RgbControllerProtocol),
        ),
        Family::MasterMouse => {
            let protocol = simple::MasterMouseProtocol::new(pid);
            (
                registration.name.to_string(),
                vec![ZoneInfo::fixed(registration.name, protocol.led_count())],
                Box::new(protocol),
            )
        }
        Family::Mm711 => {
            let name = usb_name(node, registration.name);
            let zone = ZoneInfo::fixed(name.clone(), 2);
            (name, vec![zone], Box::new(simple::Mm711Protocol))
        }
        Family::Mm712 => {
            let name = usb_name(node, registration.name);
            let zone = ZoneInfo::fixed(name.clone(), 1);
            (name, vec![zone], Box::new(simple::Mm712Protocol))
        }
        Family::Mp750 => (
            usb_name(node, registration.name),
            vec![ZoneInfo::fixed("Mousepad", 1)],
            Box::new(simple::Mp750Protocol),
        ),
        Family::Gpu => (
            "AMD RX 6xxx GPU".to_string(),
            vec![ZoneInfo::fixed("GPU", 1)],
            Box::new(simple::GpuProtocol {
                rx6900: pid == PID_RADEON_6900,
            }),
        ),
        Family::Monitor => (
            registration.name.to_string(),
            vec![ZoneInfo::fixed("Monitor", simple::MONITOR_LEDS)],
            Box::new(simple::MonitorProtocol),
        ),
        Family::Gd160 => (
            registration.name.to_string(),
            vec![
                ZoneInfo::fixed("Front Desk", simple::GD160_LEDS_PER_SIDE),
                ZoneInfo::fixed("Back Desk", simple::GD160_LEDS_PER_SIDE),
            ],
            Box::new(simple::Gd160Protocol),
        ),
        Family::KeyboardV1 | Family::KeyboardV2 => {
            let model = keyboard::model(pid)?;
            (
                registration.name.to_string(),
                vec![ZoneInfo::fixed("Keyboard", model.layout.len())],
                Box::new(keyboard::KeyboardProtocol::new(model)),
            )
        }
        Family::ArgbGen2A1 => return None,
    };

    Some(described)
}

struct CoolerMasterDriver {
    family: Family,
}

impl Driver for CoolerMasterDriver {
    fn name(&self) -> &'static str {
        self.family.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static Registration)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| registration_for(self.family, node).map(|r| (node.clone(), r)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids = HashSet::new();

        for (node, registration) in candidates {
            let path = node.path.display().to_string();

            if let Err(reason) = identify(self.family, &node) {
                ctx.log(format!("{path}: {}: {reason}", registration.name));
                continue;
            }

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

            let mut id = device_id(self.family, &node);
            let mut suffix = 2;
            while ids.contains(&id) {
                id = format!("{}#{suffix}", device_id(self.family, &node));
                suffix += 1;
            }
            ids.insert(id.clone());

            let device: Box<dyn Device> = if self.family == Family::ArgbGen2A1 {
                let (device, message) =
                    argb_gen2_a1::detect_device(Box::new(io), &node, registration.name, id);
                ctx.log(format!("{path}: {message}"));
                Box::new(device)
            } else {
                let Some((name, zones, protocol)) = describe(self.family, registration, &node)
                else {
                    continue;
                };
                Box::new(CoolerMasterDevice {
                    info: DeviceInfo {
                        id,
                        name,
                        vendor: VENDOR.to_string(),
                        kind: self.family.kind(),
                        location: node.location(),
                        driver: self.family.driver_name().to_string(),
                        zones,
                    },
                    io: Box::new(io),
                    protocol,
                    opened: false,
                })
            };

            ctx.log(format!(
                "{path}: {} with {} LED(s)",
                device.info().name,
                device.info().led_count()
            ));
            devices.push(device);
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.family, controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Cooler Master controller to the node its location names
/// on the running system. Keyboards store the bare hidraw path as location.
fn import_with(
    family: Family,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    let location = controller.location.trim();
    let path = location.strip_prefix("HID: ").unwrap_or(location).trim();
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && registration_for(family, node).is_some())?;
    identify(family, node).ok()?;

    let colors = controller.effective_colors();
    if colors.is_empty() {
        return None;
    }

    let mut config = DeviceConfig::new(device_id(family, node), controller.name.clone(), colors);
    if matches!(
        family,
        Family::Argb | Family::SmallArgb | Family::ArgbGen2A1
    ) {
        config.zone_sizes = controller.zone_sizes();
    }
    Some(config)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    Family::ALL
        .iter()
        .map(|&family| Box::new(CoolerMasterDriver { family }) as Box<dyn Driver>)
        .collect()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    use crate::hid::{HidUsage, BUS_USB};

    /// A transport that records writes and answers reads from a queue.
    #[derive(Clone, Default)]
    pub(crate) struct Recorder {
        pub writes: Arc<Mutex<Vec<Vec<u8>>>>,
        pub replies: Arc<Mutex<Vec<Vec<u8>>>>,
    }

    impl Transport for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.writes.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        /// Reads with a timeout of 1 ms or less are drains and see an empty
        /// queue, so scripted answers reach the request they belong to.
        fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
            let mut replies = self.replies.lock().unwrap();
            if replies.is_empty() || timeout <= Duration::from_millis(1) {
                return Ok(0);
            }
            let reply = replies.remove(0);
            let len = reply.len().min(buffer.len());
            buffer[..len].copy_from_slice(&reply[..len]);
            Ok(len)
        }
    }

    pub(crate) fn node(
        pid: u16,
        interface: Option<u8>,
        usage: (u16, u16),
        serial: &str,
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::from("/sys/class/hidraw/hidraw7/device"),
            bus_type: BUS_USB,
            vendor_id: COOLER_MASTER_VID,
            product_id: pid,
            interface_number: interface,
            serial: serial.to_string(),
            name: String::new(),
            manufacturer: "Cooler Master".to_string(),
            product: "Thing".to_string(),
            physical_path: "usb-0000:0d:00.0-4/input1".to_string(),
            usages: vec![HidUsage {
                page: usage.0,
                usage: usage.1,
            }],
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let pids: HashSet<u16> = REGISTRATIONS.iter().map(|r| r.product_id).collect();
        assert_eq!(pids.len(), REGISTRATIONS.len());

        // _IPU: interface and usage must match
        let mm712 = node(PID_MM712, Some(3), (0xFF0A, 2), "");
        assert_eq!(
            registration_for(Family::Mm712, &mm712).unwrap().name,
            "Cooler Master MM712"
        );
        assert!(
            registration_for(Family::Mm712, &node(PID_MM712, Some(1), (0xFF0A, 2), "")).is_none()
        );
        assert!(
            registration_for(Family::Mm712, &node(PID_MM712, Some(3), (0xFF00, 1), "")).is_none()
        );

        // _PU: any interface
        assert!(
            registration_for(Family::Mp750, &node(PID_MP750_L, None, (0xFF00, 1), "")).is_some()
        );

        // _I: interface only
        assert!(registration_for(
            Family::Gpu,
            &node(PID_RADEON_6900, Some(1), (0x0001, 6), "")
        )
        .is_some());
        assert!(registration_for(
            Family::Gpu,
            &node(PID_RADEON_6900, Some(0), (0xFF00, 1), "")
        )
        .is_none());

        // MM531 is commented out in OpenRGB
        assert!(registration_for(
            Family::MasterMouse,
            &node(PID_MM531, Some(1), (0xFF00, 1), "")
        )
        .is_none());

        // V1 keyboards are never matched by the V2 driver
        assert!(registration_for(
            Family::KeyboardV2,
            &node(PID_PRO_L, Some(1), (0xFF00, 1), "")
        )
        .is_none());
    }

    #[test]
    fn identification_follows_openrgb() {
        let argb = node(PID_ARGB, Some(0), (0xFF00, 1), "A202105291658");
        assert!(identify(Family::Argb, &argb).is_ok());
        assert!(identify(
            Family::Argb,
            &node(PID_ARGB, Some(0), (0xFF00, 1), "A201804091608")
        )
        .is_err());
        assert!(identify(
            Family::SmallArgb,
            &node(PID_SMALL_ARGB, Some(0), (0xFF00, 1), "A202104052336")
        )
        .is_ok());
        assert!(identify(
            Family::KeyboardV2,
            &node(PID_MK850, Some(1), (0xFF00, 1), "")
        )
        .is_err());
        assert!(identify(
            Family::KeyboardV2,
            &node(PID_SK653, Some(1), (0xFF00, 1), "")
        )
        .is_ok());

        assert_eq!(
            device_id(Family::Argb, &argb),
            "hid:2516:1011:usb-0000:0d:00.0-4"
        );
    }

    #[test]
    fn driver_names_are_unique() {
        let names: HashSet<&str> = Family::ALL.iter().map(|f| f.driver_name()).collect();
        assert_eq!(names.len(), Family::ALL.len());
        assert_eq!(drivers().len(), Family::ALL.len());
    }

    #[test]
    fn resize_checks_range() {
        let mut info = DeviceInfo {
            id: "x".into(),
            name: "x".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::LedStrip,
            location: String::new(),
            driver: String::new(),
            zones: argb::argb_zones(),
        };
        assert!(resize_info(&mut info, 0, 48).is_ok());
        assert_eq!(info.zones[0].led_count, 48);
        assert!(resize_info(&mut info, 0, 49).is_err());
        assert!(resize_info(&mut info, 4, 1).is_err());
        assert!(resize_info(&mut info, 9, 1).is_err());
    }

    #[test]
    fn device_runs_setup_once() {
        let recorder = Recorder::default();
        let mut device = CoolerMasterDevice {
            info: DeviceInfo {
                id: "x".into(),
                name: "MM712".into(),
                vendor: VENDOR.into(),
                kind: DeviceKind::Mouse,
                location: String::new(),
                driver: String::new(),
                zones: vec![ZoneInfo::fixed("MM712", 1)],
            },
            io: Box::new(recorder.clone()),
            protocol: Box::new(simple::Mm712Protocol),
            opened: false,
        };

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        device.set_colors(&[Rgb::new(4, 5, 6)]).unwrap();
        assert!(device.set_colors(&[]).is_err());

        let writes = recorder.writes.lock().unwrap();
        assert_eq!(writes.len(), 3);
        assert_eq!(&writes[0][..4], &[0x00, 0x5A, 0x81, 0x02]);
        assert_eq!(&writes[1][..7], &[0x00, 0x5A, 0x81, 0x03, 1, 2, 3]);
        assert_eq!(&writes[2][..7], &[0x00, 0x5A, 0x81, 0x03, 4, 5, 6]);
        assert!(writes.iter().all(|w| w.len() == PACKET_LEN));
    }
}
