// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cougar lighting: the 700K EVO keyboard and the Revenger ST mouse, both
//! over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/CougarController`
//! (`CougarKeyboardController`, Chris M (DrNo); `CougarRevengerSTController`,
//! Morgan Guimard). This module exports two drivers, `cougar_keyboard` and
//! `cougar_revenger_st`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU`:
//!
//! | Device | VID:PID | Interface | Usage page | Usage |
//! |---|---|---|---|---|
//! | Cougar 700K EVO Gaming Keyboard | 060b:7010 | 3 | 0xFF00 | 1 |
//! | Cougar Revenger ST | 12cf:0412 | 0 | 0x0001 | 2 |
//!
//! Detection only opens the hidraw node. Nothing is sent. OpenRGB's Revenger
//! ST constructor activates the direct mode of its three zones right away;
//! here that is part of the first [`Device::set_colors`] call, so detection
//! (and a dry run) never changes the device.
//!
//! # Cougar 700K EVO (`cougar_keyboard`)
//!
//! One zone "Keyboard" with 113 LEDs in OpenRGB's LED order (see
//! [`KEYBOARD_LED_NAMES`], which carries the key names OpenRGB shows; the
//! device model has no per-LED names yet). OpenRGB's "Direct" mode needs no
//! mode packet, so `set_colors` only sends the direct packets: output reports
//! of 65 bytes (report id 0) `00 14 2C 0B 00 FF 64 00 <flag>` followed by up
//! to 14 `<key value> R G B` groups. The flag is 1 for the first packet, 2 for
//! the following ones and 3 for the last one, but only when the last packet is
//! shorter than 14 LEDs (OpenRGB's rule; 113 LEDs end with a one-LED packet).
//! The packet buffer is reused, so the unused tail of the last packet repeats
//! the previous packet like in OpenRGB. 1 ms pause between packets.
//!
//! Never sent: the save sequence (`12 02`, `14 .. profile`, mode, `12 03`),
//! the hardware effect packets and the off mode.
//!
//! # Cougar Revenger ST (`cougar_revenger_st`)
//!
//! Three zones of one LED each: "Bottom", "Mouse wheel", "Logo". Feature
//! reports of 9 bytes (report id 0). Once, per zone, direct mode is activated
//! (`00 C4 0F 00 <mode map> <mode byte> 01`). Every `set_colors` sends, per
//! zone, one feature report for each of R, G and B (`00 C4 0F 00 <rgb map +
//! 0..2> <mode byte> <value>`) and one for the brightness (255). Nothing is
//! applied with the `C4 03 03 03` apply report, which OpenRGB sends only
//! after hardware effects.
//!
//! Not ported: the keyboard's hardware effects and save, the mouse's breathing,
//! swift and flow effects. `set_colors` needs only the direct paths.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;
use std::io;
use std::thread;
use std::time::Duration;

const VENDOR: &str = "Cougar";

const KEYBOARD_DRIVER: &str = "cougar_keyboard";
const KEYBOARD_VID: u16 = 0x060B;
const KEYBOARD_PID: u16 = 0x7010;
const KEYBOARD_INTERFACE: u8 = 3;
const KEYBOARD_USAGE_PAGE: u16 = 0xFF00;
const KEYBOARD_USAGE: u16 = 1;
const KEYBOARD_NAME: &str = "Cougar 700K EVO Gaming Keyboard";

const MOUSE_DRIVER: &str = "cougar_revenger_st";
const MOUSE_VID: u16 = 0x12CF;
const MOUSE_PID: u16 = 0x0412;
const MOUSE_INTERFACE: u8 = 0;
const MOUSE_USAGE_PAGE: u16 = 0x0001;
const MOUSE_USAGE: u16 = 2;
const MOUSE_NAME: &str = "Cougar Revenger ST";

const KEYBOARD_PACKET_LEN: usize = 65;
/// LED groups per direct packet.
const KEYBOARD_LEDS_PER_PACKET: usize = 14;
const KEYBOARD_DATA_OFFSET: usize = 9;
const KEYBOARD_FLAG_OFFSET: usize = 8;
/// Direct packet header, `COUGARKEYBOARDCONTROLLER_MODE_DIRECT`.
const KEYBOARD_DIRECT_HEADER: [u8; 9] = [0x00, 0x14, 0x2C, 0x0B, 0x00, 0xFF, 0x64, 0x00, 0x01];
const KEYBOARD_PACKET_PAUSE: Duration = Duration::from_millis(1);

/// Number of LEDs of the keyboard zone.
pub const KEYBOARD_LED_COUNT: usize = 113;

/// OpenRGB's LED names of the keyboard, in LED order.
pub const KEYBOARD_LED_NAMES: [&str; KEYBOARD_LED_COUNT] = [
    "Key: Escape",
    "Key: F1",
    "Key: F2",
    "Key: F3",
    "Key: F4",
    "Key: F5",
    "Key: F6",
    "Key: F7",
    "Key: F8",
    "Key: F9",
    "Key: F10",
    "Key: F11",
    "Key: F12",
    "Key: Print Screen",
    "Key: Scroll Lock",
    "Key: Pause/Break",
    "Key: Media Play/Pause",
    "Key: Media Volume -",
    "Key: Media Volume +",
    "Key: Media Mute",
    "Key: `",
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
    "Key: Insert",
    "Key: Home",
    "Key: Page Up",
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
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
    "Key: End",
    "Key: Page Down",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad +",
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
    "Key: Enter",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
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
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad Enter",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Windows",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: G1",
    "Key: G2",
    "Key: G3",
    "Key: G4",
    "Key: G5",
];

/// The key value the controller expects for each LED (`keyvalue_map`).
const KEYVALUE_MAP: [u8; KEYBOARD_LED_COUNT] = [
    0, 9, 18, 27, 36, 45, 54, 63, 72, 81, 90, 99, 108, 117, 126, 15, 135, 140, 141, 142, 1, 10, 19,
    28, 37, 46, 55, 64, 73, 82, 91, 100, 109, 127, 128, 24, 33, 42, 51, 60, 69, 2, 11, 20, 29, 38,
    47, 56, 65, 74, 83, 92, 101, 110, 119, 129, 78, 87, 96, 105, 16, 25, 3, 12, 21, 30, 39, 48, 57,
    66, 75, 84, 93, 102, 120, 34, 43, 52, 4, 22, 31, 40, 49, 58, 67, 76, 85, 94, 103, 121, 130, 70,
    79, 88, 106, 5, 14, 23, 50, 86, 95, 104, 113, 122, 131, 132, 133, 97, 147, 148, 149, 150, 151,
];

const MOUSE_ZONE_NAMES: [&str; 3] = ["Bottom", "Mouse wheel", "Logo"];
const MOUSE_REPORT_LEN: usize = 9;
const MOUSE_PACKET_START: u8 = 0xC4;
const MOUSE_ACTION_SET: u8 = 0x0F;
const MOUSE_DIRECT_MODE: u8 = 0x01;
const MOUSE_BRIGHTNESS_MAX: u8 = 0xFF;
/// `DIRECT_MODE` of OpenRGB's `cougar_mode`, per zone.
const MOUSE_MODE_MAPPING: [u8; 3] = [0x77, 0x55, 0xE6];
const MOUSE_MODE_BYTE: [u8; 3] = [0x01, 0x00, 0x00];
const MOUSE_RGB_MAPPING: [u8; 3] = [0x79, 0x57, 0xE8];
const MOUSE_BRIGHTNESS_MAPPING: [u8; 3] = [0x78, 0x56, 0xE7];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CougarKeyboard), Box::new(CougarRevengerSt)]
}

/// What the devices need from a hidraw node; a trait so tests can record.
trait Node: Send {
    fn output(&mut self, report: &[u8]) -> io::Result<()>;
    fn feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Node for HidDevice {
    fn output(&mut self, report: &[u8]) -> io::Result<()> {
        let written = self.write(report)?;
        if written < report.len() {
            return Err(io::Error::new(
                io::ErrorKind::WriteZero,
                format!("short write: {written} of {} bytes", report.len()),
            ));
        }
        Ok(())
    }

    fn feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

// ---------------------------------------------------------------------------
// Keyboard
// ---------------------------------------------------------------------------

/// OpenRGB `SetLedsDirect`: the output reports that show `colors` (one per
/// LED, in [`KEYBOARD_LED_NAMES`] order).
pub fn keyboard_direct_packets(colors: &[Rgb]) -> Vec<[u8; KEYBOARD_PACKET_LEN]> {
    let mut buffer = [0u8; KEYBOARD_PACKET_LEN];
    buffer[..KEYBOARD_DIRECT_HEADER.len()].copy_from_slice(&KEYBOARD_DIRECT_HEADER);

    let total = colors.len().min(KEYBOARD_LED_COUNT);
    let mut packets = Vec::new();
    let mut count = KEYBOARD_LEDS_PER_PACKET;
    let mut sent = 0;

    while sent < total {
        // The last packet, when it is not a full one, carries flag 3
        if sent + count > total {
            count = total - sent;
            buffer[KEYBOARD_FLAG_OFFSET] = 3;
        }

        for i in 0..count {
            let offset = KEYBOARD_DATA_OFFSET + i * 4;
            let led = sent + i;
            buffer[offset] = KEYVALUE_MAP[led];
            buffer[offset + 1] = colors[led].r;
            buffer[offset + 2] = colors[led].g;
            buffer[offset + 3] = colors[led].b;
        }

        packets.push(buffer);

        // After the first packet the flag is 2
        buffer[KEYBOARD_FLAG_OFFSET] = 2;
        sent += count;
    }

    packets
}

struct KeyboardDevice<T: Node> {
    info: DeviceInfo,
    node: T,
    pause: Duration,
}

impl<T: Node> Device for KeyboardDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != KEYBOARD_LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {KEYBOARD_LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for packet in keyboard_direct_packets(colors) {
            self.node
                .output(&packet)
                .map_err(|err| Error::io(format!("writing colours to {}", self.info.name), err))?;
            thread::sleep(self.pause);
        }

        Ok(())
    }
}

fn is_keyboard_node(node: &HidDeviceInfo) -> bool {
    node.matches(KEYBOARD_VID, KEYBOARD_PID)
        && node.interface_number == Some(KEYBOARD_INTERFACE)
        && node.has_usage(KEYBOARD_USAGE_PAGE, KEYBOARD_USAGE)
}

fn keyboard_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: KEYBOARD_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: KEYBOARD_DRIVER.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", KEYBOARD_LED_COUNT)],
    }
}

struct CougarKeyboard;

impl Driver for CougarKeyboard {
    fn name(&self) -> &'static str {
        KEYBOARD_DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_keyboard_node(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(KeyboardDevice {
                    info: keyboard_info(&node),
                    node: io,
                    pause: KEYBOARD_PACKET_PAUSE,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(
            controller,
            KEYBOARD_NAME,
            &hid::enumerate(),
            is_keyboard_node,
        )
    }
}

// ---------------------------------------------------------------------------
// Revenger ST
// ---------------------------------------------------------------------------

fn mouse_base_report() -> [u8; MOUSE_REPORT_LEN] {
    let mut report = [0u8; MOUSE_REPORT_LEN];
    report[1] = MOUSE_PACKET_START;
    report[2] = MOUSE_ACTION_SET;
    report
}

/// OpenRGB `ActivateMode(zone, DIRECT_MODE_VALUE)`.
pub fn mouse_activate_direct(zone: usize) -> [u8; MOUSE_REPORT_LEN] {
    let mut report = mouse_base_report();
    report[4] = MOUSE_MODE_MAPPING[zone];
    report[5] = MOUSE_MODE_BYTE[zone];
    report[6] = MOUSE_DIRECT_MODE;
    report
}

/// OpenRGB `SetDirect(zone, color, brightness)`: one report per colour
/// channel, then the brightness.
pub fn mouse_direct_reports(
    zone: usize,
    color: Rgb,
    brightness: u8,
) -> [[u8; MOUSE_REPORT_LEN]; 4] {
    let mut report = mouse_base_report();
    report[5] = MOUSE_MODE_BYTE[zone];

    let mut reports = [[0u8; MOUSE_REPORT_LEN]; 4];

    for (channel, value) in [color.r, color.g, color.b].into_iter().enumerate() {
        report[4] = MOUSE_RGB_MAPPING[zone] + channel as u8;
        report[6] = value;
        reports[channel] = report;
    }

    report[4] = MOUSE_BRIGHTNESS_MAPPING[zone];
    report[6] = brightness;
    reports[3] = report;
    reports
}

struct MouseDevice<T: Node> {
    info: DeviceInfo,
    node: T,
    activated: bool,
}

impl<T: Node> MouseDevice<T> {
    fn send(&mut self, report: &[u8; MOUSE_REPORT_LEN], what: &str) -> Result<(), Error> {
        self.node
            .feature(report)
            .map_err(|err| Error::io(format!("{what} on {}", self.info.name), err))
    }
}

impl<T: Node> Device for MouseDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != MOUSE_ZONE_NAMES.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                MOUSE_ZONE_NAMES.len(),
                colors.len()
            )));
        }

        if !self.activated {
            for zone in 0..MOUSE_ZONE_NAMES.len() {
                self.send(&mouse_activate_direct(zone), "activating direct mode")?;
            }
            self.activated = true;
        }

        for (zone, &color) in colors.iter().enumerate() {
            for report in mouse_direct_reports(zone, color, MOUSE_BRIGHTNESS_MAX) {
                self.send(&report, "setting colours")?;
            }
        }

        Ok(())
    }
}

fn is_mouse_node(node: &HidDeviceInfo) -> bool {
    node.matches(MOUSE_VID, MOUSE_PID)
        && node.interface_number == Some(MOUSE_INTERFACE)
        && node.has_usage(MOUSE_USAGE_PAGE, MOUSE_USAGE)
}

fn mouse_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: MOUSE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: MOUSE_DRIVER.to_string(),
        zones: MOUSE_ZONE_NAMES
            .iter()
            .map(|name| ZoneInfo::fixed(*name, 1))
            .collect(),
    }
}

struct CougarRevengerSt;

impl Driver for CougarRevengerSt {
    fn name(&self) -> &'static str {
        MOUSE_DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_mouse_node(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(MouseDevice {
                    info: mouse_info(&node),
                    node: io,
                    activated: false,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, MOUSE_NAME, &hid::enumerate(), is_mouse_node)
    }
}

// ---------------------------------------------------------------------------
// OpenRGB import
// ---------------------------------------------------------------------------

/// Maps an OpenRGB Cougar controller (named like the detector) to the id of
/// the node its location names on the running system.
fn import_with(
    controller: &OpenRgbController,
    name: &str,
    nodes: &[HidDeviceInfo],
    is_candidate: fn(&HidDeviceInfo) -> bool,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != name {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Log = Arc<Mutex<Vec<(&'static str, Vec<u8>)>>>;

    struct Recorder(Log);

    impl Node for Recorder {
        fn output(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(("output", report.to_vec()));
            Ok(())
        }

        fn feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(("feature", report.to_vec()));
            Ok(())
        }
    }

    fn node(vid: u16, pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-2/input3".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn tables_have_one_entry_per_led() {
        assert_eq!(KEYBOARD_LED_NAMES.len(), 113);
        assert_eq!(KEYVALUE_MAP.len(), 113);
        assert_eq!(KEYBOARD_LED_NAMES[0], "Key: Escape");
        assert_eq!(KEYBOARD_LED_NAMES[18], "Key: Media Volume +");
        assert_eq!(KEYBOARD_LED_NAMES[108], "Key: G1");
        assert_eq!(KEYBOARD_LED_NAMES[112], "Key: G5");
        assert_eq!(KEYBOARD_LED_NAMES[54], "Key: \\ (ANSI)");
        assert_eq!(&KEYVALUE_MAP[..4], &[0, 9, 18, 27]);
        assert_eq!(&KEYVALUE_MAP[108..], &[147, 148, 149, 150, 151]);

        let mut seen = std::collections::HashSet::new();
        assert!(KEYVALUE_MAP.iter().all(|value| seen.insert(*value)));
    }

    #[test]
    fn keyboard_packets_follow_openrgb() {
        let colors: Vec<Rgb> = (0..113).map(|i| Rgb::new(i as u8, 2, 3)).collect();
        let packets = keyboard_direct_packets(&colors);

        // 8 full packets and a one-LED packet
        assert_eq!(packets.len(), 9);
        assert_eq!(
            &packets[0][..9],
            &[0, 0x14, 0x2C, 0x0B, 0, 0xFF, 0x64, 0, 1]
        );
        assert_eq!(&packets[0][9..13], &[0, 0, 2, 3]);
        assert_eq!(&packets[0][13..17], &[9, 1, 2, 3]);
        assert_eq!(packets[0][61], KEYVALUE_MAP[13]);
        assert_eq!(packets[0][64], 3);

        for packet in &packets[1..8] {
            assert_eq!(packet[8], 2);
        }

        // Last packet: LED 112 (value 148... KEYVALUE_MAP[112]), flag 3, the
        // rest repeats the previous packet
        assert_eq!(packets[8][8], 3);
        assert_eq!(&packets[8][9..13], &[KEYVALUE_MAP[112], 112, 2, 3]);
        assert_eq!(&packets[8][13..], &packets[7][13..]);
    }

    #[test]
    fn short_updates_end_with_flag_3() {
        let packets = keyboard_direct_packets(&[Rgb::new(9, 8, 7)]);

        assert_eq!(packets.len(), 1);
        assert_eq!(packets[0][8], 3);
        assert_eq!(&packets[0][9..13], &[0, 9, 8, 7]);

        let packets = keyboard_direct_packets(&[Rgb::WHITE; 28]);

        // OpenRGB gives a run of whole packets no flag 3
        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][8], 1);
        assert_eq!(packets[1][8], 2);
    }

    #[test]
    fn keyboard_device_writes_every_packet() {
        let log: Log = Arc::default();
        let mut device = KeyboardDevice {
            info: keyboard_info(&node(KEYBOARD_VID, KEYBOARD_PID, 3, 0xFF00, 1)),
            node: Recorder(log.clone()),
            pause: Duration::ZERO,
        };

        assert!(device.set_colors(&[Rgb::BLACK; 5]).is_err());
        device.set_colors(&[Rgb::new(1, 2, 3); 113]).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.len(), 9);
        assert!(log
            .iter()
            .all(|(kind, report)| *kind == "output" && report.len() == 65 && report[0] == 0));
    }

    #[test]
    fn mouse_reports_follow_openrgb() {
        assert_eq!(
            mouse_activate_direct(0),
            [0, 0xC4, 0x0F, 0, 0x77, 0x01, 0x01, 0, 0]
        );
        assert_eq!(
            mouse_activate_direct(2),
            [0, 0xC4, 0x0F, 0, 0xE6, 0x00, 0x01, 0, 0]
        );

        let reports = mouse_direct_reports(1, Rgb::new(0x11, 0x22, 0x33), 0xFF);
        assert_eq!(reports[0], [0, 0xC4, 0x0F, 0, 0x57, 0x00, 0x11, 0, 0]);
        assert_eq!(reports[1], [0, 0xC4, 0x0F, 0, 0x58, 0x00, 0x22, 0, 0]);
        assert_eq!(reports[2], [0, 0xC4, 0x0F, 0, 0x59, 0x00, 0x33, 0, 0]);
        assert_eq!(reports[3], [0, 0xC4, 0x0F, 0, 0x56, 0x00, 0xFF, 0, 0]);

        let reports = mouse_direct_reports(0, Rgb::new(1, 2, 3), 0xFF);
        assert_eq!(reports[0][4], 0x79);
        assert_eq!(reports[0][5], 0x01);
        assert_eq!(reports[3][4], 0x78);
    }

    #[test]
    fn mouse_activates_once_then_sets_zones() {
        let log: Log = Arc::default();
        let mut device = MouseDevice {
            info: mouse_info(&node(MOUSE_VID, MOUSE_PID, 0, 1, 2)),
            node: Recorder(log.clone()),
            activated: false,
        };
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
        ];

        assert!(device.set_colors(&colors[..2]).is_err());
        device.set_colors(&colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 3 + 3 * 4);

        device.set_colors(&colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 3 + 2 * 3 * 4);
        assert!(log.lock().unwrap().iter().all(|(kind, report)| {
            *kind == "feature" && report.len() == MOUSE_REPORT_LEN && report[0] == 0
        }));
        assert_eq!(device.info().led_count(), 3);
    }

    #[test]
    fn detection_filters_match_openrgb() {
        assert!(is_keyboard_node(&node(0x060B, 0x7010, 3, 0xFF00, 1)));
        assert!(!is_keyboard_node(&node(0x060B, 0x7010, 2, 0xFF00, 1)));
        assert!(!is_keyboard_node(&node(0x060B, 0x7010, 3, 0xFF00, 2)));
        assert!(!is_keyboard_node(&node(0x12CF, 0x7010, 3, 0xFF00, 1)));
        assert!(is_mouse_node(&node(0x12CF, 0x0412, 0, 0x0001, 2)));
        assert!(!is_mouse_node(&node(0x12CF, 0x0412, 1, 0x0001, 2)));
        assert!(!is_mouse_node(&node(0x12CF, 0x0412, 0, 0x0001, 6)));
        assert!(!is_mouse_node(&node(0x060B, 0x0412, 0, 0x0001, 2)));
    }

    #[test]
    fn device_info_layouts() {
        let keyboard = keyboard_info(&node(KEYBOARD_VID, KEYBOARD_PID, 3, 0xFF00, 1));
        assert_eq!(keyboard.kind, DeviceKind::Keyboard);
        assert_eq!(keyboard.led_count(), 113);
        assert_eq!(keyboard.driver, "cougar_keyboard");
        assert!(keyboard.id.starts_with("hid:060b:7010:"));

        let mouse = mouse_info(&node(MOUSE_VID, MOUSE_PID, 0, 1, 2));
        assert_eq!(mouse.kind, DeviceKind::Mouse);
        let names: Vec<&str> = mouse.zones.iter().map(|zone| zone.name.as_str()).collect();
        assert_eq!(names, ["Bottom", "Mouse wheel", "Logo"]);
        assert!(mouse.zones.iter().all(|zone| zone.led_count == 1));
    }

    #[test]
    fn driver_names() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["cougar_keyboard", "cougar_revenger_st"]);
    }
}
