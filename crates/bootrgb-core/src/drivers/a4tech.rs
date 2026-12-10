// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A4Tech Bloody peripherals: the B820R keyboard and the W60 Pro, W70 Max,
//! W90 Max and W90 Pro mice and the MP 50RS mouse mat.
//!
//! Ported from OpenRGB's `A4TechController` (`BloodyB820RController` and
//! `BloodyMouseController`, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB). Two drivers:
//!
//! - `a4tech_b820r`: USB 09DA:FA10, interface 2, usage page 0xFF52, usage
//!   0x0210.
//! - `a4tech_mouse`: USB 09DA with product 37EA (W60 Pro, page 0xFF33 usage
//!   0x0529), 79EF (W70 Max, 0xFF33/0x0518), 3666 (W90 Max, 0xFF33/0x053D),
//!   39B6 (W90 Pro, 0xFF33/0x054D) or FA60 (MP 50RS, page 0xFFF2 usage
//!   0x6009), all interface 2.
//!
//! All devices speak 64-byte feature reports whose first byte is the report
//! id 0x07. Before colours are accepted the device must be switched to
//! software control with two reports (`07 03 06 01 ..`, then
//! `07 03 06 00 .. [8] = 01`). OpenRGB sends them when it creates the
//! controller; bootrgb detection opens the node but writes nothing, and the
//! two reports go out before the first colours instead.
//!
//! Colours (direct mode, nothing is stored on the device):
//!
//! - Keyboard: 104 keys, one plain zone `Keyboard` in the order of
//!   [`B820R_KEY_NAMES`]. Six reports `07 03 06 NN` (NN = 07 red, 08 red
//!   continued, 09 green, 0A green continued, 0B blue, 0C blue continued)
//!   carry the plane values; key *i* sits at byte `6 + i % 58` of the first
//!   report of its plane for keys 0 to 57 and of the continued report for
//!   keys 58 to 103.
//! - Mice and mat: one report `07 03 06 02` with R, G, B of the LED with
//!   hardware index *n* at bytes `8 + 3n`.
//!
//! OpenRGB's keyboard destructor sends the "release control" report so the
//! keyboard returns to its own effects when OpenRGB exits. bootrgb must not
//! do that after applying colours, so it never sends it.
//!
//! Lighting modes: every device has the single "Direct" mode (value 0x01,
//! per-LED colours), the only one OpenRGB offers. Its `DeviceUpdateMode()`
//! sends nothing, so `set_mode` does what [`Device::set_colors`] does. There
//! are no hardware effects and nothing is saved.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const A4TECH_VID: u16 = 0x09DA;
const INTERFACE: u8 = 2;

const PACKET_SIZE: usize = 64;

const B820R_PID: u16 = 0xFA10;
const B820R_USAGE_PAGE: u16 = 0xFF52;
const B820R_USAGE: u16 = 0x0210;
const B820R_KEY_COUNT: usize = 104;
/// Keys per report; the rest go into the "continued" report.
const B820R_KEYS_PER_REPORT: usize = 58;
const B820R_COLOR_OFFSET: usize = 6;

const MOUSE_DATA_OFFSET: usize = 8;

/// Key names of the B820R's 104 LEDs, in LED order (OpenRGB
/// `led_names`); the matrix of the full-size ANSI layout is not needed.
pub const B820R_KEY_NAMES: [&str; B820R_KEY_COUNT] = [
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
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Number Pad 0",
    "Key: Number Pad .",
];

/// A zone of a mouse or mouse mat: its name and the hardware index of each
/// of its LEDs, in order.
struct MouseZone {
    name: &'static str,
    leds: &'static [u8],
}

const W60_PRO: &[MouseZone] = &[
    MouseZone {
        name: "Scroll Wheel",
        leds: &[14],
    },
    MouseZone {
        name: "Mid Line",
        leds: &[0, 1, 2, 9, 3, 4, 5, 6],
    },
    MouseZone {
        name: "Logo",
        leds: &[10],
    },
    MouseZone {
        name: "Rear",
        leds: &[8, 7, 13, 12, 11],
    },
];

/// Shared by the W70 Max, W90 Max and W90 Pro.
const W90_MAX: &[MouseZone] = &[
    MouseZone {
        name: "Scroll Wheel",
        leds: &[14],
    },
    MouseZone {
        name: "Logo",
        leds: &[7],
    },
    MouseZone {
        name: "Rear",
        leds: &[13, 12, 11, 10, 9, 8, 6, 5, 4, 3, 2, 1, 0],
    },
];

const MP_50RS: &[MouseZone] = &[MouseZone {
    name: "Mouse Pad",
    leds: &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
}];

/// One mouse or mat registration of `BloodyMouseControllerDetect.cpp`.
struct MouseModel {
    name: &'static str,
    product_id: u16,
    usage_page: u16,
    usage: u16,
    mouse_mat: bool,
    zones: &'static [MouseZone],
}

const MICE: [MouseModel; 5] = [
    MouseModel {
        name: "Bloody W60 Pro",
        product_id: 0x37EA,
        usage_page: 0xFF33,
        usage: 0x0529,
        mouse_mat: false,
        zones: W60_PRO,
    },
    MouseModel {
        name: "Bloody W70 Max",
        product_id: 0x79EF,
        usage_page: 0xFF33,
        usage: 0x0518,
        mouse_mat: false,
        zones: W90_MAX,
    },
    MouseModel {
        name: "Bloody W90 Max",
        product_id: 0x3666,
        usage_page: 0xFF33,
        usage: 0x053D,
        mouse_mat: false,
        zones: W90_MAX,
    },
    MouseModel {
        name: "Bloody W90 Pro",
        product_id: 0x39B6,
        usage_page: 0xFF33,
        usage: 0x054D,
        mouse_mat: false,
        zones: W90_MAX,
    },
    MouseModel {
        name: "Bloody MP 50RS",
        product_id: 0xFA60,
        usage_page: 0xFFF2,
        usage: 0x6009,
        mouse_mat: true,
        zones: MP_50RS,
    },
];

impl MouseModel {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(A4TECH_VID, self.product_id)
            && node.interface_number == Some(INTERFACE)
            && node.has_usage(self.usage_page, self.usage)
    }

    #[cfg(test)]
    fn led_count(&self) -> usize {
        self.zones.iter().map(|zone| zone.leds.len()).sum()
    }

    fn zone_infos(&self) -> Vec<ZoneInfo> {
        self.zones
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.leds.len()))
            .collect()
    }
}

fn is_b820r(node: &HidDeviceInfo) -> bool {
    node.matches(A4TECH_VID, B820R_PID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(B820R_USAGE_PAGE, B820R_USAGE)
}

/// The two reports that switch the device to software control (`data` = 1)
/// or give control back (`data` = 0, never sent by bootrgb).
fn control_reports(data: u8) -> [[u8; PACKET_SIZE]; 2] {
    let mut first = [0u8; PACKET_SIZE];
    first[..4].copy_from_slice(&[0x07, 0x03, 0x06, 0x01]);

    let mut second = first;
    second[3] = 0x00;
    second[8] = data;

    [first, second]
}

/// The six colour reports of the keyboard: red, red continued, green, green
/// continued, blue, blue continued. Keys beyond `colors` stay black.
fn keyboard_reports(colors: &[Rgb]) -> [[u8; PACKET_SIZE]; 6] {
    let mut reports = [[0u8; PACKET_SIZE]; 6];

    for (index, report) in reports.iter_mut().enumerate() {
        report[..4].copy_from_slice(&[0x07, 0x03, 0x06, 0x07 + index as u8]);
    }

    for (key, color) in colors.iter().take(B820R_KEY_COUNT).enumerate() {
        let continued = usize::from(key >= B820R_KEYS_PER_REPORT);
        let byte = B820R_COLOR_OFFSET + key % B820R_KEYS_PER_REPORT;

        reports[continued][byte] = color.r;
        reports[2 + continued][byte] = color.g;
        reports[4 + continued][byte] = color.b;
    }

    reports
}

/// The report of a mouse or mat: `leds[i]` is the hardware index of
/// `colors[i]`.
fn mouse_report(leds: &[u8], colors: &[Rgb]) -> [u8; PACKET_SIZE] {
    let mut report = [0u8; PACKET_SIZE];
    report[..4].copy_from_slice(&[0x07, 0x03, 0x06, 0x02]);

    for (&led, color) in leds.iter().zip(colors) {
        let offset = MOUSE_DATA_OFFSET + 3 * usize::from(led);

        report[offset] = color.r;
        report[offset + 1] = color.g;
        report[offset + 2] = color.b;
    }

    report
}

/// The one thing the drivers need from a node, so the report sequences can be
/// tested without hardware.
trait FeatureSink: Send {
    fn send(&mut self, report: &[u8]) -> io::Result<()>;
}

impl FeatureSink for HidDevice {
    fn send(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

/// What a device does with its LED list.
enum Layout {
    Keyboard,
    Mouse { leds: Vec<u8> },
}

/// `BLOODY_B820R_MODE_DIRECT` and `BLOODYMOUSE_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0x01;

/// The mode list of OpenRGB's `RGBController_BloodyB820R` and
/// `RGBController_BloodyMouse` constructors.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

/// A detected A4Tech device.
struct A4Device<T: FeatureSink> {
    info: DeviceInfo,
    sink: T,
    layout: Layout,
    /// The software-control reports have been sent.
    controlled: bool,
}

impl<T: FeatureSink> A4Device<T> {
    fn take_control(&mut self) -> io::Result<()> {
        if !self.controlled {
            for report in control_reports(1) {
                self.sink.send(&report)?;
            }

            self.controlled = true;
        }

        Ok(())
    }
}

impl<T: FeatureSink> Device for A4Device<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let context = format!("writing the colours to {}", self.info.name);
        let result = (|| {
            self.take_control()?;

            match &self.layout {
                Layout::Keyboard => {
                    for report in keyboard_reports(colors) {
                        self.sink.send(&report)?;
                    }
                }
                Layout::Mouse { leds } => self.sink.send(&mouse_report(leds, colors))?,
            }

            Ok(())
        })();

        result.map_err(|err| Error::io(context, err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index >= mode_list().len() {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        }

        // Direct: DeviceUpdateMode() sends nothing; the colours are the update
        self.set_colors(colors)
    }
}

fn build_info(
    node: &HidDeviceInfo,
    driver: &str,
    name: &str,
    vendor: &str,
    kind: DeviceKind,
    zones: Vec<ZoneInfo>,
) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: name.to_string(),
        vendor: vendor.to_string(),
        kind,
        location: node.location(),
        driver: driver.to_string(),
        zones,
    }
}

/// Opens `node` for `driver`; logs and returns `None` when it is claimed or
/// cannot be opened.
fn open_node(ctx: &mut DetectContext, node: &HidDeviceInfo) -> Option<HidDevice> {
    let path = node.path.display().to_string();

    if !ctx.claim(path.clone()) {
        return None;
    }

    match node.open() {
        Ok(device) => Some(device),
        Err(err) => {
            ctx.log(format!("cannot open {path}: {err}"));
            None
        }
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(BloodyKeyboard), Box::new(BloodyMouse)]
}

struct BloodyKeyboard;

impl Driver for BloodyKeyboard {
    fn name(&self) -> &'static str {
        "a4tech_b820r"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_b820r(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let Some(sink) = open_node(ctx, &node) else {
                continue;
            };

            let info = build_info(
                &node,
                self.name(),
                "Bloody B820R",
                "A4Tech",
                DeviceKind::Keyboard,
                vec![ZoneInfo::fixed("Keyboard", B820R_KEY_COUNT)],
            );

            devices.push(Box::new(A4Device {
                info,
                sink,
                layout: Layout::Keyboard,
                controlled: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_keyboard(controller, &hid::enumerate())
    }
}

struct BloodyMouse;

impl Driver for BloodyMouse {
    fn name(&self) -> &'static str {
        "a4tech_mouse"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        // OpenRGB walks the registrations, then the nodes
        for model in &MICE {
            for node in nodes.iter().filter(|node| model.matches(node)) {
                let Some(sink) = open_node(ctx, node) else {
                    continue;
                };

                let kind = if model.mouse_mat {
                    DeviceKind::Other
                } else {
                    DeviceKind::Mouse
                };
                let info = build_info(
                    node,
                    self.name(),
                    model.name,
                    "Bloody",
                    kind,
                    model.zone_infos(),
                );
                let leds = model
                    .zones
                    .iter()
                    .flat_map(|zone| zone.leds.iter().copied())
                    .collect();

                devices.push(Box::new(A4Device {
                    info,
                    sink,
                    layout: Layout::Mouse { leds },
                    controlled: false,
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_mouse(controller, &hid::enumerate())
    }
}

fn node_of<'a>(
    controller: &OpenRgbController,
    nodes: &'a [HidDeviceInfo],
    accept: impl Fn(&HidDeviceInfo) -> bool,
) -> Option<&'a HidDeviceInfo> {
    let path = controller.hid_path()?;
    nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && accept(node))
}

fn import_keyboard(
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.name != "Bloody B820R" {
        return None;
    }

    let node = node_of(controller, nodes, is_b820r)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), "Bloody B820R", colors))
}

fn import_mouse(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let model = MICE.iter().find(|model| model.name == controller.name)?;
    let node = node_of(controller, nodes, |node| model.matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode};
    use crate::openrgb;
    use std::collections::HashSet;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        reports: Vec<Vec<u8>>,
        fail_at: Option<usize>,
    }

    impl FeatureSink for Fake {
        fn send(&mut self, report: &[u8]) -> io::Result<()> {
            if self.fail_at == Some(self.reports.len()) {
                return Err(io::Error::other("stall"));
            }

            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(path: &str, pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: A4TECH_VID,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input2".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    fn keyboard() -> A4Device<Fake> {
        A4Device {
            info: build_info(
                &node("/dev/hidraw4", B820R_PID, 2, B820R_USAGE_PAGE, B820R_USAGE),
                "a4tech_b820r",
                "Bloody B820R",
                "A4Tech",
                DeviceKind::Keyboard,
                vec![ZoneInfo::fixed("Keyboard", B820R_KEY_COUNT)],
            ),
            sink: Fake::default(),
            layout: Layout::Keyboard,
            controlled: false,
        }
    }

    fn mouse(model: &MouseModel) -> A4Device<Fake> {
        A4Device {
            info: build_info(
                &node(
                    "/dev/hidraw5",
                    model.product_id,
                    2,
                    model.usage_page,
                    model.usage,
                ),
                "a4tech_mouse",
                model.name,
                "Bloody",
                DeviceKind::Mouse,
                model.zone_infos(),
            ),
            sink: Fake::default(),
            layout: Layout::Mouse {
                leds: model
                    .zones
                    .iter()
                    .flat_map(|zone| zone.leds.iter().copied())
                    .collect(),
            },
            controlled: false,
        }
    }

    #[test]
    fn key_names_are_complete() {
        assert_eq!(B820R_KEY_NAMES.len(), 104);
        let unique: HashSet<&str> = B820R_KEY_NAMES.iter().copied().collect();
        assert_eq!(unique.len(), 104);
        assert_eq!(B820R_KEY_NAMES[0], "Key: Escape");
        assert_eq!(B820R_KEY_NAMES[15], "Key: Pause/Break");
        assert_eq!(B820R_KEY_NAMES[16], "Key: `");
        assert_eq!(B820R_KEY_NAMES[57], "Key: Number Pad +");
        assert_eq!(B820R_KEY_NAMES[58], "Key: Caps Lock");
        assert_eq!(B820R_KEY_NAMES[103], "Key: Number Pad .");
    }

    #[test]
    fn mouse_tables_match_openrgb() {
        assert_eq!(MICE.len(), 5);
        assert_eq!(MICE[0].led_count(), 15);
        assert_eq!(MICE[1].led_count(), 15);
        assert_eq!(MICE[4].led_count(), 10);

        // Hardware indices are unique within a device and fit the report
        for model in &MICE {
            let leds: Vec<u8> = model
                .zones
                .iter()
                .flat_map(|zone| zone.leds.iter().copied())
                .collect();
            let unique: HashSet<u8> = leds.iter().copied().collect();

            assert_eq!(unique.len(), leds.len(), "{}", model.name);
            assert!(leds
                .iter()
                .all(|&led| MOUSE_DATA_OFFSET + 3 * usize::from(led) + 2 < PACKET_SIZE));
        }

        let products: HashSet<u16> = MICE.iter().map(|model| model.product_id).collect();
        assert_eq!(products.len(), 5);
        assert!(MICE[4].mouse_mat && !MICE[0].mouse_mat);
    }

    #[test]
    fn matches_nodes_like_openrgb() {
        let w60 = &MICE[0];

        assert!(w60.matches(&node("/dev/hidraw1", 0x37EA, 2, 0xFF33, 0x0529)));
        assert!(!w60.matches(&node("/dev/hidraw1", 0x37EA, 1, 0xFF33, 0x0529)));
        assert!(!w60.matches(&node("/dev/hidraw1", 0x37EA, 2, 0xFF33, 0x0518)));
        assert!(!w60.matches(&node("/dev/hidraw1", 0x79EF, 2, 0xFF33, 0x0529)));

        let mut other_vendor = node("/dev/hidraw1", 0x37EA, 2, 0xFF33, 0x0529);
        other_vendor.vendor_id = 0x046D;
        assert!(!w60.matches(&other_vendor));

        assert!(is_b820r(&node("/dev/hidraw2", 0xFA10, 2, 0xFF52, 0x0210)));
        assert!(!is_b820r(&node("/dev/hidraw2", 0xFA10, 0, 0xFF52, 0x0210)));
        assert!(!is_b820r(&node("/dev/hidraw2", 0xFA10, 2, 0xFF52, 0x0001)));
        // The mat has its own usage
        assert!(MICE[4].matches(&node("/dev/hidraw3", 0xFA60, 2, 0xFFF2, 0x6009)));
    }

    #[test]
    fn control_reports_take_software_control() {
        let [first, second] = control_reports(1);

        assert_eq!(first[..9], [0x07, 0x03, 0x06, 0x01, 0, 0, 0, 0, 0]);
        assert_eq!(second[..9], [0x07, 0x03, 0x06, 0x00, 0, 0, 0, 0, 1]);
        assert_eq!(first.len(), 64);
        assert!(first[9..].iter().all(|&byte| byte == 0));
        assert!(second[9..].iter().all(|&byte| byte == 0));
        assert_eq!(control_reports(0)[1][8], 0);
    }

    #[test]
    fn keyboard_reports_split_the_planes() {
        let mut colors = vec![Rgb::BLACK; 104];
        colors[0] = Rgb::new(1, 2, 3);
        colors[57] = Rgb::new(4, 5, 6);
        colors[58] = Rgb::new(7, 8, 9);
        colors[103] = Rgb::new(10, 11, 12);

        let reports = keyboard_reports(&colors);

        for (index, report) in reports.iter().enumerate() {
            assert_eq!(report[..6], [0x07, 0x03, 0x06, 0x07 + index as u8, 0, 0]);
        }

        // Key 0 and 57: first report of each plane, bytes 6 and 63
        assert_eq!((reports[0][6], reports[2][6], reports[4][6]), (1, 2, 3));
        assert_eq!((reports[0][63], reports[2][63], reports[4][63]), (4, 5, 6));
        // Key 58 and 103: continued reports, bytes 6 and 51
        assert_eq!((reports[1][6], reports[3][6], reports[5][6]), (7, 8, 9));
        assert_eq!(
            (reports[1][51], reports[3][51], reports[5][51]),
            (10, 11, 12)
        );
        // Nothing else is set
        let lit: usize = reports
            .iter()
            .map(|report| report[6..].iter().filter(|&&byte| byte != 0).count())
            .sum();
        assert_eq!(lit, 12);
    }

    #[test]
    fn mouse_reports_use_hardware_indices() {
        let leds = [14u8, 0, 9];
        let report = mouse_report(
            &leds,
            &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)],
        );

        assert_eq!(report[..4], [0x07, 0x03, 0x06, 0x02]);
        assert_eq!(report[50..53], [1, 2, 3]);
        assert_eq!(report[8..11], [4, 5, 6]);
        assert_eq!(report[35..38], [7, 8, 9]);
        assert_eq!(report.len(), 64);
    }

    #[test]
    fn keyboard_takes_control_once_then_colours() {
        let mut dev = keyboard();
        dev.set_colors(&[Rgb::WHITE; 104]).unwrap();

        // 2 control reports + 6 colour reports
        assert_eq!(dev.sink.reports.len(), 8);
        assert_eq!(dev.sink.reports[0][3], 0x01);
        assert_eq!(dev.sink.reports[1][8], 1);
        assert_eq!(dev.sink.reports[2][3], 0x07);
        assert_eq!(dev.sink.reports[7][3], 0x0C);

        dev.set_colors(&[Rgb::BLACK; 104]).unwrap();
        assert_eq!(dev.sink.reports.len(), 14);

        // The release report (data = 0) is never sent
        assert!(dev
            .sink
            .reports
            .iter()
            .all(|report| !(report[3] == 0x00 && report[2] == 0x06 && report[8] == 0)));
    }

    #[test]
    fn mouse_sends_one_report_after_control() {
        let mut dev = mouse(&MICE[2]);
        assert_eq!(dev.info.led_count(), 15);
        assert_eq!(dev.info.zones.len(), 3);

        dev.set_colors(&[Rgb::new(9, 9, 9); 15]).unwrap();
        assert_eq!(dev.sink.reports.len(), 3);
        assert_eq!(dev.sink.reports[2][3], 0x02);

        // Logo (zone 1) is LED 7, scroll wheel (zone 0) LED 14
        assert_eq!(dev.sink.reports[2][8 + 21..8 + 24], [9, 9, 9]);
        assert_eq!(dev.sink.reports[2][8 + 42..8 + 45], [9, 9, 9]);

        dev.set_colors(&[Rgb::BLACK; 15]).unwrap();
        assert_eq!(dev.sink.reports.len(), 4);
    }

    #[test]
    fn direct_is_the_only_mode() {
        let dev = keyboard();
        let modes = dev.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0x01);
        assert_eq!(modes[0].flags, crate::ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(mouse(&MICE[0]).modes(), modes);
    }

    #[test]
    fn direct_mode_sends_the_colours() {
        let mut keys = keyboard();
        let settings = keys.modes()[0].settings(&Default::default());
        keys.set_mode(0, &settings, &[Rgb::WHITE; 104]).unwrap();
        // 2 control reports + 6 colour reports, like set_colors
        assert_eq!(keys.sink.reports.len(), 8);
        assert!(keys.set_mode(1, &settings, &[Rgb::WHITE; 104]).is_err());

        let mut mice = mouse(&MICE[2]);
        mice.set_mode(0, &settings, &[Rgb::new(9, 9, 9); 15])
            .unwrap();
        assert_eq!(mice.sink.reports.len(), 3);
        assert_eq!(mice.sink.reports[2][3], 0x02);
    }

    #[test]
    fn wrong_colour_counts_and_failures() {
        let mut dev = keyboard();
        assert!(dev.set_colors(&[Rgb::WHITE]).is_err());
        assert!(dev.sink.reports.is_empty());

        // A failing control report is retried on the next update
        let mut flaky = keyboard();
        flaky.sink.fail_at = Some(0);
        assert!(flaky.set_colors(&[Rgb::WHITE; 104]).is_err());
        assert!(flaky.sink.reports.is_empty());

        flaky.sink.fail_at = None;
        flaky.set_colors(&[Rgb::WHITE; 104]).unwrap();
        assert_eq!(flaky.sink.reports.len(), 8);
    }

    fn controller(name: &str, vendor: &str, path: &str) -> OpenRgbController {
        let profile = format!(
            r#"{{"controllers": [{{"name": "{name}", "vendor": "{vendor}",
            "location": "HID: {path}", "active_mode": 0, "modes": [{{"name": "Direct"}}],
            "colors": [255, 65280]}}]}}"#
        );
        openrgb::parse_profile(&profile).unwrap().remove(0)
    }

    #[test]
    fn imports_resolve_the_node() {
        let nodes = [
            node("/dev/hidraw4", B820R_PID, 2, B820R_USAGE_PAGE, B820R_USAGE),
            node("/dev/hidraw5", 0x3666, 2, 0xFF33, 0x053D),
        ];

        let keyboard = import_keyboard(
            &controller("Bloody B820R", "A4Tech", "/dev/hidraw4"),
            &nodes,
        )
        .expect("keyboard");
        assert_eq!(keyboard.id, "hid:09da:fa10:usb-0000:0d:00.0-3");
        assert_eq!(
            keyboard.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );

        // The node number moved: no mapping
        assert!(import_keyboard(
            &controller("Bloody B820R", "A4Tech", "/dev/hidraw9"),
            &nodes
        )
        .is_none());

        let mouse = import_mouse(
            &controller("Bloody W90 Max", "Bloody", "/dev/hidraw5"),
            &nodes,
        )
        .expect("mouse");
        assert_eq!(mouse.id, "hid:09da:3666:usb-0000:0d:00.0-3");
        assert_eq!(mouse.name, "Bloody W90 Max");

        // Wrong name for the node, and the keyboard is not a mouse
        assert!(import_mouse(
            &controller("Bloody W60 Pro", "Bloody", "/dev/hidraw5"),
            &nodes
        )
        .is_none());
        assert!(import_mouse(
            &controller("Bloody B820R", "A4Tech", "/dev/hidraw4"),
            &nodes
        )
        .is_none());
    }
}
