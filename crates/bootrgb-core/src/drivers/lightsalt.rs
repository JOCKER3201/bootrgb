//! Light&Salt keyboards and keypads (0483:5750, USB interface 1, usage page
//! 1 usage 0).
//!
//! Ported from OpenRGB 1.1 `Controllers/LightSaltController` (James Buren,
//! GPL-2.0-or-later, <https://gitlab.com/CalcProgrammer1/OpenRGB>), matching
//! `REGISTER_HID_DETECTOR_IPU("LightSalt Peripherals", ..., 0x0483, 0x5750,
//! 1, 1, 0)`.
//!
//! Detection: the vendor/product pair is shared with other devices, so the
//! node's USB manufacturer and product strings must both contain
//! `Light&Salt` (checked first, before anything is written). Then, as
//! OpenRGB, two query reports are sent, both read-only: `FE F5 06` (model
//! name, informational) and `FE FF` (device class and firmware version).
//! The class decides what the device is: `Light&Salt_keyboard1` is the
//! 83-key keyboard, `Light&Salt_KEY_PAD` the 18-key keypad; any other class is
//! skipped. The queries do not change device state, so a dry run sends them
//! as well.
//!
//! Colours: 33-byte output reports (report id 0, 32 bytes of payload). The
//! "custom" mode is selected (`FE 05 <brightness>`, 25 ms pause, `FE 03 00
//! 00 <speed>`; OpenRGB's Custom mode, brightness 0x80), the colour filter
//! is set (`FE 04 R G B`), then for each of the 4 (keyboard) or 1 (keypad)
//! colour sets the rows are written (`<0x03 + set> <0x01 + row * columns>
//! <columns * RGB>`) and applied (`FE 01 <sets>`). Some keys have a
//! "deflection": bit `n` of it lightens the key's colour in set `n` by
//! 50 % towards white, as in OpenRGB.
//!
//! The device has a separate "save to device" command (`FE F0 <sets>`) which
//! bootrgb never sends; the colours only apply until the next power cycle or
//! mode change.
//!
//! The colour filter is the last LED of the device (zone "Color Filter"),
//! a colour applied on top of the key colours. OpenRGB starts it as white,
//! which leaves the colours as they are; configurations that give one colour
//! for all LEDs set the filter to that colour as well.

use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const LIGHTSALT_VID: u16 = 0x0483;
const LIGHTSALT_PID: u16 = 0x5750;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 1;
const USAGE: u16 = 0;

const PACKET_LENGTH: usize = 32;
const WRITE_LENGTH: usize = PACKET_LENGTH + 1;
const QUERY_TIMEOUT: Duration = Duration::from_millis(100);
const MODE_PAUSE: Duration = Duration::from_millis(25);
/// Stale reports drained before the queries.
const DRAIN_LIMIT: usize = 64;

/// OpenRGB's Custom mode: wire value 0, default brightness, no direction.
const BRIGHTNESS_DEFAULT: u8 = 0x80;
const SPEED: u8 = 0;

const MANUFACTURER_MARK: &str = "Light&Salt";
const CLASS_KEYBOARD: &str = "Light&Salt_keyboard1";
const CLASS_KEYPAD: &str = "Light&Salt_KEY_PAD";

const KEYBOARD_NAMES: [&str; 83] = [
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
    "Key: Delete",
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
    "Key: Print Screen",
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
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
];

const KEYBOARD_INDICES: [u8; 83] = [
    // Row 1
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, // Row 2
    15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, // Row 3
    30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, // Row 4
    45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, // Row 5
    60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 73, // Row 6
    75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 87, 88, 89,
];

const KEYBOARD_DEFLECTIONS: [u8; 83] = [
    // Row 1
    0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, // Row 2
    0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0x0, 0x0, // Row 3
    0x0, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0xA, 0xA, 0xA, 0x0, // Row 4
    0x0, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0xA, 0xA, 0x0, // Row 5
    0x0, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0xA, 0xA, 0xA, 0x0, 0x0, // Row 6
    0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0,
];

const KEYPAD_NAMES: [&str; 18] = [
    "Key: Tab",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Backspace",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad -",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: +",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: Number Pad Enter",
];

const KEYPAD_INDICES: [u8; 18] = [
    // Row 1
    0, 1, 2, 3, // Row 2
    4, 5, 6, 7, // Row 3
    8, 9, 10, 11, // Row 4
    12, 13, 14, // Row 5
    16, 17, 18,
];

const KEYPAD_DEFLECTIONS: [u8; 18] = [0; 18];

/// What differs between the two device types.
struct Layout {
    class: &'static str,
    /// "Keyboard" or "Keypad", the zone and device name suffix.
    label: &'static str,
    sets: usize,
    rows: usize,
    columns: usize,
    names: &'static [&'static str],
    indices: &'static [u8],
    deflections: &'static [u8],
}

static KEYBOARD: Layout = Layout {
    class: CLASS_KEYBOARD,
    label: "Keyboard",
    sets: 4,
    rows: 9,
    columns: 10,
    names: &KEYBOARD_NAMES,
    indices: &KEYBOARD_INDICES,
    deflections: &KEYBOARD_DEFLECTIONS,
};

static KEYPAD: Layout = Layout {
    class: CLASS_KEYPAD,
    label: "Keypad",
    sets: 1,
    rows: 5,
    columns: 10,
    names: &KEYPAD_NAMES,
    indices: &KEYPAD_INDICES,
    deflections: &KEYPAD_DEFLECTIONS,
};

impl Layout {
    fn for_class(class: &str) -> Option<&'static Layout> {
        [&KEYBOARD, &KEYPAD]
            .into_iter()
            .find(|layout| layout.class == class)
    }

    fn name(&self) -> String {
        format!("LightSalt {}", self.label)
    }

    fn led_count(&self) -> usize {
        self.indices.len()
    }
}

/// The OpenRGB LED names of a device class (`Light&Salt_keyboard1`,
/// `Light&Salt_KEY_PAD`), in LED order; the colour filter follows them.
pub fn led_names(class: &str) -> Option<&'static [&'static str]> {
    Layout::for_class(class).map(|layout| layout.names)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LightSalt)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(LIGHTSALT_VID, LIGHTSALT_PID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB's check before it talks to the node.
fn has_lightsalt_strings(node: &HidDeviceInfo) -> bool {
    node.manufacturer.contains(MANUFACTURER_MARK) && node.product.contains(MANUFACTURER_MARK)
}

/// A NUL-terminated string at the start of `bytes`.
fn c_string(bytes: &[u8]) -> &str {
    let end = bytes
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..end]).unwrap_or("")
}

/// Device class and firmware version of a `FE FF` answer.
fn parse_class(report: &[u8]) -> (String, String) {
    let class = c_string(report);
    let rest = report.get(class.len() + 1..).unwrap_or(&[]);

    (class.to_string(), c_string(rest).to_string())
}

/// The model name of a `FE F5 06` answer.
fn parse_model(report: &[u8]) -> String {
    c_string(report.get(3..).unwrap_or(&[])).to_string()
}

fn query_packet(args: &[u8]) -> [u8; WRITE_LENGTH] {
    let mut packet = [0u8; WRITE_LENGTH];
    packet[1] = 0xFE;
    packet[2..2 + args.len()].copy_from_slice(args);
    packet
}

/// `SetBrightness`.
fn brightness_packet(brightness: u8) -> [u8; WRITE_LENGTH] {
    query_packet(&[0x05, brightness])
}

/// `SetMode` for the Custom mode.
fn custom_mode_packet() -> [u8; WRITE_LENGTH] {
    query_packet(&[0x03, 0x00, 0x00, SPEED])
}

/// `SetFilter`.
fn filter_packet(color: Rgb) -> [u8; WRITE_LENGTH] {
    query_packet(&[0x04, color.r, color.g, color.b])
}

/// `ApplyColors`.
fn apply_packet(sets: usize) -> [u8; WRITE_LENGTH] {
    let mut packet = query_packet(&[0x01]);

    for set in 0..sets {
        packet[3 + set] = 0x03 + set as u8;
    }

    packet
}

/// 50 % towards white (`DeflectColor`).
fn deflect(color: Rgb) -> Rgb {
    let lighten = |value: u8| {
        let value = u32::from(value);
        (value + (255 - value) * 50 / 100) as u8
    };

    Rgb::new(lighten(color.r), lighten(color.g), lighten(color.b))
}

/// The colour grid of every set, rows of `columns` colours; unused cells are
/// black.
fn color_sets(layout: &Layout, colors: &[Rgb]) -> Vec<Vec<Vec<Rgb>>> {
    let mut data = vec![vec![vec![Rgb::BLACK; layout.columns]; layout.rows]; layout.sets];

    for (led, color) in colors.iter().take(layout.led_count()).enumerate() {
        let index = usize::from(layout.indices[led]);
        let (row, column) = (index / layout.columns, index % layout.columns);

        for (set, grid) in data.iter_mut().enumerate() {
            grid[row][column] = if layout.deflections[led] & (1 << set) != 0 {
                deflect(*color)
            } else {
                *color
            };
        }
    }

    data
}

/// `SetColors`: one report per row of every set.
fn row_packets(layout: &Layout, colors: &[Rgb]) -> Vec<[u8; WRITE_LENGTH]> {
    let data = color_sets(layout, colors);
    let mut packets = Vec::new();

    for (set, grid) in data.iter().enumerate() {
        for (row, cells) in grid.iter().enumerate() {
            let mut packet = [0u8; WRITE_LENGTH];
            packet[1] = 0x03 + set as u8;
            packet[2] = 0x01 + (row * layout.columns) as u8;

            for (column, color) in cells.iter().enumerate() {
                packet[3 + column * 3] = color.r;
                packet[4 + column * 3] = color.g;
                packet[5 + column * 3] = color.b;
            }

            packets.push(packet);
        }
    }

    packets
}

struct LightSalt;

impl Driver for LightSalt {
    fn name(&self) -> &'static str {
        "lightsalt"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !has_lightsalt_strings(&node) {
                ctx.log(format!("{path}: not a Light&Salt device, skipped"));
                continue;
            }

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

            let Some(identity) = query_identity(&mut io) else {
                ctx.log(format!("{path}: the device did not answer the class query"));
                continue;
            };

            let Some(layout) = Layout::for_class(&identity.class) else {
                ctx.log(format!(
                    "{path}: unknown device class `{}`, skipped",
                    identity.class
                ));
                continue;
            };

            ctx.log(format!(
                "{path}: {} (model {}, firmware {})",
                layout.name(),
                identity.model,
                identity.firmware
            ));
            devices.push(Box::new(LightSaltDevice {
                info: device_info(&node, layout, &identity),
                io,
                layout,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB "LightSalt Keyboard" or "LightSalt Keypad" controller to
/// the id of the node its location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let layout = [&KEYBOARD, &KEYPAD]
        .into_iter()
        .find(|layout| layout.name() == controller.name)?;

    if controller.vendor != "LightSalt" || controller.colors.len() != layout.led_count() + 1 {
        return None;
    }

    let path = std::path::Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_candidate(node))?;

    Some(DeviceConfig::new(
        node.stable_id(),
        layout.name(),
        controller.effective_colors(),
    ))
}

struct Identity {
    model: String,
    class: String,
    firmware: String,
}

/// Reads one full report; `None` for a short read, a timeout or an error
/// (OpenRGB requires exactly 32 bytes).
fn read_report(io: &mut HidDevice) -> Option<[u8; PACKET_LENGTH]> {
    let mut report = [0u8; PACKET_LENGTH];

    match io.read_timeout(&mut report, QUERY_TIMEOUT) {
        Ok(PACKET_LENGTH) => Some(report),
        _ => None,
    }
}

/// `QueryDeviceModel` and `QueryDeviceClass`. The model is informational and
/// may be missing; the class answer is required.
fn query_identity(io: &mut HidDevice) -> Option<Identity> {
    // stale input would be taken for the answer
    for _ in 0..DRAIN_LIMIT {
        let mut stale = [0u8; PACKET_LENGTH];

        if !matches!(io.read_timeout(&mut stale, Duration::ZERO), Ok(read) if read > 0) {
            break;
        }
    }

    let mut model = String::new();

    if io.write(&query_packet(&[0xF5, 0x06])).ok() == Some(WRITE_LENGTH) {
        if let Some(report) = read_report(io) {
            model = parse_model(&report);
        }
    }

    if io.write(&query_packet(&[0xFF])).ok() != Some(WRITE_LENGTH) {
        return None;
    }

    let report = read_report(io)?;
    let (class, firmware) = parse_class(&report);

    Some(Identity {
        model,
        class,
        firmware,
    })
}

fn device_info(node: &HidDeviceInfo, layout: &Layout, identity: &Identity) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: layout.name(),
        vendor: "LightSalt".to_string(),
        kind: DeviceKind::Keyboard,
        location: format!(
            "{} (model {}, firmware {})",
            node.location(),
            identity.model,
            identity.firmware
        ),
        driver: "lightsalt".to_string(),
        zones: vec![
            ZoneInfo::fixed(layout.label, layout.led_count()),
            ZoneInfo::fixed("Color Filter", 1),
        ],
    }
}

struct LightSaltDevice {
    info: DeviceInfo,
    io: HidDevice,
    layout: &'static Layout,
}

impl LightSaltDevice {
    fn send(&mut self, packet: &[u8; WRITE_LENGTH]) -> Result<(), Error> {
        self.io
            .write(packet)
            .map(|_| ())
            .map_err(|err| Error::io(format!("{}: output report", self.info.name), err))
    }
}

impl Device for LightSaltDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let keys = self.layout.led_count();

        if colors.len() != keys + 1 {
            return Err(Error::protocol(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                keys + 1,
                colors.len()
            )));
        }

        // OpenRGB's Custom mode
        self.send(&brightness_packet(BRIGHTNESS_DEFAULT))?;
        thread::sleep(MODE_PAUSE);
        self.send(&custom_mode_packet())?;

        self.send(&filter_packet(colors[keys]))?;

        for packet in row_packets(self.layout, &colors[..keys]) {
            self.send(&packet)?;
        }

        self.send(&apply_packet(self.layout.sets))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::collections::HashSet;
    use std::path::PathBuf;

    fn node(manufacturer: &str, product: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: LIGHTSALT_VID,
            product_id: LIGHTSALT_PID,
            interface_number: Some(1),
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: manufacturer.into(),
            product: product.into(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
            usages: vec![HidUsage { page: 1, usage: 0 }],
        }
    }

    #[test]
    fn detector_registration() {
        let good = node("Light&Salt", "Light&Salt Board");
        assert!(is_candidate(&good));
        assert!(has_lightsalt_strings(&good));

        let mut other = good.clone();
        other.interface_number = Some(0);
        assert!(!is_candidate(&other));

        let mut other = good.clone();
        other.usages = vec![HidUsage { page: 1, usage: 6 }];
        assert!(!is_candidate(&other));

        let mut other = good.clone();
        other.product_id = 0x5751;
        assert!(!is_candidate(&other));

        assert!(!has_lightsalt_strings(&node(
            "STMicroelectronics",
            "Light&Salt"
        )));
        assert!(!has_lightsalt_strings(&node("Light&Salt", "Other")));
        assert!(!has_lightsalt_strings(&node("", "")));
    }

    #[test]
    fn tables_are_consistent() {
        for layout in [&KEYBOARD, &KEYPAD] {
            assert_eq!(layout.names.len(), layout.led_count());
            assert_eq!(layout.deflections.len(), layout.led_count());

            let unique: HashSet<u8> = layout.indices.iter().copied().collect();
            assert_eq!(unique.len(), layout.led_count(), "duplicate cell");

            for &index in layout.indices {
                assert!(
                    usize::from(index) / layout.columns < layout.rows,
                    "index {index} outside the grid"
                );
            }
        }

        assert_eq!(KEYBOARD.led_count(), 83);
        assert_eq!(KEYPAD.led_count(), 18);
        assert_eq!(led_names(CLASS_KEYBOARD).unwrap()[0], "Key: Escape");
        assert_eq!(led_names(CLASS_KEYPAD).unwrap()[11], "Key: +");
        assert!(led_names("other").is_none());
    }

    #[test]
    fn identity_answers() {
        let mut report = [0u8; 32];
        report[..20].copy_from_slice(b"Light&Salt_keyboard1");
        report[21..25].copy_from_slice(b"1.23");
        let (class, firmware) = parse_class(&report);

        assert_eq!(class, "Light&Salt_keyboard1");
        assert_eq!(firmware, "1.23");
        assert!(Layout::for_class(&class).is_some());
        assert!(Layout::for_class("Light&Salt_other").is_none());
        assert_eq!(
            Layout::for_class("Light&Salt_KEY_PAD").unwrap().label,
            "Keypad"
        );

        // no terminator at all must not run out of bounds
        let full = [b'x'; 32];
        let (class, firmware) = parse_class(&full);
        assert_eq!(class.len(), 32);
        assert_eq!(firmware, "");

        let mut model = [0u8; 32];
        model[3..9].copy_from_slice(b"LS-KB1");
        assert_eq!(parse_model(&model), "LS-KB1");
    }

    #[test]
    fn command_packets() {
        let brightness = brightness_packet(0x80);
        assert_eq!(brightness.len(), 33);
        assert_eq!(&brightness[..4], &[0, 0xFE, 5, 0x80]);

        assert_eq!(&custom_mode_packet()[..6], &[0, 0xFE, 3, 0, 0, 0]);
        assert_eq!(
            &filter_packet(Rgb::new(1, 2, 3))[..6],
            &[0, 0xFE, 4, 1, 2, 3]
        );
        assert_eq!(&apply_packet(4)[..7], &[0, 0xFE, 1, 3, 4, 5, 6]);
        assert_eq!(&apply_packet(1)[..5], &[0, 0xFE, 1, 3, 0]);
        assert_eq!(&query_packet(&[0xF5, 0x06])[..4], &[0, 0xFE, 0xF5, 6]);
        assert_eq!(&query_packet(&[0xFF])[..3], &[0, 0xFE, 0xFF]);
    }

    #[test]
    fn deflection_lightens_halfway() {
        assert_eq!(deflect(Rgb::BLACK), Rgb::new(127, 127, 127));
        assert_eq!(deflect(Rgb::WHITE), Rgb::WHITE);
        assert_eq!(deflect(Rgb::new(100, 0, 255)), Rgb::new(177, 127, 255));
    }

    #[test]
    fn keyboard_rows() {
        let colors = vec![Rgb::new(200, 100, 0); KEYBOARD.led_count()];
        let packets = row_packets(&KEYBOARD, &colors);

        // 4 sets of 9 rows
        assert_eq!(packets.len(), 36);
        assert_eq!(packets[0][0], 0);
        assert_eq!(packets[0][1], 0x03);
        assert_eq!(packets[0][2], 0x01);
        assert_eq!(packets[9][1], 0x04);
        assert_eq!(packets[1][2], 0x01 + 10);
        assert_eq!(packets[8][2], 0x01 + 80);

        // Escape is cell 0 of row 0, set 0, no deflection
        assert_eq!(&packets[0][3..6], &[200, 100, 0]);
        // index 13 (row 1, column 3) is not a key
        assert_eq!(&packets[1][3 + 9..3 + 12], &[0, 0, 0]);
        // index 12 (F12) is
        assert_eq!(&packets[1][3 + 6..3 + 9], &[200, 100, 0]);
        // Backtick = index 15: row 1, column 5; deflection 0xA = sets 1 and 3
        assert_eq!(&packets[1][3 + 15..3 + 18], &[200, 100, 0]);
        assert_eq!(&packets[10][3 + 15..3 + 18], &[227, 177, 127]);
        assert_eq!(&packets[19][3 + 15..3 + 18], &[200, 100, 0]);
        assert_eq!(&packets[28][3 + 15..3 + 18], &[227, 177, 127]);
    }

    #[test]
    fn keypad_rows() {
        let mut colors = vec![Rgb::BLACK; KEYPAD.led_count()];
        colors[15] = Rgb::new(1, 2, 3); // index 16: row 1, column 6
        let packets = row_packets(&KEYPAD, &colors);

        assert_eq!(packets.len(), 5);
        assert_eq!(packets[1][1], 0x03);
        assert_eq!(packets[1][2], 0x0B);
        assert_eq!(&packets[1][3 + 18..3 + 21], &[1, 2, 3]);
    }

    #[test]
    fn imports_use_the_zone_layout() {
        let nodes = vec![node("Light&Salt", "Light&Salt")];
        let mut controller = OpenRgbController {
            name: "LightSalt Keypad".into(),
            vendor: "LightSalt".into(),
            location: "HID: /dev/hidraw4".into(),
            colors: vec![Rgb::WHITE; 19],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors.len(), 19);

        // the keyboard has 84 colours, not 19
        controller.name = "LightSalt Keyboard".into();
        assert!(import_with(&controller, &nodes).is_none());
    }
}
