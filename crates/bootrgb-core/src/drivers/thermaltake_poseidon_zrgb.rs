// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Thermaltake Poseidon Z RGB keyboard over hidraw feature reports.
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/ThermaltakePoseidonZRGBController`, which is
//! GPL-2.0-or-later like bootrgb. The keyboard matrix of OpenRGB is a plain
//! zone here; [`led_names`] gives the key name of each LED.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP("Thermaltake Poseidon Z RGB", ...,
//! 0x264A, 0x3006, interface 1, usage page 0xFF01)`: any usage on that
//! page. The node is opened; nothing is written or read during detection,
//! so a dry run is identical to a real one.
//!
//! # Layout
//!
//! One zone, `Keyboard`, of 104 LEDs in OpenRGB's order (see [`led_names`]).
//!
//! # Protocol (OpenRGB "Direct" mode)
//!
//! All reports are 264-byte feature reports with report id 7.
//!
//! Once per opened device, as OpenRGB does when its Direct mode is selected
//! (`SetMode`), the keyboard is put into the static effect of profile 1:
//! `07 02 <activate 1> 00.. [0x08] <edit 1> [0x0A] <direction 0> [0x0C]
//! <mode 0 = static> [0x0D] <brightness 4> [0x10] 08 [0x12] <speed 0>
//! [0x13] 50`, followed by 200 ms of silence.
//!
//! Every call then sends two "direct colour" reports 5 ms apart:
//! `07 0E 01 01 ...` with red at `offset[led]` and green at
//! `offset[led] + 128`, and `07 0E 01 02 ...` with blue at `offset[led]`,
//! where the offsets are the key table of OpenRGB (`KEY_OFFSETS`).
//!
//! # Modes
//!
//! OpenRGB's five modes, in its order:
//!
//! | Mode | Value | Flags |
//! |---|---|---|
//! | Direct | 0 | per-LED colour |
//! | Static | 0 | per-LED colour, automatic save |
//! | Wave | 3 | speed 0x10 (slow) to 0x05 (fast), direction left/right, automatic save |
//! | Ripple | 4 | automatic save |
//! | Reactive | 1 | automatic save |
//!
//! `DeviceUpdateMode()` is OpenRGB's `SetMode`: the effect report of the
//! protocol section with the mode, its direction (0 left, 1 right) and its
//! speed (0 where the mode has none) and brightness 4, then 200 ms of
//! silence. `Direct` then sends the direct colour reports, `Static` the
//! profile colours (`DeviceUpdateLEDs()` -> `SetLEDs`): report `07 09 01
//! <channel> ...` with the red (1), green (2) and blue (3) values of all keys
//! at the key offsets, 10 ms apart, followed by the effect report again.
//! `Wave`, `Ripple` and `Reactive` send no colours. Any mode other than
//! `Direct` makes the next [`Device::set_colors`] send the effect report of
//! the static effect again. `Arrow Flow` (0x02) is not an OpenRGB mode.
//!
//! # Persistence
//!
//! The direct colour reports do not touch the stored profile. The one-time
//! effect report edits profile 1 (static, full brightness): OpenRGB sends
//! the same report for its Direct mode, and for its "Static" mode, which it
//! flags as automatically saved, so the keyboard may keep the static effect
//! as profile 1's setting. The profile colour reports (`07 09 ...`) of the
//! `Static` mode and the effect reports of `Wave`, `Ripple` and `Reactive`
//! also edit profile 1; OpenRGB flags all four modes
//! `MODE_FLAG_AUTOMATIC_SAVE`, and so does bootrgb. There is no separate
//! save command.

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

const DRIVER_NAME: &str = "thermaltake_poseidon_zrgb";
const NAME: &str = "Thermaltake Poseidon Z RGB";
const VENDOR: &str = "Thermaltake";
const OPENRGB_DESCRIPTION: &str = "Thermaltake Poseidon Z RGB Device";

const VENDOR_ID: u16 = 0x264A;
const PRODUCT_ID: u16 = 0x3006;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;

const REPORT_LEN: usize = 264;
const LED_COUNT: usize = 104;

const START: u8 = 0x07;
const PACKET_SET_EFFECT: u8 = 0x02;
const PACKET_SET_COLOR: u8 = 0x09;
const PACKET_SET_DIRECT: u8 = 0x0E;
const PROFILE_1: u8 = 0x01;
const DIRECT_RED_GREEN: u8 = 0x01;
const DIRECT_BLUE: u8 = 0x02;
const MODE_STATIC: u8 = 0x00;
const MODE_REACTIVE: u8 = 0x01;
const MODE_WAVE: u8 = 0x03;
const MODE_RIPPLE: u8 = 0x04;
/// OpenRGB's `POSEIDONZ_COLOR_*`: the channel of a profile colour report.
const COLOR_RED: u8 = 0x01;
const COLOR_GREEN: u8 = 0x02;
const COLOR_BLUE: u8 = 0x03;
const SPEED_SLOW: u32 = 0x10;
const SPEED_FAST: u32 = 0x05;
const BRIGHTNESS_MAX: u8 = 0x04;
/// OpenRGB's Direct mode leaves direction and speed at their defaults.
const DIRECTION_DEFAULT: u8 = 0x00;
const SPEED_DEFAULT: u8 = 0x00;

const MODE_DELAY: Duration = Duration::from_millis(200);
const PACKET_DELAY: Duration = Duration::from_millis(5);
const COLOR_DELAY: Duration = Duration::from_millis(10);

#[rustfmt::skip]
const KEY_NAMES: [&str; LED_COUNT] = [
    "Key: Escape", "Key: `", "Key: Tab", "Key: Caps Lock",
    "Key: Left Shift", "Key: Left Control", "Key: Left Arrow", "Key: Insert",
    "Key: F1", "Key: 1", "Key: Q", "Key: A",
    "Key: Left Windows", "Key: Down Arrow", "Key: Delete", "Key: F2",
    "Key: 2", "Key: W", "Key: S", "Key: Left Alt",
    "Key: Right Arrow", "Key: Home", "Key: F3", "Key: 3",
    "Key: E", "Key: D", "Key: Z", "Key: Up Arrow",
    "Key: End", "Key: F4", "Key: 4", "Key: R",
    "Key: F", "Key: X", "Key: Space", "Key: Number Pad 4",
    "Key: Page Up", "Key: F5", "Key: 5", "Key: T",
    "Key: G", "Key: C", "Key: Number Pad 1", "Key: Page Down",
    "Key: F6", "Key: 6", "Key: Y", "Key: H",
    "Key: V", "Key: Number Pad 2", "Key: Num Lock", "Key: F7",
    "Key: 7", "Key: U", "Key: J", "Key: B",
    "Key: Number Pad 0", "Key: Number Pad 7", "Key: F8", "Key: 8",
    "Key: I", "Key: K", "Key: N", "Key: Number Pad 6",
    "Key: Number Pad /", "Key: F9", "Key: 9", "Key: O",
    "Key: L", "Key: M", "Key: Right Alt", "Key: Number Pad 3",
    "Key: Number Pad 8", "Key: F10", "Key: 0", "Key: P",
    "Key: ;", "Key: ,", "Key: Right Fn", "Key: Number Pad .",
    "Key: Number Pad *", "Key: F11", "Key: -", "Key: [",
    "Key: '", "Key: .", "Key: Number Pad +", "Key: Number Pad 9",
    "Key: F12", "Key: =", "Key: ]", "Key: /",
    "Key: Menu", "Key: Number Pad -", "Key: Print Screen", "Key: \\ (ANSI)",
    "Key: Enter", "Key: Right Control", "Key: Number Pad Enter", "Key: Number Pad 5",
    "Key: Scroll Lock", "Key: Right Shift", "Key: Pause/Break", "Key: Backspace",
];

#[rustfmt::skip]
const KEY_OFFSETS: [u8; LED_COUNT] = [
    0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x15,
    0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1D, 0x1E, 0x1F, 0x20, 0x21, 0x22, 0x23,
    0x24, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x31,
    0x32, 0x33, 0x34, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3E, 0x3F, 0x40,
    0x41, 0x42, 0x43, 0x44, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4E, 0x4F,
    0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x5B, 0x5C,
    0x5D, 0x5E, 0x5F, 0x60, 0x61, 0x62, 0x63, 0x64, 0x66, 0x67, 0x68, 0x69, 0x6A,
    0x6C, 0x6D, 0x6F, 0x70, 0x72, 0x73, 0x75, 0x76, 0x77, 0x78, 0x7C, 0x80, 0x81,
];

/// The key name of each LED of the `Keyboard` zone, in LED order.
pub fn led_names() -> &'static [&'static str] {
    &KEY_NAMES
}

/// OpenRGB `SendControl`: activate and edit profile 1 with one effect.
fn control_report(direction: u8, mode: u8, brightness: u8, speed: u8) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0x00] = START;
    report[0x01] = PACKET_SET_EFFECT;
    report[0x02] = PROFILE_1;
    report[0x08] = PROFILE_1;
    report[0x0A] = direction;
    report[0x0C] = mode;
    report[0x0D] = brightness;
    report[0x10] = 0x08;
    report[0x12] = speed;
    report[0x13] = 0x50;
    report
}

/// OpenRGB `SendColor`: one channel of the profile colours of all keys.
fn color_report(channel: u8, values: &[u8]) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0x00] = START;
    report[0x01] = PACKET_SET_COLOR;
    report[0x02] = PROFILE_1;
    report[0x03] = channel;

    for (&value, &offset) in values.iter().zip(&KEY_OFFSETS) {
        report[usize::from(offset)] = value;
    }

    report
}

/// The modes of OpenRGB's `RGBController_PoseidonZRGB`, in its order.
fn poseidon_modes() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;

    vec![
        ModeInfo::new("Direct", u32::from(MODE_STATIC)).with_per_led_colors(),
        ModeInfo::new("Static", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_flags(save),
        ModeInfo::new("Wave", u32::from(MODE_WAVE))
            .with_speed(SPEED_SLOW, SPEED_FAST, SPEED_FAST)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
            .with_flags(save),
        ModeInfo::new("Ripple", u32::from(MODE_RIPPLE)).with_flags(save),
        ModeInfo::new("Reactive", u32::from(MODE_REACTIVE)).with_flags(save),
    ]
}

/// OpenRGB `SetLEDsDirect`: the red/green report and the blue report.
fn direct_reports(colors: &[Rgb]) -> [[u8; REPORT_LEN]; 2] {
    let mut red_green = [0u8; REPORT_LEN];
    let mut blue = [0u8; REPORT_LEN];

    for report in [&mut red_green, &mut blue] {
        report[0] = START;
        report[1] = PACKET_SET_DIRECT;
        report[2] = PROFILE_1;
    }

    red_green[3] = DIRECT_RED_GREEN;
    blue[3] = DIRECT_BLUE;

    for (color, &offset) in colors.iter().zip(&KEY_OFFSETS) {
        let offset = usize::from(offset);

        red_green[offset] = color.r;
        red_green[offset + 128] = color.g;
        blue[offset] = color.b;
    }

    [red_green, blue]
}

/// What the keyboard is written through.
trait Port: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }
}

struct PoseidonZ<P: Port> {
    info: DeviceInfo,
    port: P,
    in_direct_mode: bool,
    mode_delay: Duration,
    packet_delay: Duration,
    color_delay: Duration,
}

impl<P: Port> PoseidonZ<P> {
    fn new(info: DeviceInfo, port: P) -> PoseidonZ<P> {
        PoseidonZ {
            info,
            port,
            in_direct_mode: false,
            mode_delay: MODE_DELAY,
            packet_delay: PACKET_DELAY,
            color_delay: COLOR_DELAY,
        }
    }

    fn send(&mut self, report: &[u8; REPORT_LEN]) -> Result<(), Error> {
        self.port
            .send_feature_report(report)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        Ok(())
    }
}

impl<P: Port> Device for PoseidonZ<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if !self.in_direct_mode {
            let report = control_report(
                DIRECTION_DEFAULT,
                MODE_STATIC,
                BRIGHTNESS_MAX,
                SPEED_DEFAULT,
            );
            self.send(&report)?;
            thread::sleep(self.mode_delay);
            self.in_direct_mode = true;
        }

        let [red_green, blue] = direct_reports(colors);
        self.send(&red_green)?;
        thread::sleep(self.packet_delay);
        self.send(&blue)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        poseidon_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = poseidon_modes().get(index).cloned() else {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        };

        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        // OpenRGB's SetMode, then the colours of DeviceUpdateLEDs()
        let direction = settings.direction.openrgb_value() as u8;
        let mode_byte = mode.value as u8;
        let speed = settings.speed as u8;
        let control = control_report(direction, mode_byte, BRIGHTNESS_MAX, speed);

        // The keyboard no longer shows the static effect of the direct path
        // (cleared before the write: a failed write leaves it unknown)
        self.in_direct_mode = false;
        self.send(&control)?;
        thread::sleep(self.mode_delay);

        if mode.name == "Direct" {
            let [red_green, blue] = direct_reports(colors);
            self.send(&red_green)?;
            thread::sleep(self.packet_delay);
            self.send(&blue)?;
            self.in_direct_mode = true;
        } else if settings.color_mode == ColorMode::PerLed {
            // OpenRGB SetLEDs: the three channels, then the effect again
            let channels = [
                (
                    COLOR_RED,
                    colors.iter().map(|color| color.r).collect::<Vec<u8>>(),
                ),
                (COLOR_GREEN, colors.iter().map(|color| color.g).collect()),
                (COLOR_BLUE, colors.iter().map(|color| color.b).collect()),
            ];

            for (channel, values) in channels {
                self.send(&color_report(channel, &values))?;
                thread::sleep(self.color_delay);
            }

            self.send(&control)?;
        }

        Ok(())
    }
}

fn is_supported(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage_page(USAGE_PAGE)
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ThermaltakePoseidonZrgb)]
}

struct ThermaltakePoseidonZrgb;

impl Driver for ThermaltakePoseidonZrgb {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    ctx.log(format!("{path}: {NAME}"));
                    found_ids.insert(id);
                    devices.push(Box::new(PoseidonZ::new(build_info(&node), port)));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Poseidon Z RGB controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_supported(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode, ModeChoice};

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Port for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.push(data.to_vec());
            Ok(data.len())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw8"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(1),
            serial: "SN0001".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-1/input1".into(),
            usages: vec![HidUsage {
                page: 0xFF01,
                usage: 0x0002,
            }],
        }
    }

    fn device() -> PoseidonZ<Recorder> {
        let mut device = PoseidonZ::new(build_info(&node()), Recorder::default());
        device.mode_delay = Duration::ZERO;
        device.packet_delay = Duration::ZERO;
        device.color_delay = Duration::ZERO;
        device
    }

    #[test]
    fn tables_are_consistent() {
        assert_eq!(KEY_NAMES.len(), 104);
        assert_eq!(led_names().len(), LED_COUNT);
        assert_eq!(led_names()[0], "Key: Escape");
        assert_eq!(led_names()[103], "Key: Backspace");
        assert_eq!(led_names()[34], "Key: Space");
        assert_eq!(led_names()[70], "Key: Right Alt");

        let mut names: Vec<&str> = KEY_NAMES.to_vec();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), LED_COUNT, "key names are unique");

        let mut offsets = KEY_OFFSETS.to_vec();
        assert!(offsets.windows(2).all(|pair| pair[0] < pair[1]));
        offsets.dedup();
        assert_eq!(offsets.len(), LED_COUNT);
        // Green is stored 128 bytes after red and must fit the report
        assert!(usize::from(*KEY_OFFSETS.last().unwrap()) + 128 < REPORT_LEN);
        // The header (bytes 0-7) is never overwritten, and the red and green
        // positions of different keys never coincide
        assert!(KEY_OFFSETS[0] >= 8);
        let mut used: Vec<usize> = KEY_OFFSETS
            .iter()
            .flat_map(|&offset| [usize::from(offset), usize::from(offset) + 128])
            .collect();
        used.sort_unstable();
        used.dedup();
        assert_eq!(used.len(), 2 * LED_COUNT);
    }

    #[test]
    fn matching_follows_the_openrgb_registration() {
        assert!(is_supported(&node()));

        // Any usage on page 0xFF01 matches, other pages and interfaces not
        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF01,
            usage: 0x0001,
        }];
        assert!(is_supported(&other));

        other.usages = vec![HidUsage {
            page: 0xFF00,
            usage: 0x0002,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.interface_number = Some(0);
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0x3007;
        assert!(!is_supported(&other));
    }

    #[test]
    fn control_report_layout() {
        let report = control_report(0, MODE_STATIC, BRIGHTNESS_MAX, 0);

        assert_eq!(report.len(), 264);
        assert_eq!(report[..3], [0x07, 0x02, 0x01]);
        assert_eq!(report[0x08], 0x01);
        assert_eq!(report[0x0A], 0x00);
        assert_eq!(report[0x0C], 0x00);
        assert_eq!(report[0x0D], 0x04);
        assert_eq!(report[0x10], 0x08);
        assert_eq!(report[0x12], 0x00);
        assert_eq!(report[0x13], 0x50);
        assert_eq!(report.iter().filter(|&&byte| byte != 0).count(), 7);
    }

    #[test]
    fn direct_reports_place_each_channel() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(0x11, 0x22, 0x33);
        colors[103] = Rgb::new(0x44, 0x55, 0x66);

        let [red_green, blue] = direct_reports(&colors);

        assert_eq!(red_green[..4], [0x07, 0x0E, 0x01, 0x01]);
        assert_eq!(blue[..4], [0x07, 0x0E, 0x01, 0x02]);

        // LED 0 is at offset 0x08, the last LED at 0x81
        assert_eq!(red_green[0x08], 0x11);
        assert_eq!(red_green[0x08 + 128], 0x22);
        assert_eq!(blue[0x08], 0x33);
        assert_eq!(red_green[0x81], 0x44);
        assert_eq!(red_green[0x81 + 128], 0x55);
        assert_eq!(blue[0x81], 0x66);

        // Blue never uses the upper half
        assert!(blue[0x82..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn mode_is_set_once_then_two_reports_per_call() {
        let mut device = device();
        let colors = vec![Rgb::WHITE; LED_COUNT];

        device.set_colors(&colors).unwrap();
        assert_eq!(device.port.0.len(), 3);
        assert!(device.port.0.iter().all(|report| report.len() == 264));
        assert_eq!(device.port.0[0][1], PACKET_SET_EFFECT);
        assert_eq!(device.port.0[1][3], DIRECT_RED_GREEN);
        assert_eq!(device.port.0[2][3], DIRECT_BLUE);

        device.set_colors(&colors).unwrap();
        assert_eq!(device.port.0.len(), 5);
        assert_eq!(device.port.0[3][1], PACKET_SET_DIRECT);
    }

    /// `set_mode` with the named mode's initial settings, adjusted by `change`.
    fn send_mode_with(
        device: &mut PoseidonZ<Recorder>,
        name: &str,
        colors: &[Rgb],
        change: impl FnOnce(&mut ModeSettings),
    ) {
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let mut settings = modes[index].settings(&ModeChoice::new(name));
        change(&mut settings);
        device.set_mode(index, &settings, colors).unwrap();
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = poseidon_modes();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Direct", "Static", "Wave", "Ripple", "Reactive"]);
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 0, 3, 4, 1]);

        assert!(!modes[0].saves_automatically());
        assert!(modes[1..].iter().all(ModeInfo::saves_automatically));
        assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
        assert_eq!(modes[1].color_modes(), [ColorMode::PerLed]);

        let wave = &modes[2];
        assert!(wave.has_speed());
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (0x10, 0x05, 0x05)
        );
        assert_eq!(wave.directions(), [Direction::Left, Direction::Right]);
        assert_eq!(wave.defaults.direction, Direction::Left);
        assert_eq!(wave.color_modes(), [ColorMode::None]);
        assert!(modes[3].flags == ModeFlags::AUTOMATIC_SAVE);
        assert!(modes[4].flags == ModeFlags::AUTOMATIC_SAVE);

        assert!(device().zone_modes(0).is_empty());
    }

    #[test]
    fn direct_mode_sends_the_effect_then_the_direct_colours() {
        let colors = vec![Rgb::new(9, 8, 7); LED_COUNT];

        let mut device = device();
        send_mode_with(&mut device, "Direct", &colors, |_| {});

        let mut reference = self::device();
        reference.set_colors(&colors).unwrap();
        assert_eq!(device.port.0, reference.port.0);

        // Selecting Direct again repeats the effect report like OpenRGB's SetMode
        send_mode_with(&mut device, "Direct", &colors, |_| {});
        assert_eq!(device.port.0.len(), 6);
        assert_eq!(device.port.0[3][1], PACKET_SET_EFFECT);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(9, 8, 7); LED_COUNT];
        let mut fresh = device();
        fresh.set_colors(&colors).unwrap();

        // After any effect, and after the profile-editing Static mode, the
        // next set_colors selects the static effect again and then sends
        // the colours: the same traffic as on a fresh instance.
        for name in ["Wave", "Ripple", "Reactive", "Static"] {
            let mut device = device();
            device.set_colors(&colors).unwrap();
            send_mode_with(&mut device, name, &colors, |_| {});
            let before = device.port.0.len();
            device.set_colors(&colors).unwrap();
            assert_eq!(device.port.0[before..], fresh.port.0, "{name}");
            assert_eq!(device.port.0[before][1], PACKET_SET_EFFECT, "{name}");

            // Direct is already selected: only the colours.
            let before = device.port.0.len();
            device.set_colors(&colors).unwrap();
            assert_eq!(device.port.0.len(), before + 2, "{name}");
        }
    }

    #[test]
    fn static_mode_edits_the_profile_colours() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(0x11, 0x22, 0x33);
        colors[103] = Rgb::new(0x44, 0x55, 0x66);

        let mut device = device();
        send_mode_with(&mut device, "Static", &colors, |_| {});

        let writes = &device.port.0;
        assert_eq!(writes.len(), 5);
        assert!(writes.iter().all(|report| report.len() == 264));

        let control = control_report(0, MODE_STATIC, BRIGHTNESS_MAX, 0);
        assert_eq!(writes[0], control);
        assert_eq!(writes[4], control);

        for (report, channel, first, last) in [
            (&writes[1], COLOR_RED, 0x11, 0x44),
            (&writes[2], COLOR_GREEN, 0x22, 0x55),
            (&writes[3], COLOR_BLUE, 0x33, 0x66),
        ] {
            assert_eq!(report[..4], [0x07, 0x09, 0x01, channel]);
            assert_eq!(report[0x08], first);
            assert_eq!(report[0x81], last);
            assert_eq!(report.iter().filter(|&&byte| byte != 0).count(), 4 + 2);
        }

        // The next set_colors puts the keyboard back on the direct path
        device.set_colors(&colors).unwrap();
        assert_eq!(device.port.0.len(), 8);
        assert_eq!(device.port.0[5][1], PACKET_SET_EFFECT);
    }

    #[test]
    fn wave_sends_speed_and_direction() {
        let colors = vec![Rgb::WHITE; LED_COUNT];

        let mut device = device();
        send_mode_with(&mut device, "Wave", &colors, |settings| {
            settings.speed = 0x10;
            settings.direction = Direction::Right;
        });
        assert_eq!(device.port.0.len(), 1);
        let report = &device.port.0[0];
        assert_eq!(report[..3], [0x07, 0x02, 0x01]);
        assert_eq!(report[0x08], 0x01);
        assert_eq!(report[0x0A], 0x01);
        assert_eq!(report[0x0C], 0x03);
        assert_eq!(report[0x0D], 0x04);
        assert_eq!(report[0x12], 0x10);
        assert_eq!(report[0x13], 0x50);

        // Defaults: fast, to the left
        send_mode_with(&mut device, "Wave", &colors, |_| {});
        assert_eq!(device.port.0[1][0x0A], 0x00);
        assert_eq!(device.port.0[1][0x12], 0x05);
    }

    #[test]
    fn ripple_and_reactive_send_only_the_effect() {
        let colors = vec![Rgb::WHITE; LED_COUNT];

        let mut device = device();
        send_mode_with(&mut device, "Ripple", &colors, |_| {});
        send_mode_with(&mut device, "Reactive", &colors, |_| {});

        assert_eq!(device.port.0.len(), 2);
        assert_eq!(device.port.0[0], control_report(0, MODE_RIPPLE, 4, 0));
        assert_eq!(device.port.0[1], control_report(0, MODE_REACTIVE, 4, 0));
    }

    #[test]
    fn invalid_mode_requests_write_nothing() {
        let mut device = device();
        let settings = device.modes()[0].settings(&ModeChoice::new("Direct"));

        assert!(device
            .set_mode(5, &settings, &[Rgb::WHITE; LED_COUNT])
            .is_err());
        assert!(device.set_mode(0, &settings, &[Rgb::WHITE; 103]).is_err());
        assert!(device
            .set_zone_mode(0, 0, &settings, &[Rgb::WHITE; LED_COUNT])
            .is_err());
        assert!(device.port.0.is_empty());
    }

    #[test]
    fn wrong_colour_count_is_rejected_without_writing() {
        let mut device = device();

        assert!(device.set_colors(&[Rgb::WHITE; 103]).is_err());
        assert!(device.port.0.is_empty());
        assert_eq!(device.info().led_count(), 104);
        assert_eq!(device.info().kind, DeviceKind::Keyboard);
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: VENDOR.into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw8".into(),
            colors: vec![Rgb::new(1, 2, 3); LED_COUNT],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &[node()]).unwrap();
        assert_eq!(config.id, "hid:264a:3006:SN0001");
        assert_eq!(config.colors.len(), LED_COUNT);

        assert!(import_with(&controller, &[]).is_none());
    }
}
