// SPDX-License-Identifier: GPL-2.0-or-later
//
//! OKS Optical Axis RGB keyboards over HID.
//!
//! Ported from OpenRGB's `OKSController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector, the 0x5C
//! framed command protocol and the 6x21 LED matrix upload.
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_I`, vendor 0x1C4F, product
//! 0xEE88, USB interface 1): the hidraw node is only opened. OpenRGB sends
//! a "brightness 0, direct mode" command while creating the controller;
//! bootrgb sends the direct-mode command with OpenRGB's default Direct
//! brightness (2 of 0-5) right before the first colour upload instead, so
//! detection never writes.
//!
//! The device serial decides the layout, like in OpenRGB: a serial starting
//! with `B` is the 87-key variant (102 LEDs, 17 columns), anything else the
//! full-size keyboard (126 LEDs, 21 columns). The keyboard is one zone
//! ("Keyboard"); LED `n` is matrix cell `(n / columns, n % columns)` and
//! [`OPTICAL_LED_NAMES`] / [`KB87_LED_NAMES`] hold the key names (empty names
//! of matrix holes are called "Unused"). Nothing is ever saved to the
//! keyboard.
//!
//! Lighting modes: OpenRGB's six modes, "Direct" (value 0) and "User mode1"
//! to "User mode5" (values 1-5). All offer brightness 0-5 and per-LED
//! colours. Each mode change sends the 0x15 command with the mode's
//! brightness, value, speed and direction (speed and direction have no
//! flags in OpenRGB, so they cannot be changed: Direct runs at speed 2,
//! direction right, the user modes at speed 0, direction left), followed
//! by the LED upload, as `DeviceUpdateMode()` and `DeviceUpdateLEDs()` do.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{Direction, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const OKS_VID: u16 = 0x1C4F;
const OKS_OPTICAL_RGB_PID: u16 = 0xEE88;
const INTERFACE: u8 = 1;
const NAME: &str = "OKS Optical Axis RGB";

/// HID report id and payload size.
const REPORT_ID: u8 = 0x04;
const REPORT_LEN: usize = 65;

const PACK_HEAD: u8 = 0x5C;
const PACK_HEAD_SIZE: usize = 4;
/// `KB2_DATA_SIZE`: 64 * 4 - 4.
const PACK_DATA_SIZE: usize = 252;

const CMD_WRGB: u8 = 0x15;
const CMD_WLED: u8 = 0x17;

/// The controller's LED frame: 6 rows of 21 columns, sent as 9 packets of
/// 14 LEDs.
const FRAME_COLUMNS: usize = 21;
const FRAME_LEDS: usize = 6 * FRAME_COLUMNS;
const LEDS_PER_PACKET: usize = 14;

/// OpenRGB's Direct mode: `UP_RGB_MODES_DIRECT`, default brightness 2,
/// speed `OKS_SPEED_NORMAL`, `MODE_DIRECTION_RIGHT`.
const MODE_DIRECT: u8 = 0x00;
const DIRECT_BRIGHTNESS: u8 = 2;
const DIRECT_SPEED: u8 = 2;
const DIRECT_DIRECTION: u8 = 1;

/// `UP_RGB_MODES_UDEF1`..`UDEF5` follow the Direct value.
const USER_MODES: u32 = 5;
/// OpenRGB's brightness range of every mode.
const BRIGHTNESS_MAX: u32 = 5;
/// `OKS_SPEED_FASTEST` and `OKS_SPEED_SLOWEST`.
const SPEED_FASTEST: u32 = 6;
const SPEED_SLOWEST: u32 = 0;

const FRAME_DELAY: Duration = Duration::from_millis(5);
const PACKET_DELAY: Duration = Duration::from_millis(2);

/// The two layouts OpenRGB distinguishes by the serial number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    Optical,
    Kb87,
}

impl Layout {
    fn from_serial(serial: &str) -> Layout {
        if serial.starts_with('B') {
            Layout::Kb87
        } else {
            Layout::Optical
        }
    }

    fn leds(self) -> usize {
        match self {
            Layout::Optical => 126,
            Layout::Kb87 => 102,
        }
    }

    fn columns(self) -> usize {
        match self {
            Layout::Optical => 21,
            Layout::Kb87 => 17,
        }
    }
}

/// Key names of the full-size layout, in LED order.
pub const OPTICAL_LED_NAMES: [&str; 126] = [
    "Key: Escape",
    "Unused",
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
    "Unused",
    "Unused",
    "Unused",
    "Unused",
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
    "Unused",
    "Key: Enter",
    "Unused",
    "Unused",
    "Unused",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Unused",
    "Key: Left Shift",
    "Unused",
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
    "Unused",
    "Key: Right Shift",
    "Unused",
    "Key: Up Arrow",
    "Unused",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad Enter",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Unused",
    "Unused",
    "Unused",
    "Key: Space",
    "Unused",
    "Unused",
    "Unused",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Number Pad 0",
    "Unused",
    "Key: Number Pad .",
    "Unused",
];

/// Key names of the 87-key layout, in LED order.
pub const KB87_LED_NAMES: [&str; 102] = [
    "Key: Escape",
    "Unused",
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
    "Unused",
    "Key: Enter",
    "Unused",
    "Unused",
    "Unused",
    "Key: Left Shift",
    "Unused",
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
    "Unused",
    "Key: Right Shift",
    "Unused",
    "Key: Up Arrow",
    "Unused",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Unused",
    "Unused",
    "Unused",
    "Key: Space",
    "Unused",
    "Unused",
    "Unused",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(OksKeyboard)]
}

fn is_keyboard(node: &HidDeviceInfo) -> bool {
    node.matches(OKS_VID, OKS_OPTICAL_RGB_PID) && node.interface_number == Some(INTERFACE)
}

type Report = [u8; REPORT_LEN];

/// A command frame (`kb2_port_t`): head, length, command, checksum, data.
struct Pack {
    length: usize,
    cmd: u8,
    data: [u8; PACK_DATA_SIZE],
}

impl Pack {
    fn new(cmd: u8) -> Pack {
        Pack {
            length: 0,
            cmd,
            data: [0; PACK_DATA_SIZE],
        }
    }

    fn push(&mut self, byte: u8) {
        self.data[self.length] = byte;
        self.length += 1;
    }

    /// `kb2_add_32b`: little-endian.
    fn push_u32(&mut self, value: u32) {
        for byte in value.to_le_bytes() {
            self.push(byte);
        }
    }

    /// `kb2_ComputeChecksum`: 0x35 plus head, length, command and the last
    /// data byte (wrapping).
    fn checksum(&self) -> u8 {
        let mut sum = 0x35u8
            .wrapping_add(PACK_HEAD)
            .wrapping_add(self.length as u8)
            .wrapping_add(self.cmd);

        if self.length > 0 && self.length <= PACK_DATA_SIZE {
            sum = sum.wrapping_add(self.data[self.length - 1]);
        }

        sum
    }

    /// The frame bytes: `length + 4` of them.
    fn bytes(&self) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(PACK_HEAD_SIZE + self.length);
        bytes.extend_from_slice(&[PACK_HEAD, self.length as u8, self.cmd, self.checksum()]);
        bytes.extend_from_slice(&self.data[..self.length]);
        bytes
    }
}

/// `kb2M_wrgb`: brightness (32 bit), mode, speed, direction, 0xFF, 0xFF.
fn mode_pack(brightness: u8, mode: u8, speed: u8, direction: u8) -> Pack {
    let mut pack = Pack::new(CMD_WRGB);
    pack.push_u32(u32::from(brightness));
    pack.push(mode);
    pack.push(speed);
    pack.push(direction);
    pack.push(0xFF);
    pack.push(0xFF);
    pack
}

/// `kb2M_wled`: 14 little-endian words `[index, r, g, b]`, 0xFF, 0xFF.
fn led_pack(first: usize, frame: &[[u8; 3]; FRAME_LEDS]) -> Pack {
    let mut pack = Pack::new(CMD_WLED);

    for (index, &[red, green, blue]) in frame.iter().enumerate().skip(first).take(LEDS_PER_PACKET) {
        pack.push(index as u8);
        pack.push(red);
        pack.push(green);
        pack.push(blue);
    }

    pack.push(0xFF);
    pack.push(0xFF);
    pack
}

/// A pack as HID reports: report id 0x04, then up to 64 frame bytes per
/// report, zero padded (OpenRGB `Send`).
fn reports_for(frame_bytes: &[u8]) -> Vec<Report> {
    frame_bytes
        .chunks(REPORT_LEN - 1)
        .map(|chunk| {
            let mut report = [0u8; REPORT_LEN];
            report[0] = REPORT_ID;
            report[1..=chunk.len()].copy_from_slice(chunk);
            report
        })
        .collect()
}

/// Puts the keyboard's colours into the controller's 6x21 frame
/// (OpenRGB `DeviceUpdateLEDs`); cells without a LED stay black.
fn frame_for(layout: Layout, colors: &[Rgb]) -> [[u8; 3]; FRAME_LEDS] {
    let mut frame = [[0u8; 3]; FRAME_LEDS];
    let columns = layout.columns();

    for (led, color) in colors.iter().take(layout.leds()).enumerate() {
        let cell = (led / columns) * FRAME_COLUMNS + led % columns;
        frame[cell] = [color.r, color.g, color.b];
    }

    frame
}

/// The reports of a colour upload: 9 packets of 14 LEDs, each as one
/// report.
fn upload_reports(layout: Layout, colors: &[Rgb]) -> Vec<Report> {
    let frame = frame_for(layout, colors);

    (0..FRAME_LEDS / LEDS_PER_PACKET)
        .flat_map(|packet| reports_for(&led_pack(packet * LEDS_PER_PACKET, &frame).bytes()))
        .collect()
}

/// The reports that select Direct mode.
fn direct_mode_reports() -> Vec<Report> {
    reports_for(
        &mode_pack(
            DIRECT_BRIGHTNESS,
            MODE_DIRECT,
            DIRECT_SPEED,
            DIRECT_DIRECTION,
        )
        .bytes(),
    )
}

/// The modes `RGBController_OKSKeyboard` pushes: Direct, then five copies
/// of it with the values 1-5, direction left and speed 0.
fn oks_modes() -> Vec<ModeInfo> {
    let mut direct = ModeInfo::new("Direct", u32::from(MODE_DIRECT))
        .with_brightness(0, BRIGHTNESS_MAX, u32::from(DIRECT_BRIGHTNESS))
        .with_per_led_colors();

    // OpenRGB sets speed and direction without offering them as flags
    direct.speed_min = SPEED_FASTEST;
    direct.speed_max = SPEED_SLOWEST;
    direct.defaults.speed = u32::from(DIRECT_SPEED);
    direct.defaults.direction = Direction::Right;

    let mut modes = vec![direct.clone()];

    for number in 1..=USER_MODES {
        let mut user = direct.clone();
        user.name = format!("User mode{number}");
        user.value = number;
        user.defaults.direction = Direction::Left;
        user.defaults.speed = 0;
        modes.push(user);
    }

    modes
}

struct OksKeyboard;

impl Driver for OksKeyboard {
    fn name(&self) -> &'static str {
        "oks_keyboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_keyboard(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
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

            let layout = Layout::from_serial(&node.serial);
            let info = DeviceInfo {
                id: node.stable_id(),
                name: NAME.to_string(),
                vendor: "OKS".to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", layout.leds())],
            };

            devices.push(Box::new(Keyboard {
                info,
                layout,
                io: Box::new(io),
                initialized: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_keyboard(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

/// Report output, so the upload can be tested without hardware.
trait Output: Send {
    fn send(&mut self, report: &Report) -> io::Result<()>;
}

impl Output for HidDevice {
    fn send(&mut self, report: &Report) -> io::Result<()> {
        self.write(report)?;
        Ok(())
    }
}

struct Keyboard {
    info: DeviceInfo,
    layout: Layout,
    io: Box<dyn Output>,
    /// Whether the Direct mode command was sent.
    initialized: bool,
}

impl Device for Keyboard {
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

        let mut reports = Vec::new();

        if !self.initialized {
            reports.extend(direct_mode_reports().into_iter().map(|r| (r, PACKET_DELAY)));
        }

        reports.extend(self.upload_with_delays(colors));
        self.send_all(
            reports,
            format!("writing the colours to {}", self.info.name),
        )?;
        self.initialized = true;
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        oks_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = oks_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        // DeviceUpdateMode(): SendKeyboardModeEx, then DeviceUpdateLEDs()
        let pack = mode_pack(
            settings.brightness as u8,
            mode.value as u8,
            settings.speed as u8,
            settings.direction.openrgb_value() as u8,
        );
        let mut reports: Vec<(Report, Duration)> = reports_for(&pack.bytes())
            .into_iter()
            .map(|report| (report, PACKET_DELAY))
            .collect();

        reports.extend(self.upload_with_delays(colors));
        self.send_all(
            reports,
            format!("setting mode {} on {}", mode.name, self.info.name),
        )?;

        // set_colors goes back to Direct unless Direct is running
        self.initialized = mode.value == u32::from(MODE_DIRECT);
        Ok(())
    }
}

impl Keyboard {
    /// The colour upload with OpenRGB's 5 ms pause after the whole frame.
    fn upload_with_delays(&self, colors: &[Rgb]) -> Vec<(Report, Duration)> {
        let upload = upload_reports(self.layout, colors);
        let last = upload.len().saturating_sub(1);

        upload
            .into_iter()
            .enumerate()
            .map(|(index, report)| {
                let delay = if index == last {
                    FRAME_DELAY
                } else {
                    Duration::ZERO
                };

                (report, delay)
            })
            .collect()
    }

    fn send_all(&mut self, reports: Vec<(Report, Duration)>, context: String) -> Result<(), Error> {
        for (report, delay) in reports {
            self.io
                .send(&report)
                .map_err(|err| Error::io(context.clone(), err))?;

            if !delay.is_zero() {
                thread::sleep(delay);
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::openrgb;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Report>>>);

    impl Output for Recorder {
        fn send(&mut self, report: &Report) -> io::Result<()> {
            self.0.lock().unwrap().push(*report);
            Ok(())
        }
    }

    fn node(serial: &str, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: OKS_VID,
            product_id: OKS_OPTICAL_RGB_PID,
            interface_number: interface,
            serial: serial.to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input1".to_string(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn detector_and_layouts() {
        assert!(is_keyboard(&node("A123", Some(1))));
        assert!(!is_keyboard(&node("A123", Some(0))));
        assert!(!is_keyboard(&node("A123", None)));

        assert_eq!(Layout::from_serial("B0001"), Layout::Kb87);
        assert_eq!(Layout::from_serial("A0001"), Layout::Optical);
        assert_eq!(Layout::from_serial(""), Layout::Optical);
        assert_eq!(Layout::Optical.leds(), OPTICAL_LED_NAMES.len());
        assert_eq!(Layout::Kb87.leds(), KB87_LED_NAMES.len());
        assert_eq!(Layout::Optical.leds(), 6 * Layout::Optical.columns());
        assert_eq!(Layout::Kb87.leds(), 6 * Layout::Kb87.columns());
        assert_eq!(OPTICAL_LED_NAMES[0], "Key: Escape");
        assert_eq!(KB87_LED_NAMES[101], "Key: Right Arrow");
    }

    #[test]
    fn initialisation_frame_checksums() {
        // OpenRGB SendInitialize: kb2M_wrgb(0, 0, 2, 1)
        let init = mode_pack(0, 0, 2, 1).bytes();
        assert_eq!(init.len(), 13);
        // 0x35 + 0x5C + 9 + 0x15 + 0xFF = 0x1AE, truncated to a byte
        assert_eq!(init[..4], [0x5C, 9, 0x15, 0xAE]);
        assert_eq!(init[4..], [0, 0, 0, 0, 0, 2, 1, 0xFF, 0xFF]);
    }

    #[test]
    fn direct_mode_report() {
        let reports = direct_mode_reports();
        assert_eq!(reports.len(), 1);

        let report = &reports[0];
        assert_eq!(report[0], 0x04);
        assert_eq!(report[1], 0x5C);
        assert_eq!(report[2], 9);
        assert_eq!(report[3], 0x15);
        assert_eq!(report[5..9], [2, 0, 0, 0]);
        assert_eq!(report[9..14], [0, 2, 1, 0xFF, 0xFF]);
        assert!(report[14..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn led_packets() {
        let colors: Vec<Rgb> = (0..126u8)
            .map(|i| Rgb::new(i, 100 + i % 100, 200))
            .collect();
        let reports = upload_reports(Layout::Optical, &colors);
        assert_eq!(reports.len(), 9);

        let first = &reports[0];
        assert_eq!(first[0], 0x04);
        assert_eq!(first[1], 0x5C);
        assert_eq!(first[2], 58);
        assert_eq!(first[3], 0x17);
        assert_eq!(
            first[4],
            0x35u8
                .wrapping_add(0x5C)
                .wrapping_add(58)
                .wrapping_add(0x17)
                .wrapping_add(0xFF)
        );
        // [index, r, g, b] per LED
        assert_eq!(first[5..9], [0, 0, 100, 200]);
        assert_eq!(first[9..13], [1, 1, 101, 200]);
        assert_eq!(first[5 + 13 * 4..5 + 14 * 4], [13, 13, 113, 200]);
        assert_eq!(first[61..63], [0xFF, 0xFF]);
        assert!(first[63..].iter().all(|&byte| byte == 0));

        // The last packet starts at LED 112 and ends with LED 125
        let last = &reports[8];
        assert_eq!(last[5..9], [112, 112, 112, 200]);
        assert_eq!(last[5 + 13 * 4..5 + 14 * 4], [125, 125, 125, 200]);
    }

    #[test]
    fn kb87_cells_use_the_21_column_frame() {
        let mut colors = vec![Rgb::BLACK; 102];
        // Row 1, column 0 of the 17-column layout is LED 17
        colors[17] = Rgb::new(1, 2, 3);
        // Last LED: row 5, column 16
        colors[101] = Rgb::new(4, 5, 6);

        let frame = frame_for(Layout::Kb87, &colors);
        assert_eq!(frame[21], [1, 2, 3]);
        assert_eq!(frame[5 * 21 + 16], [4, 5, 6]);
        assert_eq!(frame.iter().filter(|cell| **cell != [0, 0, 0]).count(), 2);

        let full = frame_for(Layout::Optical, &vec![Rgb::WHITE; 126]);
        assert!(full.iter().all(|cell| *cell == [255, 255, 255]));
    }

    #[test]
    fn set_colors_sends_direct_mode_once() {
        let recorder = Recorder::default();
        let mut keyboard = Keyboard {
            info: DeviceInfo {
                id: "hid:1c4f:ee88:x".into(),
                name: NAME.into(),
                vendor: "OKS".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "oks_keyboard".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", 126)],
            },
            layout: Layout::Optical,
            io: Box::new(recorder.clone()),
            initialized: false,
        };

        assert!(keyboard.set_colors(&[Rgb::WHITE; 5]).is_err());
        assert!(recorder.0.lock().unwrap().is_empty());

        keyboard.set_colors(&[Rgb::WHITE; 126]).unwrap();
        keyboard.set_colors(&[Rgb::BLACK; 126]).unwrap();

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 1 + 9 + 9);
        assert_eq!(sent[0][3], 0x15);
        assert_eq!(sent[1][3], 0x17);
        assert_eq!(sent[10][3], 0x17);
    }

    fn keyboard(recorder: &Recorder) -> Keyboard {
        Keyboard {
            info: DeviceInfo {
                id: "hid:1c4f:ee88:x".into(),
                name: NAME.into(),
                vendor: "OKS".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "oks_keyboard".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", 126)],
            },
            layout: Layout::Optical,
            io: Box::new(recorder.clone()),
            initialized: false,
        }
    }

    /// After a user mode `set_colors` selects the Direct mode again before the
    /// upload, with the same traffic as on a fresh keyboard; after Direct it
    /// only uploads.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(3, 2, 1); 126];

        let fresh = Recorder::default();
        keyboard(&fresh).set_colors(&colors).unwrap();
        let expected = fresh.0.lock().unwrap().clone();
        assert_eq!(expected.len(), 1 + 9);
        assert_eq!(expected[0][3], CMD_WRGB);
        assert_eq!(expected[0][9], MODE_DIRECT);

        for (index, mode) in oks_modes().iter().enumerate() {
            let recorder = Recorder::default();
            let mut device = keyboard(&recorder);
            device.set_mode(index, &mode.defaults, &colors).unwrap();
            let before = recorder.0.lock().unwrap().len();
            device.set_colors(&colors).unwrap();

            let sent = recorder.0.lock().unwrap();

            if mode.value == u32::from(MODE_DIRECT) {
                assert_eq!(sent[before..], expected[1..], "after {}", mode.name);
            } else {
                assert_eq!(sent[before..], expected[..], "after {}", mode.name);
            }
        }
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = oks_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "User mode1",
                "User mode2",
                "User mode3",
                "User mode4",
                "User mode5"
            ]
        );

        for (index, mode) in modes.iter().enumerate() {
            assert_eq!(mode.value, index as u32);
            // per-LED colours and brightness only
            assert_eq!(mode.flags.bits(), (1 << 4) | (1 << 5));
            assert_eq!(
                (
                    mode.brightness_min,
                    mode.brightness_max,
                    mode.defaults.brightness
                ),
                (0, 5, 2)
            );
            assert_eq!((mode.speed_min, mode.speed_max), (6, 0));
        }

        assert_eq!(modes[0].defaults.speed, 2);
        assert_eq!(modes[0].defaults.direction, Direction::Right);
        assert_eq!(modes[3].defaults.speed, 0);
        assert_eq!(modes[3].defaults.direction, Direction::Left);
    }

    #[test]
    fn direct_mode_matches_the_set_colors_path() {
        let recorder = Recorder::default();
        let mut keyboard = keyboard(&recorder);
        let modes = keyboard.modes();
        let colors = vec![Rgb::new(9, 8, 7); 126];

        keyboard.set_mode(0, &modes[0].defaults, &colors).unwrap();
        keyboard.set_colors(&colors).unwrap();

        let sent = recorder.0.lock().unwrap();
        // The mode command, then the frame; no second mode command after
        // Direct was selected
        assert_eq!(sent.len(), 1 + 9 + 9);
        assert_eq!(sent[0], direct_mode_reports()[0]);
        assert_eq!(sent[1..10], sent[10..19]);
    }

    #[test]
    fn user_mode_sends_brightness_value_speed_direction_then_colours() {
        let recorder = Recorder::default();
        let mut keyboard = keyboard(&recorder);
        let modes = keyboard.modes();
        let mut settings = modes[3].defaults.clone();
        settings.brightness = 4;
        let colors = vec![Rgb::new(1, 2, 3); 126];

        assert!(keyboard.set_mode(6, &settings, &colors).is_err());
        assert!(keyboard.set_mode(3, &settings, &colors[..5]).is_err());
        assert!(recorder.0.lock().unwrap().is_empty());

        keyboard.set_mode(3, &settings, &colors).unwrap();

        {
            let sent = recorder.0.lock().unwrap();
            assert_eq!(sent.len(), 1 + 9);

            // kb2M_wrgb(4, 3, 0, MODE_DIRECTION_LEFT = 0)
            let report = &sent[0];
            assert_eq!(report[..4], [0x04, 0x5C, 9, 0x15]);
            assert_eq!(report[5..9], [4, 0, 0, 0]);
            assert_eq!(report[9..14], [3, 0, 0, 0xFF, 0xFF]);
            // 0x35 + 0x5C + 9 + 0x15 + 0xFF
            assert_eq!(report[4], 0xAE);
            assert!(report[14..].iter().all(|&byte| byte == 0));
            assert_eq!(sent[1][3], 0x17);
            assert_eq!(sent[1][5..9], [0, 1, 2, 3]);
        }

        // After a user mode, set_colors selects Direct again
        keyboard.set_colors(&colors).unwrap();
        assert_eq!(recorder.0.lock().unwrap()[10][3], 0x15);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "OKS Optical Axis RGB", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "HID: /dev/hidraw7", "colors": [255, 255]},
            {"name": "OKS Other", "location": "HID: /dev/hidraw7", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node("", Some(1))];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:1c4f:ee88:usb-0000:0d:00.0-4");
        assert_eq!(config.colors.len(), 2);
        assert!(import_with(&controllers[1], &nodes).is_none());
    }
}
