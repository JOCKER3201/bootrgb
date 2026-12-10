// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Das Keyboard Q4 RGB, Q5 RGB and Q5S RGB (Metadot).
//!
//! Ported from OpenRGB 1.1 `Controllers/DasKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DasKeyboardControllerDetect.cpp` (three registrations),
//! `DasKeyboardController.cpp` (feature-report protocol) and
//! `RGBController_DasKeyboard.cpp` (one "Keyboard" zone of 131 LEDs, their
//! names, "Direct" mode).
//!
//! Matching, as the OpenRGB registrations: vendor 0x24F0 and
//! - Q4 RGB (0x2037): USB interface 1, usage page 0x01, usage 0x80;
//! - Q5 RGB (0x2020) and Q5S RGB (0x209A): USB interface 1.
//!
//! Protocol: every command is `[0xEA, length, ...]` sent as a feature
//! report with id 1. The "modern" transfer sends the command and an XOR
//! checksum in one report; keyboards that do not answer that way get the
//! "traditional" transfer, 7 command bytes per 8-byte report. Replies are
//! feature reports read until the keyboard returns id 0; the XOR of all
//! bytes read must be 0.
//!
//! Detection writes: OpenRGB's `SendInitialize` is part of detection. It
//! sends `[0xEA, 0x02, 0xB0]` ("initialise connection", answered with the
//! firmware version string) and reads the answer, first with the modern
//! and, if nothing came back, with the traditional transfer. The version
//! string must be at least 17 bytes long, otherwise the node is not taken
//! for a keyboard (OpenRGB's layout `NONE`). This query changes no
//! lighting state, so it also runs in a dry run; no colour or mode
//! command is sent at detection.
//!
//! Colours: every LED is sent with its own key id (the LED index) in the
//! "Direct" mode (0x01) as `[0xEA, 0x08, 0x78, 0x08, key, mode, R, G, B]`;
//! the Q button (LED 130) takes `[0xEA, 0x06, 0x78, 0x06, R, G, B]`. After
//! all LEDs an apply command `[0xEA, 0x03, 0x78, 0x0A]` is sent. LEDs whose
//! colour did not change since the last frame are skipped, as in OpenRGB.
//!
//! Modes: OpenRGB offers "Direct" (0x01), "Flashing" (0x1F), "Breathing"
//! (0x08) and "Spectrum Cycle" (0x14), all with per-LED colours and without
//! speed, brightness or direction. The mode is only the `mode` byte of the
//! per-LED colour command, so OpenRGB's empty `DeviceUpdateMode()` takes
//! effect with the next colour frame. `set_mode` sends that frame for all
//! 131 LEDs at once (also those whose colour did not change, as the
//! keyboard learns the mode from each colour command) followed by the
//! apply command. After a mode other than "Direct", the next `set_colors`
//! resends every LED in "Direct". No save command exists in this protocol.
//!
//! Differences from OpenRGB, all on the safe side:
//! - the answer is read for at most 32 reports (OpenRGB loops until the
//!   keyboard sends id 0);
//! - a failed traditional report is retried by itself (OpenRGB restarts
//!   from its second report and keeps the checksum of the first attempt).

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DAS_VID: u16 = 0x24F0;

/// What OpenRGB uses as the keyboard layout when the version string is
/// too short to read one.
const MIN_VERSION_LEN: usize = 17;

const MODE_DIRECT: u8 = 0x01;
const MODE_FLASHING: u8 = 0x1F;
const MODE_BREATHING: u8 = 0x08;
const MODE_SPECTRUM_CYCLE: u8 = 0x14;

/// LED index of the Q button (OpenRGB handles `key_id >= 130` specially).
const Q_BUTTON: usize = 130;
pub const LED_COUNT: usize = 131;

/// Attempts of a feature report (the first one plus three retries).
const SEND_ATTEMPTS: usize = 4;
const MAX_REPLY_REPORTS: usize = 32;
/// "Hack to work around a firmware bug in v21.27.0".
const SEND_PAUSE: Duration = Duration::from_micros(300);

/// One of OpenRGB's `REGISTER_HID_DETECTOR_I(PU)` entries.
struct Model {
    product_id: u16,
    name: &'static str,
    /// Usage page and usage that must be present, `None` for no check.
    usage: Option<(u16, u16)>,
}

const MODELS: [Model; 3] = [
    Model {
        product_id: 0x2037,
        name: "Das Keyboard Q4 RGB",
        usage: Some((0x01, 0x80)),
    },
    Model {
        product_id: 0x2020,
        name: "Das Keyboard Q5 RGB",
        usage: None,
    },
    Model {
        product_id: 0x209A,
        name: "Das Keyboard Q5S RGB",
        usage: None,
    },
];

fn model_for(info: &HidDeviceInfo) -> Option<&'static Model> {
    if info.interface_number != Some(1) {
        return None;
    }

    MODELS.iter().find(|model| {
        info.matches(DAS_VID, model.product_id)
            && model
                .usage
                .is_none_or(|(page, usage)| info.has_usage(page, usage))
    })
}

/// LED names of the "Keyboard" zone, index = key id. An empty name is an
/// unused position of the 7 x 21 key matrix.
pub const LED_NAMES: [&str; LED_COUNT] = [
    "Key: Left Control",
    "Key: Left Shift",
    "Key: Caps Lock",
    "Key: Tab",
    "Key: `",
    "Key: Escape",
    "Key: Left Windows",
    "Key: \\ (ANSI)",
    "Key: A",
    "Key: Q",
    "Key: 1",
    "",
    "Key: Left Alt",
    "Key: Z",
    "Key: S",
    "Key: W",
    "Key: 2",
    "Key: F1",
    "",
    "Key: X",
    "Key: D",
    "Key: E",
    "Key: 3",
    "Key: F2",
    "",
    "Key: C",
    "Key: F",
    "Key: R",
    "Key: 4",
    "Key: F3",
    "",
    "Key: V",
    "Key: G",
    "Key: T",
    "Key: 5",
    "Key: F4",
    "Key: Space",
    "Key: B",
    "Key: H",
    "Key: Y",
    "Key: 6",
    "Key: F5",
    "",
    "Key: N",
    "Key: J",
    "Key: U",
    "Key: 7",
    "Key: F6",
    "",
    "Key: M",
    "Key: K",
    "Key: I",
    "Key: 8",
    "Key: F7",
    "",
    "Key: ,",
    "Key: L",
    "Key: O",
    "Key: 9",
    "Key: F8",
    "Key: Right Alt",
    "Key: .",
    "Key: ;",
    "Key: P",
    "Key: 0",
    "Key: F9",
    "Key: Right Windows",
    "Key: /",
    "Key: '",
    "Key: [",
    "Key: -",
    "Key: F10",
    "Key: Menu",
    "",
    "",
    "Key: ]",
    "Key: =",
    "Key: F11",
    "Key: Right Control",
    "Key: Right Shift",
    "Key: Enter",
    "Key: #",
    "Key: Backspace",
    "Key: F12",
    "Key: Left Arrow",
    "",
    "",
    "Key: Delete",
    "Key: Insert",
    "Key: Print Screen",
    "Key: Down Arrow",
    "Key: Up Arrow",
    "",
    "Key: End",
    "Key: Home",
    "Key: Scroll Lock",
    "Key: Right Arrow",
    "",
    "",
    "Key: Page Down",
    "Key: Page Up",
    "Key: Pause/Break",
    "Key: Number Pad 0",
    "Key: Number Pad 1",
    "Key: Number Pad 4",
    "Key: Number Pad 7",
    "Key: Num Lock",
    "",
    "",
    "Key: Number Pad 2",
    "Key: Number Pad 5",
    "Key: Number Pad 8",
    "Key: Number Pad /",
    "",
    "Key: Number Pad .",
    "Key: Number Pad 3",
    "Key: Number Pad 6",
    "Key: Number Pad 9",
    "Key: Number Pad *",
    "",
    "",
    "",
    "Key: Number Pad Enter",
    "Key: Number Pad +",
    "Key: Number Pad -",
    "",
    "Key: Sleep",
    "Key: Brightness",
    "Key: Media Play/Pause",
    "Key: Media Next",
    "Key: Q-Button",
];

/// Feature-report access, so the protocol can be tested without hardware.
trait FeatureIo: Send {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl FeatureIo for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |sum, byte| sum ^ byte)
}

/// The protocol state of one keyboard.
struct Das<T: FeatureIo> {
    io: T,
    traditional: bool,
    pause: Duration,
}

impl<T: FeatureIo> Das<T> {
    fn new(io: T) -> Das<T> {
        Das {
            io,
            traditional: false,
            pause: SEND_PAUSE,
        }
    }

    fn send_data(&mut self, data: &[u8]) -> io::Result<()> {
        if self.traditional {
            self.send_traditional(data)
        } else {
            self.send_modern(data)
        }
    }

    fn sleep(&self) {
        if !self.pause.is_zero() {
            thread::sleep(self.pause);
        }
    }

    /// The command and its checksum in one report of `length + 2` bytes.
    fn send_modern(&mut self, data: &[u8]) -> io::Result<()> {
        let mut report = Vec::with_capacity(data.len() + 2);
        report.push(1);
        report.extend_from_slice(data);
        report.push(checksum(data));
        self.send_with_retries(&report)
    }

    /// 7 command bytes per 8-byte report; the checksum follows the command
    /// and the rest is zero.
    fn send_traditional(&mut self, data: &[u8]) -> io::Result<()> {
        let mut stream = data.to_vec();
        stream.push(checksum(data));
        stream.resize(stream.len().div_ceil(7) * 7, 0);

        for chunk in stream.chunks(7) {
            let mut report = [0u8; 8];
            report[0] = 1;
            report[1..].copy_from_slice(chunk);
            self.send_with_retries(&report)?;
        }

        Ok(())
    }

    fn send_with_retries(&mut self, report: &[u8]) -> io::Result<()> {
        let mut result = Ok(0);

        for _ in 0..SEND_ATTEMPTS {
            result = self.io.send_feature(report);
            self.sleep();

            if result.is_ok() {
                break;
            }
        }

        result.map(|_| ())
    }

    /// `ReceiveData`: reads reports until the keyboard answers with id 0.
    /// Returns the response size and the payload (zero padded to
    /// `max_length`); a size of -1 means a broken answer, 0 no answer.
    fn receive_data(&mut self, max_length: usize) -> (i32, Vec<u8>) {
        let mut received: Vec<u8> = Vec::new();
        let mut sum = 0u8;

        for _ in 0..MAX_REPLY_REPORTS {
            let mut report = [0u8; 8];
            report[0] = 1;

            if self.io.get_feature(&mut report).is_err() {
                break;
            }

            if report[0] == 0 {
                break;
            }

            received.extend_from_slice(&report);
            sum ^= checksum(&report);
        }

        let mut data = vec![0u8; max_length];

        if sum != 0 {
            return (-1, data);
        }

        let mut size = 0usize;

        if received.len() > 1 {
            size = usize::from(received[1]);

            if size + 2 > received.len() {
                return (-1, data);
            }

            size = size.min(max_length);

            for (index, slot) in data.iter_mut().enumerate().take(size.saturating_sub(1)) {
                *slot = received[index + 2];
            }
        }

        (size as i32, data)
    }

    /// `SendInitialize`: asks for the firmware version string, first with
    /// the modern and then once with the traditional transfer.
    fn initialize(&mut self) -> Vec<u8> {
        let data = loop {
            // A failed write counts as no answer
            let _ = self.send_data(&[0xEA, 0x02, 0xB0]);
            let (size, reply) = self.receive_data(65);

            if size != 0 || self.traditional {
                break reply;
            }

            self.traditional = true;
        };

        // The version string is the C string at offset 2 of the reply
        let tail = data.get(2..).unwrap_or(&[]);
        let end = tail
            .iter()
            .position(|&byte| byte == 0)
            .unwrap_or(tail.len());
        tail[..end].to_vec()
    }

    fn send_color(&mut self, led: usize, mode: u8, color: Rgb) -> io::Result<()> {
        if led < Q_BUTTON {
            self.send_data(&[
                0xEA, 0x08, 0x78, 0x08, led as u8, mode, color.r, color.g, color.b,
            ])
        } else {
            // The Q button has a colour but no mode
            self.send_data(&[0xEA, 0x06, 0x78, 0x06, color.r, color.g, color.b])
        }
    }

    fn apply(&mut self) -> io::Result<()> {
        self.send_data(&[0xEA, 0x03, 0x78, 0x0A])?;
        let _ = self.receive_data(9);
        Ok(())
    }
}

/// `"US"` for layout ids 16 and 63, `"EU"` otherwise, `None` when the
/// version string is too short to be a Das Keyboard's.
fn layout(version: &[u8]) -> Option<&'static str> {
    if version.len() < MIN_VERSION_LEN {
        return None;
    }

    Some(match &version[3..5] {
        b"16" | b"63" => "US",
        _ => "EU",
    })
}

/// `GetVersionString`: `V<version[6..8]>.<version[15..17]>.0`.
fn firmware_string(version: &[u8]) -> String {
    if version.len() < MIN_VERSION_LEN {
        return String::from_utf8_lossy(version).into_owned();
    }

    format!(
        "V{}.{}.0",
        String::from_utf8_lossy(&version[6..8]),
        String::from_utf8_lossy(&version[15..17])
    )
}

struct DasDevice<T: FeatureIo> {
    info: DeviceInfo,
    das: Das<T>,
    last: Vec<Option<Rgb>>,
}

impl<T: FeatureIo> Device for DasDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_frame(MODE_DIRECT, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![
            ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
            ModeInfo::new("Flashing", u32::from(MODE_FLASHING)).with_per_led_colors(),
            ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors(),
            ModeInfo::new("Spectrum Cycle", u32::from(MODE_SPECTRUM_CYCLE)).with_per_led_colors(),
        ]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = self.modes().get(index).map(|mode| mode.value as u8) else {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };

        // The keyboard learns the mode from the colour commands, so every
        // LED is sent again, now and with the next `set_colors`.
        self.last = vec![None; LED_COUNT];
        let result = self.send_frame(mode, colors);

        if mode != MODE_DIRECT {
            self.last = vec![None; LED_COUNT];
        }

        result
    }
}

impl<T: FeatureIo> DasDevice<T> {
    /// OpenRGB's `DeviceUpdateLEDs`: the LEDs whose colour changed with the
    /// given mode byte, then the apply command.
    fn send_frame(&mut self, mode: u8, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let name = self.info.name.clone();
        let fail = |err| Error::io(format!("{name}: writing colours"), err);

        for (led, &color) in colors.iter().enumerate() {
            if self.last[led] == Some(color) {
                continue;
            }

            self.das.send_color(led, mode, color).map_err(fail)?;
            self.last[led] = Some(color);
        }

        self.das.apply().map_err(fail)
    }
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: "Metadot".to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: "das_keyboard".to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

struct DasKeyboardDriver;

impl Driver for DasKeyboardDriver {
    fn name(&self) -> &'static str {
        "das_keyboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| model_for(node).map(|model| (node.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, model) in nodes {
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

            let mut das = Das::new(io);
            let version = das.initialize();

            let Some(layout) = layout(&version) else {
                ctx.log(format!(
                    "{path}: no usable firmware answer ({} bytes), not taken",
                    version.len()
                ));
                continue;
            };

            ctx.log(format!(
                "{path}: {} firmware {}, {layout} layout",
                model.name,
                firmware_string(&version)
            ));
            devices.push(Box::new(DasDevice {
                info: build_info(&node, model),
                das,
                last: vec![None; LED_COUNT],
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "Das Keyboard Device" to the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Metadot" || controller.description != "Das Keyboard Device" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && model_for(node).is_some())?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        model_for(node)?.name,
        colors,
    ))
}

/// The drivers of this module.
pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DasKeyboardDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use std::collections::VecDeque;
    use std::path::PathBuf;

    /// A keyboard that records feature reports and answers reads from a
    /// queue of 8-byte reports (an empty queue answers id 0).
    #[derive(Default)]
    struct Fake {
        sent: Vec<Vec<u8>>,
        replies: VecDeque<[u8; 8]>,
        /// Reply scripts started by each send, consumed in order.
        scripts: VecDeque<Vec<[u8; 8]>>,
        fail_sends: usize,
    }

    impl FeatureIo for Fake {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.fail_sends > 0 {
                self.fail_sends -= 1;
                return Err(io::Error::other("stall"));
            }

            self.sent.push(data.to_vec());

            if let Some(script) = self.scripts.pop_front() {
                self.replies.extend(script);
            }

            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            let report = self.replies.pop_front().unwrap_or([0; 8]);
            buffer[..8].copy_from_slice(&report);
            Ok(8)
        }
    }

    fn das(fake: Fake) -> Das<Fake> {
        let mut das = Das::new(fake);
        das.pause = Duration::ZERO;
        das
    }

    /// The reply of a keyboard: `[1, size, body...]` cut into 8-byte
    /// reports (each starting with the id 1) and an XOR byte that makes the
    /// sum of all bytes zero.
    fn reply(body: &[u8]) -> Vec<[u8; 8]> {
        build_reply(body, body.len() as u8 + 1)
    }

    /// Like `reply`, with a size byte that covers every byte sent.
    fn full_reply(body: &[u8]) -> Vec<[u8; 8]> {
        let reports = build_reply(body, 0);
        build_reply(body, (reports.len() * 8 - 2) as u8)
    }

    fn build_reply(body: &[u8], size: u8) -> Vec<[u8; 8]> {
        let mut stream = vec![size];
        stream.extend_from_slice(body);
        stream.push(0);
        stream.resize(stream.len().div_ceil(7) * 7, 0);

        let mut reports: Vec<[u8; 8]> = stream
            .chunks(7)
            .map(|chunk| {
                let mut report = [1u8; 8];
                report[1..].copy_from_slice(chunk);
                report
            })
            .collect();

        // Fix the checksum in the last padding byte
        let sum = reports.iter().flatten().fold(0u8, |sum, byte| sum ^ byte);
        let last = reports.last_mut().unwrap();
        last[7] ^= sum;
        reports
    }

    /// What `initialize` must read for the reports of `reply(body)`: the C
    /// string at offset 4 of the bytes the keyboard sent, ids included.
    fn expected_version(reports: &[[u8; 8]]) -> Vec<u8> {
        let flat: Vec<u8> = reports.iter().flatten().copied().collect();
        let tail = &flat[4..];
        let end = tail.iter().position(|&byte| byte == 0).unwrap();
        tail[..end].to_vec()
    }

    const FIRMWARE: &[u8] = b"\0\0DK5LL16V21.27.0.QWERTZ\0";

    #[test]
    fn matches_the_three_registrations() {
        let node = |vid, pid, interface, usages: Vec<(u16, u16)>| HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw1"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: usages
                .into_iter()
                .map(|(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        };

        assert!(model_for(&node(0x24F0, 0x2020, Some(1), vec![])).is_some());
        assert!(model_for(&node(0x24F0, 0x209A, Some(1), vec![])).is_some());
        assert!(model_for(&node(0x24F0, 0x2020, Some(0), vec![])).is_none());
        assert!(model_for(&node(0x24F0, 0x2037, Some(1), vec![])).is_none());
        assert!(model_for(&node(0x24F0, 0x2037, Some(1), vec![(0x01, 0x80)])).is_some());
        assert!(model_for(&node(0x24F0, 0x2037, Some(1), vec![(0x01, 0x06)])).is_none());
        assert!(model_for(&node(0x1234, 0x2020, Some(1), vec![])).is_none());
        assert!(model_for(&node(0x24F0, 0x2020, None, vec![])).is_none());
    }

    #[test]
    fn led_names_cover_the_zone() {
        assert_eq!(LED_NAMES.len(), 131);
        assert_eq!(LED_NAMES[0], "Key: Left Control");
        assert_eq!(LED_NAMES[5], "Key: Escape");
        assert_eq!(LED_NAMES[11], "");
        assert_eq!(LED_NAMES[130], "Key: Q-Button");
        assert_eq!(LED_NAMES[126], "Key: Sleep");
    }

    #[test]
    fn modern_transfer_appends_a_checksum() {
        let mut das = das(Fake::default());
        das.send_data(&[0xEA, 0x02, 0xB0]).unwrap();
        assert_eq!(
            das.io.sent,
            vec![vec![1, 0xEA, 0x02, 0xB0, 0xEA ^ 0x02 ^ 0xB0]]
        );
    }

    #[test]
    fn traditional_transfer_splits_into_8_byte_reports() {
        let mut das = das(Fake::default());
        das.traditional = true;
        let command = [0xEA, 0x08, 0x78, 0x08, 5, 1, 10, 20, 30];
        das.send_data(&command).unwrap();

        assert_eq!(das.io.sent.len(), 2);
        assert_eq!(das.io.sent[0], vec![1, 0xEA, 0x08, 0x78, 0x08, 5, 1, 10]);
        assert_eq!(
            das.io.sent[1],
            vec![1, 20, 30, checksum(&command), 0, 0, 0, 0]
        );
    }

    #[test]
    fn sends_are_retried_four_times() {
        let mut das = das(Fake {
            fail_sends: 3,
            ..Fake::default()
        });
        das.send_data(&[0xEA, 0x03, 0x78, 0x0A]).unwrap();
        assert_eq!(das.io.sent.len(), 1);

        let mut das = self::das(Fake {
            fail_sends: 4,
            ..Fake::default()
        });
        assert!(das.send_data(&[0xEA, 0x03, 0x78, 0x0A]).is_err());
    }

    #[test]
    fn receives_checked_replies() {
        let mut fake = Fake::default();
        fake.replies.extend(reply(&[0x11, 0x22, 0x33]));
        let (size, data) = das(fake).receive_data(9);
        assert_eq!(size, 4);
        assert_eq!(&data[..3], &[0x11, 0x22, 0x33]);

        // A wrong checksum gives an empty buffer and -1
        let mut fake = Fake::default();
        let mut bad = reply(&[0x11, 0x22, 0x33]);
        bad[0][7] ^= 0xFF;
        fake.replies.extend(bad);
        let (size, data) = das(fake).receive_data(9);
        assert_eq!(size, -1);
        assert!(data.iter().all(|&byte| byte == 0));

        // Nothing at all
        assert_eq!(das(Fake::default()).receive_data(9).0, 0);
    }

    #[test]
    fn initialize_reads_the_version_string() {
        let reports = full_reply(FIRMWARE);
        let expected = expected_version(&reports);
        let mut fake = Fake::default();
        fake.scripts.push_back(reports);
        let mut das = das(fake);
        let read = das.initialize();

        assert!(!das.traditional);
        assert_eq!(das.io.sent.len(), 1);
        assert_eq!(read, expected);
        assert!(read.len() >= MIN_VERSION_LEN);
        assert_eq!(&read[..4], b"DK5L");
        // The id byte that opens the second report lands inside the string
        assert_eq!(read[4], 1);
    }

    #[test]
    fn initialize_falls_back_to_the_traditional_transfer() {
        let reports = full_reply(FIRMWARE);
        let expected = expected_version(&reports);
        let mut fake = Fake::default();
        // The modern init gets no answer, the traditional one does
        fake.scripts.push_back(Vec::new());
        fake.scripts.push_back(reports);
        let mut das = das(fake);
        let read = das.initialize();

        assert!(das.traditional);
        assert_eq!(das.io.sent.len(), 2);
        assert_eq!(read, expected);

        // No answer at all: one attempt of each transfer, empty version
        let mut das = self::das(Fake::default());
        assert!(das.initialize().is_empty());
        assert!(das.traditional);
        assert_eq!(das.io.sent.len(), 2);

        // A damaged answer is not retried and gives an empty version
        let mut bad = full_reply(FIRMWARE);
        bad[1][3] ^= 0x55;
        let mut fake = Fake::default();
        fake.scripts.push_back(bad);
        let mut das = self::das(fake);
        assert!(das.initialize().is_empty());
        assert!(!das.traditional);
        assert_eq!(das.io.sent.len(), 1);
    }

    #[test]
    fn version_helpers() {
        assert_eq!(layout(b"short"), None);
        let make = |layout: &str| format!("DK5{layout}V21.abcdef27").into_bytes();
        // "DK5" + layout (3..5) + "V" + "21" (6..8) ... "27" (15..17)
        let us = make("16");
        assert_eq!(us.len(), 17);
        assert_eq!(layout(&us), Some("US"));
        assert_eq!(layout(&make("63")), Some("US"));
        assert_eq!(layout(&make("28")), Some("EU"));
        assert_eq!(firmware_string(&us), "V21.27.0");
        assert_eq!(firmware_string(b"abc"), "abc");
    }

    #[test]
    fn colour_commands() {
        let mut das = das(Fake::default());
        das.send_color(5, MODE_DIRECT, Rgb::new(1, 2, 3)).unwrap();
        das.send_color(Q_BUTTON, MODE_DIRECT, Rgb::new(4, 5, 6))
            .unwrap();
        das.apply().unwrap();

        let command = [0xEA, 0x08, 0x78, 0x08, 5, 1, 1, 2, 3];
        assert_eq!(
            &das.io.sent[0][..10],
            &[1, 0xEA, 0x08, 0x78, 0x08, 5, 1, 1, 2, 3]
        );
        assert_eq!(das.io.sent[0][10], checksum(&command));
        assert_eq!(&das.io.sent[1][..8], &[1, 0xEA, 0x06, 0x78, 0x06, 4, 5, 6]);
        assert_eq!(&das.io.sent[2][..5], &[1, 0xEA, 0x03, 0x78, 0x0A]);
    }

    #[test]
    fn set_colors_skips_unchanged_leds() {
        let info = DeviceInfo {
            id: "hid:24f0:2020:x".into(),
            name: "Das".into(),
            vendor: "Metadot".into(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: "das_keyboard".into(),
            zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
        };
        let mut device = DasDevice {
            info,
            das: das(Fake::default()),
            last: vec![None; LED_COUNT],
        };

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        device.set_colors(&[Rgb::WHITE; LED_COUNT]).unwrap();
        // 131 colour commands and one apply
        assert_eq!(device.das.io.sent.len(), 132);

        device.set_colors(&[Rgb::WHITE; LED_COUNT]).unwrap();
        assert_eq!(device.das.io.sent.len(), 133);

        let mut colors = vec![Rgb::WHITE; LED_COUNT];
        colors[7] = Rgb::BLACK;
        device.set_colors(&colors).unwrap();
        assert_eq!(device.das.io.sent.len(), 135);
        assert_eq!(device.das.io.sent[133][5], 7);
    }

    fn test_device() -> DasDevice<Fake> {
        DasDevice {
            info: DeviceInfo {
                id: "hid:24f0:2020:x".into(),
                name: "Das".into(),
                vendor: "Metadot".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "das_keyboard".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
            },
            das: das(Fake::default()),
            last: vec![None; LED_COUNT],
        }
    }

    #[test]
    fn modes_follow_openrgb() {
        let modes = test_device().modes();
        assert!(check_modes(&modes).is_empty());

        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            listed,
            vec![
                ("Direct", 0x01),
                ("Flashing", 0x1F),
                ("Breathing", 0x08),
                ("Spectrum Cycle", 0x14)
            ]
        );

        for mode in &modes {
            assert_eq!(mode.flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(mode.defaults.color_mode, ColorMode::PerLed);
        }
    }

    #[test]
    fn set_mode_sends_every_led_with_the_mode_byte() {
        let mut device = test_device();
        let settings = device.modes()[2].defaults.clone();
        let mut colors = vec![Rgb::new(1, 2, 3); LED_COUNT];
        colors[Q_BUTTON] = Rgb::new(4, 5, 6);

        device.set_mode(2, &settings, &colors).unwrap();

        // 131 colour commands and one apply
        let sent = &device.das.io.sent;
        assert_eq!(sent.len(), LED_COUNT + 1);
        assert_eq!(
            &sent[0][..10],
            &[1, 0xEA, 0x08, 0x78, 0x08, 0, 0x08, 1, 2, 3]
        );
        assert_eq!(
            &sent[129][..10],
            &[1, 0xEA, 0x08, 0x78, 0x08, 129, 0x08, 1, 2, 3]
        );
        // The Q button has no mode byte
        assert_eq!(&sent[130][..8], &[1, 0xEA, 0x06, 0x78, 0x06, 4, 5, 6]);
        assert_eq!(&sent[131][..5], &[1, 0xEA, 0x03, 0x78, 0x0A]);

        // The same mode again is sent in full again
        device.set_mode(2, &settings, &colors).unwrap();
        assert_eq!(device.das.io.sent.len(), 2 * (LED_COUNT + 1));

        // set_colors afterwards switches every LED back to "Direct"
        let before = device.das.io.sent.len();
        device.set_colors(&colors).unwrap();
        let sent = &device.das.io.sent[before..];
        assert_eq!(sent.len(), LED_COUNT + 1);
        assert_eq!(sent[0][6], MODE_DIRECT);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];

        let mut fresh = test_device();
        fresh.set_colors(&colors).unwrap();

        let mut device = test_device();
        let settings = device.modes()[3].defaults.clone();
        device.set_mode(3, &settings, &colors).unwrap();
        let before = device.das.io.sent.len();
        // The same colours again: unchanged LEDs must not be skipped
        device.set_colors(&colors).unwrap();

        assert_eq!(&device.das.io.sent[before..], &fresh.das.io.sent[..]);
        assert_eq!(device.das.io.sent[before][6], MODE_DIRECT);
    }

    #[test]
    fn direct_mode_matches_set_colors() {
        let mut device = test_device();
        let settings = device.modes()[0].defaults.clone();
        let colors = vec![Rgb::WHITE; LED_COUNT];
        device.set_mode(0, &settings, &colors).unwrap();
        assert_eq!(device.das.io.sent.len(), LED_COUNT + 1);
        assert_eq!(device.das.io.sent[7][6], MODE_DIRECT);

        // Direct keeps the unchanged-LED optimisation afterwards
        device.set_colors(&colors).unwrap();
        assert_eq!(device.das.io.sent.len(), LED_COUNT + 2);

        assert!(device.set_mode(4, &settings, &colors).is_err());
        assert!(device.set_mode(1, &settings, &colors[..3]).is_err());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let node = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: 0x24F0,
            product_id: 0x2020,
            interface_number: Some(1),
            serial: "ABC123".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        };
        let controller = OpenRgbController {
            name: "Das Keyboard Q5 RGB".to_string(),
            vendor: "Metadot".to_string(),
            description: "Das Keyboard Device".to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            colors: vec![Rgb::new(9, 8, 7); LED_COUNT],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, std::slice::from_ref(&node)).unwrap();
        assert_eq!(config.id, "hid:24f0:2020:ABC123");
        assert_eq!(config.colors.len(), LED_COUNT);
        assert!(import_with(&controller, &[]).is_none());
    }
}
