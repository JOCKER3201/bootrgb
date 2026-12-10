// SPDX-License-Identifier: GPL-2.0-or-later
//
//! AOC GK500 keyboards (104 keys, per-key RGB) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/AOCKeyboardController`
//! (Adam Honse, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU("AOC GK500", ..., 0x3938, 0x1178 and
//! 0x1229, 0xFF19, 0xFF19)`: vendor 0x3938, product 0x1178 or 0x1229, usage
//! page 0xFF19, usage 0xFF19, any interface. The node is only opened;
//! nothing is sent during detection, so a dry run behaves like a normal run.
//!
//! # Writing
//!
//! `set_colors` is OpenRGB's "Direct" (custom) mode. On the first call of a
//! device instance, OpenRGB's mode switch is replayed: start packet
//! (`09 21`), the 117-byte lighting configuration feature report that
//! selects custom mode 9 (`14 01 ... mode ... colour of LED 0, random 0,
//! direction 1, speed 0, brightness 3 ... checksum`), end packet (`09 22`).
//! Every call then sends start, the 361-byte custom feature report
//! (`20`, 120 reds, 120 greens, 120 blues, indexed by the key's hardware
//! value) and end, with OpenRGB's 5 ms / 10 ms pauses.
//!
//! The lighting configuration packet is the only way to enter custom mode.
//! Like OpenRGB's, it carries zeros for every other mode slot. No "save"
//! command exists in this protocol (OpenRGB marks the device as not
//! saveable) and none is sent.
//!
//! # LED layout
//!
//! One zone, "Keyboard", with 104 LEDs in OpenRGB's ANSI full-size order
//! (rows top to bottom, left to right: function row, main block with the
//! edit keys, numpad), generated from `KeyboardLayoutManager` with
//! OpenRGB's `aoc_keyboard_offset_values`; [`led_names`] lists the names.
//!
//! # Lighting modes
//!
//! [`Device::modes`] lists OpenRGB's 13 modes in its order: Static,
//! Spectrum Cycle, Breathing, React, Ripple, Radar, Fireworks, Flashing,
//! Wave, Rainbow Wave, Concentric Circles, W Wave and Direct. Every effect
//! is `SetLightingConfig`: start packet, the 117-byte lighting
//! configuration report with the mode's slot filled in (colour, random
//! flag, direction, speed, brightness; OpenRGB zeroes the other slots),
//! end packet, with the 5 ms / 5 ms / 10 ms pauses. The colour is the mode
//! colour for effects with their own colours and the first LED's colour
//! otherwise (OpenRGB passes `colors[0]`); direction Left means
//! counter-clockwise, everything else clockwise, and every mode starts on
//! Left, as in OpenRGB. "Direct" selects custom mode 9 and sends the
//! per-key colours like `set_colors`. After an effect the next
//! `set_colors` selects custom mode again. The protocol has no save
//! command and none is sent; no mode carries `AUTOMATIC_SAVE`.
//!
//! Skipped from OpenRGB: the matrix map.

use std::io;
use std::path::Path;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "aoc_keyboard";
const DEVICE_NAME: &str = "AOC GK500";
const VENDOR: &str = "AOC";

/// `AOC_VID`, `AOC_GK500_PID` and `AOC_GK500_PID_2`.
const VENDOR_ID: u16 = 0x3938;
const PRODUCT_IDS: [u16; 2] = [0x1178, 0x1229];
const USAGE_PAGE: u16 = 0xFF19;
const USAGE: u16 = 0xFF19;

const MODE_CUSTOM: u8 = 0x09;
const BRIGHTNESS_HIGH: u8 = 0x03;
/// `AOC_KEYBOARD_DIRECTION_COUNTERCLOCKWISE`: `MODE_DIRECTION_LEFT`, which
/// is also OpenRGB's initial direction, maps to it.
const DIRECTION_COUNTERCLOCKWISE: u8 = 0x01;
/// `AOC_KEYBOARD_DIRECTION_CLOCKWISE`.
const DIRECTION_CLOCKWISE: u8 = 0x00;
const SINGLE_COLOR: u8 = 0x00;
/// `AOC_KEYBOARD_RANDOM`.
const RANDOM_COLOR: u8 = 0x01;
/// `AOC_KEYBOARD_SPEED_SLOW`, `_MEDIUM` and `_FAST`.
const SPEED_SLOW: u32 = 0x03;
const SPEED_MEDIUM: u32 = 0x02;
const SPEED_FAST: u32 = 0x01;
/// `AOC_KEYBOARD_BRIGHTNESS_OFF`.
const BRIGHTNESS_OFF: u32 = 0x00;

const PACKET_SIZE: usize = 64;
const CONFIG_SIZE: usize = 117;
/// Colour slots in the custom report (`RGBColor color_buf[120]`).
const CUSTOM_SLOTS: usize = 120;
const CUSTOM_SIZE: usize = 1 + 3 * CUSTOM_SLOTS;

/// The keys in OpenRGB's LED order with their custom-report slot
/// (`KeyboardLayoutManager` ANSI QWERTY, full size, plus
/// `aoc_keyboard_offset_values`).
const KEYS: [(&str, u8); 104] = [
    ("Key: Escape", 90),
    ("Key: F1", 92),
    ("Key: F2", 77),
    ("Key: F3", 63),
    ("Key: F4", 79),
    ("Key: F5", 94),
    ("Key: F6", 81),
    ("Key: F7", 96),
    ("Key: F8", 82),
    ("Key: F9", 83),
    ("Key: F10", 98),
    ("Key: F11", 40),
    ("Key: F12", 55),
    ("Key: Print Screen", 85),
    ("Key: Scroll Lock", 100),
    ("Key: Pause/Break", 104),
    ("Key: `", 75),
    ("Key: 1", 76),
    ("Key: 2", 91),
    ("Key: 3", 62),
    ("Key: 4", 48),
    ("Key: 5", 64),
    ("Key: 6", 50),
    ("Key: 7", 65),
    ("Key: 8", 66),
    ("Key: 9", 67),
    ("Key: 0", 97),
    ("Key: -", 68),
    ("Key: =", 84),
    ("Key: Backspace", 70),
    ("Key: Insert", 59),
    ("Key: Home", 74),
    ("Key: Page Up", 89),
    ("Key: Num Lock", 58),
    ("Key: Number Pad /", 73),
    ("Key: Number Pad *", 88),
    ("Key: Number Pad -", 103),
    ("Key: Tab", 60),
    ("Key: Q", 61),
    ("Key: W", 47),
    ("Key: E", 78),
    ("Key: R", 33),
    ("Key: T", 49),
    ("Key: Y", 35),
    ("Key: U", 80),
    ("Key: I", 51),
    ("Key: O", 52),
    ("Key: P", 53),
    ("Key: [", 69),
    ("Key: ]", 99),
    ("Key: \\ (ANSI)", 25),
    ("Key: Delete", 44),
    ("Key: End", 29),
    ("Key: Page Down", 14),
    ("Key: Number Pad 7", 43),
    ("Key: Number Pad 8", 28),
    ("Key: Number Pad 9", 13),
    ("Key: Number Pad +", 102),
    ("Key: Caps Lock", 45),
    ("Key: A", 46),
    ("Key: S", 32),
    ("Key: D", 93),
    ("Key: F", 18),
    ("Key: G", 34),
    ("Key: H", 20),
    ("Key: J", 95),
    ("Key: K", 36),
    ("Key: L", 37),
    ("Key: ;", 38),
    ("Key: '", 54),
    ("Key: Enter", 10),
    ("Key: Number Pad 4", 57),
    ("Key: Number Pad 5", 72),
    ("Key: Number Pad 6", 87),
    ("Key: Left Shift", 30),
    ("Key: Z", 31),
    ("Key: X", 17),
    ("Key: C", 2),
    ("Key: V", 3),
    ("Key: B", 19),
    ("Key: N", 5),
    ("Key: M", 6),
    ("Key: ,", 21),
    ("Key: .", 22),
    ("Key: /", 23),
    ("Key: Right Shift", 39),
    ("Key: Up Arrow", 11),
    ("Key: Number Pad 1", 42),
    ("Key: Number Pad 2", 27),
    ("Key: Number Pad 3", 12),
    ("Key: Number Pad Enter", 101),
    ("Key: Left Control", 15),
    ("Key: Left Windows", 0),
    ("Key: Left Alt", 1),
    ("Key: Space", 4),
    ("Key: Right Alt", 7),
    ("Key: Right Fn", 8),
    ("Key: Menu", 24),
    ("Key: Right Control", 9),
    ("Key: Left Arrow", 26),
    ("Key: Down Arrow", 41),
    ("Key: Right Arrow", 56),
    ("Key: Number Pad 0", 71),
    ("Key: Number Pad .", 86),
];

/// The names of the 104 LEDs, in colour order.
pub fn led_names() -> Vec<&'static str> {
    KEYS.iter().map(|&(name, _)| name).collect()
}

/// `SendStartPacket` (`end == false`) and `SendEndPacket`.
fn frame_packet(end: bool) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = 0x09;
    packet[1] = if end { 0x22 } else { 0x21 };
    packet
}

/// `SendCustomPacket`: the colours scattered to the keys' hardware slots.
fn custom_report(colors: &[Rgb]) -> [u8; CUSTOM_SIZE] {
    let mut report = [0u8; CUSTOM_SIZE];
    report[0] = 0x20;

    for (color, &(_, slot)) in colors.iter().zip(KEYS.iter()) {
        let slot = usize::from(slot);
        report[slot + 1] = color.r;
        report[slot + 1 + CUSTOM_SLOTS] = color.g;
        report[slot + 1 + 2 * CUSTOM_SLOTS] = color.b;
    }

    report
}

/// `SendLightingConfigPacket`: the slot of `mode` holds the colour, random
/// flag, direction, speed and brightness; every other slot is zero.
fn config_report(
    mode: u8,
    color: Rgb,
    random: u8,
    brightness: u8,
    speed: u8,
    direction: u8,
) -> [u8; CONFIG_SIZE] {
    let mut report = [0u8; CONFIG_SIZE];
    report[0x00] = 0x14;
    report[0x01] = 0x01;
    report[0x06] = mode;

    let slot = 0x07 + 9 * usize::from(mode);
    report[slot] = color.r;
    report[slot + 1] = color.g;
    report[slot + 2] = color.b;
    report[slot + 3] = random;
    report[slot + 4] = direction;
    report[slot + 5] = speed;
    report[slot + 6] = brightness;

    let checksum = report[..CONFIG_SIZE - 2]
        .iter()
        .fold(0x4A9Eu16, |sum, &byte| sum.wrapping_add(u16::from(byte)));
    report[CONFIG_SIZE - 2] = (checksum & 0xFF) as u8;
    report[CONFIG_SIZE - 1] = (checksum >> 8) as u8;

    report
}

/// A mode with brightness, speed and (optionally) one colour of its own,
/// like the effects of `RGBController_AOCKeyboard`'s constructor. Their
/// colour option comes first when the mode has a colour of its own, so the
/// initial colour mode is the one OpenRGB sets.
fn effect(name: &str, value: u8, own_color: bool, random: bool) -> ModeInfo {
    let mut mode = ModeInfo::new(name, u32::from(value))
        .with_brightness(
            BRIGHTNESS_OFF,
            u32::from(BRIGHTNESS_HIGH),
            u32::from(BRIGHTNESS_HIGH),
        )
        .with_speed(SPEED_SLOW, SPEED_FAST, SPEED_MEDIUM);

    if own_color {
        mode = mode.with_mode_colors(1, 1, &[Rgb::BLACK]);
    }
    if random {
        mode = mode.with_random_colors();
    }

    mode
}

/// The mode list of `RGBController_AOCKeyboard`.
fn aoc_modes() -> Vec<ModeInfo> {
    let left_right =
        |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);

    vec![
        ModeInfo::new("Static", 0x00)
            .with_brightness(
                BRIGHTNESS_OFF,
                u32::from(BRIGHTNESS_HIGH),
                u32::from(BRIGHTNESS_HIGH),
            )
            .with_mode_colors(1, 1, &[Rgb::BLACK]),
        effect("Spectrum Cycle", 0x00, false, true),
        effect("Breathing", 0x01, true, true),
        effect("React", 0x02, true, true),
        effect("Ripple", 0x04, true, true),
        left_right(effect("Radar", 0x05, true, true)),
        effect("Fireworks", 0x06, true, true),
        effect("Flashing", 0x07, true, true),
        left_right(effect("Wave", 0x08, true, false)),
        left_right(effect("Rainbow Wave", 0x08, false, true)),
        left_right(effect("Concentric Circles", 0x0A, true, true)),
        effect("W Wave", 0x0B, true, true),
        ModeInfo::new("Direct", u32::from(MODE_CUSTOM))
            .with_brightness(
                BRIGHTNESS_OFF,
                u32::from(BRIGHTNESS_HIGH),
                u32::from(BRIGHTNESS_HIGH),
            )
            .with_per_led_colors(),
    ]
}

/// Report output, so the write sequences can be tested.
trait Sink {
    fn write_output(&mut self, data: &[u8]) -> io::Result<()>;
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

impl Sink for HidDevice {
    fn write_output(&mut self, data: &[u8]) -> io::Result<()> {
        self.write(data).map(|_| ())
    }

    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

struct AocDevice<S: Sink> {
    info: DeviceInfo,
    sink: S,
    /// Custom mode has been selected by this instance.
    custom_selected: bool,
}

impl<S: Sink> AocDevice<S> {
    /// `SetLightingConfig`: start, the lighting configuration report, end.
    fn send_config(&mut self, config: &[u8; CONFIG_SIZE]) -> io::Result<()> {
        self.sink.write_output(&frame_packet(false))?;
        self.sink.pause(Duration::from_millis(5));
        self.sink.send_feature(config)?;
        self.sink.pause(Duration::from_millis(5));
        self.sink.write_output(&frame_packet(true))?;
        self.sink.pause(Duration::from_millis(10));

        Ok(())
    }

    /// `SetLightingConfig` for the custom mode, as OpenRGB's
    /// `DeviceUpdateMode` sends it for "Direct": single colour (the first
    /// LED's), counter-clockwise, speed 0.
    fn select_custom_mode(&mut self, first: Rgb, brightness: u8) -> io::Result<()> {
        self.send_config(&config_report(
            MODE_CUSTOM,
            first,
            SINGLE_COLOR,
            brightness,
            0,
            DIRECTION_COUNTERCLOCKWISE,
        ))
    }

    /// `SetCustom` (start, custom colours, end).
    fn send_custom(&mut self, colors: &[Rgb]) -> io::Result<()> {
        self.sink.write_output(&frame_packet(false))?;
        self.sink.pause(Duration::from_millis(5));
        self.sink.send_feature(&custom_report(colors))?;
        self.sink.pause(Duration::from_millis(5));
        self.sink.write_output(&frame_packet(true))?;
        self.sink.pause(Duration::from_millis(5));

        Ok(())
    }

    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() == KEYS.len() {
            Ok(())
        } else {
            Err(Error::config(format!(
                "{DEVICE_NAME}: expected {} colours, got {}",
                KEYS.len(),
                colors.len()
            )))
        }
    }
}

impl<S: Sink + Send> Device for AocDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.check_colors(colors)?;

        let name = self.info.name.clone();
        let context = || format!("writing the colours of {name}");

        if !self.custom_selected {
            self.select_custom_mode(colors[0], BRIGHTNESS_HIGH)
                .map_err(|err| Error::io(context(), err))?;
            self.custom_selected = true;
        }

        self.send_custom(colors)
            .map_err(|err| Error::io(context(), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        aoc_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = aoc_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{DEVICE_NAME}: no mode {index}")))?;
        self.check_colors(colors)?;

        let name = self.info.name.clone();
        let context = || format!("setting the mode of {name}");
        let brightness = settings.brightness as u8;

        if mode.name == "Direct" {
            self.select_custom_mode(colors[0], brightness)
                .map_err(|err| Error::io(context(), err))?;
            self.send_custom(colors)
                .map_err(|err| Error::io(context(), err))?;
            self.custom_selected = true;

            return Ok(());
        }

        // OpenRGB passes the mode's own colour only in the mode-specific
        // colour mode and the first LED's colour otherwise.
        let color = match settings.colors.first() {
            Some(&color) if settings.color_mode == ColorMode::ModeSpecific => color,
            _ => colors[0],
        };
        let random = if settings.color_mode == ColorMode::Random {
            RANDOM_COLOR
        } else {
            SINGLE_COLOR
        };
        let direction = if settings.direction == Direction::Left {
            DIRECTION_COUNTERCLOCKWISE
        } else {
            DIRECTION_CLOCKWISE
        };
        let config = config_report(
            mode.value as u8,
            color,
            random,
            brightness,
            settings.speed as u8,
            direction,
        );

        // The keyboard leaves custom mode, so the next `set_colors` has to
        // select it again.
        self.custom_selected = false;
        self.send_config(&config)
            .map_err(|err| Error::io(context(), err))
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.vendor_id == VENDOR_ID
        && PRODUCT_IDS.contains(&info.product_id)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(id: String, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", KEYS.len())],
    }
}

/// `base`, or `base#2`, `base#3`, ... when an earlier device took it.
fn unique_id(devices: &[Box<dyn Device>], base: String) -> String {
    let prefix = format!("{base}#");
    let taken = devices
        .iter()
        .filter(|device| device.info().id == base || device.info().id.starts_with(&prefix))
        .count();

    if taken == 0 {
        base
    } else {
        format!("{base}#{}", taken + 1)
    }
}

struct AocKeyboardDriver;

impl Driver for AocKeyboardDriver {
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

        for info in &candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let id = unique_id(&devices, info.stable_id());
            devices.push(Box::new(AocDevice {
                info: device_info(id, info.location()),
                sink: hid,
                custom_selected: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "AOC GK500" controller to the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path.as_path() == path && is_supported(node))?;
    let colors = import_colors(controller)?;

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

/// The colour of every key as OpenRGB shows it: per-LED colours in Direct
/// mode, the mode colour on every key in the single-colour "Static" mode,
/// the stored per-LED colours as the closest equivalent otherwise.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; KEYS.len()]
        }
        _ => controller.effective_colors(),
    };

    (colors.len() == KEYS.len()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AocKeyboardDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(path: &str, product_id: u16, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    enum Sent {
        Output(Vec<u8>),
        Feature(Vec<u8>),
        Pause(u64),
    }

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Sent>,
    }

    impl Sink for Recorder {
        fn write_output(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(Sent::Output(data.to_vec()));
            Ok(())
        }

        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(Sent::Feature(data.to_vec()));
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.sent.push(Sent::Pause(duration.as_millis() as u64));
        }
    }

    fn device() -> AocDevice<Recorder> {
        AocDevice {
            info: device_info("hid:3938:1178:x".into(), String::new()),
            sink: Recorder::default(),
            custom_selected: false,
        }
    }

    #[test]
    fn matches_both_product_ids_on_the_vendor_usage() {
        assert!(is_supported(&node("/dev/hidraw1", 0x1178, 0xFF19, 0xFF19)));
        assert!(is_supported(&node("/dev/hidraw1", 0x1229, 0xFF19, 0xFF19)));
        assert!(!is_supported(&node("/dev/hidraw1", 0x1230, 0xFF19, 0xFF19)));
        assert!(!is_supported(&node("/dev/hidraw1", 0x1178, 0xFF19, 0x0001)));
        assert!(!is_supported(&node("/dev/hidraw1", 0x1178, 0x0001, 0xFF19)));

        let mut other = node("/dev/hidraw1", 0x1178, 0xFF19, 0xFF19);
        other.vendor_id = 0x3939;
        assert!(!is_supported(&other));
    }

    #[test]
    fn key_table_is_the_ansi_full_layout() {
        let names = led_names();

        assert_eq!(names.len(), 104);
        assert_eq!(names[0], "Key: Escape");
        assert_eq!(names[15], "Key: Pause/Break");
        assert_eq!(names[16], "Key: `");
        assert_eq!(names[103], "Key: Number Pad .");

        // No ISO backslash, no ISO pound key.
        assert!(!names.contains(&"Key: \\ (ISO)"));
        assert!(!names.contains(&"Key: #"));
        assert!(names.contains(&"Key: \\ (ANSI)"));

        // Every name once, every hardware slot once and inside the report.
        let mut slots: Vec<u8> = KEYS.iter().map(|&(_, slot)| slot).collect();
        slots.sort_unstable();
        slots.dedup();
        assert_eq!(slots.len(), 104);
        assert!(slots.iter().all(|&slot| usize::from(slot) < CUSTOM_SLOTS));
        let mut unique = names.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), 104);

        // Spot checks against aoc_keyboard_offset_values.
        let slot = |key: &str| KEYS.iter().find(|&&(name, _)| name == key).unwrap().1;
        assert_eq!(slot("Key: Escape"), 90);
        assert_eq!(slot("Key: F12"), 55);
        assert_eq!(slot("Key: Number Pad Enter"), 101);
        assert_eq!(slot("Key: Left Windows"), 0);
        assert_eq!(slot("Key: Space"), 4);
        assert_eq!(slot("Key: Right Arrow"), 56);
        assert_eq!(slot("Key: Number Pad ."), 86);
    }

    #[test]
    fn frame_packets() {
        let start = frame_packet(false);
        let end = frame_packet(true);

        assert_eq!(start.len(), 64);
        assert_eq!(start[..3], [0x09, 0x21, 0x00]);
        assert_eq!(end[..3], [0x09, 0x22, 0x00]);
        assert!(start[2..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn custom_report_scatters_channels_by_slot() {
        let mut colors = vec![Rgb::BLACK; 104];
        colors[0] = Rgb::new(0x11, 0x22, 0x33); // Escape, slot 90
        colors[103] = Rgb::new(0xAA, 0xBB, 0xCC); // Number Pad ., slot 86
        let report = custom_report(&colors);

        assert_eq!(report.len(), 361);
        assert_eq!(report[0], 0x20);
        assert_eq!(report[90 + 1], 0x11);
        assert_eq!(report[90 + 121], 0x22);
        assert_eq!(report[90 + 241], 0x33);
        assert_eq!(report[86 + 1], 0xAA);
        assert_eq!(report[86 + 121], 0xBB);
        assert_eq!(report[86 + 241], 0xCC);
        // Slots 105..=119 belong to no key.
        assert!(report[106..=120].iter().all(|&byte| byte == 0));
        assert!(report[226..=240].iter().all(|&byte| byte == 0));
        assert!(report[346..=360].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn config_report_for_custom_mode() {
        let report = config_report(MODE_CUSTOM, Rgb::new(1, 2, 3), 0, 3, 0, 1);

        assert_eq!(report.len(), 117);
        assert_eq!(report[..2], [0x14, 0x01]);
        assert_eq!(report[6], 9);
        // Slot of mode 9: 7 + 81.
        assert_eq!(report[88..95], [1, 2, 3, 0, 1, 0, 3]);

        let sum = 0x4A9Eu32 + report[..115].iter().map(|&b| u32::from(b)).sum::<u32>();
        assert_eq!(report[115], (sum & 0xFF) as u8);
        assert_eq!(report[116], ((sum >> 8) & 0xFF) as u8);

        // Mode 0 (static) lands in the first slot.
        let report = config_report(0, Rgb::new(9, 8, 7), 0, 3, 2, 1);
        assert_eq!(report[7..14], [9, 8, 7, 0, 1, 2, 3]);
    }

    #[test]
    fn first_write_selects_custom_mode_then_sends_colors() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 104];

        device.set_colors(&colors).unwrap();

        let sent = &device.sink.sent;
        let start = Sent::Output(frame_packet(false).to_vec());
        let end = Sent::Output(frame_packet(true).to_vec());
        let config = Sent::Feature(config_report(9, colors[0], 0, 3, 0, 1).to_vec());
        let custom = Sent::Feature(custom_report(&colors).to_vec());

        assert_eq!(
            *sent,
            vec![
                Sent::Output(start_bytes()),
                Sent::Pause(5),
                config,
                Sent::Pause(5),
                Sent::Output(end_bytes()),
                Sent::Pause(10),
                start,
                Sent::Pause(5),
                custom,
                Sent::Pause(5),
                end,
                Sent::Pause(5),
            ]
        );

        // The second write only sends the colours.
        device.sink.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.sink.sent.len(), 6);
        assert!(matches!(&device.sink.sent[2], Sent::Feature(data) if data.len() == 361));

        assert!(device.set_colors(&colors[..10]).is_err());
    }

    /// The packets of one `SetLightingConfig`: start, config, end.
    fn config_sequence(config: [u8; CONFIG_SIZE]) -> Vec<Sent> {
        vec![
            Sent::Output(start_bytes()),
            Sent::Pause(5),
            Sent::Feature(config.to_vec()),
            Sent::Pause(5),
            Sent::Output(end_bytes()),
            Sent::Pause(10),
        ]
    }

    fn set_named(
        device: &mut AocDevice<Recorder>,
        name: &str,
        tweak: impl FnOnce(&mut ModeChoice),
        colors: &[Rgb],
    ) {
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let mut choice = ModeChoice::new(name);
        tweak(&mut choice);

        device
            .set_mode(index, &modes[index].settings(&choice), colors)
            .unwrap();
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = aoc_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(device().modes(), modes);

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Static",
                "Spectrum Cycle",
                "Breathing",
                "React",
                "Ripple",
                "Radar",
                "Fireworks",
                "Flashing",
                "Wave",
                "Rainbow Wave",
                "Concentric Circles",
                "W Wave",
                "Direct"
            ]
        );

        let value = |name: &str| modes[find_mode(&modes, name).unwrap()].value;
        assert_eq!(value("Static"), 0x00);
        assert_eq!(value("Spectrum Cycle"), 0x00);
        assert_eq!(value("Ripple"), 0x04);
        assert_eq!(value("Rainbow Wave"), 0x08);
        assert_eq!(value("W Wave"), 0x0B);
        assert_eq!(value("Direct"), 0x09);

        // Static: one colour, brightness, no speed.
        let static_mode = &modes[0];
        assert!(!static_mode.has_speed());
        assert_eq!(static_mode.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(static_mode.defaults.colors, vec![Rgb::BLACK]);
        assert_eq!(
            (static_mode.brightness_min, static_mode.brightness_max),
            (0, 3)
        );

        // Spectrum Cycle: random colours only; speed 3 (slowest) ... 1.
        let spectrum = &modes[1];
        assert_eq!(spectrum.color_modes(), vec![ColorMode::Random]);
        assert_eq!((spectrum.speed_min, spectrum.speed_max), (3, 1));
        assert_eq!(spectrum.defaults.speed, 2);

        // Breathing: own colour or random, starting on the own colour.
        let breathing = &modes[2];
        assert_eq!(
            breathing.color_modes(),
            vec![ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);

        // Radar and Wave have left/right, Rainbow Wave too; Fireworks none.
        assert_eq!(
            modes[5].directions(),
            vec![Direction::Left, Direction::Right]
        );
        assert!(modes[6].directions().is_empty());
        assert_eq!(modes[9].defaults.color_mode, ColorMode::Random);

        let direct = &modes[12];
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert!(!direct.has_speed() && direct.has_brightness());
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn effect_with_colour_speed_brightness_and_direction() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 104];

        set_named(
            &mut device,
            "Radar",
            |choice| {
                choice.colors = Some(vec![Rgb::new(10, 20, 30)]);
                choice.speed = Some(1);
                choice.brightness = Some(2);
                choice.direction = Some(Direction::Right);
            },
            &colors,
        );

        let config = config_report(0x05, Rgb::new(10, 20, 30), 0, 2, 1, DIRECTION_CLOCKWISE);
        assert_eq!(device.sink.sent, config_sequence(config));
        // Slot of mode 5: 7 + 45.
        assert_eq!(config[6], 0x05);
        assert_eq!(config[52..59], [10, 20, 30, 0, 0, 1, 2]);
        assert!(config[7..52].iter().all(|&byte| byte == 0));

        // Left is counter-clockwise, and every mode starts on it.
        device.sink.sent.clear();
        set_named(&mut device, "Radar", |_| {}, &colors);
        let config = config_report(0x05, Rgb::BLACK, 0, 3, 2, DIRECTION_COUNTERCLOCKWISE);
        assert_eq!(device.sink.sent, config_sequence(config));
        assert_eq!(config[56], 1);
    }

    #[test]
    fn random_colours_and_per_led_colour_fallback() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 104];

        // Random: the random flag, and OpenRGB passes colors[0].
        set_named(
            &mut device,
            "Breathing",
            |choice| choice.color_mode = Some(ColorMode::Random),
            &colors,
        );
        let config = config_report(0x01, Rgb::new(5, 6, 7), 1, 3, 2, DIRECTION_COUNTERCLOCKWISE);
        assert_eq!(device.sink.sent, config_sequence(config));
        assert_eq!(config[16..23], [5, 6, 7, 1, 1, 2, 3]);

        // Spectrum Cycle is static mode 0 with the random flag.
        device.sink.sent.clear();
        set_named(&mut device, "Spectrum Cycle", |_| {}, &colors);
        let config = config_report(0x00, Rgb::new(5, 6, 7), 1, 3, 2, DIRECTION_COUNTERCLOCKWISE);
        assert_eq!(device.sink.sent, config_sequence(config));
        assert_eq!(config[7..14], [5, 6, 7, 1, 1, 2, 3]);
    }

    #[test]
    fn static_mode_uses_its_colour_and_no_speed() {
        let mut device = device();

        set_named(
            &mut device,
            "Static",
            |choice| choice.colors = Some(vec![Rgb::new(1, 2, 3)]),
            &[Rgb::WHITE; 104],
        );

        let config = config_report(0x00, Rgb::new(1, 2, 3), 0, 3, 0, DIRECTION_COUNTERCLOCKWISE);
        assert_eq!(device.sink.sent, config_sequence(config));
    }

    #[test]
    fn direct_mode_selects_custom_then_sends_colors() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 104];

        set_named(
            &mut device,
            "Direct",
            |choice| choice.brightness = Some(1),
            &colors,
        );

        let mut expected = config_sequence(config_report(
            9,
            colors[0],
            0,
            1,
            0,
            DIRECTION_COUNTERCLOCKWISE,
        ));
        expected.extend([
            Sent::Output(start_bytes()),
            Sent::Pause(5),
            Sent::Feature(custom_report(&colors).to_vec()),
            Sent::Pause(5),
            Sent::Output(end_bytes()),
            Sent::Pause(5),
        ]);
        assert_eq!(device.sink.sent, expected);
        assert!(device.custom_selected);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(5, 6, 7); 104];

        let mut fresh = device();
        fresh.set_colors(&colors).unwrap();
        let expected = std::mem::take(&mut fresh.sink.sent);

        let mut device = device();
        device.set_colors(&colors).unwrap();
        assert!(device.custom_selected);

        set_named(&mut device, "Wave", |_| {}, &colors);
        assert!(!device.custom_selected);

        device.sink.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.sink.sent.len(), 12);
        assert!(
            matches!(&device.sink.sent[2], Sent::Feature(data) if data.len() == 117 && data[6] == 9)
        );
        assert_eq!(device.sink.sent, expected);
    }

    #[test]
    fn bad_mode_requests_send_nothing() {
        let mut device = device();
        let settings = ModeSettings::default();

        assert!(device.set_mode(13, &settings, &[Rgb::BLACK; 104]).is_err());
        assert!(device.set_mode(0, &settings, &[Rgb::BLACK; 3]).is_err());
        assert!(device.sink.sent.is_empty());
    }

    fn start_bytes() -> Vec<u8> {
        frame_packet(false).to_vec()
    }

    fn end_bytes() -> Vec<u8> {
        frame_packet(true).to_vec()
    }

    #[test]
    fn unopenable_node_is_logged_not_fatal() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/nonexistent/hidraw99", 0x1229, 0xFF19, 0xFF19)],
            DmiInfo::default(),
            true,
        );

        assert!(AocKeyboardDriver.detect(&mut ctx).is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("cannot open")));
    }

    fn controller(mode: &str, colors: Vec<Rgb>, mode_colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw1".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: mode_colors,
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_profiles() {
        let nodes = vec![node("/dev/hidraw1", 0x1178, 0xFF19, 0xFF19)];
        let direct = vec![Rgb::new(1, 2, 3); 104];

        let config = import_with(&controller("Direct", direct.clone(), vec![]), &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors, direct);

        let red = Rgb::new(255, 0, 0);
        let config = import_with(&controller("Static", direct, vec![red]), &nodes).unwrap();
        assert_eq!(config.colors, vec![red; 104]);

        assert!(import_with(&controller("Direct", vec![Rgb::BLACK; 104], vec![]), &[]).is_none());
        assert!(import_with(&controller("Direct", vec![Rgb::BLACK; 3], vec![]), &nodes).is_none());
    }
}
