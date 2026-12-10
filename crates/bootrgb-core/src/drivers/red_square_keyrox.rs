// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Red Square Keyrox TKL keyboards (87 keys, per-key RGB) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/RedSquareKeyroxController`
//! (cafeed28, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` for "Red Square Keyrox TKL"
//! (0x1A2C:0x1511) and "Red Square Keyrox TKL V2" (0x1A2C:0x2511), both USB
//! interface 3, usage page 0xFF00, usage 2. The node is only opened;
//! nothing is sent during detection, so a dry run behaves like a normal run.
//!
//! # Writing
//!
//! `set_colors` is OpenRGB's "Custom" mode, the only per-key mode. Every
//! command is a 521-byte feature report (report id 0 followed by 520 data
//! bytes) followed by a 10 ms pause. On the first call of a device instance
//! the mode switch OpenRGB sends is replayed: data `[4]=0x01, [6]=0x04,
//! [8]=0x0C` ("set mode, custom"). Each call then sends the LED data
//! packet: `[4]=0xB0, [5]=0x01, [6]=0x07` and, for LED `i`, `R G B 0xFF` at
//! data offset `8 + 4 * position[i]` (the position table of the TKL
//! board, brightness 0xFF in the alpha slot).
//!
//! The mode command only selects the active effect. No save command exists
//! in OpenRGB's protocol for this keyboard and none is sent; whether the
//! keyboard remembers the selected mode itself is not known.
//!
//! # LED layout
//!
//! One zone, "Keyboard", with 87 LEDs in OpenRGB's matrix scan order (rows
//! top to bottom, left to right: Escape ... Right Arrow); [`led_names`]
//! lists the names.
//!
//! # Lighting modes
//!
//! [`Device::modes`] lists OpenRGB's 13 modes: Custom (value 0x0C, per-key
//! colours, brightness 0x00-0xFF stored in the alpha byte), Wave, Const,
//! Breathe, Heartrate, Point, Winnower, Stars, Spectrum, Plumflower, Shoot,
//! Ambilight Rotate and Ripple (values 0x00-0x0B, brightness 0x00-0x7F,
//! speed 0x00-0x04, initially the fastest). Every mode is OpenRGB's
//! `DeviceUpdateMode`: the mode command `[4]=0x01, [6]=0x04, [8]=value`
//! and, for the effects, `SetModeData`: `[4]=0x09, [6]=0x05, [7]=value,
//! [8]=brightness, [9]=0xFF`, the speed in `[10]` (+0x80 for Spectrum),
//! the colour in `[11..=13]` (or +0x80 on `[10]` for random colours) and
//! the direction added to `[10]` (`GetDirectionLRUD`: left 0x10, right
//! 0x00, up 0x20, down 0x30; `GetDirectionUD`: up 0xA0, down 0xB0). OpenRGB
//! never changes the direction of the up/down-only effects from its
//! initial value 0, which that function reads as up; they start on Up
//! here. Custom sends the per-key colours with the mode's brightness in
//! the alpha byte. After an effect the next `set_colors` selects custom
//! mode again. No save command is sent; no mode carries `AUTOMATIC_SAVE`.
//!
//! Skipped from OpenRGB: the matrix map. OpenRGB only knows the TKL variant
//! ("other Keyrox boards" are a TODO there), so only the TKL is matched.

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

const DRIVER_NAME: &str = "red_square_keyrox";
const VENDOR: &str = "Red Square";

/// `RED_SQUARE_VID`, `RED_SQUARE_KEYROX_TKL_PID`,
/// `RED_SQUARE_KEYROX_TKL_V2_PID` with the names OpenRGB registers.
const VENDOR_ID: u16 = 0x1A2C;
const VARIANTS: [(u16, &str); 2] = [
    (0x1511, "Red Square Keyrox TKL"),
    (0x2511, "Red Square Keyrox TKL V2"),
];
const INTERFACE: u8 = 3;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 2;

/// `PACKET_DATA_LENGTH`; the report adds the leading report id.
const PACKET_DATA_LENGTH: usize = 520;
/// `CUSTOM_MODE_VALUE`.
const MODE_CUSTOM: u8 = 0x0C;
/// Custom mode stores brightness in the alpha byte, 0x00-0xFF.
const CUSTOM_BRIGHTNESS: u8 = 0xFF;
/// `KEYROX_BRIGHTNESS_MAX` of the effects, `KEYROX_SPEED_MIN` and `_MAX`.
const EFFECT_BRIGHTNESS_MAX: u32 = 0x7F;
const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0x04;
/// `SPECTRUM_MODE_VALUE`.
const MODE_SPECTRUM: u8 = 0x07;

/// Names of the 87 keys, in matrix scan order (`keyrox_tkl.led_names`).
const LED_NAMES: [&str; 87] = [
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
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
];

/// Position of each LED in the data packet (`led_sequence_positions`).
const POSITIONS: [u8; 87] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31, 32, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 70, 51, 52, 53,
    58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 50, 75, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86,
    88, 89, 94, 95, 96, 98, 100, 101, 102, 103, 104, 105, 106,
];

/// The matrix of the TKL board (`keyrox_tkl.matrix_map`, `NA` = 0xFF),
/// kept to document that the scan order is the LED order.
#[cfg(test)]
const MATRIX: [[u8; 18]; 6] = {
    const NA: u8 = 0xFF;
    [
        [0, NA, 1, 2, 3, 4, 5, 6, 7, 8, NA, 9, 10, 11, 12, 13, 14, 15],
        [
            16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, NA, 30, 31, 32,
        ],
        [
            33, NA, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49,
        ],
        [
            50, NA, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, NA, 62, NA, NA, NA,
        ],
        [
            63, NA, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, NA, 74, NA, NA, 75, NA,
        ],
        [
            76, 77, 78, NA, NA, NA, 79, NA, NA, NA, 80, 81, NA, 82, 83, 84, 85, 86,
        ],
    ]
};

/// The names of the 87 LEDs, in colour order.
pub fn led_names() -> Vec<&'static str> {
    LED_NAMES.to_vec()
}

/// A command as OpenRGB's `Send` frames it: report id 0, then 520 bytes.
fn report(data: &[u8; PACKET_DATA_LENGTH]) -> [u8; PACKET_DATA_LENGTH + 1] {
    let mut report = [0u8; PACKET_DATA_LENGTH + 1];
    report[1..].copy_from_slice(data);
    report
}

/// `SetMode`: selects the active mode.
fn mode_data(value: u8) -> [u8; PACKET_DATA_LENGTH] {
    let mut data = [0u8; PACKET_DATA_LENGTH];
    data[4] = 0x01;
    data[6] = 0x04;
    data[8] = value;
    data
}

/// `GetDirectionLRUD`: the direction of the effects that run left, right,
/// up and down.
fn direction_lrud(direction: Direction) -> u8 {
    match direction {
        Direction::Left => 0x10,
        Direction::Right => 0x00,
        Direction::Up => 0x20,
        Direction::Down => 0x30,
        _ => 0x00,
    }
}

/// `GetDirectionUD`: the direction of the up/down-only effects.
fn direction_ud(direction: Direction) -> u8 {
    match direction {
        Direction::Down => 0xB0,
        _ => 0xA0,
    }
}

/// `SetModeData` for an effect (not Custom).
fn effect_data(mode: &ModeInfo, settings: &ModeSettings) -> [u8; PACKET_DATA_LENGTH] {
    let value = mode.value as u8;
    let mut data = [0u8; PACKET_DATA_LENGTH];
    data[4] = 0x09;
    data[6] = 0x05;
    data[7] = value;
    data[8] = settings.brightness as u8;
    data[9] = 0xFF;

    if mode.has_speed() {
        data[10] = settings.speed as u8;
        data[11] = 0xFF;

        if value == MODE_SPECTRUM {
            data[10] = data[10].wrapping_add(0x80);
        }
    }

    if mode.has_mode_colors() {
        if mode.has(ModeFlags::RANDOM_COLOR) && settings.color_mode == ColorMode::Random {
            data[10] = data[10].wrapping_add(0x80);
        } else if let Some(color) = settings.colors.first() {
            data[11] = color.r;
            data[12] = color.g;
            data[13] = color.b;
        }
    }

    let left_right = mode.has(ModeFlags::DIRECTION_LR);
    let up_down = mode.has(ModeFlags::DIRECTION_UD);

    if left_right && up_down {
        data[10] = data[10].wrapping_add(direction_lrud(settings.direction));
    } else if up_down {
        data[10] = data[10].wrapping_add(direction_ud(settings.direction));
    }

    data
}

/// One effect of `RGBController_RedSquareKeyrox`'s `keyrox_effects` table.
struct Effect {
    name: &'static str,
    value: u8,
    speed: bool,
    left_right: bool,
    up_down: bool,
    /// Colour of its own (mode-specific colour).
    color: bool,
    random: bool,
}

const fn effect(
    name: &'static str,
    value: u8,
    speed: bool,
    left_right: bool,
    up_down: bool,
    color: bool,
    random: bool,
) -> Effect {
    Effect {
        name,
        value,
        speed,
        left_right,
        up_down,
        color,
        random,
    }
}

/// The effects after Custom, in OpenRGB's order.
const EFFECTS: [Effect; 12] = [
    effect("Wave", 0x00, true, true, true, false, false),
    effect("Const", 0x01, false, false, false, true, false),
    effect("Breathe", 0x02, true, false, false, true, true),
    effect("Heartrate", 0x03, true, false, false, true, true),
    effect("Point", 0x04, true, false, false, true, true),
    effect("Winnower", 0x05, true, false, true, false, false),
    effect("Stars", 0x06, true, false, false, true, true),
    effect("Spectrum", MODE_SPECTRUM, true, false, false, false, false),
    effect("Plumflower", 0x08, true, false, false, true, true),
    effect("Shoot", 0x09, true, false, false, true, true),
    effect("Ambilight Rotate", 0x0A, true, false, true, false, false),
    effect("Ripple", 0x0B, true, false, false, true, true),
];

/// The mode list of `RGBController_RedSquareKeyrox`: Custom, then the
/// effects, every one with brightness.
fn keyrox_modes() -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Custom", u32::from(MODE_CUSTOM))
        .with_brightness(
            0,
            u32::from(CUSTOM_BRIGHTNESS),
            u32::from(CUSTOM_BRIGHTNESS),
        )
        .with_per_led_colors()];

    for effect in &EFFECTS {
        let mut mode = ModeInfo::new(effect.name, u32::from(effect.value)).with_brightness(
            0,
            EFFECT_BRIGHTNESS_MAX,
            EFFECT_BRIGHTNESS_MAX,
        );

        if effect.speed {
            mode = mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_MAX);
        }
        if effect.left_right && effect.up_down {
            mode = mode.with_directions(
                ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
                Direction::Left,
            );
        } else if effect.up_down {
            mode = mode.with_directions(ModeFlags::DIRECTION_UD, Direction::Up);
        }
        if effect.color {
            mode = mode.with_mode_colors(1, 1, &[Rgb::WHITE]);
        }
        if effect.random {
            mode = mode.with_random_colors();
        }

        modes.push(mode);
    }

    modes
}

/// `SetLEDsData` in custom mode; `brightness` goes into the alpha byte.
fn leds_data(colors: &[Rgb], brightness: u8) -> [u8; PACKET_DATA_LENGTH] {
    let mut data = [0u8; PACKET_DATA_LENGTH];
    data[4] = 0xB0;
    data[5] = 0x01;
    data[6] = 0x07;

    for (color, &position) in colors.iter().zip(POSITIONS.iter()) {
        let offset = 7 + usize::from(position) * 4;
        data[offset + 1] = color.r;
        data[offset + 2] = color.g;
        data[offset + 3] = color.b;
        data[offset + 4] = brightness;
    }

    data
}

/// Feature-report output, so the write sequences can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

struct KeyroxDevice<S: Sink> {
    info: DeviceInfo,
    sink: S,
    /// Custom mode has been selected by this instance.
    custom_selected: bool,
}

impl<S: Sink> KeyroxDevice<S> {
    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() == LED_NAMES.len() {
            Ok(())
        } else {
            Err(Error::config(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                LED_NAMES.len(),
                colors.len()
            )))
        }
    }

    /// OpenRGB `Send`: one feature report, then 10 ms.
    fn send(&mut self, data: &[u8; PACKET_DATA_LENGTH]) -> io::Result<()> {
        self.sink.send_feature(&report(data))?;
        self.sink.pause(Duration::from_millis(10));
        Ok(())
    }
}

impl<S: Sink + Send> Device for KeyroxDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.check_colors(colors)?;

        let context = format!("writing the colours of {}", self.info.name);

        if !self.custom_selected {
            self.send(&mode_data(MODE_CUSTOM))
                .map_err(|err| Error::io(context.clone(), err))?;
            self.custom_selected = true;
        }

        self.send(&leds_data(colors, CUSTOM_BRIGHTNESS))
            .map_err(|err| Error::io(context, err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        keyrox_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = keyrox_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        self.check_colors(colors)?;

        let context = format!("setting the mode of {}", self.info.name);

        if mode.value == u32::from(MODE_CUSTOM) {
            // `SetMode`, then the LED data (`SetModeData` does nothing for
            // custom mode).
            self.send(&mode_data(MODE_CUSTOM))
                .map_err(|err| Error::io(context.clone(), err))?;
            self.custom_selected = true;

            return self
                .send(&leds_data(colors, settings.brightness as u8))
                .map_err(|err| Error::io(context, err));
        }

        // The keyboard leaves custom mode, so the next `set_colors` has to
        // select it again.
        self.custom_selected = false;
        self.send(&mode_data(mode.value as u8))
            .map_err(|err| Error::io(context.clone(), err))?;
        self.send(&effect_data(&mode, settings))
            .map_err(|err| Error::io(context, err))
    }
}

/// The name OpenRGB registers for a matching node.
fn variant_name(info: &HidDeviceInfo) -> Option<&'static str> {
    if info.vendor_id != VENDOR_ID
        || info.interface_number != Some(INTERFACE)
        || !info.has_usage(USAGE_PAGE, USAGE)
    {
        return None;
    }

    VARIANTS
        .iter()
        .find(|&&(product_id, _)| product_id == info.product_id)
        .map(|&(_, name)| name)
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    variant_name(info).is_some()
}

fn device_info(id: String, name: &str, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_NAMES.len())],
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

struct RedSquareKeyroxDriver;

impl Driver for RedSquareKeyroxDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static str)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| variant_name(info).map(|name| (info.clone(), name)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (info, name) in &candidates {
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
            devices.push(Box::new(KeyroxDevice {
                info: device_info(id, name, info.location()),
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

/// Maps an OpenRGB "Red Square Keyrox TKL" controller to the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path.as_path() == path && is_supported(node))?;
    let name = variant_name(node)?;

    if controller.name != name {
        return None;
    }

    let colors = import_colors(controller)?;

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

/// The colour of every key as OpenRGB shows it: the stored per-LED colours
/// in Custom mode, the "Const" colour on every key in that mode.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Const" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_NAMES.len()]
        }
        _ => controller.effective_colors(),
    };

    (colors.len() == LED_NAMES.len()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RedSquareKeyroxDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(path: &str, product_id: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input3".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    enum Sent {
        Feature(Vec<u8>),
        Pause(u64),
    }

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Sent>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(Sent::Feature(data.to_vec()));
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.sent.push(Sent::Pause(duration.as_millis() as u64));
        }
    }

    fn device() -> KeyroxDevice<Recorder> {
        KeyroxDevice {
            info: device_info(
                "hid:1a2c:1511:x".into(),
                "Red Square Keyrox TKL",
                String::new(),
            ),
            sink: Recorder::default(),
            custom_selected: false,
        }
    }

    #[test]
    fn matches_both_variants_on_interface_3() {
        let tkl = node("/dev/hidraw2", 0x1511, 3, 0xFF00, 2);
        let v2 = node("/dev/hidraw2", 0x2511, 3, 0xFF00, 2);

        assert_eq!(variant_name(&tkl), Some("Red Square Keyrox TKL"));
        assert_eq!(variant_name(&v2), Some("Red Square Keyrox TKL V2"));
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x1511, 2, 0xFF00, 2)),
            None
        );
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x1511, 3, 0xFF00, 1)),
            None
        );
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x1511, 3, 0xFF01, 2)),
            None
        );
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x3511, 3, 0xFF00, 2)),
            None
        );
    }

    #[test]
    fn scan_order_is_the_led_order() {
        let mut next = 0u8;

        for row in MATRIX {
            for key in row {
                if key != 0xFF {
                    assert_eq!(key, next);
                    next += 1;
                }
            }
        }

        assert_eq!(usize::from(next), LED_NAMES.len());
        assert_eq!(POSITIONS.len(), LED_NAMES.len());

        // Every position once, inside the packet.
        let mut positions = POSITIONS.to_vec();
        positions.sort_unstable();
        positions.dedup();
        assert_eq!(positions.len(), 87);
        assert!(positions
            .iter()
            .all(|&p| 8 + usize::from(p) * 4 + 3 < PACKET_DATA_LENGTH));

        let names = led_names();
        assert_eq!(names[0], "Key: Escape");
        assert_eq!(names[16], "Key: `");
        assert_eq!(names[46], "Key: \\ (ANSI)");
        assert_eq!(names[86], "Key: Right Arrow");
        let mut unique = names.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), 87);
    }

    #[test]
    fn mode_and_led_packets() {
        let framed = report(&mode_data(MODE_CUSTOM));

        assert_eq!(framed.len(), 521);
        assert_eq!(framed[0], 0);
        assert_eq!(framed[5], 0x01);
        assert_eq!(framed[7], 0x04);
        assert_eq!(framed[9], 0x0C);
        assert_eq!(framed.iter().filter(|&&byte| byte != 0).count(), 3);

        let mut colors = vec![Rgb::BLACK; 87];
        colors[0] = Rgb::new(1, 2, 3); // Escape, position 0
        colors[46] = Rgb::new(4, 5, 6); // backslash, position 70
        colors[86] = Rgb::new(7, 8, 9); // Right Arrow, position 106
        let data = leds_data(&colors, CUSTOM_BRIGHTNESS);

        assert_eq!(data[4..7], [0xB0, 0x01, 0x07]);
        assert_eq!(data[8..12], [1, 2, 3, 0xFF]);
        assert_eq!(data[8 + 70 * 4..12 + 70 * 4], [4, 5, 6, 0xFF]);
        assert_eq!(data[8 + 106 * 4..12 + 106 * 4], [7, 8, 9, 0xFF]);
        // A LED that is off still carries full brightness.
        assert_eq!(data[8 + 4..12 + 4], [0, 0, 0, 0xFF]);
        // Positions without a key stay zero (position 33 is unused).
        assert!(data[8 + 33 * 4..12 + 33 * 4].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn first_write_selects_custom_mode() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 87];

        device.set_colors(&colors).unwrap();
        assert_eq!(
            device.sink.sent,
            vec![
                Sent::Feature(report(&mode_data(MODE_CUSTOM)).to_vec()),
                Sent::Pause(10),
                Sent::Feature(report(&leds_data(&colors, CUSTOM_BRIGHTNESS)).to_vec()),
                Sent::Pause(10),
            ]
        );

        device.sink.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.sink.sent.len(), 2);

        assert!(device.set_colors(&colors[..5]).is_err());
    }

    /// Sets the named mode with the initial settings plus the changes
    /// `tweak` makes and returns the data bytes (without the report id) of
    /// every report sent.
    fn send_mode(
        device: &mut KeyroxDevice<Recorder>,
        name: &str,
        tweak: impl FnOnce(&mut ModeChoice),
    ) -> Vec<Vec<u8>> {
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let mut choice = ModeChoice::new(name);
        tweak(&mut choice);

        device.sink.sent.clear();
        device
            .set_mode(
                index,
                &modes[index].settings(&choice),
                &[Rgb::new(5, 6, 7); 87],
            )
            .unwrap();

        device
            .sink
            .sent
            .iter()
            .filter_map(|sent| match sent {
                Sent::Feature(report) => {
                    assert_eq!(report.len(), 521);
                    assert_eq!(report[0], 0);
                    Some(report[1..].to_vec())
                }
                Sent::Pause(ms) => {
                    assert_eq!(*ms, 10);
                    None
                }
            })
            .collect()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = keyrox_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(device().modes(), modes);
        assert_eq!(modes.len(), 13);

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Wave",
                "Const",
                "Breathe",
                "Heartrate",
                "Point",
                "Winnower",
                "Stars",
                "Spectrum",
                "Plumflower",
                "Shoot",
                "Ambilight Rotate",
                "Ripple"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0x0C, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);

        let custom = &modes[0];
        assert_eq!(
            custom.flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!((custom.brightness_min, custom.brightness_max), (0, 0xFF));
        assert_eq!(custom.defaults.brightness, 0xFF);
        assert_eq!(custom.defaults.color_mode, ColorMode::PerLed);

        let wave = &modes[1];
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (0, 4, 4)
        );
        assert_eq!((wave.brightness_min, wave.brightness_max), (0, 0x7F));
        assert_eq!(wave.defaults.brightness, 0x7F);
        assert_eq!(
            wave.directions(),
            vec![
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(wave.defaults.color_mode, ColorMode::None);

        let constant = &modes[2];
        assert!(!constant.has_speed());
        assert_eq!(constant.defaults.colors, vec![Rgb::WHITE]);
        assert_eq!(constant.color_modes(), vec![ColorMode::ModeSpecific]);

        let breathe = &modes[3];
        assert_eq!(
            breathe.color_modes(),
            vec![ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(breathe.defaults.color_mode, ColorMode::ModeSpecific);

        assert_eq!(modes[6].directions(), vec![Direction::Up, Direction::Down]);
        assert_eq!(modes[11].directions(), vec![Direction::Up, Direction::Down]);
        assert!(modes[8].directions().is_empty());
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn custom_mode_selects_custom_and_sends_leds_with_brightness() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 87];

        let reports = send_mode(&mut device, "Custom", |choice| {
            choice.brightness = Some(0x40)
        });

        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0], mode_data(MODE_CUSTOM).to_vec());
        assert_eq!(reports[1], leds_data(&colors, 0x40).to_vec());
        assert_eq!(reports[1][8..12], [5, 6, 7, 0x40]);
        assert!(device.custom_selected);

        // The default brightness is what `set_colors` uses.
        let reports = send_mode(&mut device, "Custom", |_| {});
        assert_eq!(reports[1], leds_data(&colors, CUSTOM_BRIGHTNESS).to_vec());
    }

    #[test]
    fn effect_with_speed_brightness_and_colour() {
        let mut device = device();

        let reports = send_mode(&mut device, "Breathe", |choice| {
            choice.speed = Some(2);
            choice.brightness = Some(0x30);
            choice.colors = Some(vec![Rgb::new(9, 8, 7)]);
        });

        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0], mode_data(0x02).to_vec());
        let data = &reports[1];
        assert_eq!(
            data[4..14],
            [0x09, 0x00, 0x05, 0x02, 0x30, 0xFF, 2, 9, 8, 7]
        );
        assert!(data[14..].iter().all(|&byte| byte == 0));
        assert!(!device.custom_selected);
    }

    #[test]
    fn random_colours_add_0x80_to_the_speed_byte() {
        let mut device = device();

        let reports = send_mode(&mut device, "Stars", |choice| {
            choice.color_mode = Some(ColorMode::Random);
            choice.speed = Some(3);
        });

        // The colour bytes stay at their 0xFF/0x00 defaults.
        assert_eq!(
            reports[1][4..14],
            [0x09, 0x00, 0x05, 0x06, 0x7F, 0xFF, 0x83, 0xFF, 0x00, 0x00]
        );
    }

    #[test]
    fn spectrum_adds_0x80_and_const_has_no_speed() {
        let mut device = device();

        let reports = send_mode(&mut device, "Spectrum", |choice| choice.speed = Some(1));
        assert_eq!(
            reports[1][4..13],
            [0x09, 0x00, 0x05, 0x07, 0x7F, 0xFF, 0x81, 0xFF, 0x00]
        );

        let reports = send_mode(&mut device, "Const", |choice| {
            choice.colors = Some(vec![Rgb::new(1, 2, 3)]);
            choice.brightness = Some(0x10);
        });
        assert_eq!(reports[0], mode_data(0x01).to_vec());
        // No speed: byte 10 stays zero and the colour starts at byte 11.
        assert_eq!(
            reports[1][4..14],
            [0x09, 0x00, 0x05, 0x01, 0x10, 0xFF, 0x00, 1, 2, 3]
        );
    }

    #[test]
    fn directions_follow_the_two_openrgb_helpers() {
        let mut device = device();

        // Wave offers left, right, up, down (GetDirectionLRUD).
        for (direction, added) in [
            (Direction::Left, 0x10u8),
            (Direction::Right, 0x00),
            (Direction::Up, 0x20),
            (Direction::Down, 0x30),
        ] {
            let reports = send_mode(&mut device, "Wave", |choice| {
                choice.direction = Some(direction);
                choice.speed = Some(1);
            });
            assert_eq!(reports[1][4 + 6], 1 + added, "{direction}");
        }

        // Initial direction: left.
        let reports = send_mode(&mut device, "Wave", |_| {});
        assert_eq!(reports[1][4 + 6], 4 + 0x10);

        // Winnower is up/down only (GetDirectionUD), initially up.
        let reports = send_mode(&mut device, "Winnower", |_| {});
        assert_eq!(reports[1][4 + 6], 4 + 0xA0);
        let reports = send_mode(&mut device, "Winnower", |choice| {
            choice.direction = Some(Direction::Down);
        });
        assert_eq!(reports[1][4 + 6], 4 + 0xB0);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(5, 6, 7); 87];

        let mut fresh = device();
        fresh.set_colors(&colors).unwrap();
        let expected = std::mem::take(&mut fresh.sink.sent);

        let mut device = device();
        device.set_colors(&colors).unwrap();
        send_mode(&mut device, "Ripple", |_| {});
        assert!(!device.custom_selected);

        device.sink.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.sink.sent.len(), 4);
        assert!(matches!(&device.sink.sent[0], Sent::Feature(data) if data[9] == 0x0C));
        // The same traffic as the first call on a freshly detected device
        assert_eq!(device.sink.sent, expected);
    }

    #[test]
    fn bad_mode_requests_send_nothing() {
        let mut device = device();
        let settings = ModeSettings::default();

        assert!(device.set_mode(13, &settings, &[Rgb::BLACK; 87]).is_err());
        assert!(device.set_mode(0, &settings, &[Rgb::BLACK; 3]).is_err());
        assert!(device.sink.sent.is_empty());
    }

    #[test]
    fn unopenable_node_is_logged_not_fatal() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/nonexistent/hidraw99", 0x2511, 3, 0xFF00, 2)],
            DmiInfo::default(),
            true,
        );

        assert!(RedSquareKeyroxDriver.detect(&mut ctx).is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("cannot open")));
    }

    fn controller(
        name: &str,
        mode: &str,
        colors: Vec<Rgb>,
        mode_colors: Vec<Rgb>,
    ) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw2".to_string(),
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
    fn imports_profiles_for_the_matching_variant() {
        let nodes = vec![node("/dev/hidraw2", 0x2511, 3, 0xFF00, 2)];
        let custom = vec![Rgb::new(1, 2, 3); 87];
        let v2 = "Red Square Keyrox TKL V2";

        let config =
            import_with(&controller(v2, "Custom", custom.clone(), vec![]), &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.name, v2);
        assert_eq!(config.colors, custom);

        let white = Rgb::WHITE;
        let config = import_with(
            &controller(v2, "Const", custom.clone(), vec![white]),
            &nodes,
        )
        .unwrap();
        assert_eq!(config.colors, vec![white; 87]);

        // The name must be the one of the variant the node is.
        assert!(import_with(
            &controller("Red Square Keyrox TKL", "Custom", custom, vec![]),
            &nodes
        )
        .is_none());
        assert!(import_with(
            &controller(v2, "Custom", vec![Rgb::BLACK; 3], vec![]),
            &nodes
        )
        .is_none());
    }
}
