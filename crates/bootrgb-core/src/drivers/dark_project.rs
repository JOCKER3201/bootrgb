// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Dark Project KD3B V2 keyboard (full size, ANSI layout, 87 LEDs).
//!
//! Ported from OpenRGB release 1.1 `Controllers/DarkProject`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectDarkProjectKeyboardControllers`,
//! `DarkProjectKeyboardController::SetLedsDirect` with its `packet_map`, and
//! the LED list of `RGBController_DarkProjectKeyboard`. The keyboard is one
//! zone "Keyboard"; [`LED_NAMES`] has the key name of every LED in order.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IPU`: vendor 0x195D,
//! product 0x2061, USB interface 2, usage page 0xFFC2, usage 4. Detection
//! only opens the node; it writes nothing.
//!
//! The keyboard has one lighting mode, OpenRGB's "Direct" (per-LED colours,
//! no parameters; `DeviceUpdateMode` does nothing there, so `set_mode` sends
//! the colours like `set_colors`).
//!
//! `set_colors` sends OpenRGB's only mode, "Direct": two 256 byte output
//! reports (report id 0x08, header `08 07 00 <part> 00`). The first (part 0)
//! holds red at `5 + offset` and green at `107 + offset`, the second (part 1)
//! holds blue at `5 + offset`, where `offset` is the key's entry in
//! `PACKET_MAP`. The keyboard has no other mode and no save command.
//!
//! Device id: `hid:195d:2061:<serial or port path>`.

use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "dark_project";
const DEVICE_NAME: &str = "Dark Project KD3B V2";
const VENDOR: &str = "Dark Project";
const ZONE_NAME: &str = "Keyboard";

const VENDOR_ID: u16 = 0x195D;
const PRODUCT_ID: u16 = 0x2061;
const INTERFACE: u8 = 2;
const USAGE_PAGE: u16 = 0xFFC2;
const USAGE: u16 = 4;

/// `DARKPROJECTKEYBOARD_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0x01;

const PACKET_LEN: usize = 256;
const RED_BLUE_BYTE: usize = 5;
const GREEN_BYTE: usize = 107;
/// `DARKPROKECTKEYBOARD_TKL_KEYCOUNT`.
pub const LED_COUNT: usize = 87;

/// Key name of every LED, in LED order (OpenRGB `led_names`).
pub const LED_NAMES: [&str; LED_COUNT] = [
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

/// Position of every LED in the packet (OpenRGB `packet_map`).
const PACKET_MAP: [u8; LED_COUNT] = [
    // Esc, F1-F9
    5, 11, 17, 23, 29, 35, 41, 47, 53, 59, //
    // F10-F12, Prt, Slk, Pbk, `, 1, 2, 3
    65, 71, 77, 83, 89, 95, 0, 6, 12, 18, //
    // 4-0, -, =, Bsp
    24, 30, 36, 42, 48, 54, 60, 66, 72, 78, //
    // Ins, Hme, Pup, Tab, Q, W, E, R, T, Y
    84, 90, 96, 1, 7, 13, 19, 25, 31, 37, //
    // U, I, O, P, [, ], \, Del, End, Pdn
    43, 49, 55, 61, 67, 73, 79, 85, 91, 97, //
    // Cap, A, S, D, F, G, H, J, K, L
    2, 8, 14, 20, 26, 32, 38, 44, 50, 56, //
    // ;, ', Ent, LSh, Z, X, C, V, B, N
    62, 68, 80, 3, 15, 21, 27, 33, 39, 45, //
    // M, ",", ., /, RSh, Up, LCtl, LWin, LAlt, Spc
    51, 57, 63, 69, 81, 93, 4, 10, 16, 34, //
    // RAlt, RFn, Menu, RCtl, Left, Down, Right
    52, 58, 64, 76, 88, 94, 100,
];

/// The `RGBController_DarkProjectKeyboard` constructor: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DarkProjectDriver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// `DarkProjectKeyboardController::SetLedsDirect`: the red/green packet and
/// the blue packet.
fn direct_packets(colors: &[Rgb]) -> [[u8; PACKET_LEN]; 2] {
    let mut red_green = [0u8; PACKET_LEN];
    let mut blue = [0u8; PACKET_LEN];

    red_green[..5].copy_from_slice(&[0x08, 0x07, 0x00, 0x00, 0x00]);
    blue[..5].copy_from_slice(&[0x08, 0x07, 0x00, 0x01, 0x00]);

    for (color, &offset) in colors.iter().zip(PACKET_MAP.iter()) {
        let offset = usize::from(offset);

        red_green[RED_BLUE_BYTE + offset] = color.r;
        red_green[GREEN_BYTE + offset] = color.g;
        blue[RED_BLUE_BYTE + offset] = color.b;
    }

    [red_green, blue]
}

struct DarkProjectKeyboard {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for DarkProjectKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for packet in direct_packets(colors) {
            self.device.write(&packet).map_err(|err| {
                Error::io(format!("{}: sending the colours", self.info.name), err)
            })?;
        }

        Ok(())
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
                "{}: no mode {index}",
                self.info.name
            )));
        }

        self.set_colors(colors)
    }
}

/// `base` for the first device with that id, then `base#2`, `base#3`, ...
fn unique_id(base: String, used: &mut Vec<String>) -> String {
    let count = used.iter().filter(|id| **id == base).count();
    used.push(base.clone());

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

fn device_info(info: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, LED_COUNT)],
    }
}

/// The hidraw node a profile's `HID: /dev/hidrawN` location names, as it is
/// now.
fn resolve_node(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

struct DarkProjectDriver;

impl Driver for DarkProjectDriver {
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
        let mut used = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            match info.open() {
                Ok(device) => {
                    let id = unique_id(info.stable_id(), &mut used);

                    devices.push(Box::new(DarkProjectKeyboard {
                        info: device_info(info, id),
                        device,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {}: {err}", info.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let info = resolve_node(controller).filter(is_supported)?;
        let colors = controller.effective_colors();

        (colors.len() == LED_COUNT)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode};

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-1/input2".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_the_lighting_interface() {
        assert!(is_supported(&node(Some(2), 0xFFC2, 4)));
        assert!(!is_supported(&node(Some(1), 0xFFC2, 4)));
        assert!(!is_supported(&node(Some(2), 0xFFC2, 3)));
        assert!(!is_supported(&node(Some(2), 0xFFC1, 4)));
        assert!(!is_supported(&node(None, 0xFFC2, 4)));
    }

    #[test]
    fn the_packet_map_has_distinct_slots() {
        let distinct: HashSet<u8> = PACKET_MAP.iter().copied().collect();

        assert_eq!(distinct.len(), LED_COUNT);
        assert_eq!(PACKET_MAP.iter().copied().max(), Some(100));

        // OpenRGB's comment lists the unused indexes below 101
        for missing in [9, 22, 28, 40, 46, 70, 74, 75, 82, 86, 87, 92, 98, 99] {
            assert!(!distinct.contains(&missing), "{missing} is used");
        }

        // The green plane of the last slot still fits in the packet
        const { assert!(GREEN_BYTE + 100 < PACKET_LEN) };
    }

    #[test]
    fn led_names_are_distinct() {
        let names: HashSet<&str> = LED_NAMES.iter().copied().collect();

        assert_eq!(names.len(), LED_COUNT);
        assert_eq!(LED_NAMES[0], "Key: Escape");
        assert_eq!(LED_NAMES[LED_COUNT - 1], "Key: Right Arrow");
        assert_eq!(LED_NAMES[47], "Key: Delete");
    }

    #[test]
    fn direct_packets_split_the_channels() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(0x11, 0x22, 0x33); // Escape, offset 5
        colors[16] = Rgb::new(0x44, 0x55, 0x66); // Backtick, offset 0
        colors[86] = Rgb::new(0x77, 0x88, 0x99); // Right Arrow, offset 100
        let [red_green, blue] = direct_packets(&colors);

        assert_eq!(&red_green[..5], &[0x08, 0x07, 0x00, 0x00, 0x00]);
        assert_eq!(&blue[..5], &[0x08, 0x07, 0x00, 0x01, 0x00]);
        assert_eq!(red_green.len(), 256);

        assert_eq!(red_green[10], 0x11);
        assert_eq!(red_green[107 + 5], 0x22);
        assert_eq!(blue[10], 0x33);

        assert_eq!(red_green[5], 0x44);
        assert_eq!(red_green[107], 0x55);
        assert_eq!(blue[5], 0x66);

        assert_eq!(red_green[105], 0x77);
        assert_eq!(red_green[207], 0x88);
        assert_eq!(blue[105], 0x99);
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 1);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].has_speed() && !modes[0].has_brightness());
    }

    #[test]
    fn describes_the_device() {
        let info = node(Some(2), 0xFFC2, 4);
        let described = device_info(&info, info.stable_id());

        assert_eq!(described.id, "hid:195d:2061:usb-0000:0d:00.0-1");
        assert_eq!(described.name, "Dark Project KD3B V2");
        assert_eq!(described.vendor, "Dark Project");
        assert_eq!(described.zones, vec![ZoneInfo::fixed("Keyboard", 87)]);
    }

    #[test]
    fn numbers_duplicate_ids() {
        let mut used = Vec::new();

        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#2");
    }

    #[test]
    fn ignores_foreign_profiles() {
        let controller = OpenRgbController {
            vendor: "Other".into(),
            location: "HID: /dev/hidraw9".into(),
            colors: vec![Rgb::WHITE; LED_COUNT],
            ..OpenRgbController::default()
        };

        assert!(DarkProjectDriver.import_openrgb(&controller).is_none());
    }
}
