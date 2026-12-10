// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA Z15 and Z20 keyboards.
//!
//! Ported from OpenRGB 1.1 `EVGAKeyboardController` (Chris M (Dr_No)).
//!
//! # Detection
//!
//! Nodes of vendor 0x3842 with product 0x260E or 0x2608 ("EVGA Z15
//! Keyboard") or 0x260A or 0x2610 ("EVGA Z20 Keyboard"), USB interface 1,
//! usage page 0x0008 usage 0x4B. The node is only opened; no report is sent
//! or read during detection, like OpenRGB's detector.
//!
//! # Zones and LEDs
//!
//! One zone `Keyboard` with the 108 keys of a full size board (OpenRGB's
//! 6 x 21 matrix, here a plain list). The Z20 adds `Right Side LEDs` (9),
//! `Left Side LEDs` (9) and `Macro Keys` (6: the feature button and macro
//! keys 1 to 5). [`KEYBOARD_LED_NAMES`] holds the OpenRGB LED name of every
//! colour index.
//!
//! # Direct mode
//!
//! OpenRGB's "Direct" mode is one 792 byte feature report with report id 6:
//! `06 EA 02 01`, the checksum at byte 7 (0 minus the sum of bytes 8 to
//! 791), and from byte 8 four bytes per key slot `<brightness 0xFF> <R> <G>
//! <B>`. The slot of colour index `i` is `SLOT_OF_LED[i]`. No mode packet
//! is needed to enter it.
//!
//! # Differences from OpenRGB
//!
//! - OpenRGB's constructor sends two "sleep time" reports (feature 0x1B and
//!   0x03 with minutes = 0, which disables the lighting sleep timer). They
//!   are not part of detection here; they go out once before the first
//!   `set_colors` of a device, so listing or a dry run never writes.
//! - The hardware effect modes (static, breathing, flashing, spiral,
//!   rainbow wave, star shining, typing and reactive) and OpenRGB's
//!   "save mode" report (`04 EA 02 12`) are not ported: the library only
//!   shows colours and never saves.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{
    detect_hid, find_registration, import_config, resolve_import, Registration, Transport, VENDOR,
};

pub const DRIVER_NAME: &str = "evga_usb_keyboard";

pub const Z15_ISO_PID: u16 = 0x260E;
pub const Z15_ANSI_PID: u16 = 0x2608;
pub const Z20_ANSI_PID: u16 = 0x260A;
pub const Z20_UK_PID: u16 = 0x2610;

/// The four `REGISTER_HID_DETECTOR_IPU` entries.
pub const REGISTRATIONS: [Registration; 4] = [
    Registration {
        name: "EVGA Z15 Keyboard",
        product_id: Z15_ISO_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
    Registration {
        name: "EVGA Z15 Keyboard",
        product_id: Z15_ANSI_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
    Registration {
        name: "EVGA Z20 Keyboard",
        product_id: Z20_ANSI_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
    Registration {
        name: "EVGA Z20 Keyboard",
        product_id: Z20_UK_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
];

/// Keys of a full size board (`EVGA_KEYBOARD_FULL_SIZE_KEYCOUNT`).
pub const FULL_SIZE_KEYS: usize = 108;
/// LEDs the Z20 adds (`EVGA_KEYBOARD_Z20_EXTRA_KEYS`).
pub const Z20_EXTRA_KEYS: usize = 24;
/// Total LEDs of a Z20.
pub const Z20_LEDS: usize = FULL_SIZE_KEYS + Z20_EXTRA_KEYS;

/// Report ids and sizes (`EVGA_KEYBOARD_CONTROLLER_ID_N_SIZE`).
const ID_6_SIZE: usize = 792;
const ID_7_SIZE: usize = 136;
const BRIGHTNESS_MAX: u8 = 0xFF;
const CRC_BYTE: usize = 7;
const PAYLOAD_BYTE: usize = 8;

/// The Z20 extra zones: name and LED count.
pub const Z20_EXTRA_ZONES: [(&str, usize); 3] = [
    ("Right Side LEDs", 9),
    ("Left Side LEDs", 9),
    ("Macro Keys", 6),
];

/// OpenRGB's `led_names`, the name of every colour index: 108 keys, then
/// the Z20 side LEDs and macro keys.
pub const KEYBOARD_LED_NAMES: [&str; Z20_LEDS] = [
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
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
    "Key: Number Pad +",
    "Key: Number Pad Enter",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: Media Previous",
    "Key: Media Play/Pause",
    "Key: Media Next",
    "Key: Media Mute",
    "Key: Right LED 1",
    "Key: Right LED 2",
    "Key: Right LED 3",
    "Key: Right LED 4",
    "Key: Right LED 5",
    "Key: Right LED 6",
    "Key: Right LED 7",
    "Key: Right LED 8",
    "Key: Right LED 9",
    "Key: Left LED 1",
    "Key: Left LED 2",
    "Key: Left LED 3",
    "Key: Left LED 4",
    "Key: Left LED 5",
    "Key: Left LED 6",
    "Key: Left LED 7",
    "Key: Left LED 8",
    "Key: Left LED 9",
    "Key: Feature Button",
    "Key: Macro 1",
    "Key: Macro 2",
    "Key: Macro 3",
    "Key: Macro 4",
    "Key: Macro 5",
];

/// OpenRGB `packet_map`: the key slot in the direct packet of every colour
/// index.
pub const SLOT_OF_LED: [u8; Z20_LEDS] = [
    // 0: Esc F1-F9
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, //
    // 10: F10-F12 Prt Scr Pause, ` 1 2 3
    11, 12, 13, 14, 15, 16, 22, 23, 24, 25, //
    // 20: 4-0 - = Bksp
    26, 27, 28, 29, 30, 31, 32, 33, 34, 35, //
    // 30: Ins Home PgUp Tab Q-Y
    36, 37, 38, 44, 45, 46, 47, 48, 49, 50, //
    // 40: U I O P [ ] \ Del End PgDn
    51, 52, 53, 54, 55, 56, 57, 58, 59, 60, //
    // 50: Caps A-L
    66, 67, 68, 69, 70, 71, 72, 73, 74, 75, //
    // 60: ; ' Enter LShift Z-N
    76, 77, 78, 83, 84, 85, 86, 87, 88, 89, //
    // 70: M , . / RShift Up LCtrl LWin LAlt Space
    90, 91, 92, 93, 94, 96, 103, 104, 105, 106, //
    // 80: RAlt RFn Menu RCtrl Left Down Right NumLk Num/ Num*
    107, 108, 109, 110, 111, 112, 113, 39, 40, 41, //
    // 90: Num- Num+ NumEnter Num1-7
    42, 64, 101, 98, 99, 100, 79, 80, 81, 61, //
    // 100: Num8 Num9 Num0 Num. Prev Play Next Mute, right LEDs 1-2
    62, 63, 114, 115, 18, 19, 20, 118, 176, 177, //
    // 110: right LEDs 3-9, left LEDs 1-3
    178, 179, 180, 181, 182, 183, 184, 160, 161, 162, //
    // 120: left LEDs 4-9, feature button, macro 1-3
    163, 164, 165, 166, 167, 168, 0, 21, 43, 65, //
    // 130: macro 4-5
    82, 102,
];

/// Number of LEDs of the keyboard with this product id.
pub fn led_count(product_id: u16) -> usize {
    if is_z20(product_id) {
        Z20_LEDS
    } else {
        FULL_SIZE_KEYS
    }
}

pub fn is_z20(product_id: u16) -> bool {
    matches!(product_id, Z20_ANSI_PID | Z20_UK_PID)
}

/// The zones of the keyboard with this product id.
pub fn zones(product_id: u16) -> Vec<ZoneInfo> {
    let mut zones = vec![ZoneInfo::fixed("Keyboard", FULL_SIZE_KEYS)];

    if is_z20(product_id) {
        zones.extend(
            Z20_EXTRA_ZONES
                .iter()
                .map(|&(name, leds)| ZoneInfo::fixed(name, leds)),
        );
    }

    zones
}

/// OpenRGB `GetChecksum`: 0 minus the sum of the bytes.
pub fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |sum, &byte| sum.wrapping_sub(byte))
}

/// The Direct mode report (`SetLedsDirect`) for `colors`, one per LED.
pub fn direct_packet(colors: &[Rgb]) -> Result<Vec<u8>, Error> {
    if colors.len() > Z20_LEDS {
        return Err(Error::config(format!(
            "an EVGA keyboard has at most {Z20_LEDS} LEDs, got {} colours",
            colors.len()
        )));
    }

    let mut buffer = vec![0u8; ID_6_SIZE];
    buffer[..4].copy_from_slice(&[0x06, 0xEA, 0x02, 0x01]);

    for (color, &slot) in colors.iter().zip(SLOT_OF_LED.iter()) {
        let offset = PAYLOAD_BYTE + usize::from(slot) * 4;

        buffer[offset] = BRIGHTNESS_MAX;
        buffer[offset + 1] = color.r;
        buffer[offset + 2] = color.g;
        buffer[offset + 3] = color.b;
    }

    buffer[CRC_BYTE] = checksum(&buffer[PAYLOAD_BYTE..]);
    Ok(buffer)
}

/// The two reports of `SetSleepTime()` with the timer disabled (0 minutes).
pub fn sleep_time_packets() -> [Vec<u8>; 2] {
    let mut first = vec![0u8; ID_7_SIZE];
    first[..9].copy_from_slice(&[0x07, 0xEA, 0x02, 0x1B, 0x00, 0x00, 0x00, 0xFE, 0x02]);

    // Zone byte 0 and sleep time 0 (little endian in bytes 9 to 11)
    let mut second = vec![0u8; ID_7_SIZE];
    second[..4].copy_from_slice(&[0x07, 0xEA, 0x02, 0x03]);
    second[CRC_BYTE] = checksum(&second[PAYLOAD_BYTE..]);

    [first, second]
}

pub struct KeyboardDevice<T: Transport> {
    info: DeviceInfo,
    transport: T,
    sleep_disabled: bool,
}

impl<T: Transport> KeyboardDevice<T> {
    pub fn new(info: DeviceInfo, transport: T) -> KeyboardDevice<T> {
        KeyboardDevice {
            info,
            transport,
            sleep_disabled: false,
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn send(&mut self, data: &[u8]) -> Result<(), Error> {
        self.transport
            .send_feature(data)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }
}

impl<T: Transport> Device for KeyboardDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let packet = direct_packet(colors)?;

        if !self.sleep_disabled {
            for report in sleep_time_packets() {
                self.send(&report)?;
            }

            self.sleep_disabled = true;
        }

        self.send(&packet)
    }
}

pub fn is_supported(info: &HidDeviceInfo) -> bool {
    find_registration(&REGISTRATIONS, info).is_some()
}

pub struct KeyboardDriver;

impl KeyboardDriver {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let registration = find_registration(&REGISTRATIONS, info)?;
        let path = info.path.display().to_string();

        let transport = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("{path}: cannot open: {err}"));
                return None;
            }
        };

        ctx.log(format!(
            "{path}: {} (product 0x{:04x})",
            registration.name, info.product_id
        ));

        let device_info = DeviceInfo {
            id,
            name: registration.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: info.location(),
            driver: DRIVER_NAME.to_string(),
            zones: zones(info.product_id),
        };

        Some(Box::new(KeyboardDevice::new(device_info, transport)))
    }
}

impl Driver for KeyboardDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_hid(ctx, is_supported, |ctx, info, id| self.probe(ctx, info, id))
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let info = resolve_import(controller, is_supported)?;
        import_config(&info, controller, import_colors(controller))
    }
}

/// Direct mode shows the per-LED colours; Static mode its one mode colour
/// on every LED; the other hardware effects have no static equivalent, so
/// their stored per-LED colours stand in.
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let leds: usize = controller.zones.iter().map(|zone| zone.leds_count).sum();
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; leds]
        }
        _ => controller.effective_colors(),
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::Recorder;
    use super::*;
    use crate::hid::HidUsage;
    use crate::openrgb::OpenRgbMode;
    use std::collections::HashSet;
    use std::path::PathBuf;

    fn device(pid: u16) -> KeyboardDevice<Recorder> {
        let info = DeviceInfo {
            id: "hid:3842:260a:test".into(),
            name: "EVGA Z20 Keyboard".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Keyboard,
            location: "HID: /dev/hidraw1".into(),
            driver: DRIVER_NAME.into(),
            zones: zones(pid),
        };
        KeyboardDevice::new(info, Recorder::default())
    }

    #[test]
    fn tables_are_consistent() {
        assert_eq!(KEYBOARD_LED_NAMES.len(), 132);
        assert_eq!(SLOT_OF_LED.len(), 132);

        // Every LED has its own slot and the slot fits the report
        let slots: HashSet<u8> = SLOT_OF_LED.iter().copied().collect();
        assert_eq!(slots.len(), SLOT_OF_LED.len());
        assert!(SLOT_OF_LED
            .iter()
            .all(|&slot| PAYLOAD_BYTE + usize::from(slot) * 4 + 3 < ID_6_SIZE));

        let names: HashSet<&str> = KEYBOARD_LED_NAMES.iter().copied().collect();
        assert_eq!(names.len(), KEYBOARD_LED_NAMES.len());
        assert_eq!(KEYBOARD_LED_NAMES[0], "Key: Escape");
        assert_eq!(KEYBOARD_LED_NAMES[46], "Key: \\ (ANSI)");
        assert_eq!(KEYBOARD_LED_NAMES[107], "Key: Media Mute");
        assert_eq!(KEYBOARD_LED_NAMES[126], "Key: Feature Button");
        assert_eq!(KEYBOARD_LED_NAMES[131], "Key: Macro 5");
        assert_eq!(SLOT_OF_LED[126], 0);
        assert_eq!(SLOT_OF_LED[131], 102);
    }

    #[test]
    fn zones_by_model() {
        let z15 = zones(Z15_ANSI_PID);
        assert_eq!(z15.len(), 1);
        assert_eq!(z15[0].led_count, 108);

        let z20 = zones(Z20_UK_PID);
        let counts: Vec<usize> = z20.iter().map(|zone| zone.led_count).collect();
        assert_eq!(counts, [108, 9, 9, 6]);
        assert_eq!(z20[3].name, "Macro Keys");
        assert_eq!(led_count(Z20_ANSI_PID), 132);
        assert_eq!(led_count(Z15_ISO_PID), 108);
    }

    #[test]
    fn direct_packet_layout() {
        let mut colors = vec![Rgb::BLACK; 108];
        colors[0] = Rgb::new(255, 0, 0); // Escape, slot 1
        colors[107] = Rgb::new(1, 2, 3); // Mute, slot 118

        let packet = direct_packet(&colors).unwrap();

        assert_eq!(packet.len(), 792);
        assert_eq!(&packet[..4], &[0x06, 0xEA, 0x02, 0x01]);
        assert_eq!(&packet[12..16], &[0xFF, 255, 0, 0]);
        assert_eq!(&packet[8 + 118 * 4..8 + 118 * 4 + 4], &[0xFF, 1, 2, 3]);
        // Slot 0 belongs to the Z20 feature button only
        assert_eq!(&packet[8..12], &[0, 0, 0, 0]);
        // The sum of everything after the checksum plus the checksum is 0
        let sum: u32 = packet[8..].iter().map(|&b| u32::from(b)).sum();
        assert_eq!((sum + u32::from(packet[7])) % 256, 0);
    }

    #[test]
    fn checksum_matches_openrgb() {
        assert_eq!(checksum(&[]), 0);
        assert_eq!(checksum(&[0xFF, 0xFF]), 2);
        assert_eq!(checksum(&[1]), 255);
    }

    #[test]
    fn too_many_colors_are_refused() {
        assert!(direct_packet(&vec![Rgb::WHITE; 133]).is_err());
    }

    #[test]
    fn sleep_packets() {
        let [first, second] = sleep_time_packets();

        assert_eq!(first.len(), 136);
        assert_eq!(&first[..9], &[0x07, 0xEA, 0x02, 0x1B, 0, 0, 0, 0xFE, 0x02]);
        assert_eq!(&second[..4], &[0x07, 0xEA, 0x02, 0x03]);
        assert!(second[4..].iter().all(|&b| b == 0));
    }

    #[test]
    fn sleep_timer_is_disabled_once_before_the_first_write() {
        let mut keyboard = device(Z20_ANSI_PID);
        let colors = vec![Rgb::new(9, 8, 7); 132];

        keyboard.set_colors(&colors).unwrap();
        keyboard.set_colors(&colors).unwrap();

        let sent = &keyboard.transport().sent;
        assert_eq!(sent.len(), 4);
        assert_eq!(sent[0][3], 0x1B);
        assert_eq!(sent[1][3], 0x03);
        assert_eq!(sent[2][..4], [0x06, 0xEA, 0x02, 0x01]);
        assert_eq!(sent[3][..4], [0x06, 0xEA, 0x02, 0x01]);
    }

    #[test]
    fn wrong_color_count_is_refused() {
        let mut keyboard = device(Z20_ANSI_PID);
        assert!(keyboard.set_colors(&vec![Rgb::WHITE; 108]).is_err());
        assert!(keyboard.transport().sent.is_empty());
    }

    #[test]
    fn send_errors_are_reported() {
        let mut keyboard = device(Z20_ANSI_PID);
        keyboard.transport.fail_sends = true;
        assert!(keyboard.set_colors(&vec![Rgb::WHITE; 132]).is_err());
    }

    fn node(pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: crate::hid::BUS_USB,
            vendor_id: super::super::EVGA_VID,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn detector_matches_the_four_registrations() {
        for pid in [0x260E, 0x2608, 0x260A, 0x2610] {
            assert!(is_supported(&node(pid, 1, 0x08, 0x4B)));
            assert!(!is_supported(&node(pid, 0, 0x08, 0x4B)));
            assert!(!is_supported(&node(pid, 1, 0xFF00, 1)));
        }

        assert!(!is_supported(&node(0x2422, 1, 0x08, 0x4B)));
        assert_eq!(REGISTRATIONS.len(), 4);
    }

    #[test]
    fn imports_static_mode_as_one_colour() {
        let controller = OpenRgbController {
            name: "EVGA Z20 Keyboard".into(),
            vendor: "EVGA".into(),
            zones: vec![crate::openrgb::OpenRgbZone {
                name: "Keyboard".into(),
                leds_count: 3,
                leds_min: 3,
                leds_max: 3,
            }],
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Direct".into(),
                    colors: vec![],
                },
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![Rgb::new(1, 2, 3)],
                },
            ],
            colors: vec![Rgb::BLACK; 3],
            ..OpenRgbController::default()
        };

        assert_eq!(import_colors(&controller), vec![Rgb::new(1, 2, 3); 3]);
    }
}
