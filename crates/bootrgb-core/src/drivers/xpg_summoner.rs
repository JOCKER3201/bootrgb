// SPDX-License-Identifier: GPL-2.0-or-later
//
//! XPG Summoner gaming keyboard (per-key RGB over hidraw).
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/XPGSummonerKeyboardController` (Erick Granados).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` for `125f:9418`, USB interface 2,
//! usage page 0xFF01, usage 0x0001. The node is only opened. OpenRGB sends
//! its initialisation report (`07 EA 00 ...`, 265 bytes) from the
//! controller's constructor; here it goes out with the first
//! [`Device::set_colors`], so detection (and `bootrgb list`) stays
//! read-only.
//!
//! # Protocol (OpenRGB "Direct" mode, value 0x01, the only mode)
//!
//! All reports are 265 bytes with report id 0x07, followed by a 2 ms pause.
//!
//! 1. Once: `07 EA 00 00 ...` (initialise).
//! 2. A frame of 126 LED slots x 4 bytes (`64 R G B`; 0x64 is the fixed
//!    brightness OpenRGB uses) is sent as two packets,
//!    `07 A3 08 00 <n> 00 <256 data bytes>`, n = 0 for bytes 0..256 and 1
//!    for bytes 256..504 (the rest of the packet is zero).
//!
//! The 104 keys are the zone's LEDs in the order of OpenRGB's logical
//! matrix (row-major, skipping empty cells); each key's slot in the frame
//! is the cell's value in that matrix. Unused slots stay zero (off).
//!
//! Never sent: the "terminate colour" packet (same bytes as initialise),
//! which OpenRGB declares but never uses, and nothing is saved.

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "xpg_summoner";
const VENDOR: &str = "XPG";
/// The name OpenRGB's detector registers; used as the device name.
const NAME: &str = "XPG Summoner Gaming Keyboard";

/// OpenRGB `XPG_VID` / `XPG_SUMMONER_PID`.
const VENDOR_ID: u16 = 0x125F;
const PRODUCT_ID: u16 = 0x9418;
const INTERFACE: u8 = 2;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x0001;

const PACKET_SIZE: usize = 265;
const REPORT_ID: u8 = 0x07;
const PAUSE: Duration = Duration::from_millis(2);

/// Slots in a frame (`leds_count`), bytes per slot, bytes per packet.
const SLOTS: usize = 126;
const BYTES_PER_SLOT: usize = 4;
const BLOCK_SIZE: usize = 256;
/// The fixed brightness byte OpenRGB writes in front of every colour.
const BRIGHTNESS: u8 = 0x64;

/// `XPG_SUMMONER_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0x01;

/// Empty cell of [`MATRIX`].
const NA: u8 = 0xFF;

/// OpenRGB `matrix_map`: for every physical key position the slot of the
/// key in the frame.
const MATRIX: [[u8; 21]; 6] = [
    [
        11, NA, 22, 30, 25, 27, 7, 51, 57, 62, 86, 87, 83, 85, 79, 72, 0, NA, NA, NA, NA,
    ],
    [
        14, 15, 23, 31, 39, 38, 46, 47, 55, 63, 71, 70, 54, 81, 102, 118, 110, 92, 100, 108, 109,
    ],
    [
        9, 8, 16, 24, 32, 33, 41, 40, 48, 56, 64, 65, 49, 82, 94, 119, 111, 88, 96, 104, 112,
    ],
    [
        17, 10, 18, 26, 34, 35, 43, 42, 50, 58, 66, 67, NA, 84, NA, NA, NA, 89, 97, 105, NA,
    ],
    [
        121, NA, 12, 20, 28, 36, 37, 45, 44, 52, 60, 69, 122, NA, NA, 115, NA, 90, 98, 106, 114,
    ],
    [
        6, 124, 75, NA, NA, NA, 91, NA, NA, NA, 77, 125, 61, 4, 117, 93, 101, 99, NA, 107, NA,
    ],
];

/// Number of keys (OpenRGB `LED_COUNT`).
pub const LED_COUNT: usize = 104;

/// The frame slot of every key, in LED order.
fn slot_table() -> Vec<usize> {
    MATRIX
        .iter()
        .flatten()
        .filter(|&&slot| slot != NA)
        .map(|&slot| usize::from(slot))
        .collect()
}

/// LED names in LED order (OpenRGB `led_names`).
pub const SUMMONER_LED_NAMES: [&str; 104] = [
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
    "Key: Enter (ISO)",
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

/// Where reports go; a mock in the tests.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// `07 EA 00 ...`, OpenRGB `SendInitialize`.
fn init_packet() -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0xEA;
    packet
}

/// The 504-byte frame: `64 R G B` at each key's slot.
fn build_frame(slots: &[usize], colors: &[Rgb]) -> [u8; SLOTS * BYTES_PER_SLOT] {
    let mut frame = [0u8; SLOTS * BYTES_PER_SLOT];

    for (&slot, color) in slots.iter().zip(colors) {
        let offset = slot * BYTES_PER_SLOT;
        frame[offset..offset + BYTES_PER_SLOT]
            .copy_from_slice(&[BRIGHTNESS, color.r, color.g, color.b]);
    }

    frame
}

/// The two colour packets of a frame (OpenRGB `SendColors`).
fn frame_packets(frame: &[u8; SLOTS * BYTES_PER_SLOT]) -> Vec<[u8; PACKET_SIZE]> {
    frame
        .chunks(BLOCK_SIZE)
        .enumerate()
        .map(|(index, chunk)| {
            let mut packet = [0u8; PACKET_SIZE];
            packet[..6].copy_from_slice(&[REPORT_ID, 0xA3, 0x08, 0x00, index as u8, 0x00]);
            packet[6..6 + chunk.len()].copy_from_slice(chunk);
            packet
        })
        .collect()
}

struct Summoner {
    info: DeviceInfo,
    slots: Vec<usize>,
    transport: Box<dyn Transport>,
    initialised: bool,
}

impl Summoner {
    fn send(&mut self, packet: &[u8; PACKET_SIZE], what: &str) -> Result<(), Error> {
        self.transport
            .write_report(packet)
            .map_err(|err| Error::io(format!("{NAME}: {what}"), err))?;
        self.transport.pause(PAUSE);
        Ok(())
    }
}

impl Device for Summoner {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.slots.len() {
            return Err(Error::protocol(format!(
                "{NAME}: expected {} colours, got {}",
                self.slots.len(),
                colors.len()
            )));
        }

        if !self.initialised {
            self.send(&init_packet(), "initialising")?;
            self.initialised = true;
        }

        let frame = build_frame(&self.slots, colors);

        for (index, packet) in frame_packets(&frame).iter().enumerate() {
            self.send(packet, &format!("writing colour packet {index}"))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![direct_mode()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{}: no lighting mode {index}",
                self.info.name
            ))),
        }
    }
}

/// OpenRGB's only mode, `Direct` (`XPG_SUMMONER_MODE_DIRECT`; `DeviceUpdateMode` is `DeviceUpdateLEDs`).
fn direct_mode() -> ModeInfo {
    ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()
}

/// OpenRGB's exact match: vendor/product, interface 2, usage 0xFF01:0x0001.
fn is_summoner(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(id: String, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

struct XpgSummonerDriver;

impl Driver for XpgSummonerDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_summoner(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let id = if devices.is_empty() {
                base_id
            } else {
                format!("{base_id}#{}", devices.len() + 1)
            };

            devices.push(Box::new(Summoner {
                info: device_info(id, info.location()),
                slots: slot_table(),
                transport: Box::new(device),
                initialised: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !is_summoner(&info) {
            return None;
        }

        let colors = controller.effective_colors();

        (!colors.is_empty())
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(XpgSummonerDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::collections::HashSet;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder {
        reports: Arc<Mutex<Vec<Vec<u8>>>>,
        pauses: Arc<Mutex<usize>>,
    }

    impl Transport for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.lock().unwrap().push(report.to_vec());
            Ok(())
        }

        fn pause(&mut self, _duration: Duration) {
            *self.pauses.lock().unwrap() += 1;
        }
    }

    fn summoner(recorder: &Recorder) -> Summoner {
        Summoner {
            info: device_info("hid:test".into(), String::new()),
            slots: slot_table(),
            transport: Box::new(recorder.clone()),
            initialised: false,
        }
    }

    #[test]
    fn matrix_and_names_are_consistent() {
        let slots = slot_table();
        let unique: HashSet<usize> = slots.iter().copied().collect();

        assert_eq!(slots.len(), LED_COUNT);
        assert_eq!(unique.len(), LED_COUNT, "slots must be distinct");
        assert!(slots.iter().all(|&slot| slot < SLOTS));
        assert_eq!(SUMMONER_LED_NAMES.len(), LED_COUNT);
        // The first key is Escape in slot 11, the last one Number Pad . in
        // slot 107.
        assert_eq!(slots[0], 11);
        assert_eq!(SUMMONER_LED_NAMES[0], "Key: Escape");
        assert_eq!(slots[LED_COUNT - 1], 107);
        assert_eq!(SUMMONER_LED_NAMES[LED_COUNT - 1], "Key: Number Pad .");
    }

    #[test]
    fn frame_has_brightness_and_rgb_per_slot() {
        let slots = slot_table();
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(1, 2, 3);
        let frame = build_frame(&slots, &colors);

        // LED 0 lives in slot 11.
        assert_eq!(&frame[44..48], [0x64, 1, 2, 3]);
        // Unused slots stay zero.
        assert_eq!(&frame[3 * 4..3 * 4 + 4], [0, 0, 0, 0]);
    }

    #[test]
    fn sends_init_once_then_two_packets_per_frame() {
        let recorder = Recorder::default();
        let mut keyboard = summoner(&recorder);
        let colors = vec![Rgb::new(9, 8, 7); LED_COUNT];

        keyboard.set_colors(&colors).unwrap();
        keyboard.set_colors(&colors).unwrap();

        let reports = recorder.reports.lock().unwrap();
        assert_eq!(reports.len(), 1 + 2 + 2);
        assert_eq!(*recorder.pauses.lock().unwrap(), 5);
        assert!(reports.iter().all(|report| report.len() == PACKET_SIZE));
        assert_eq!(&reports[0][..4], [0x07, 0xEA, 0x00, 0x00]);
        assert!(reports[0][4..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[1][..6], [0x07, 0xA3, 0x08, 0x00, 0x00, 0x00]);
        assert_eq!(&reports[2][..6], [0x07, 0xA3, 0x08, 0x00, 0x01, 0x00]);
        assert_eq!(&reports[3][..6], [0x07, 0xA3, 0x08, 0x00, 0x00, 0x00]);

        // Slot 0 (the matrix' "Pause/Break" key) starts the first block.
        assert_eq!(&reports[1][6..10], [0x64, 9, 8, 7]);
        // The second block holds bytes 256..504 and is zero padded.
        assert!(reports[2][6 + 248..].iter().all(|&byte| byte == 0));
        assert_eq!(reports[2][6 + 247], 7);

        assert!(keyboard.set_colors(&colors[..3]).is_err());
    }

    #[test]
    fn matches_what_openrgb_registers() {
        let mut node = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(2),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-4/input2".to_string(),
            usages: vec![HidUsage {
                page: 0xFF01,
                usage: 1,
            }],
        };

        assert!(is_summoner(&node));
        node.interface_number = Some(1);
        assert!(!is_summoner(&node));
        node.interface_number = Some(2);
        node.usages[0].page = 0xFF00;
        assert!(!is_summoner(&node));
    }

    #[test]
    fn direct_is_the_only_mode_and_sends_what_set_colors_sends() {
        let colors: Vec<Rgb> = (0..LED_COUNT)
            .map(|index| Rgb::new(index as u8, 5, 6))
            .collect();
        let reference = Recorder::default();
        summoner(&reference).set_colors(&colors).unwrap();

        let recorder = Recorder::default();
        let mut keyboard = summoner(&recorder);
        let modes = keyboard.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0x01);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        keyboard.set_mode(0, &settings, &colors).unwrap();

        assert_eq!(
            *recorder.reports.lock().unwrap(),
            *reference.reports.lock().unwrap()
        );
        assert!(keyboard.set_mode(1, &settings, &colors).is_err());
    }
}
