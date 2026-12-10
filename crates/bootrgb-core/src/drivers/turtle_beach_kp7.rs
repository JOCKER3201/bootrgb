// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Turtle Beach Command Series KP7 keypad (USB HID 10f5:503a, interface 4).
//!
//! Ported from OpenRGB release 1.1, `Controllers/TurtleBeachKP7Controller`
//! (Joe Peterson).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_I("Turtle Beach Command Series KP7", ...,
//! 0x10F5, 0x503A, 4)`: vendor 0x10F5, product 0x503A, USB interface 4, any
//! usage. The dock's internal hub (product 0x503E) is not handled, as in
//! OpenRGB. The node is only opened during detection. OpenRGB's constructor
//! already switches the keypad to host control with a feature report; here
//! that is part of the first [`Device::set_colors`], so detection (and a
//! dry run) changes nothing.
//!
//! # Zones and colour order
//!
//! 33 LEDs in three zones: Indicators (3), Keypad (28) and Wrist Rest (2).
//! The device numbers its LEDs 0-32 in an order that differs from the zone
//! order; [`LED_ORDER`] is OpenRGB's table. The keypad's matrix is not
//! modelled, only the LED names ([`led_names`]).
//!
//! # Modes
//!
//! OpenRGB implements "Direct" only (value 0, per-LED colours): the
//! keypad's onboard effects are not handled, and `DeviceUpdateMode` is
//! empty. The keypad's own hue-shift effect is what it falls back to when
//! the host goes quiet, not a mode OpenRGB offers.
//!
//! # Writing colours
//!
//! 1. once: feature report `0E 00 01 00 00` (enter host-controlled mode,
//!    without it the keypad ignores the pixel stream),
//! 2. the frame: two 64-byte output reports `EF 00 <62 bytes>` and
//!    `EF 01 <37 bytes, zero padded>` carrying 33 x `[R, G, B]` in device
//!    LED order.
//!
//! The keypad falls back to its onboard hue-shift effect when the host goes
//! quiet, so the device keeps a thread that re-sends the last frame every
//! 50 ms (OpenRGB does the same). **The colours therefore only last while
//! the process holding the device is alive**; a one-shot `bootrgb apply`
//! shows them until it exits. The thread starts with the first
//! `set_colors` call and stops when the device is dropped.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x10F5;
const PRODUCT_ID: u16 = 0x503A;
const INTERFACE: u8 = 4;

const NAME: &str = "Turtle Beach Command Series KP7";
const VENDOR: &str = "Turtle Beach";
const DRIVER: &str = "turtle_beach_kp7";

const LED_COUNT: usize = 33;
const INDICATOR_COUNT: usize = 3;
const KEYPAD_COUNT: usize = 28;
const WRIST_COUNT: usize = 2;

const REPORT_SIZE: usize = 64;
const REPORT_ID: u8 = 0xEF;
const PAGE0_BYTES: usize = 62;
const PAGE1_BYTES: usize = 37;
const ENTER_DIRECT_REPORT_ID: u8 = 14;
const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(50);

/// OpenRGB `turtle_beach_kp7_led_order`: the device LED slot of each LED in
/// zone order.
pub const LED_ORDER: [usize; LED_COUNT] = [
    28, 29, 30, //
    21, 0, 7, 14, //
    8, 22, 15, 1, 11, //
    23, 2, 9, 4, 18, //
    10, 24, 16, 25, 5, //
    17, 3, 13, 12, 19, //
    27, 6, 20, //
    26, //
    31, 32,
];

/// LED names in zone order (OpenRGB `RGBControllerKeyNames` spelling).
pub fn led_names() -> Vec<String> {
    let mut names: Vec<String> = [
        "Num Lock Indicator",
        "Shift Mode Indicator",
        "Key: Shift Mode",
        "Key: F13",
        "Key: F14",
        "Key: F15",
        "Key: Profile Switch",
        "Key: Num Lock",
        "Key: Number Pad /",
        "Key: Number Pad *",
        "Key: Number Pad -",
        "Key: Mode 1",
        "Key: Number Pad 7",
        "Key: Number Pad 8",
        "Key: Number Pad 9",
        "Key: Number Pad +",
        "Key: Mode 2",
        "Key: Number Pad 4",
        "Key: Number Pad 5",
        "Key: Number Pad 6",
        "Key: Number Pad +",
        "Key: Mode 3",
        "Key: Number Pad 1",
        "Key: Number Pad 2",
        "Key: Number Pad 3",
        "Key: Number Pad Enter",
        "Key: Mode 4",
        "Key: Number Pad 0",
        "Key: Number Pad .",
        "Key: Number Pad Enter",
        "Key: Space",
    ]
    .iter()
    .map(|name| name.to_string())
    .collect();

    names.extend((1..=WRIST_COUNT).map(|index| format!("Wrist Rest {index}")));
    names
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(TurtleBeachKp7)]
}

/// Puts the zone-ordered colours into the device's LED slots.
fn led_data(colors: &[Rgb]) -> [u8; LED_COUNT * 3] {
    let mut data = [0u8; LED_COUNT * 3];

    for (index, color) in colors.iter().take(LED_COUNT).enumerate() {
        let slot = LED_ORDER[index] * 3;

        data[slot] = color.r;
        data[slot + 1] = color.g;
        data[slot + 2] = color.b;
    }

    data
}

/// The two 64-byte output reports of one frame.
fn frame_reports(data: &[u8; LED_COUNT * 3]) -> [[u8; REPORT_SIZE]; 2] {
    let mut page0 = [0u8; REPORT_SIZE];
    let mut page1 = [0u8; REPORT_SIZE];

    page0[0] = REPORT_ID;
    page0[1] = 0x00;
    page0[2..2 + PAGE0_BYTES].copy_from_slice(&data[..PAGE0_BYTES]);

    let rest = data.len() - PAGE0_BYTES;
    debug_assert!(rest <= PAGE1_BYTES);

    page1[0] = REPORT_ID;
    page1[1] = 0x01;
    page1[2..2 + rest].copy_from_slice(&data[PAGE0_BYTES..]);

    [page0, page1]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID) && info.interface_number == Some(INTERFACE)
}

struct TurtleBeachKp7;

impl Driver for TurtleBeachKp7 {
    fn name(&self) -> &'static str {
        DRIVER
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
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let id = match devices.len() {
                0 => base_id,
                taken => format!("{base_id}#{}", taken + 1),
            };

            devices.push(Box::new(Kp7::new(id, info, hid)));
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

        if !is_supported(&info) {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.len() != LED_COUNT {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

/// What the keep-alive thread shares with the device.
struct Shared {
    hid: Mutex<HidDevice>,
    /// The last frame, `None` until the first `set_colors`.
    frame: Mutex<Option<[u8; LED_COUNT * 3]>>,
    running: AtomicBool,
}

impl Shared {
    fn lock_hid(&self) -> MutexGuard<'_, HidDevice> {
        self.hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn send_frame(&self, data: &[u8; LED_COUNT * 3]) -> std::io::Result<()> {
        let mut hid = self.lock_hid();

        for report in frame_reports(data) {
            hid.write(&report)?;
        }

        Ok(())
    }
}

struct Kp7 {
    info: DeviceInfo,
    shared: Arc<Shared>,
    in_direct_mode: bool,
    keepalive: Option<JoinHandle<()>>,
}

impl Kp7 {
    fn new(id: String, node: &HidDeviceInfo, hid: HidDevice) -> Kp7 {
        Kp7 {
            info: DeviceInfo {
                id,
                name: NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: DRIVER.to_string(),
                zones: vec![
                    ZoneInfo::fixed("Indicators", INDICATOR_COUNT),
                    ZoneInfo::fixed("Keypad", KEYPAD_COUNT),
                    ZoneInfo::fixed("Wrist Rest", WRIST_COUNT),
                ],
            },
            shared: Arc::new(Shared {
                hid: Mutex::new(hid),
                frame: Mutex::new(None),
                running: AtomicBool::new(false),
            }),
            in_direct_mode: false,
            keepalive: None,
        }
    }

    fn start_keepalive(&mut self) {
        if self.keepalive.is_some() {
            return;
        }

        let shared = Arc::clone(&self.shared);
        shared.running.store(true, Ordering::SeqCst);

        self.keepalive = Some(thread::spawn(move || {
            while shared.running.load(Ordering::SeqCst) {
                thread::sleep(KEEPALIVE_INTERVAL);

                if !shared.running.load(Ordering::SeqCst) {
                    break;
                }

                let frame = *shared
                    .frame
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());

                if let Some(frame) = frame {
                    // Errors here only mean the keypad went away
                    let _ = shared.send_frame(&frame);
                }
            }
        }));
    }
}

impl Device for Kp7 {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::protocol(format!(
                "{NAME} takes {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        if !self.in_direct_mode {
            self.shared
                .lock_hid()
                .send_feature_report(&[ENTER_DIRECT_REPORT_ID, 0x00, 0x01, 0x00, 0x00])
                .map_err(|err| Error::io("switching to host control", err))?;
            self.in_direct_mode = true;
        }

        let data = led_data(colors);

        *self
            .shared
            .frame
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(data);

        self.shared
            .send_frame(&data)
            .map_err(|err| Error::io("sending the colour frame", err))?;
        self.start_keepalive();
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
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

/// OpenRGB's only mode, "Direct".
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

impl Drop for Kp7 {
    fn drop(&mut self) {
        self.shared.running.store(false, Ordering::SeqCst);

        if let Some(handle) = self.keepalive.take() {
            let _ = handle.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};

    #[test]
    fn led_order_is_a_permutation() {
        let mut sorted = LED_ORDER;
        sorted.sort_unstable();

        assert_eq!(sorted, std::array::from_fn::<usize, LED_COUNT, _>(|i| i));
        assert_eq!(INDICATOR_COUNT + KEYPAD_COUNT + WRIST_COUNT, LED_COUNT);
        assert_eq!(led_names().len(), LED_COUNT);
    }

    #[test]
    fn colors_land_in_device_slots() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|i| Rgb::new(i, 100 + i, 200))
            .collect();
        let data = led_data(&colors);

        // Zone LED 0 is device slot 28, zone LED 3 is slot 21, the last is 32
        assert_eq!(&data[28 * 3..28 * 3 + 3], &[0, 100, 200]);
        assert_eq!(&data[21 * 3..21 * 3 + 3], &[3, 103, 200]);
        assert_eq!(&data[32 * 3..32 * 3 + 3], &[32, 132, 200]);
    }

    #[test]
    fn frame_is_split_over_two_pages() {
        let mut data = [0u8; LED_COUNT * 3];

        for (index, byte) in data.iter_mut().enumerate() {
            *byte = index as u8 + 1;
        }

        let [page0, page1] = frame_reports(&data);

        assert_eq!(&page0[..2], &[0xEF, 0x00]);
        assert_eq!(page0[2], 1);
        assert_eq!(page0[63], 62);
        assert_eq!(&page1[..2], &[0xEF, 0x01]);
        assert_eq!(page1[2], 63);
        assert_eq!(page1[2 + 36], 99);
        assert!(page1[2 + 37..].iter().all(|&b| b == 0));
    }

    #[test]
    fn interface_four_only() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(4),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        };

        assert!(is_supported(&info));
        info.interface_number = Some(2);
        assert!(!is_supported(&info));
        info.interface_number = Some(4);
        info.product_id = 0x503E;
        assert!(!is_supported(&info));
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }
}
