// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EK-Loop Connect (EK Water Blocks) addressable RGB controller.
//!
//! Ported from OpenRGB release 1.1 `Controllers/EKController` (Chris M,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectEKControllers`, `EKController::SendUpdate` and the single "EK LED"
//! of `RGBController_EKController`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IPU`: vendor 0x0483,
//! product 0x5750, USB interface 0, usage page 0xFFA0, usage 1. Detection
//! only opens the node; it writes nothing. The device is named like OpenRGB
//! names it, from the USB manufacturer and product strings.
//!
//! `set_colors` sends OpenRGB's "Static" mode: one 63 byte output report
//! (report id 0x10) with the static effect (mode byte 0x01 at offset 12,
//! speed 0) and the colour at offsets 16 to 18. The device has one colour
//! for the whole Loop Connect. The other lighting modes (Breathing, Fading,
//! Marquee, Covering Marquee, Pulse, Spectrum_Wave, Alternating, Candle)
//! are the same report with another mode byte and a speed byte from
//! OpenRGB's `ek_speed_mode_data`; `set_mode` sends the first LED colour
//! with it (OpenRGB resends the last colour it set). Nothing is stored.
//!
//! One deviation from OpenRGB's flags: its "Alternating" starts in the
//! per-LED colour mode without `MODE_FLAG_HAS_PER_LED_COLOR`; the flag is
//! set here so that the mode list is consistent (the packet is the same).
//!
//! Device id: `hid:0483:5750:<serial or port path>`.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "ek_loop_connect";
const DEFAULT_NAME: &str = "EK Loop Connect";
const VENDOR: &str = "EK";
const ZONE_NAME: &str = "Loop Connect";

const VENDOR_ID: u16 = 0x0483;
const PRODUCT_ID: u16 = 0x5750;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFFA0;
const USAGE: u16 = 1;

const PACKET_LEN: usize = 0x3F;

/// `EK_MODE_STATIC` ... `EK_MODE_CANDLE`: the index into the tables.
const MODE_STATIC: u32 = 0x00;
const MODE_BREATHING: u32 = 0x01;
const MODE_FADING: u32 = 0x02;
const MODE_MARQUEE: u32 = 0x03;
const MODE_COVERING_MARQUEE: u32 = 0x04;
const MODE_PULSE: u32 = 0x05;
const MODE_SPECTRUM_WAVE: u32 = 0x06;
const MODE_ALTERNATING: u32 = 0x07;
const MODE_CANDLE: u32 = 0x08;

/// `EK_SPEED_SLOWEST`, `EK_SPEED_NORMAL` and `EK_SPEED_FASTEST`.
const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x04;
const SPEED_FASTEST: u32 = 0x08;

/// `ek_colour_mode_data`: the 16 byte header of every mode, in mode order.
const MODE_DATA: [[u8; 16]; 9] = [
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x01, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x02, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x03, 0xFF, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x04, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x05, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x06, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x07, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x08, 0x00, 0xFF,
        0x64,
    ],
    [
        0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x09, 0x00, 0xFF,
        0x64,
    ],
];
/// `ek_speed_mode_data`: the speed byte of a speed step. Static ignores
/// the speed (all zero), every other mode uses the same steps.
const SPEED_DATA: [u8; 9] = [0x00, 0x0C, 0x19, 0x25, 0x32, 0x3E, 0x4B, 0x57, 0x64];
const SPEED_BYTE: usize = 14;
const RED_BYTE: usize = 16;
const GREEN_BYTE: usize = 17;
const BLUE_BYTE: usize = 18;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EkLoopConnectDriver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// `EKController::SendUpdate` for `mode` (an `EK_MODE_*` value) at speed
/// step `speed`. `None` for a mode or speed the tables do not have.
fn packet(mode: u32, speed: u32, color: Rgb) -> Option<[u8; PACKET_LEN]> {
    let header = MODE_DATA.get(usize::try_from(mode).ok()?)?;
    let mut buffer = [0u8; PACKET_LEN];

    buffer[..header.len()].copy_from_slice(header);
    buffer[RED_BYTE] = color.r;
    buffer[GREEN_BYTE] = color.g;
    buffer[BLUE_BYTE] = color.b;
    buffer[SPEED_BYTE] = if mode == MODE_STATIC {
        0x00
    } else {
        *SPEED_DATA.get(usize::try_from(speed).ok()?)?
    };
    buffer[10] = 0x10;
    buffer[47] = 0xFF;
    buffer[48] = 0x00;
    Some(buffer)
}

/// `EKController::SendUpdate` in static mode.
fn static_packet(color: Rgb) -> [u8; PACKET_LEN] {
    packet(MODE_STATIC, SPEED_NORMAL, color).unwrap_or([0; PACKET_LEN])
}

/// The `RGBController_EKController` constructor. Every mode but Fading,
/// Covering Marquee and Spectrum_Wave shows the LED colour.
fn mode_list() -> Vec<ModeInfo> {
    let timed = |name: &str, value: u32| {
        ModeInfo::new(name, value).with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
    };

    vec![
        ModeInfo::new("Static", MODE_STATIC).with_per_led_colors(),
        timed("Breathing", MODE_BREATHING).with_per_led_colors(),
        timed("Fading", MODE_FADING),
        timed("Marquee", MODE_MARQUEE).with_per_led_colors(),
        timed("Covering Marquee", MODE_COVERING_MARQUEE),
        timed("Pulse", MODE_PULSE).with_per_led_colors(),
        timed("Spectrum_Wave", MODE_SPECTRUM_WAVE),
        timed("Alternating", MODE_ALTERNATING).with_per_led_colors(),
        timed("Candle", MODE_CANDLE).with_per_led_colors(),
    ]
}

/// OpenRGB's `<manufacturer> <product>`.
fn device_name(info: &HidDeviceInfo) -> String {
    let name = format!("{} {}", info.manufacturer.trim(), info.product.trim());
    let name = name.trim();

    if name.is_empty() {
        DEFAULT_NAME.to_string()
    } else {
        name.to_string()
    }
}

/// Output report writes, so the packet sequences can be tested.
trait Sink {
    fn write_output(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn write_output(&mut self, data: &[u8]) -> io::Result<()> {
        self.write(data).map(|_| ())
    }
}

/// The controller keeps no host-side state: every packet carries the mode,
/// speed and colour, so the next `set_colors` after an effect mode sends
/// the static packet again.
struct EkLoopConnect<S = HidDevice> {
    info: DeviceInfo,
    device: S,
}

impl<S: Sink + Send> Device for EkLoopConnect<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{}: expected 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.device
            .write_output(&static_packet(*color))
            .map_err(|err| Error::io(format!("{}: sending the colour", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        let packet = packet(mode.value, settings.speed, color).ok_or_else(|| {
            Error::config(format!(
                "{}: speed {} is out of range",
                self.info.name, settings.speed
            ))
        })?;

        self.device
            .write_output(&packet)
            .map_err(|err| Error::io(format!("{}: sending the mode", self.info.name), err))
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
        name: device_name(info),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, 1)],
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

struct EkLoopConnectDriver;

impl Driver for EkLoopConnectDriver {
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

                    devices.push(Box::new(EkLoopConnect {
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

        (colors.len() == 1)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice};

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "0000000000".into(),
            name: String::new(),
            manufacturer: "EKWB".into(),
            product: "EK-Loop Connect".into(),
            physical_path: "usb-0000:0d:00.0-5/input0".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_the_control_interface() {
        assert!(is_supported(&node(Some(0), 0xFFA0, 1)));
        assert!(!is_supported(&node(Some(1), 0xFFA0, 1)));
        assert!(!is_supported(&node(Some(0), 0xFFA0, 2)));
        assert!(!is_supported(&node(Some(0), 0x0001, 1)));
        assert!(!is_supported(&node(None, 0xFFA0, 1)));
    }

    #[test]
    fn static_packet_layout() {
        let packet = static_packet(Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(packet.len(), 63);
        assert_eq!(
            &packet[..19],
            &[
                0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x10, 0x01, 0x01, 0x00,
                0x00, 0x64, 0xAA, 0xBB, 0xCC
            ]
        );
        assert!(packet[19..47].iter().all(|byte| *byte == 0));
        assert_eq!(packet[47], 0xFF);
        assert!(packet[48..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            modes.iter().map(|m| m.name.as_str()).collect::<Vec<_>>(),
            [
                "Static",
                "Breathing",
                "Fading",
                "Marquee",
                "Covering Marquee",
                "Pulse",
                "Spectrum_Wave",
                "Alternating",
                "Candle"
            ]
        );
        for (value, mode) in modes.iter().enumerate() {
            assert_eq!(mode.value as usize, value);
        }
        assert!(!modes[0].has_speed());
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(
            (
                modes[1].speed_min,
                modes[1].speed_max,
                modes[1].defaults.speed
            ),
            (0, 8, 4)
        );
    }

    #[test]
    fn effect_packets_follow_the_openrgb_tables() {
        let modes = mode_list();
        let color = Rgb::new(1, 2, 3);

        // Breathing at the default speed (step 4 = 0x32)
        let settings = modes[1].settings(&ModeChoice::new("Breathing"));
        let breathing = packet(modes[1].value, settings.speed, color).unwrap();
        assert_eq!(
            &breathing[..19],
            &[
                0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x10, 0x01, 0x02, 0x00,
                0x32, 0x64, 1, 2, 3
            ]
        );

        // Candle (index 8) at the fastest step (0x64)
        let candle = packet(8, 8, color).unwrap();
        assert_eq!(candle[12], 0x09);
        assert_eq!(candle[14], 0x64);
        assert_eq!(candle[47], 0xFF);

        // Fading keeps 0xFF at 13; the speed byte replaces the 0xFF at 14
        let fading = packet(2, 0, Rgb::BLACK).unwrap();
        assert_eq!(&fading[11..16], &[0x01, 0x03, 0xFF, 0x00, 0x64]);

        // Static ignores the speed
        assert_eq!(packet(0, 8, color).unwrap(), static_packet(color));
        assert!(packet(9, 0, color).is_none());
        assert!(packet(1, 9, color).is_none());
    }

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn write_output(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(data.to_vec());
            Ok(())
        }
    }

    fn controller() -> EkLoopConnect<Recorder> {
        EkLoopConnect {
            info: device_info(&node(Some(0), 0xFFA0, 1), "hid:test".into()),
            device: Recorder::default(),
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = [Rgb::new(9, 8, 7)];
        let mut fresh = controller();
        fresh.set_colors(&color).unwrap();

        for index in 1..mode_list().len() {
            let mut loop_connect = controller();
            let modes = loop_connect.modes();
            let settings = modes[index].settings(&ModeChoice::new(modes[index].name.clone()));

            loop_connect
                .set_mode(index, &settings, &[Rgb::WHITE])
                .unwrap();
            assert_ne!(loop_connect.device.sent, fresh.device.sent);

            loop_connect.device.sent.clear();
            loop_connect.set_colors(&color).unwrap();
            assert_eq!(
                loop_connect.device.sent, fresh.device.sent,
                "after {}",
                modes[index].name
            );
        }

        // "Static" is the colour path itself
        let mut loop_connect = controller();
        let modes = loop_connect.modes();
        let settings = modes[0].settings(&ModeChoice::new("Static"));
        loop_connect.set_mode(0, &settings, &color).unwrap();
        assert_eq!(loop_connect.device.sent, fresh.device.sent);
    }

    #[test]
    fn names_the_device_from_the_usb_strings() {
        let mut info = node(Some(0), 0xFFA0, 1);

        assert_eq!(device_name(&info), "EKWB EK-Loop Connect");

        info.manufacturer.clear();
        info.product.clear();
        assert_eq!(device_name(&info), "EK Loop Connect");
    }

    #[test]
    fn describes_the_device() {
        let info = node(Some(0), 0xFFA0, 1);
        let described = device_info(&info, "hid:0483:5750:x".into());

        assert_eq!(described.kind, DeviceKind::LedStrip);
        assert_eq!(described.vendor, "EK");
        assert_eq!(described.location, "HID: /dev/hidraw5");
        assert_eq!(described.zones, vec![ZoneInfo::fixed("Loop Connect", 1)]);
        // An all-zero serial is no serial: the id uses the port path
        assert_eq!(info.stable_id(), "hid:0483:5750:usb-0000:0d:00.0-5");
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
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };

        assert!(EkLoopConnectDriver.import_openrgb(&controller).is_none());
    }
}
