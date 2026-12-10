// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI Mystic Light keyboards over hidraw: the MS-1565 keyboard (four
//! lighting zones) and the 64-byte "Mystic Light 64" keyboards MS-1562,
//! MS-1563 and MS-1564 (one lighting zone, for example the GL66 laptop).
//!
//! Ported from OpenRGB release 1.1 `Controllers/MSIKeyboardController`
//! (`MSIKeyboard1565Controller` and `MSIMysticLight64Controller`,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU` with vendor 0x1462 and usage page
//! 0x00FF, usage 0x01 (any interface) for:
//!
//! | Product | Driver | OpenRGB name |
//! |---|---|---|
//! | 0x1601 | `msi_keyboard_1565` | MSI Keyboard MS_1565 |
//! | 0x1562 | `msi_keyboard_mystic_light_64` | MSI Mystic Light MS_1562 |
//! | 0x1563 | `msi_keyboard_mystic_light_64` | MSI Mystic Light MS_1563 |
//! | 0x1564 | `msi_keyboard_mystic_light_64` | MSI Mystic Light MS_1564 |
//!
//! Detection only opens the node (as OpenRGB does) and sends nothing.
//! The device name is the USB manufacturer and product string, like
//! OpenRGB's `GetDeviceName()`.
//!
//! # MS-1565 (feature reports of 64 bytes, report id 0x02)
//!
//! The keyboard has four zones and the "device" pseudo zone that addresses
//! all of them. For every zone that is written, OpenRGB `SetMode()` sends:
//!
//! 1. the zone selection `02 01 <zone>`, zone byte 1, 2, 4, 8 for zones 1
//!    to 4 and 15 for the whole device;
//! 2. the effect packet `02 02 <mode> <speed lo> <speed hi> 00 00 0F 01
//!    <wave direction> <10 x (time, R, G, B) key frames>`.
//!
//! The static mode (mode 1) is used: key frames 0 and 1 hold the colour at
//! times 0 and 100, the speed is OpenRGB's 12.00 s default (1200 = 0x04B0)
//! and the brightness 100 %. When all four colours are equal one write to
//! the whole device is sent, otherwise one write per zone.
//!
//! # MS-1562/3/4 (feature report of 64 bytes, report id 0x02)
//!
//! `02 00 <mode> <speed> <brightness> <colour count> <7 x RGB>`; the steady
//! mode (1) with brightness level 10 (100 %), speed 0 and one colour.
//!
//! Nothing is ever saved to the devices: neither OpenRGB controller has a
//! save command, and none is sent here.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "MSI";
const MSI_USB_VID: u16 = 0x1462;
const USAGE_PAGE: u16 = 0x00FF;
const USAGE: u16 = 0x01;

const PID_MS_1565: u16 = 0x1601;
const PIDS_MYSTIC_LIGHT_64: [u16; 3] = [0x1562, 0x1563, 0x1564];

const REPORT_ID: u8 = 0x02;
const PACKET_SIZE: usize = 64;

const DRIVER_1565: &str = "msi_keyboard_1565";
const DRIVER_64: &str = "msi_keyboard_mystic_light_64";

const DESCRIPTION_1565: &str = "MSI Mystic Light MS-1565 Keyboard Device";
const DESCRIPTION_64: &str = "MSI Mystic Light Device (64-byte)";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Ms1565Driver), Box::new(MysticLight64Driver)]
}

/// Feature-report output, so the write sequences can be tested.
trait Transport: Send {
    fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
        self.send_feature_report(packet).map(|_| ())
    }
}

fn check_len(name: &str, colors: &[Rgb], expected: usize) -> Result<(), Error> {
    if colors.len() == expected {
        Ok(())
    } else {
        Err(Error::config(format!(
            "{name}: expected {expected} colours, got {}",
            colors.len()
        )))
    }
}

/// OpenRGB `GetDeviceName()`: manufacturer string, a space, product string.
fn device_name(info: &HidDeviceInfo, fallback: &str) -> String {
    let name = format!("{} {}", info.manufacturer.trim(), info.product.trim());
    let name = name.trim();

    if name.is_empty() {
        fallback.to_string()
    } else {
        name.to_string()
    }
}

/// `base`, or `base#2`, `base#3`, ... when earlier devices took it.
fn unique_id(taken: &[String], base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

/// Opens every accepted node and builds a device from it.
fn detect_nodes(
    ctx: &mut DetectContext,
    accepts: fn(&HidDeviceInfo) -> bool,
    build: fn(String, &HidDeviceInfo, HidDevice) -> Box<dyn Device>,
) -> Vec<Box<dyn Device>> {
    let candidates: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| accepts(info))
        .cloned()
        .collect();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
    let mut ids: Vec<String> = Vec::new();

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

        let id = unique_id(&ids, info.stable_id());
        ids.push(id.clone());
        devices.push(build(id, info, hid));
    }

    devices
}

/// Resolves the `HID: /dev/hidrawN` location of an OpenRGB controller on
/// the running system; the node must still be one of our devices.
fn resolve_node(
    controller: &OpenRgbController,
    accepts: fn(&HidDeviceInfo) -> bool,
) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;
    let info = hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )?;

    accepts(&info).then_some(info)
}

fn msi_node(info: &HidDeviceInfo) -> bool {
    info.vendor_id == MSI_USB_VID && info.has_usage(USAGE_PAGE, USAGE)
}

fn mode_color(controller: &OpenRgbController) -> Option<Rgb> {
    let index = controller.active_mode?;
    controller.modes.get(index)?.colors.first().copied()
}

// ---------------------------------------------------------------------------
// MS-1565
// ---------------------------------------------------------------------------

const ZONE_COUNT: usize = 4;
/// `zone_map` of `MSIKeyboard1565Controller.cpp`: zones 1 to 4, then the
/// whole device (`MS_1565_ZONE_DEVICE`).
const ZONE_BYTES: [u8; ZONE_COUNT] = [1, 2, 4, 8];
const ZONE_DEVICE_BYTE: u8 = 15;
const MODE_1565_STEADY: u8 = 1;
const KEY_FRAMES: usize = 10;
/// Cycle duration in 1/100 s of mode speed 0 (`1200 - 9 * speed`).
const STATIC_SPEED: u16 = 1200;

/// The zone selection packet (`02 01 <zone>`).
fn select_packet(zone_byte: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0x01;
    packet[2] = zone_byte;
    packet
}

/// `FeaturePacket_MS1565` in the steady mode with one colour.
fn steady_packet(color: Rgb) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0x02;
    packet[2] = MODE_1565_STEADY;
    // speed2 is the low byte, speed1 the high byte (little endian)
    packet[3] = (STATIC_SPEED & 0xFF) as u8;
    packet[4] = (STATIC_SPEED >> 8) as u8;
    // unused, unused2, unused3, unused4
    packet[7] = 0x0F;
    packet[8] = 0x01;
    // packet[9] is the wave direction, 0

    let frames = [(0u8, color), (100u8, color)];
    debug_assert!(frames.len() <= KEY_FRAMES);

    for (index, (time, color)) in frames.iter().enumerate() {
        let base = 10 + index * 4;
        packet[base] = *time;
        packet[base + 1] = color.r;
        packet[base + 2] = color.g;
        packet[base + 3] = color.b;
    }

    packet
}

/// The packets that show `colors` (one per zone): one write to the whole
/// device when all zones agree, otherwise one write per zone.
fn frames_1565(colors: &[Rgb; ZONE_COUNT]) -> Vec<[u8; PACKET_SIZE]> {
    if colors.iter().all(|color| *color == colors[0]) {
        return vec![select_packet(ZONE_DEVICE_BYTE), steady_packet(colors[0])];
    }

    colors
        .iter()
        .zip(ZONE_BYTES)
        .flat_map(|(color, zone)| [select_packet(zone), steady_packet(*color)])
        .collect()
}

struct Ms1565<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Ms1565<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_len(&self.info.name, colors, ZONE_COUNT)?;
        let colors: [Rgb; ZONE_COUNT] = [colors[0], colors[1], colors[2], colors[3]];

        for packet in frames_1565(&colors) {
            self.io.send_feature(&packet).map_err(|err| {
                Error::io(format!("writing the colours of {}", self.info.name), err)
            })?;
        }

        Ok(())
    }
}

fn is_1565(info: &HidDeviceInfo) -> bool {
    msi_node(info) && info.product_id == PID_MS_1565
}

fn build_1565(id: String, info: &HidDeviceInfo, hid: HidDevice) -> Box<dyn Device> {
    Box::new(Ms1565 {
        info: DeviceInfo {
            id,
            name: device_name(info, "MSI Mystic Light MS-1565 Keyboard"),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: info.location(),
            driver: DRIVER_1565.to_string(),
            zones: (1..=ZONE_COUNT)
                .map(|zone| ZoneInfo::fixed(format!("Zone {zone}"), 1))
                .collect(),
        },
        io: hid,
    })
}

struct Ms1565Driver;

impl Driver for Ms1565Driver {
    fn name(&self) -> &'static str {
        DRIVER_1565
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, is_1565, build_1565)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != DESCRIPTION_1565 {
            return None;
        }

        let colors = import_colors_1565(controller)?;
        let info = resolve_node(controller, is_1565)?;
        Some(DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            colors,
        ))
    }
}

/// The OpenRGB device-wide "Static" and "Off" modes; the per-zone modes
/// ("Static zone 2", ...) cannot be told apart from a four-colour state.
fn import_colors_1565(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    match controller.active_mode_name()? {
        "Off" => Some(vec![Rgb::BLACK; ZONE_COUNT]),
        "Static" => Some(vec![mode_color(controller)?; ZONE_COUNT]),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// MS-1562/3/4
// ---------------------------------------------------------------------------

const MODE_64_STEADY: u8 = 1;
const BRIGHTNESS_64_MAX: u8 = 10;
/// Colour slots of the packet; the driver uses the first.
const MAX_COLORS_64: usize = 7;
const _: () = assert!(6 + MAX_COLORS_64 * 3 <= PACKET_SIZE);

/// `FeaturePacket_64` in the steady mode with one colour.
fn steady_packet_64(color: Rgb) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    // packet[1] is the constant 0
    packet[2] = MODE_64_STEADY;
    packet[3] = 0; // speed: low
    packet[4] = BRIGHTNESS_64_MAX;
    packet[5] = 1; // colour count
    packet[6] = color.r;
    packet[7] = color.g;
    packet[8] = color.b;
    packet
}

struct MysticLight64<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for MysticLight64<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_len(&self.info.name, colors, 1)?;

        self.io
            .send_feature(&steady_packet_64(colors[0]))
            .map_err(|err| Error::io(format!("writing the colour of {}", self.info.name), err))
    }
}

fn is_mystic_light_64(info: &HidDeviceInfo) -> bool {
    msi_node(info) && PIDS_MYSTIC_LIGHT_64.contains(&info.product_id)
}

fn build_mystic_light_64(id: String, info: &HidDeviceInfo, hid: HidDevice) -> Box<dyn Device> {
    Box::new(MysticLight64 {
        info: DeviceInfo {
            id,
            name: device_name(info, "MSI Mystic Light Keyboard"),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: info.location(),
            driver: DRIVER_64.to_string(),
            zones: vec![ZoneInfo::fixed("MSI Zone", 1)],
        },
        io: hid,
    })
}

struct MysticLight64Driver;

impl Driver for MysticLight64Driver {
    fn name(&self) -> &'static str {
        DRIVER_64
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, is_mystic_light_64, build_mystic_light_64)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != DESCRIPTION_64 {
            return None;
        }

        let colors = import_colors_64(controller)?;
        let info = resolve_node(controller, is_mystic_light_64)?;
        Some(DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            colors,
        ))
    }
}

/// Modes with a colour map to that colour; the two spectrum cycles have no
/// colour of their own, "Off" is black.
fn import_colors_64(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    match controller.active_mode_name()? {
        "Off" => Some(vec![Rgb::BLACK]),
        "Spectrum Cycle" | "Smooth Spectrum Cycle" => None,
        _ => mode_color(controller).map(|color| vec![color]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::OpenRgbMode;

    #[derive(Default)]
    struct Mock {
        sent: Vec<[u8; PACKET_SIZE]>,
    }

    impl Transport for Mock {
        fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
            self.sent.push(*packet);
            Ok(())
        }
    }

    fn node(vendor: u16, product: u16, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: "MSI".to_string(),
            product: "GL66 Keyboard".to_string(),
            physical_path: "usb-0000:00:14.0-3/input1".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    fn device_1565() -> Ms1565<Mock> {
        Ms1565 {
            info: DeviceInfo {
                id: "hid:1462:1601:x".to_string(),
                name: "MSI keyboard".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_1565.to_string(),
                zones: (1..=ZONE_COUNT)
                    .map(|zone| ZoneInfo::fixed(format!("Zone {zone}"), 1))
                    .collect(),
            },
            io: Mock::default(),
        }
    }

    #[test]
    fn select_packet_layout() {
        let packet = select_packet(4);
        assert_eq!(&packet[..4], &[0x02, 0x01, 4, 0]);
        assert!(packet[4..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn steady_packet_layout() {
        let packet = steady_packet(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(
            &packet[..10],
            &[0x02, 0x02, 0x01, 0xB0, 0x04, 0, 0, 0x0F, 0x01, 0]
        );
        // key frame 0 at time 0, key frame 1 at time 100
        assert_eq!(&packet[10..14], &[0, 0x11, 0x22, 0x33]);
        assert_eq!(&packet[14..18], &[100, 0x11, 0x22, 0x33]);
        // the other eight key frames and the padding stay zero
        assert!(packet[18..].iter().all(|&byte| byte == 0));
        assert_eq!(packet.len(), 64);
    }

    #[test]
    fn equal_colours_use_the_device_zone() {
        let color = Rgb::new(1, 2, 3);
        let frames = frames_1565(&[color; 4]);

        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0], select_packet(15));
        assert_eq!(frames[1], steady_packet(color));
    }

    #[test]
    fn different_colours_use_one_write_per_zone() {
        let colors = [
            Rgb::new(1, 0, 0),
            Rgb::new(0, 1, 0),
            Rgb::new(0, 0, 1),
            Rgb::new(1, 1, 1),
        ];
        let frames = frames_1565(&colors);

        assert_eq!(frames.len(), 8);
        for (index, zone) in [1u8, 2, 4, 8].into_iter().enumerate() {
            assert_eq!(frames[index * 2], select_packet(zone));
            assert_eq!(frames[index * 2 + 1], steady_packet(colors[index]));
        }
    }

    #[test]
    fn ms1565_device_writes_and_checks_length() {
        let mut device = device_1565();

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert!(device.io.sent.is_empty());

        device.set_colors(&[Rgb::new(9, 8, 7); 4]).unwrap();
        assert_eq!(device.io.sent.len(), 2);
        assert_eq!(device.io.sent[0][2], 15);
    }

    #[test]
    fn mystic_light_64_packet_layout() {
        let packet = steady_packet_64(Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(&packet[..9], &[0x02, 0, 1, 0, 10, 1, 0xAA, 0xBB, 0xCC]);
        assert!(packet[9..].iter().all(|&byte| byte == 0));
        assert_eq!(packet.len(), 64);
    }

    #[test]
    fn mystic_light_64_device_writes_one_packet() {
        let mut device = MysticLight64 {
            info: DeviceInfo {
                id: "hid:1462:1562:x".to_string(),
                name: "MSI".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_64.to_string(),
                zones: vec![ZoneInfo::fixed("MSI Zone", 1)],
            },
            io: Mock::default(),
        };

        assert!(device.set_colors(&[]).is_err());
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(device.io.sent, vec![steady_packet_64(Rgb::new(1, 2, 3))]);
    }

    #[test]
    fn detector_matches_openrgb_registrations() {
        let page = (0x00FF, 0x01);

        assert!(is_1565(&node(0x1462, 0x1601, &[page])));
        assert!(!is_1565(&node(0x1462, 0x1601, &[(0x00FF, 0x02)])));
        assert!(!is_1565(&node(0x1462, 0x1562, &[page])));
        assert!(!is_1565(&node(0x1463, 0x1601, &[page])));

        for product in [0x1562, 0x1563, 0x1564] {
            assert!(is_mystic_light_64(&node(0x1462, product, &[page])));
        }
        assert!(!is_mystic_light_64(&node(0x1462, 0x1565, &[page])));
        assert!(!is_mystic_light_64(&node(
            0x1462,
            0x1562,
            &[(0xFF00, 0x01)]
        )));
        // any interface matches (REGISTER_HID_DETECTOR_PU)
        let mut other_interface = node(0x1462, 0x1563, &[page]);
        other_interface.interface_number = Some(3);
        assert!(is_mystic_light_64(&other_interface));
    }

    #[test]
    fn device_name_follows_openrgb() {
        let info = node(0x1462, 0x1601, &[]);
        assert_eq!(device_name(&info, "x"), "MSI GL66 Keyboard");

        let mut bare = info;
        bare.manufacturer.clear();
        bare.product.clear();
        assert_eq!(device_name(&bare, "fallback"), "fallback");
    }

    #[test]
    fn unique_ids_get_a_suffix() {
        let mut taken = Vec::new();
        for expected in ["hid:a", "hid:a#2", "hid:a#3"] {
            let id = unique_id(&taken, "hid:a".to_string());
            assert_eq!(id, expected);
            taken.push(id);
        }
    }

    fn controller(mode: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            vendor: VENDOR.to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors,
            }],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn import_of_the_1565_modes() {
        let red = Rgb::new(255, 0, 0);

        assert_eq!(
            import_colors_1565(&controller("Static", vec![red])),
            Some(vec![red; 4])
        );
        assert_eq!(
            import_colors_1565(&controller("Off", vec![])),
            Some(vec![Rgb::BLACK; 4])
        );
        assert_eq!(
            import_colors_1565(&controller("Static zone 2", vec![red])),
            None
        );
        assert_eq!(import_colors_1565(&controller("Wave", vec![red])), None);
    }

    #[test]
    fn import_of_the_mystic_light_64_modes() {
        let blue = Rgb::new(0, 0, 255);

        assert_eq!(
            import_colors_64(&controller("Static", vec![blue])),
            Some(vec![blue])
        );
        assert_eq!(
            import_colors_64(&controller("Breathing", vec![blue, Rgb::WHITE])),
            Some(vec![blue])
        );
        assert_eq!(
            import_colors_64(&controller("Off", vec![])),
            Some(vec![Rgb::BLACK])
        );
        assert_eq!(
            import_colors_64(&controller("Spectrum Cycle", vec![blue])),
            None
        );
    }

    #[test]
    fn foreign_controllers_are_not_imported() {
        let mut other = controller("Static", vec![Rgb::WHITE]);
        other.description = "Something else".to_string();

        assert!(Ms1565Driver.import_openrgb(&other).is_none());
        assert!(MysticLight64Driver.import_openrgb(&other).is_none());
    }

    #[test]
    fn driver_names() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["msi_keyboard_1565", "msi_keyboard_mystic_light_64"]);
    }
}
