// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Edifier Halo PixelBar speaker (USB, vendor id 0x2D99, product id 0xA106):
//! the ambient light bar and the pixel display colour.
//!
//! Ported from OpenRGB 1.1 `Controllers/EdifierHaloController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `EdifierHaloController` (packet framing) and the two RGB controllers
//! `RGBController_EdifierHaloPixelbarAmbient` and
//! `RGBController_EdifierHaloPixelbarScreen`.
//!
//! Matching is OpenRGB's `REGISTER_HID_DETECTOR_IPU("Edifier Halo Pixelbar",
//! ..., 0x2D99, 0xA106, 4, 0xFF14, 0x01)`: USB interface 4, usage page
//! 0xFF14, usage 1.
//!
//! The one hidraw node yields two devices, like OpenRGB's two controllers:
//!
//! - `Edifier Halo Pixelbar - Light Effects` (id `hid:...`), one LED: the
//!   ambient light in its Static effect at full brightness.
//! - `Edifier Halo Pixelbar - Pixel Display` (id `hid:...#screen`), one LED:
//!   the colour of the pixel display (OpenRGB's `SetPixelScreenColor`).
//!
//! Every packet is 64 bytes: `2e aa ec <command> <len hi> <len lo>
//! <payload...> <checksum>`; the checksum is the sum of bytes 1.. up to the
//! end of the payload, modulo 256. The first byte doubles as the HID report
//! id. Colour bytes are plain RGB.
//!
//! Detection only opens the node; it sends nothing. OpenRGB ignores the
//! first colour and mode update after start-up so the device keeps its own
//! state; bootrgb exists to apply colours, so every `set_colors` sends.
//!
//! Not avoidable: the speaker stores the ambient setting itself (OpenRGB
//! marks these controllers "automatic save"); the protocol has no separate
//! volatile mode.
//!
//! Lighting modes, as in the two OpenRGB controllers (neither has a
//! `Direct` mode; `set_colors` keeps using the Static ambient effect and
//! the plain pixel colour):
//!
//! - Light Effects: `Breathing` (1), `Rainbow` (2), `Static` (3),
//!   `Glittering and colorful` (4), `Light-flow` (5) and `Dynamic Shadows`
//!   (6), all with `MODE_FLAG_AUTOMATIC_SAVE`, speed 1..10 (initially 10),
//!   brightness 1..3 (initially 3); `Static` has no speed. `set_mode`
//!   sends `SetAmbientLightPower(true)` and `SetAmbientLight` with the
//!   mode value, the LED colour, the brightness step (1/2/3 become
//!   0x14/0x28/0x3C) and the speed (clamped to 1..10, so 1 for `Static`).
//!   OpenRGB marks `Static` with a per-LED colour flag but starts it in the
//!   mode-specific colour mode without any mode colours; here it starts in
//!   the per-LED colour mode, which is what the update uses either way.
//! - Pixel Display: `Clock 1` to `Clock 11` and the built-in layouts
//!   `Gaming`, `Work`, `Study`, `Cats`, `Dogs`, `Buzzwords`, `Cyberpunk` and
//!   `Spectrum`, all with a per-LED colour. A clock sends `SetScreenScene`
//!   (category 0, the clock number), a layout `SetScreenUIModel` (the layout
//!   number); both carry the LED colour (white without one).
//!
//! The speaker stores the ambient and screen settings itself.
//!
//! Difference from OpenRGB: `set_colors` always sends the Static effect at
//! full brightness, with the ambient speed 1 that OpenRGB also sends for the
//! Static mode.

use std::io;
use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const EDIFIER_VID: u16 = 0x2D99;
const PIXELBAR_PID: u16 = 0xA106;
const PIXELBAR_INTERFACE: u8 = 4;
const PIXELBAR_USAGE_PAGE: u16 = 0xFF14;
const PIXELBAR_USAGE: u16 = 0x01;

const DRIVER_NAME: &str = "edifier_halo";
const VENDOR: &str = "Edifier";
const AMBIENT_NAME: &str = "Edifier Halo Pixelbar - Light Effects";
const SCREEN_NAME: &str = "Edifier Halo Pixelbar - Pixel Display";
const SCREEN_ID_SUFFIX: &str = "#screen";

const PACKET_LEN: usize = 64;
const COMMAND_AMBIENT: u8 = 0x6B;
const COMMAND_SCREEN: u8 = 0xEF;

/// `EDIFIER_HALO_AMBIENT_MODE_*`.
const AMBIENT_MODE_BREATHING: u32 = 1;
const AMBIENT_MODE_TIDE: u32 = 2;
const AMBIENT_MODE_STATIC: u32 = 3;
const AMBIENT_MODE_RIPPLE: u32 = 4;
const AMBIENT_MODE_FLOW: u32 = 5;
const AMBIENT_MODE_DYNAMIC: u32 = 6;
/// `EDIFIER_HALO_AMBIENT_SPEED_SLOWEST` and `_FASTEST`.
const AMBIENT_SPEED_SLOWEST: u32 = 1;
const AMBIENT_SPEED_FASTEST: u32 = 10;
/// `EDIFIER_HALO_AMBIENT_BRIGHTNESS_LOWEST` and `_HIGHEST`: steps, not raw
/// values.
const AMBIENT_BRIGHTNESS_LOWEST: u32 = 1;
const AMBIENT_BRIGHTNESS_HIGHEST: u32 = 3;
/// The ambient light mode `set_colors` uses.
const AMBIENT_MODE_COLORS: u8 = AMBIENT_MODE_STATIC as u8;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EdifierHalo)]
}

/// Where packets go; the hidraw node, or a recorder in tests.
trait Output: Send {
    fn send(&mut self, packet: &[u8]) -> io::Result<usize>;
}

impl Output for HidDevice {
    fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
        self.write(packet)
    }
}

/// A 64-byte packet around `payload` (at most 57 bytes).
fn build_packet(command: u8, payload: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    let size = payload.len().min(PACKET_LEN - 7);

    packet[0] = 0x2E;
    packet[1] = 0xAA;
    packet[2] = 0xEC;
    packet[3] = command;
    packet[4] = (size >> 8) as u8;
    packet[5] = size as u8;
    packet[6..6 + size].copy_from_slice(&payload[..size]);

    let sum = packet[1..6 + size]
        .iter()
        .fold(0u8, |sum, &byte| sum.wrapping_add(byte));
    packet[6 + size] = sum;
    packet
}

/// `SetAmbientLightPower`.
fn ambient_power_packet(enabled: bool) -> [u8; PACKET_LEN] {
    build_packet(
        COMMAND_AMBIENT,
        &[0x00, 0x00, 0x00, 0x00, u8::from(enabled), 0xFF, 0xFF],
    )
}

/// `SetAmbientLight`: `brightness` is the step (1 to 3, anything else sends
/// the highest), `speed` is clamped to 1..=10.
fn ambient_packet(effect: u8, color: Rgb, brightness: u8, speed: u8) -> [u8; PACKET_LEN] {
    let raw_brightness = match brightness {
        1 => 0x14,
        2 => 0x28,
        _ => 0x3C,
    };

    build_packet(
        COMMAND_AMBIENT,
        &[
            0x13,
            effect,
            color.r,
            color.g,
            color.b,
            raw_brightness,
            speed.clamp(AMBIENT_SPEED_SLOWEST as u8, AMBIENT_SPEED_FASTEST as u8),
        ],
    )
}

/// `SetAmbientLight` with the Static effect at the highest brightness.
fn ambient_static_packet(color: Rgb) -> [u8; PACKET_LEN] {
    ambient_packet(
        AMBIENT_MODE_COLORS,
        color,
        AMBIENT_BRIGHTNESS_HIGHEST as u8,
        AMBIENT_SPEED_SLOWEST as u8,
    )
}

/// `SetPixelScreenColor`.
fn screen_color_packet(color: Rgb) -> [u8; PACKET_LEN] {
    build_packet(COMMAND_SCREEN, &[0x03, color.r, color.g, color.b])
}

/// `SetScreenUIModel`.
fn screen_layout_packet(layout: u8, color: Rgb) -> [u8; PACKET_LEN] {
    build_packet(
        COMMAND_SCREEN,
        &[
            0x02, color.r, color.g, color.b, 0x00, 0x01, layout, 0xFF, 0xFF,
        ],
    )
}

/// `SetScreenScene`.
fn screen_scene_packet(category: u8, index: u8, color: Rgb) -> [u8; PACKET_LEN] {
    build_packet(
        COMMAND_SCREEN,
        &[
            0x01, color.r, color.g, color.b, 0x00, 0x01, category, index, 0xFF,
        ],
    )
}

/// The modes of `RGBController_EdifierHaloPixelbarAmbient`, in its order.
fn ambient_modes() -> Vec<ModeInfo> {
    let flags = ModeFlags::AUTOMATIC_SAVE;
    let effect = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_speed(
                AMBIENT_SPEED_SLOWEST,
                AMBIENT_SPEED_FASTEST,
                AMBIENT_SPEED_FASTEST,
            )
            .with_brightness(
                AMBIENT_BRIGHTNESS_LOWEST,
                AMBIENT_BRIGHTNESS_HIGHEST,
                AMBIENT_BRIGHTNESS_HIGHEST,
            )
            .with_flags(flags)
    };

    vec![
        effect("Breathing", AMBIENT_MODE_BREATHING).with_per_led_colors(),
        effect("Rainbow", AMBIENT_MODE_TIDE),
        ModeInfo::new("Static", AMBIENT_MODE_STATIC)
            .with_brightness(
                AMBIENT_BRIGHTNESS_LOWEST,
                AMBIENT_BRIGHTNESS_HIGHEST,
                AMBIENT_BRIGHTNESS_HIGHEST,
            )
            .with_per_led_colors()
            .with_flags(flags),
        effect("Glittering and colorful", AMBIENT_MODE_RIPPLE),
        effect("Light-flow", AMBIENT_MODE_FLOW),
        effect("Dynamic Shadows", AMBIENT_MODE_DYNAMIC),
    ]
}

/// The built-in layouts of the pixel display after the clocks: name and
/// category number (`categories` of `RGBController_EdifierHaloPixelbarScreen`).
const SCREEN_LAYOUTS: [(&str, u32); 8] = [
    ("Gaming", 1),
    ("Work", 2),
    ("Study", 3),
    ("Cats", 4),
    ("Dogs", 5),
    ("Buzzwords", 6),
    ("Cyberpunk", 7),
    ("Spectrum", 8),
];

/// The modes of `RGBController_EdifierHaloPixelbarScreen`, in its order.
/// The value is `category << 8 | index`; clocks are category 0.
fn screen_modes() -> Vec<ModeInfo> {
    let clocks = (0..11u32).map(|index| ModeInfo::new(format!("Clock {}", index + 1), index));
    let layouts = SCREEN_LAYOUTS
        .iter()
        .map(|&(name, category)| ModeInfo::new(name, category << 8));

    clocks
        .chain(layouts)
        .map(ModeInfo::with_per_led_colors)
        .collect()
}

fn is_pixelbar(info: &HidDeviceInfo) -> bool {
    info.matches(EDIFIER_VID, PIXELBAR_PID)
        && info.interface_number == Some(PIXELBAR_INTERFACE)
        && info.has_usage(PIXELBAR_USAGE_PAGE, PIXELBAR_USAGE)
}

/// One id per node; a second node with the same base id gets `#2`, ...
fn assign_ids<'a>(nodes: &[&'a HidDeviceInfo]) -> Vec<(&'a HidDeviceInfo, String)> {
    let mut result: Vec<(&HidDeviceInfo, String)> = Vec::new();

    for node in nodes {
        let base = node.stable_id();
        let prefix = format!("{base}#");
        let taken = result
            .iter()
            .filter(|(_, id)| *id == base || id.starts_with(&prefix))
            .count();
        let id = if taken == 0 {
            base
        } else {
            format!("{base}#{}", taken + 1)
        };

        result.push((node, id));
    }

    result
}

fn make_info(id: String, name: &str, zone: &str, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(zone, 1)],
    }
}

type SharedOutput<T> = Arc<Mutex<T>>;

fn lock<T>(output: &Mutex<T>) -> MutexGuard<'_, T> {
    output
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn send_packet<T: Output>(output: &Mutex<T>, packet: &[u8; PACKET_LEN]) -> Result<(), Error> {
    let written = lock(output)
        .send(packet)
        .map_err(|err| Error::io("Edifier Halo write", err))?;

    if written == PACKET_LEN {
        Ok(())
    } else {
        Err(Error::protocol(format!(
            "short write to the Edifier Halo ({written}/{PACKET_LEN} bytes)"
        )))
    }
}

struct AmbientLight<T: Output> {
    info: DeviceInfo,
    output: SharedOutput<T>,
}

impl<T: Output> Device for AmbientLight<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        send_packet(&self.output, &ambient_power_packet(true))?;
        send_packet(&self.output, &ambient_static_packet(color))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        ambient_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = ambient_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        let packet = ambient_packet(
            mode.value as u8,
            color,
            settings.brightness as u8,
            settings.speed as u8,
        );

        send_packet(&self.output, &ambient_power_packet(true))?;
        send_packet(&self.output, &packet)
    }
}

struct PixelDisplay<T: Output> {
    info: DeviceInfo,
    output: SharedOutput<T>,
}

impl<T: Output> Device for PixelDisplay<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::WHITE);

        send_packet(&self.output, &screen_color_packet(color))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        screen_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = screen_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;
        let color = colors.first().copied().unwrap_or(Rgb::WHITE);
        let category = (mode.value >> 8) as u8;
        let number = (mode.value & 0xFF) as u8;
        let packet = if category == 0 {
            screen_scene_packet(0, number, color)
        } else {
            screen_layout_packet(category, color)
        };

        send_packet(&self.output, &packet)
    }
}

struct EdifierHalo;

impl Driver for EdifierHalo {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_pixelbar(info))
            .cloned()
            .collect();
        let refs: Vec<&HidDeviceInfo> = candidates.iter().collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in assign_ids(&refs) {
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
            let output: SharedOutput<HidDevice> = Arc::new(Mutex::new(io));

            devices.push(Box::new(AmbientLight {
                info: make_info(id.clone(), AMBIENT_NAME, "Light Effects", node),
                output: Arc::clone(&output),
            }));
            devices.push(Box::new(PixelDisplay {
                info: make_info(
                    format!("{id}{SCREEN_ID_SUFFIX}"),
                    SCREEN_NAME,
                    "Screen Color",
                    node,
                ),
                output,
            }));
            ctx.log(format!("Edifier Halo PixelBar at {path}"));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let screen = match controller.name.as_str() {
        AMBIENT_NAME => false,
        SCREEN_NAME => true,
        _ => return None,
    };
    let path = Path::new(controller.hid_path()?);
    let candidates: Vec<&HidDeviceInfo> = nodes.iter().filter(|node| is_pixelbar(node)).collect();
    let (_, id) = assign_ids(&candidates)
        .into_iter()
        .find(|(node, _)| node.path == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let id = if screen {
        format!("{id}{SCREEN_ID_SUFFIX}")
    } else {
        id
    };

    Some(DeviceConfig::new(id, controller.name.clone(), colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Vec<u8>>,
    }

    impl Output for Recorder {
        fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
            self.sent.push(packet.to_vec());
            Ok(packet.len())
        }
    }

    fn node(path: &str, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: EDIFIER_VID,
            product_id: PIXELBAR_PID,
            interface_number: interface,
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[test]
    fn packet_framing_and_checksum() {
        let packet = screen_color_packet(Rgb::new(1, 2, 3));

        // 0xAA + 0xEC + 0xEF + 0x00 + 0x04 + 0x03 + 1 + 2 + 3 = 0x292
        assert_eq!(
            &packet[..11],
            &[0x2E, 0xAA, 0xEC, 0xEF, 0x00, 0x04, 0x03, 1, 2, 3, 0x92]
        );
        assert!(packet[11..].iter().all(|&b| b == 0));
    }

    /// Sum of bytes 1..end, modulo 256.
    fn checksum(packet: &[u8], end: usize) -> u8 {
        packet[1..end].iter().fold(0u8, |s, &b| s.wrapping_add(b))
    }

    #[test]
    fn ambient_packets() {
        let power = ambient_power_packet(true);
        assert_eq!(
            &power[..14],
            &[
                0x2E,
                0xAA,
                0xEC,
                0x6B,
                0x00,
                0x07,
                0x00,
                0x00,
                0x00,
                0x00,
                0x01,
                0xFF,
                0xFF,
                checksum(&power, 13)
            ]
        );
        assert_eq!(ambient_power_packet(false)[10], 0x00);

        let light = ambient_static_packet(Rgb::new(0x10, 0x20, 0x30));
        assert_eq!(
            &light[..14],
            &[
                0x2E,
                0xAA,
                0xEC,
                0x6B,
                0x00,
                0x07,
                0x13,
                0x03,
                0x10,
                0x20,
                0x30,
                0x3C,
                0x01,
                checksum(&light, 13)
            ]
        );
    }

    fn devices() -> (
        AmbientLight<Recorder>,
        PixelDisplay<Recorder>,
        SharedOutput<Recorder>,
    ) {
        let output = Arc::new(Mutex::new(Recorder::default()));
        let info = node("/dev/hidraw3", Some(4), 0xFF14);

        (
            AmbientLight {
                info: make_info("a".into(), AMBIENT_NAME, "Light Effects", &info),
                output: Arc::clone(&output),
            },
            PixelDisplay {
                info: make_info("a#screen".into(), SCREEN_NAME, "Screen Color", &info),
                output: Arc::clone(&output),
            },
            output,
        )
    }

    #[test]
    fn ambient_mode_list() {
        let (ambient, ..) = devices();
        let modes = ambient.modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            names,
            [
                "Breathing",
                "Rainbow",
                "Static",
                "Glittering and colorful",
                "Light-flow",
                "Dynamic Shadows"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 2, 3, 4, 5, 6]);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert!(modes.iter().all(|mode| !mode.requires_entire_device()));

        let breathing = &modes[0];
        assert_eq!((breathing.speed_min, breathing.speed_max), (1, 10));
        assert_eq!(breathing.defaults.speed, 10);
        assert_eq!((breathing.brightness_min, breathing.brightness_max), (1, 3));
        assert_eq!(breathing.defaults.brightness, 3);
        assert_eq!(breathing.defaults.color_mode, ColorMode::PerLed);

        let rainbow = &modes[1];
        assert_eq!(rainbow.color_modes(), [ColorMode::None]);

        let fixed = &modes[2];
        assert!(!fixed.has_speed() && fixed.has_brightness());
        assert_eq!(fixed.defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn screen_mode_list() {
        let (_, screen, _) = devices();
        let modes = screen.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 19);
        assert_eq!(modes[0].name, "Clock 1");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[10].name, "Clock 11");
        assert_eq!(modes[10].value, 10);
        assert_eq!(modes[11].name, "Gaming");
        assert_eq!(modes[11].value, 0x100);
        assert_eq!(modes[18].name, "Spectrum");
        assert_eq!(modes[18].value, 0x800);
        assert!(modes.iter().all(|mode| {
            mode.flags == ModeFlags::PER_LED_COLOR && mode.defaults.color_mode == ColorMode::PerLed
        }));
    }

    #[test]
    fn ambient_modes_send_power_and_effect() {
        let (mut ambient, _, output) = devices();
        let modes = ambient.modes();
        let color = [Rgb::new(0x10, 0x20, 0x30)];

        // Breathing at speed 4, brightness step 2
        let settings = modes[0].settings(&ModeChoice {
            speed: Some(4),
            brightness: Some(2),
            ..ModeChoice::new("Breathing")
        });
        ambient.set_mode(0, &settings, &color).unwrap();
        // Rainbow with the initial settings (speed 10, brightness 3)
        ambient.set_mode(1, &modes[1].defaults, &color).unwrap();
        // Static: no speed, the packet carries 1; brightness step 1
        let settings = modes[2].settings(&ModeChoice {
            brightness: Some(1),
            ..ModeChoice::new("Static")
        });
        ambient.set_mode(2, &settings, &color).unwrap();
        assert!(ambient.set_mode(6, &settings, &color).is_err());

        let sent = &output.lock().unwrap().sent;
        assert_eq!(sent.len(), 6);
        assert_eq!(sent[0], ambient_power_packet(true).to_vec());
        assert_eq!(
            &sent[1][..14],
            &[
                0x2E,
                0xAA,
                0xEC,
                0x6B,
                0x00,
                0x07,
                0x13,
                0x01,
                0x10,
                0x20,
                0x30,
                0x28,
                0x04,
                checksum(&sent[1], 13)
            ]
        );
        assert_eq!(sent[3], ambient_packet(2, color[0], 3, 10).to_vec());
        assert_eq!(&sent[3][11..13], &[0x3C, 10]);
        assert_eq!(sent[5], ambient_packet(3, color[0], 1, 1).to_vec());
        assert_eq!(&sent[5][11..13], &[0x14, 1]);
    }

    #[test]
    fn static_mode_matches_set_colors() {
        let (mut ambient, _, output) = devices();
        let modes = ambient.modes();
        let color = [Rgb::new(9, 8, 7)];

        ambient.set_mode(2, &modes[2].defaults, &color).unwrap();
        ambient.set_colors(&color).unwrap();

        let sent = &output.lock().unwrap().sent;
        assert_eq!(sent[..2], sent[2..]);
    }

    #[test]
    fn screen_modes_send_scenes_and_layouts() {
        let (_, mut screen, output) = devices();
        let modes = screen.modes();
        let color = [Rgb::new(1, 2, 3)];

        screen.set_mode(2, &modes[2].defaults, &color).unwrap();
        screen.set_mode(12, &modes[12].defaults, &color).unwrap();
        // No colour: white
        screen.set_mode(18, &modes[18].defaults, &[]).unwrap();
        assert!(screen.set_mode(19, &modes[0].defaults, &color).is_err());

        let sent = &output.lock().unwrap().sent;
        assert_eq!(sent.len(), 3);
        // Clock 3: SetScreenScene(0, 2)
        assert_eq!(
            &sent[0][..17],
            &[
                0x2E,
                0xAA,
                0xEC,
                0xEF,
                0x00,
                0x09,
                0x01,
                1,
                2,
                3,
                0x00,
                0x01,
                0x00,
                0x02,
                0xFF,
                checksum(&sent[0], 15),
                0x00
            ]
        );
        // Work: SetScreenUIModel(2)
        assert_eq!(
            &sent[1][..16],
            &[
                0x2E,
                0xAA,
                0xEC,
                0xEF,
                0x00,
                0x09,
                0x02,
                1,
                2,
                3,
                0x00,
                0x01,
                0x02,
                0xFF,
                0xFF,
                checksum(&sent[1], 15)
            ]
        );
        // Spectrum, white
        assert_eq!(sent[2], screen_layout_packet(8, Rgb::WHITE).to_vec());
        assert_eq!(&sent[2][6..10], &[0x02, 0xFF, 0xFF, 0xFF]);
    }

    #[test]
    fn checksum_wraps() {
        let packet = build_packet(0xEF, &[0xFF; 10]);
        let expected = (0xAAu32 + 0xEC + 0xEF + 10 + 10 * 0xFF) as u8;
        assert_eq!(packet[16], expected);
    }

    #[test]
    fn detector_matches_interface_and_usage() {
        assert!(is_pixelbar(&node("/dev/hidraw3", Some(4), 0xFF14)));
        assert!(!is_pixelbar(&node("/dev/hidraw3", Some(3), 0xFF14)));
        assert!(!is_pixelbar(&node("/dev/hidraw3", Some(4), 0xFF00)));
        assert!(!is_pixelbar(&node("/dev/hidraw3", None, 0xFF14)));

        let mut other = node("/dev/hidraw3", Some(4), 0xFF14);
        other.product_id = 0xA107;
        assert!(!is_pixelbar(&other));
    }

    #[test]
    fn devices_write_expected_packets() {
        let output = Arc::new(Mutex::new(Recorder::default()));
        let info = node("/dev/hidraw3", Some(4), 0xFF14);
        let mut ambient = AmbientLight {
            info: make_info("a".into(), AMBIENT_NAME, "Light Effects", &info),
            output: Arc::clone(&output),
        };
        let mut screen = PixelDisplay {
            info: make_info("a#screen".into(), SCREEN_NAME, "Screen Color", &info),
            output: Arc::clone(&output),
        };

        ambient.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        screen.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        let sent = &output.lock().unwrap().sent;
        assert_eq!(sent.len(), 3);
        assert_eq!(sent[0], ambient_power_packet(true).to_vec());
        assert_eq!(sent[1], ambient_static_packet(Rgb::new(9, 8, 7)).to_vec());
        assert_eq!(sent[2], screen_color_packet(Rgb::new(1, 2, 3)).to_vec());
        assert_eq!(
            ambient.info().zones,
            vec![ZoneInfo::fixed("Light Effects", 1)]
        );
        assert_eq!(screen.info().led_count(), 1);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let info = node("/dev/hidraw3", Some(4), 0xFF14);
        let color = Rgb::new(9, 8, 7);
        let build = |output: &SharedOutput<Recorder>| {
            (
                AmbientLight {
                    info: make_info("a".into(), AMBIENT_NAME, "Light Effects", &info),
                    output: Arc::clone(output),
                },
                PixelDisplay {
                    info: make_info("a#screen".into(), SCREEN_NAME, "Screen Color", &info),
                    output: Arc::clone(output),
                },
            )
        };
        let fresh_output = Arc::new(Mutex::new(Recorder::default()));
        let (mut fresh_ambient, mut fresh_screen) = build(&fresh_output);
        fresh_ambient.set_colors(&[color]).unwrap();
        let ambient_sent = std::mem::take(&mut lock(&fresh_output).sent);
        fresh_screen.set_colors(&[color]).unwrap();
        let screen_sent = std::mem::take(&mut lock(&fresh_output).sent);

        let output = Arc::new(Mutex::new(Recorder::default()));
        let (mut ambient, mut screen) = build(&output);

        // The ambient light: back to the Static effect with the colour
        let breathing = find_mode(&ambient.modes(), "Breathing").unwrap();
        let settings = ambient.modes()[breathing].defaults.clone();
        ambient.set_mode(breathing, &settings, &[color]).unwrap();
        lock(&output).sent.clear();
        ambient.set_colors(&[color]).unwrap();
        assert_eq!(lock(&output).sent, ambient_sent);
        assert_eq!(lock(&output).sent[1][7], AMBIENT_MODE_STATIC as u8);

        // The pixel display has no colour mode of its own: the colour
        // command is the same after a scene or layout as on a fresh device
        for name in ["Clock 3", "Cyberpunk"] {
            let index = find_mode(&screen.modes(), name).unwrap();
            let settings = screen.modes()[index].defaults.clone();
            screen.set_mode(index, &settings, &[color]).unwrap();
            lock(&output).sent.clear();
            screen.set_colors(&[color]).unwrap();
            assert_eq!(lock(&output).sent, screen_sent);
        }
    }

    #[test]
    fn short_writes_are_errors() {
        struct Short;

        impl Output for Short {
            fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
                Ok(packet.len() - 1)
            }
        }

        let output = Mutex::new(Short);
        assert!(send_packet(&output, &screen_color_packet(Rgb::BLACK)).is_err());
    }

    #[test]
    fn ids_and_import() {
        let nodes = vec![
            node("/dev/hidraw3", Some(4), 0xFF14),
            node("/dev/hidraw4", Some(3), 0xFF14),
        ];
        let controller = OpenRgbController {
            name: SCREEN_NAME.to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            colors: vec![Rgb::new(5, 6, 7)],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:2d99:a106:ABC123#screen");
        assert_eq!(config.colors, vec![Rgb::new(5, 6, 7)]);

        let ambient = OpenRgbController {
            name: AMBIENT_NAME.to_string(),
            ..controller.clone()
        };
        assert_eq!(
            import_with(&ambient, &nodes).unwrap().id,
            "hid:2d99:a106:ABC123"
        );

        let wrong_node = OpenRgbController {
            location: "HID: /dev/hidraw4".to_string(),
            ..controller.clone()
        };
        assert!(import_with(&wrong_node, &nodes).is_none());

        let other = OpenRgbController {
            name: "Something else".to_string(),
            ..controller
        };
        assert!(import_with(&other, &nodes).is_none());
    }
}
