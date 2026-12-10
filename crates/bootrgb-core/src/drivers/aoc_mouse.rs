// SPDX-License-Identifier: GPL-2.0-or-later
//
//! AOC GM500 gaming mouse (logo and scroll wheel) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/AOCMouseController`
//! (Adam Honse, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU("AOC GM500", ..., 0x3938, 0x1179, 1,
//! 0xFF19, 0xFF19)`: vendor 0x3938, product 0x1179, USB interface 1, usage
//! page 0xFF19, usage 0xFF19. The node is opened (as OpenRGB does) and
//! nothing is written. Detection is identical in a dry run.
//!
//! # Writes
//!
//! `set_colors` sends one 60-byte feature report (report id 0x20) in the
//! static single colour mode ("Direct") at the highest brightness: the
//! logo colour at offset 0x33 and the scroll wheel colour at 0x36, both
//! `R G B`. The mouse has no save command in OpenRGB and none is sent here.
//!
//! # Modes
//!
//! The seven modes of OpenRGB's `RGBController_AOCMouse` (Direct, Spectrum
//! Cycle, Breathing, Flashing, Wave, Rainbow Wave, DPI). Every mode except
//! Direct is the same 60-byte packet with another mode byte, speed
//! (3 = slowest, 1 = fastest), brightness (0-3) and direction (OpenRGB maps
//! left to counter-clockwise, everything else to clockwise); the two zone
//! colours go in as they are. Breathing and Flashing switch to their
//! random-colour firmware modes (0x81, 0x82) in the random colour mode. The
//! mouse has no zone modes and no save command, and `set_mode` sends none.

use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "aoc_mouse";
const VENDOR: &str = "AOC";
const MODEL_NAME: &str = "AOC GM500";

const AOC_VID: u16 = 0x3938;
const AOC_GM500_PID: u16 = 0x1179;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF19;
const USAGE: u16 = 0xFF19;

const PACKET_LEN: usize = 60;

/// Effect modes (OpenRGB `AOC_MOUSE_MODE_*`). The 0x80 bit is the random
/// colour flag.
pub const MODE_STATIC_SINGLE_COLOR: u8 = 0x00;
pub const MODE_STATIC_RANDOM: u8 = 0x80;
pub const MODE_BREATHING_SINGLE_COLOR: u8 = 0x01;
pub const MODE_BREATHING_RANDOM: u8 = 0x81;
pub const MODE_BLINK_SINGLE_COLOR: u8 = 0x02;
pub const MODE_BLINK_RANDOM: u8 = 0x82;
pub const MODE_WAVE_SINGLE_COLOR: u8 = 0x03;
pub const MODE_WAVE_RANDOM: u8 = 0x83;
pub const MODE_DPI: u8 = 0x04;

pub const SPEED_SLOW: u8 = 0x03;
pub const SPEED_MEDIUM: u8 = 0x02;
pub const SPEED_FAST: u8 = 0x01;

pub const BRIGHTNESS_OFF: u8 = 0x00;
pub const BRIGHTNESS_HIGH: u8 = 0x03;

pub const DIRECTION_CLOCKWISE: u8 = 0x00;
pub const DIRECTION_COUNTERCLOCKWISE: u8 = 0x01;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AocMouse)]
}

/// The mode packet (OpenRGB `AOCMouseController::SendPacket`), report id
/// 0x20 first.
pub fn build_packet(
    mode: u8,
    brightness: u8,
    speed: u8,
    direction: u8,
    logo: Rgb,
    wheel: Rgb,
) -> [u8; PACKET_LEN] {
    let mut buf = [0u8; PACKET_LEN];

    buf[0x00] = 0x20;
    buf[0x01] = 0x03;
    buf[0x02] = 0x01;
    buf[0x03] = mode;
    buf[0x04] = speed;
    buf[0x05] = brightness;
    buf[0x06] = direction;
    buf[0x07] = 0x01;
    buf[0x08] = 0x02;
    buf[0x09] = 0xFF;
    buf[0x0D] = 0x01;
    buf[0x0E] = 0x03;
    buf[0x0F] = 0xFF;
    buf[0x10] = 0x7F;
    buf[0x13] = 0x01;
    buf[0x14] = 0x04;
    buf[0x17] = 0xFF;
    buf[0x19] = 0x01;
    buf[0x1A] = 0x05;
    buf[0x1C] = 0xFF;
    buf[0x1F] = 0x01;
    buf[0x20] = 0x06;
    buf[0x21] = 0xFF;
    buf[0x23] = 0xFF;
    buf[0x25] = 0x01;
    buf[0x26] = 0x07;
    buf[0x27] = 0xFF;
    buf[0x28] = 0xFF;
    buf[0x2C] = 0x0A;
    buf[0x2D] = 0x0A;
    buf[0x30] = 0x14;
    buf[0x31] = 0x08;
    buf[0x3A] = 0x32;
    buf[0x3B] = 0x32;

    buf[0x33] = logo.r;
    buf[0x34] = logo.g;
    buf[0x35] = logo.b;
    buf[0x36] = wheel.r;
    buf[0x37] = wheel.g;
    buf[0x38] = wheel.b;

    buf
}

/// The packet `set_colors` sends (OpenRGB `SendDirect`): the static single
/// colour mode at the highest brightness. Every packet carries its mode
/// byte, so it ends whatever effect the mouse was running.
fn colors_packet(logo: Rgb, wheel: Rgb) -> [u8; PACKET_LEN] {
    build_packet(
        MODE_STATIC_SINGLE_COLOR,
        BRIGHTNESS_HIGH,
        SPEED_MEDIUM,
        DIRECTION_CLOCKWISE,
        logo,
        wheel,
    )
}

/// The lighting modes, in the order of OpenRGB's `RGBController_AOCMouse`.
fn mode_list() -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(BRIGHTNESS_OFF),
            u32::from(BRIGHTNESS_HIGH),
            u32::from(BRIGHTNESS_HIGH),
        )
    };
    let speed = |mode: ModeInfo| {
        mode.with_speed(
            u32::from(SPEED_SLOW),
            u32::from(SPEED_FAST),
            u32::from(SPEED_MEDIUM),
        )
    };

    vec![
        brightness(
            ModeInfo::new("Direct", u32::from(MODE_STATIC_SINGLE_COLOR)).with_per_led_colors(),
        ),
        speed(brightness(
            ModeInfo::new("Spectrum Cycle", u32::from(MODE_STATIC_RANDOM)).with_random_colors(),
        )),
        speed(brightness(
            ModeInfo::new("Breathing", u32::from(MODE_BREATHING_SINGLE_COLOR))
                .with_per_led_colors()
                .with_random_colors(),
        )),
        speed(brightness(
            ModeInfo::new("Flashing", u32::from(MODE_BLINK_SINGLE_COLOR))
                .with_per_led_colors()
                .with_random_colors(),
        )),
        speed(brightness(
            ModeInfo::new("Wave", u32::from(MODE_WAVE_SINGLE_COLOR))
                .with_per_led_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        )),
        speed(brightness(
            ModeInfo::new("Rainbow Wave", u32::from(MODE_WAVE_RANDOM))
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        )),
        brightness(ModeInfo::new("DPI", u32::from(MODE_DPI)).with_random_colors()),
    ]
}

/// The packet OpenRGB's `DeviceUpdateMode()` sends for a mode other than
/// Direct: the firmware mode is the random variant for Breathing and
/// Flashing in the random colour mode, and left means counter-clockwise.
fn mode_packet(
    mode: &ModeInfo,
    settings: &ModeSettings,
    logo: Rgb,
    wheel: Rgb,
) -> [u8; PACKET_LEN] {
    let mut value = mode.value as u8;

    if settings.color_mode == ColorMode::Random {
        value = match value {
            MODE_BREATHING_SINGLE_COLOR => MODE_BREATHING_RANDOM,
            MODE_BLINK_SINGLE_COLOR => MODE_BLINK_RANDOM,
            other => other,
        };
    }

    let direction = if settings.direction == Direction::Left {
        DIRECTION_COUNTERCLOCKWISE
    } else {
        DIRECTION_CLOCKWISE
    };

    build_packet(
        value,
        settings.brightness as u8,
        settings.speed as u8,
        direction,
        logo,
        wheel,
    )
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(AOC_VID, AOC_GM500_PID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct AocMouse;

impl Driver for AocMouse {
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
        let mut ids: Vec<String> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let handle = match info.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let id = unique_id(&mut ids, info.stable_id());
            devices.push(Box::new(AocMouseDevice::new(handle, info, id)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when the id is already taken.
fn unique_id(taken: &mut Vec<String>, base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();
    let id = if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    };

    taken.push(id.clone());
    id
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != MODEL_NAME || controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_supported(node))?;
    let colors = controller.effective_colors();

    (colors.len() == 2).then(|| DeviceConfig::new(node.stable_id(), MODEL_NAME, colors))
}

struct AocMouseDevice {
    info: DeviceInfo,
    handle: HidDevice,
}

impl AocMouseDevice {
    fn new(handle: HidDevice, node: &HidDeviceInfo, id: String) -> AocMouseDevice {
        AocMouseDevice {
            info: DeviceInfo {
                id,
                name: MODEL_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Mouse,
                location: node.location(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![
                    ZoneInfo::fixed("Logo", 1),
                    ZoneInfo::fixed("Scroll Wheel", 1),
                ],
            },
            handle,
        }
    }
}

impl Device for AocMouseDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [logo, wheel] = colors else {
            return Err(Error::config(format!(
                "{MODEL_NAME} takes 2 colours, got {}",
                colors.len()
            )));
        };

        self.handle
            .send_feature_report(&colors_packet(*logo, *wheel))
            .map(|_| ())
            .map_err(|err| Error::io("AOC mouse: sending the colour packet", err))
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
        let modes = mode_list();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported("AOC mouse: no such mode"))?;

        if mode.value == u32::from(MODE_STATIC_SINGLE_COLOR) {
            return self.set_colors(colors);
        }

        let [logo, wheel] = colors else {
            return Err(Error::config(format!(
                "{MODEL_NAME} takes 2 colours, got {}",
                colors.len()
            )));
        };

        self.handle
            .send_feature_report(&mode_packet(mode, settings, *logo, *wheel))
            .map(|_| ())
            .map_err(|err| Error::io("AOC mouse: sending the mode packet", err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ModeChoice};
    use std::path::PathBuf;

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: AOC_VID,
            product_id: AOC_GM500_PID,
            interface_number: interface,
            serial: String::new(),
            name: "AOC GM500".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_interface_and_usage() {
        assert!(is_supported(&node(Some(1), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(0), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(None, 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(1), 0xFF19, 0x01)));
        assert!(!is_supported(&node(Some(1), 0x01, 0xFF19)));
    }

    #[test]
    fn packet_layout() {
        let packet = build_packet(
            MODE_STATIC_SINGLE_COLOR,
            BRIGHTNESS_HIGH,
            SPEED_MEDIUM,
            DIRECTION_CLOCKWISE,
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
        );

        assert_eq!(packet.len(), 60);
        assert_eq!(
            &packet[..10],
            &[0x20, 0x03, 0x01, 0x00, 0x02, 0x03, 0x00, 0x01, 0x02, 0xFF]
        );
        assert_eq!(&packet[0x0D..0x11], &[0x01, 0x03, 0xFF, 0x7F]);
        assert_eq!(&packet[0x30..0x39], &[0x14, 0x08, 0, 1, 2, 3, 4, 5, 6]);
        assert_eq!(&packet[0x3A..], &[0x32, 0x32]);
        // Nothing but the documented offsets is set
        assert_eq!(packet.iter().filter(|byte| **byte != 0).count(), 38);
    }

    #[test]
    fn mode_lists_are_consistent() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(
            modes
                .iter()
                .map(|mode| mode.name.as_str())
                .collect::<Vec<_>>(),
            [
                "Direct",
                "Spectrum Cycle",
                "Breathing",
                "Flashing",
                "Wave",
                "Rainbow Wave",
                "DPI"
            ]
        );
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::Random);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::PerLed);
        assert_eq!((modes[2].speed_min, modes[2].speed_max), (3, 1));
        assert_eq!(modes[2].defaults.speed, 2);
        assert_eq!(modes[2].defaults.brightness, 3);
        assert!(modes[4].has(ModeFlags::DIRECTION_LR));
        assert!(!modes[6].has_speed());
    }

    #[test]
    fn mode_packets_follow_openrgb() {
        let modes = mode_list();
        let logo = Rgb::new(1, 2, 3);
        let wheel = Rgb::new(4, 5, 6);

        // Spectrum Cycle: random colours, default speed and brightness,
        // direction left (OpenRGB's zero) = counter-clockwise
        let settings = modes[1].settings(&ModeChoice::new("Spectrum Cycle"));
        let packet = mode_packet(&modes[1], &settings, logo, wheel);
        assert_eq!(&packet[..7], &[0x20, 0x03, 0x01, 0x80, 0x02, 0x03, 0x01]);
        assert_eq!(&packet[0x33..0x39], &[1, 2, 3, 4, 5, 6]);

        // Breathing, per-LED colours: speed, brightness, mode byte 0x01
        let choice = ModeChoice {
            speed: Some(3),
            brightness: Some(1),
            ..ModeChoice::new("Breathing")
        };
        let settings = modes[2].settings(&choice);
        let packet = mode_packet(&modes[2], &settings, logo, wheel);
        assert_eq!(&packet[..7], &[0x20, 0x03, 0x01, 0x01, 0x03, 0x01, 0x01]);

        // Breathing and Flashing in random colours use 0x81 and 0x82
        let choice = ModeChoice {
            color_mode: Some(ColorMode::Random),
            ..ModeChoice::new("Breathing")
        };
        let settings = modes[2].settings(&choice);
        assert_eq!(mode_packet(&modes[2], &settings, logo, wheel)[3], 0x81);
        let choice = ModeChoice {
            color_mode: Some(ColorMode::Random),
            ..ModeChoice::new("Flashing")
        };
        let settings = modes[3].settings(&choice);
        assert_eq!(mode_packet(&modes[3], &settings, logo, wheel)[3], 0x82);

        // Wave to the right is clockwise
        let choice = ModeChoice {
            direction: Some(Direction::Right),
            ..ModeChoice::new("Wave")
        };
        let settings = modes[4].settings(&choice);
        let packet = mode_packet(&modes[4], &settings, logo, wheel);
        assert_eq!(&packet[..7], &[0x20, 0x03, 0x01, 0x03, 0x02, 0x03, 0x00]);

        // Rainbow Wave and DPI keep their values in the random colour mode
        let settings = modes[5].settings(&ModeChoice::new("Rainbow Wave"));
        assert_eq!(mode_packet(&modes[5], &settings, logo, wheel)[3], 0x83);
        let settings = modes[6].settings(&ModeChoice::new("DPI"));
        let packet = mode_packet(&modes[6], &settings, logo, wheel);
        assert_eq!(&packet[3..7], &[0x04, 0x00, 0x03, 0x01]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The device keeps no state: every packet carries its own mode byte,
        // so set_colors after any effect sends what a fresh instance sends
        // (the static single colour mode) and the effect stops
        let modes = mode_list();
        let logo = Rgb::new(1, 2, 3);
        let wheel = Rgb::new(4, 5, 6);
        let colors = colors_packet(logo, wheel);

        assert_eq!(
            colors,
            build_packet(
                MODE_STATIC_SINGLE_COLOR,
                BRIGHTNESS_HIGH,
                SPEED_MEDIUM,
                DIRECTION_CLOCKWISE,
                logo,
                wheel
            )
        );
        assert_eq!(&colors[0x33..0x39], &[1, 2, 3, 4, 5, 6]);

        for mode in modes.iter().skip(1) {
            let settings = mode.settings(&ModeChoice::new(&mode.name));
            let packet = mode_packet(mode, &settings, logo, wheel);

            assert_ne!(packet[3], MODE_STATIC_SINGLE_COLOR, "{}", mode.name);
            assert_ne!(packet, colors, "{}", mode.name);
        }

        // Direct goes through set_colors, which is this packet
        assert_eq!(colors[3], modes[0].value as u8);
    }

    #[test]
    fn imports_by_location() {
        let controller = OpenRgbController {
            name: "AOC GM500".into(),
            vendor: "AOC".into(),
            location: "HID: /dev/hidraw4".into(),
            colors: vec![Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)],
            ..Default::default()
        };
        let nodes = [node(Some(1), 0xFF19, 0xFF19)];
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:3938:1179:usb-0000:0d:00.0-3");
        assert_eq!(config.colors, controller.colors);

        let other = OpenRgbController {
            name: "Something else".into(),
            ..controller.clone()
        };
        assert!(import_with(&other, &nodes).is_none());
        assert!(import_with(&controller, &[]).is_none());
    }

    #[test]
    fn ids_are_made_unique() {
        let mut taken = Vec::new();
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#2");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#3");
    }
}
