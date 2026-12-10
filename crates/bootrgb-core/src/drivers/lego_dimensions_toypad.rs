// SPDX-License-Identifier: GPL-2.0-or-later
//
//! LEGO Dimensions Toypad base (Logic3, USB), three lit pads.
//!
//! Ported from OpenRGB's `LegoDimensionsToypadBaseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! activation frame, the direct colour frame and the pad layout.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR`): vendor id 0x0E6F (Logic3),
//! product id 0x0241, any interface and usage. Detection only opens the
//! hidraw node; one device is made per physical base even if the base
//! exposes several nodes.
//!
//! The base must be activated before it lights up: OpenRGB writes the
//! activation frame (command 0xB0 with the "(c) LEGO 2014" key) when it
//! creates the controller. Here it is written with the first colour write
//! instead, so detection stays read-only.
//!
//! [`Device::set_colors`] sends one 32-byte frame per pad in OpenRGB's
//! Direct mode: report id 0, 0x55, length 6, command 0xC0, 0x02, pad
//! number (1 centre, 2 left, 3 right), R, G, B and the 8-bit sum of
//! bytes 1 to 8 as checksum. The flash (0xC3) and fade (0xC2) effects of
//! OpenRGB are not used by `set_colors`. Nothing is stored in the base.
//!
//! Modes (OpenRGB `RGBController_LegoDimensionsToypadBase`): Direct (the
//! frames above), Flash (command 0xC3) and Fade (command 0xC2), each with
//! one colour and a speed from 0 to 255 (initially 127). OpenRGB sends the
//! effect frame to pad 0, which addresses all three pads, with 10 pulses.
//! The activation frame goes out first, as for colours.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0E6F;
const PRODUCT_ID: u16 = 0x0241;

const NAME: &str = "Lego Dimensions Toypad Base";
const PADS: [&str; 3] = ["Center", "Left", "Right"];

const PACKET_LENGTH: usize = 32;
const REPORT_ID: u8 = 0x55;

const ACTIVATE_COMMAND: u8 = 0xB0;
const DIRECT_COMMAND: u8 = 0xC0;
const FLASH_COMMAND: u8 = 0xC3;
const FADE_COMMAND: u8 = 0xC2;

/// OpenRGB's speed range.
const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0xFF;
/// Pulses an effect frame asks for.
const PULSES: u8 = 10;

/// "(c) LEGO 2014", the key the base wants for activation.
const ACTIVATION_KEY: &[u8; 13] = b"(c) LEGO 2014";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LegoDimensionsToypad)]
}

/// OpenRGB `Activate`.
fn activate_packet() -> [u8; PACKET_LENGTH] {
    let mut packet = [0u8; PACKET_LENGTH];
    packet[1] = REPORT_ID;
    packet[2] = 0x0F; // command length
    packet[3] = ACTIVATE_COMMAND;
    packet[4] = 0x01;
    packet[5..5 + ACTIVATION_KEY.len()].copy_from_slice(ACTIVATION_KEY);
    packet[18] = checksum(&packet[1..18]);
    packet
}

/// OpenRGB `SetDirect`: `pad` is 1 (centre), 2 (left) or 3 (right).
fn direct_packet(pad: u8, color: Rgb) -> [u8; PACKET_LENGTH] {
    let mut packet = [0u8; PACKET_LENGTH];
    packet[1] = REPORT_ID;
    packet[2] = 0x06; // command length
    packet[3] = DIRECT_COMMAND;
    packet[4] = 0x02; // constant value
    packet[5] = pad;
    packet[6] = color.r;
    packet[7] = color.g;
    packet[8] = color.b;
    packet[9] = checksum(&packet[1..9]);
    packet
}

/// OpenRGB `SetMode`: a Flash or Fade frame for `pad` (0 = all pads).
/// Other commands give a frame without parameters, as OpenRGB's does.
fn effect_packet(command: u8, pad: u8, speed: u8, color: Rgb) -> [u8; PACKET_LENGTH] {
    let mut packet = [0u8; PACKET_LENGTH];
    packet[1] = REPORT_ID;
    packet[3] = command;
    packet[5] = pad;

    match command {
        FLASH_COMMAND => {
            packet[2] = 0x09; // command length
            packet[4] = 0x1F; // constant value
            packet[6] = speed; // light on length
            packet[7] = speed; // light off length
            packet[8] = PULSES;
            packet[9] = color.r;
            packet[10] = color.g;
            packet[11] = color.b;
            packet[12] = checksum(&packet[1..12]);
        }
        FADE_COMMAND => {
            packet[2] = 0x08; // command length
            packet[4] = 0x0F; // constant value
            packet[6] = speed; // light on length
            packet[7] = PULSES;
            packet[8] = color.r;
            packet[9] = color.g;
            packet[10] = color.b;
            packet[11] = checksum(&packet[1..11]);
        }
        _ => {}
    }

    packet
}

/// The mode list of `RGBController_LegoDimensionsToypadBase`.
fn toypad_modes() -> Vec<ModeInfo> {
    let effect = |name: &str, command: u8| {
        ModeInfo::new(name, command as u32)
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_MAX / 2)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
    };

    vec![
        // OpenRGB leaves the value at 0
        ModeInfo::new("Direct", 0).with_per_led_colors(),
        effect("Flash", FLASH_COMMAND),
        effect("Fade", FADE_COMMAND),
    ]
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

/// Where packets go, so the protocol can be tested without hardware.
trait Sink {
    fn write(&mut self, packet: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn write(&mut self, packet: &[u8]) -> io::Result<()> {
        HidDevice::write(self, packet).map(|_| ())
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
}

struct LegoDimensionsToypad;

impl Driver for LegoDimensionsToypad {
    fn name(&self) -> &'static str {
        "lego_dimensions_toypad"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for node in nodes {
            let id = node.stable_id();

            // One base, several nodes
            if ids.contains(&id) || !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let handle = match node.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            ids.push(id.clone());
            devices.push(Box::new(Toypad {
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: "Logic3".to_string(),
                    kind: DeviceKind::LedStrip,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: PADS.iter().map(|pad| ZoneInfo::fixed(*pad, 1)).collect(),
                },
                sink: handle,
                active: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller to the id of the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME || controller.vendor != "Logic3" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Toypad<S: Sink> {
    info: DeviceInfo,
    sink: S,
    /// The activation frame has been sent.
    active: bool,
}

impl<S: Sink + Send> Device for Toypad<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != PADS.len() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                PADS.len(),
                colors.len()
            )));
        }

        let context = |err| Error::io(format!("{NAME}: cannot write a packet"), err);

        if !self.active {
            self.sink.write(&activate_packet()).map_err(context)?;
            self.active = true;
        }

        for (index, color) in colors.iter().enumerate() {
            self.sink
                .write(&direct_packet(index as u8 + 1, *color))
                .map_err(context)?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        toypad_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = toypad_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{NAME} has no mode {index}")))?;

        if settings.color_mode != ColorMode::ModeSpecific {
            // Direct: DeviceUpdateMode() sends nothing, the colours follow
            return self.set_colors(colors);
        }

        let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
        let packet = effect_packet(
            mode.value as u8,
            0,
            settings.speed.min(SPEED_MAX) as u8,
            color,
        );
        let context = |err| Error::io(format!("{NAME}: cannot write a packet"), err);

        if !self.active {
            self.sink.write(&activate_packet()).map_err(context)?;
            self.active = true;
        }

        self.sink.write(&packet).map_err(context)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn write(&mut self, packet: &[u8]) -> io::Result<()> {
            self.0.push(packet.to_vec());
            Ok(())
        }
    }

    fn toypad() -> Toypad<Recorder> {
        Toypad {
            info: DeviceInfo {
                id: "hid:0e6f:0241:x".into(),
                name: NAME.into(),
                vendor: "Logic3".into(),
                kind: DeviceKind::LedStrip,
                location: String::new(),
                driver: "lego_dimensions_toypad".into(),
                zones: PADS.iter().map(|pad| ZoneInfo::fixed(*pad, 1)).collect(),
            },
            sink: Recorder::default(),
            active: false,
        }
    }

    #[test]
    fn activation_frame_is_openrgbs() {
        let packet = activate_packet();

        assert_eq!(packet.len(), 32);
        assert_eq!(
            &packet[..19],
            [
                0x00, 0x55, 0x0F, 0xB0, 0x01, 0x28, 0x63, 0x29, 0x20, 0x4C, 0x45, 0x47, 0x4F, 0x20,
                0x32, 0x30, 0x31, 0x34, 0xF7
            ]
        );
        assert!(packet[19..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn direct_frame_layout_and_checksum() {
        let packet = direct_packet(2, Rgb::new(0x10, 0x20, 0x30));

        assert_eq!(
            &packet[..10],
            [0x00, 0x55, 0x06, 0xC0, 0x02, 0x02, 0x10, 0x20, 0x30, 0x7F]
        );
        assert!(packet[10..].iter().all(|&byte| byte == 0));

        // The checksum wraps
        let packet = direct_packet(3, Rgb::WHITE);
        assert_eq!(packet[9], 0x1D);
    }

    #[test]
    fn activates_once_then_sets_three_pads() {
        let mut toypad = toypad();
        toypad
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)])
            .unwrap();
        toypad.set_colors(&[Rgb::BLACK; 3]).unwrap();

        let writes = &toypad.sink.0;
        assert_eq!(writes.len(), 1 + 3 + 3);
        assert_eq!(writes[0][3], ACTIVATE_COMMAND);
        assert_eq!(writes[1][5], 1);
        assert_eq!(&writes[1][6..9], [1, 2, 3]);
        assert_eq!(writes[2][5], 2);
        assert_eq!(&writes[3][5..9], [3, 7, 8, 9]);
        assert_eq!(writes[4][3], DIRECT_COMMAND);
        assert!(writes.iter().all(|packet| packet.len() == 32));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let mut fresh = toypad();
        fresh.set_colors(&colors).unwrap();

        let direct: Vec<Vec<u8>> = (0..3)
            .map(|pad| direct_packet(pad + 1, colors[usize::from(pad)]).to_vec())
            .collect();
        // A fresh instance activates the base first, then sets every pad
        assert_eq!(fresh.sink.0[0], activate_packet().to_vec());
        assert_eq!(fresh.sink.0[1..], direct[..]);

        for name in ["Flash", "Fade"] {
            let mut toypad = toypad();
            let modes = toypad.modes();
            let index = crate::mode::find_mode(&modes, name).unwrap();
            let settings = modes[index].defaults.clone();

            toypad.set_mode(index, &settings, &[Rgb::WHITE; 3]).unwrap();
            // The effect frame goes to pad 0, all pads, after the activation
            assert_eq!(toypad.sink.0.len(), 2, "{name}");
            assert_eq!(toypad.sink.0[1][5], 0, "{name}");

            // The base is active already; the Direct frames of the three
            // pads replace the effect
            toypad.sink.0.clear();
            toypad.set_colors(&colors).unwrap();
            assert_eq!(toypad.sink.0, direct, "after {name}");
        }
    }

    #[test]
    fn lists_direct_flash_and_fade() {
        let modes = toypad_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());

        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(listed, [("Direct", 0), ("Flash", 0xC3), ("Fade", 0xC2)]);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            (
                modes[1].speed_min,
                modes[1].speed_max,
                modes[1].defaults.speed
            ),
            (0, 255, 127)
        );
        assert_eq!((modes[2].colors_min, modes[2].colors_max), (1, 1));
    }

    #[test]
    fn flash_and_fade_frames_match_openrgb() {
        let flash = effect_packet(FLASH_COMMAND, 0, 0x20, Rgb::new(1, 2, 3));
        assert_eq!(
            &flash[..13],
            [0x00, 0x55, 0x09, 0xC3, 0x1F, 0x00, 0x20, 0x20, 10, 1, 2, 3, 0x90]
        );
        assert!(flash[13..].iter().all(|&byte| byte == 0));

        let fade = effect_packet(FADE_COMMAND, 0, 0x30, Rgb::new(4, 5, 6));
        assert_eq!(
            &fade[..12],
            [0x00, 0x55, 0x08, 0xC2, 0x0F, 0x00, 0x30, 10, 4, 5, 6, 0x77]
        );
        assert!(fade[12..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn effects_activate_the_base_then_send_one_frame() {
        let mut toypad = toypad();
        let modes = toypad_modes();
        let mut settings = modes[1].defaults.clone();
        settings.speed = 0x20;
        settings.colors = vec![Rgb::new(1, 2, 3)];
        toypad.set_mode(1, &settings, &[Rgb::WHITE; 3]).unwrap();

        let mut settings = modes[2].defaults.clone();
        settings.speed = 0x30;
        settings.colors = vec![Rgb::new(4, 5, 6)];
        toypad.set_mode(2, &settings, &[Rgb::WHITE; 3]).unwrap();

        let writes = &toypad.sink.0;
        assert_eq!(writes.len(), 3);
        assert_eq!(writes[0][3], ACTIVATE_COMMAND);
        assert_eq!(
            writes[1],
            effect_packet(FLASH_COMMAND, 0, 0x20, Rgb::new(1, 2, 3))
        );
        assert_eq!(
            writes[2],
            effect_packet(FADE_COMMAND, 0, 0x30, Rgb::new(4, 5, 6))
        );
    }

    #[test]
    fn direct_mode_sets_the_pads() {
        let mut toypad = toypad();
        let modes = toypad_modes();
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        toypad.set_mode(0, &modes[0].defaults, &colors).unwrap();

        let writes = &toypad.sink.0;
        assert_eq!(writes.len(), 4);
        assert_eq!(writes[1], direct_packet(1, colors[0]));
        assert_eq!(writes[3], direct_packet(3, colors[2]));
        assert!(toypad.set_mode(3, &modes[0].defaults, &colors).is_err());
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let mut toypad = toypad();
        assert!(toypad.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(toypad.sink.0.is_empty());
    }

    fn node(path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: path.into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: "ABCD1234".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = vec![node("/dev/hidraw5")];
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: "Logic3".into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 1, 1); 3],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).expect("import");

        assert_eq!(config.id, "hid:0e6f:0241:ABCD1234");
        assert!(import_with(&controller, &[]).is_none());
    }
}
