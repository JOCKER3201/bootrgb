// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG Ally and Ally X joystick rings (OpenRGB `ROGAllyController`,
//! `RGBController_AsusROGAlly`).
//!
//! Zones "Left Stick" and "Right Stick", 2 LEDs each. 64-byte feature
//! reports.
//!
//! Detection sends nothing. OpenRGB sends the initialisation `[0x5D,
//! 0xB9]` and `[0x5D, "ASUS Tech.Inc."]` while constructing the
//! controller; bootrgb sends them before the first colour write.
//!
//! Colours (OpenRGB Direct): the brightness `[0x5A, 0xBA, 0xC5, 0xC4, 3]`
//! (Direct's default and maximum) and `[0x5A, 0xD1, 0x08, 0x0C, R, G, B x
//! 4]`.
//!
//! Modes (OpenRGB `DeviceUpdateMode`): the brightness report `[0x5A, 0xBA,
//! 0xC5, 0xC4, brightness]`, then for Direct the colours, for the effects
//! `[0x5A, 0xB3, 0x00, mode, R1, G1, B1, speed, direction, 0x00, R2, G2,
//! B2]` (direction 1 only for Rainbow Wave to the left) and `[0x5A, 0xB5]`
//! (apply). The effects need the initialisation reports too; bootrgb sends
//! them before the first mode or colour write. OpenRGB marks the effects
//! `MODE_FLAG_MANUAL_SAVE`; that flag and `SaveMode` `[0x5A, 0xB4]` are
//! never ported.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{
    detect_nodes, device_info, import_hid, ipu, no_such_mode, open, send_feature, Entry, Transport,
};

const NAME: &str = "asus_aura_usb_ally";
const PACKET_LEN: usize = 64;
const LEDS: usize = 4;
const DIRECT_BRIGHTNESS: u8 = 3;

const MODE_STATIC: u32 = 0;
const MODE_BREATHING: u32 = 1;
const MODE_COLOR_CYCLE: u32 = 2;
const MODE_RAINBOW: u32 = 3;
const MODE_STROBING: u32 = 10;
const MODE_DIRECT: u32 = 0xFF;
const SPEED_MIN: u32 = 0xE1;
const SPEED_MED: u32 = 0xEB;
const SPEED_MAX: u32 = 0xF5;
const DIRECTION_RIGHT: u8 = 0x00;
const DIRECTION_LEFT: u8 = 0x01;

pub(super) const ENTRIES: [Entry; 2] = [
    ipu("ASUS ROG Ally", 0x1ABE, 2, 0xFF31, 0x0076),
    ipu("ASUS ROG Ally X", 0x1B4C, 2, 0xFF31, 0x0076),
];

/// The modes of `RGBController_AsusROGAlly`.
fn ally_modes() -> Vec<ModeInfo> {
    let max = u32::from(DIRECT_BRIGHTNESS);
    let brightness = |mode: ModeInfo| mode.with_brightness(0, max, max);
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_MED);

    vec![
        brightness(ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()),
        brightness(ModeInfo::new("Static", MODE_STATIC).with_mode_colors(1, 1, &[Rgb::BLACK])),
        brightness(speed(
            ModeInfo::new("Breathing", MODE_BREATHING).with_mode_colors(2, 2, &[Rgb::BLACK; 2]),
        )),
        brightness(speed(
            ModeInfo::new("Spectrum Cycle", MODE_COLOR_CYCLE).with_random_colors(),
        )),
        brightness(speed(
            ModeInfo::new("Rainbow Wave", MODE_RAINBOW)
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        )),
        brightness(ModeInfo::new("Strobing", MODE_STROBING).with_mode_colors(1, 1, &[Rgb::BLACK])),
    ]
}

/// OpenRGB `UpdateDevice`: the effect and the apply report.
fn effect_reports(mode: u8, colors: &[Rgb], speed: u8, direction: u8) -> [[u8; PACKET_LEN]; 2] {
    let mut effect = report(&[0x5A, 0xB3, 0x00, mode]);

    if let Some(color) = colors.first() {
        effect[4] = color.r;
        effect[5] = color.g;
        effect[6] = color.b;
    }

    effect[7] = speed;
    effect[8] = direction;

    if let Some(color) = colors.get(1) {
        effect[10] = color.r;
        effect[11] = color.g;
        effect[12] = color.b;
    }

    [effect, report(&[0x5A, 0xB5])]
}

fn report(header: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[..header.len()].copy_from_slice(header);
    packet
}

/// OpenRGB `SendInitialization`.
fn init_reports() -> [[u8; PACKET_LEN]; 2] {
    let mut identify = vec![0x5D];
    identify.extend_from_slice(b"ASUS Tech.Inc.");
    [report(&[0x5D, 0xB9]), report(&identify)]
}

/// OpenRGB `UpdateLeds`.
fn leds_report(colors: &[Rgb]) -> [u8; PACKET_LEN] {
    let mut packet = report(&[0x5A, 0xD1, 0x08, 0x0C]);

    for (index, color) in colors.iter().take(LEDS).enumerate() {
        packet[4 + index * 3] = color.r;
        packet[5 + index * 3] = color.g;
        packet[6 + index * 3] = color.b;
    }

    packet
}

struct Ally<T: Transport> {
    info: DeviceInfo,
    io: T,
    initialized: bool,
}

impl<T: Transport> Ally<T> {
    /// OpenRGB `SendInitialization`, which it sends in the constructor.
    fn initialize(&mut self) -> Result<(), Error> {
        if !self.initialized {
            for packet in init_reports() {
                send_feature(&mut self.io, &packet, "ROG Ally: initialisation")?;
            }

            self.initialized = true;
        }

        Ok(())
    }

    /// OpenRGB `UpdateBrightness`.
    fn send_brightness(&mut self, brightness: u8) -> Result<(), Error> {
        let packet = report(&[0x5A, 0xBA, 0xC5, 0xC4, brightness]);
        send_feature(&mut self.io, &packet, "ROG Ally: brightness")
    }
}

impl<T: Transport> Device for Ally<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < LEDS {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        self.initialize()?;
        self.send_brightness(DIRECT_BRIGHTNESS)?;
        send_feature(&mut self.io, &leds_report(colors), "ROG Ally: direct")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        ally_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = ally_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| no_such_mode(index))?;

        if mode.value == MODE_DIRECT {
            if colors.len() < LEDS {
                return Err(Error::protocol(format!(
                    "{}: too few colours",
                    self.info.name
                )));
            }

            self.initialize()?;
            self.send_brightness(settings.brightness as u8)?;
            return send_feature(&mut self.io, &leds_report(colors), "ROG Ally: direct");
        }

        self.initialize()?;
        self.send_brightness(settings.brightness as u8)?;

        let direction =
            if mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Left {
                DIRECTION_LEFT
            } else {
                DIRECTION_RIGHT
            };
        let reports = effect_reports(
            mode.value as u8,
            &settings.colors,
            settings.speed as u8,
            direction,
        );

        for packet in reports {
            send_feature(&mut self.io, &packet, "ROG Ally: mode")?;
        }

        Ok(())
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> Ally<T> {
    let zones = vec![
        ZoneInfo::fixed("Left Stick", 2),
        ZoneInfo::fixed("Right Stick", 2),
    ];

    Ally {
        info: device_info(node, id, name, DeviceKind::Other, NAME, zones),
        io,
        initialized: false,
    }
}

struct AsusRogAlly;

impl Driver for AsusRogAlly {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry.name)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusRogAlly)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};

    #[test]
    fn modes_follow_openrgb() {
        let modes = ally_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 6);
        assert_eq!(modes[3].defaults.color_mode, ColorMode::Random);
        assert_eq!(modes[2].defaults.speed, 0xEB);
    }

    #[test]
    fn effect_reports_follow_openrgb() {
        let io = Recorder::default();
        let node = hid_info(0x1ABE, Some(2), &[(0xFF31, 0x76)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Ally");
        let modes = device.modes();
        let leds = [Rgb::WHITE; 4];

        // Breathing with two colours, brightness 2, fastest.
        let choice = ModeChoice {
            brightness: Some(2),
            speed: Some(0xF5),
            colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
            ..ModeChoice::default()
        };
        device
            .set_mode(2, &modes[2].settings(&choice), &leds)
            .unwrap();
        // Rainbow Wave keeps OpenRGB's initial direction (left).
        device
            .set_mode(4, &modes[4].settings(&ModeChoice::default()), &leds)
            .unwrap();
        // Direct at brightness 1.
        let choice = ModeChoice {
            brightness: Some(1),
            ..ModeChoice::default()
        };
        device
            .set_mode(0, &modes[0].settings(&choice), &leds)
            .unwrap();

        let features = io.features();
        assert_eq!(features.len(), 2 + 3 + 3 + 2);
        assert_eq!(features[0][..2], [0x5D, 0xB9]);
        assert_eq!(features[2][..5], [0x5A, 0xBA, 0xC5, 0xC4, 2]);
        assert_eq!(
            features[3][..13],
            [0x5A, 0xB3, 0x00, 1, 1, 2, 3, 0xF5, 0, 0, 4, 5, 6]
        );
        assert_eq!(features[4][..3], [0x5A, 0xB5, 0x00]);
        assert_eq!(features[5][4], 3);
        assert_eq!(features[6][..9], [0x5A, 0xB3, 0x00, 3, 0, 0, 0, 0xEB, 1]);
        assert_eq!(features[8][..5], [0x5A, 0xBA, 0xC5, 0xC4, 1]);
        assert_eq!(features[9][..4], [0x5A, 0xD1, 0x08, 0x0C]);
        assert!(features.iter().all(|packet| packet[1] != 0xB4));
    }

    #[test]
    fn initialises_once_then_streams() {
        let io = Recorder::default();
        let node = hid_info(0x1ABE, Some(2), &[(0xFF31, 0x76)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Ally");

        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::WHITE, Rgb::BLACK];
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        let features = io.features();

        assert_eq!(features.len(), 6);
        assert_eq!(features[0][..2], [0x5D, 0xB9]);
        assert_eq!(&features[1][1..15], b"ASUS Tech.Inc.");
        assert_eq!(features[2][..5], [0x5A, 0xBA, 0xC5, 0xC4, 3]);
        assert_eq!(
            features[3][..10],
            [0x5A, 0xD1, 0x08, 0x0C, 1, 2, 3, 4, 5, 6]
        );
        assert!(features
            .iter()
            .all(|packet| packet.len() == 64 && packet[1] != 0xB4));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let node = hid_info(0x1ABE, Some(2), &[(0xFF31, 0x76)]);
        let leds = [Rgb::new(1, 2, 3); 4];

        let fresh_io = Recorder::default();
        let mut fresh = build(fresh_io.clone(), &node, "id".into(), "ASUS ROG Ally");
        fresh.set_colors(&leds).unwrap();
        let fresh = fresh_io.features();
        // Two initialisation reports, the brightness, the LEDs.
        assert_eq!(fresh.len(), 4);

        let io = Recorder::default();
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Ally");
        let modes = device.modes();
        let choice = ModeChoice {
            brightness: Some(1),
            ..ModeChoice::default()
        };
        device
            .set_mode(2, &modes[2].settings(&choice), &leds)
            .unwrap();
        let after_mode = io.features().len();
        device.set_colors(&leds).unwrap();

        // The initialisation was sent with the effect; the colour path
        // restores the Direct brightness and streams the LEDs.
        assert_eq!(io.features()[after_mode..], fresh[2..]);
    }
}
