// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lian Li Galahad II Trinity AIO pump cap (0416:7373, Performance
//! 0416:7371, interface 2), OpenRGB `LianLiGAIITrinityController`: an inner
//! and an outer ring, each with one colour in OpenRGB's Direct mode (the
//! static colour effect for both rings). 64-byte output reports with id
//! 0x01; colours in R, G, B order.
//!
//! Modes: OpenRGB's 15 effects, each one `SetMode_*()` report for both
//! rings (mode, brightness, speed, direction and up to four colours).
//! OpenRGB sets `colors_min`/`colors_max` to 0 and sizes the colour list
//! itself; here the modes take exactly that many colours, so a mode always
//! gets every colour its report carries. "Direct" is the static colour
//! report of [`Device::set_colors`] with the chosen brightness.

use super::{import_hid, open_hid, write_reports, NUVOTON_VID, VENDOR};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

/// OpenRGB `GAII_USB_PID` and `GAII_Perf_USB_PID`.
const PRODUCT_IDS: [u16; 2] = [0x7373, 0x7371];
const INTERFACE: u8 = 0x02;
/// The RGBController name of both models.
const NAME: &str = "Lian Li GAII Trinity";

const PACKET_SIZE: usize = 64;
const REPORT_ID: u8 = 0x01;
const PT_RGB_CONTROL: u8 = 0x83;
const RING_BOTH: u8 = 0x02;
const MODE_STATIC_COLOR: u8 = 0x03;
/// OpenRGB's Direct mode default brightness `B_50`.
const BRIGHTNESS_DIRECT: u8 = 0x02;

const BA_PACKET_TYPE: usize = 0x01;
const BA_RING: usize = 0x06;
const BA_MODE: usize = 0x07;
const BA_BRIGHTNESS: usize = 0x08;
const BA_SPEED: usize = 0x09;
const BA_R0: usize = 0x0A;
const BA_R1: usize = 0x0D;
const BA_DIRECTION: usize = 0x16;

/// `GAII_Brightness`: `B_OFF` ... `B_100`.
const B_OFF: u32 = 0;
const B_50: u32 = 2;
const B_75: u32 = 3;
const B_100: u32 = 4;
/// `GAII_Speed`: `S_VERY_SLOW` ... `S_VERY_FAST`.
const S_VERY_SLOW: u32 = 0;
const S_SLOW: u32 = 1;
const S_MODERATE: u32 = 2;
const S_FAST: u32 = 3;
const S_VERY_FAST: u32 = 4;
/// `GAII_Direction`.
const D_RIGHT: u8 = 0x00;
const D_LEFT: u8 = 0x01;

/// One effect of the RGBController: OpenRGB's ranges for every mode, the
/// given initial brightness and speed.
fn effect(name: &str, value: u8, brightness: u32, speed: u32) -> ModeInfo {
    ModeInfo::new(name, u32::from(value))
        .with_brightness(B_OFF, B_100, brightness)
        .with_speed(S_VERY_SLOW, S_VERY_FAST, speed)
}

/// `effect` with a left/right direction that starts at "right".
fn moving(name: &str, value: u8, brightness: u32, speed: u32) -> ModeInfo {
    effect(name, value, brightness, speed)
        .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
}

/// Exactly `colors.len()` mode colours, `colors` initially.
fn colored(mode: ModeInfo, colors: &[Rgb]) -> ModeInfo {
    mode.with_mode_colors(colors.len(), colors.len(), colors)
}

/// The modes `RGBController_LianLiGAIITrinity` pushes, in its order.
fn trinity_modes() -> Vec<ModeInfo> {
    let rgb = Rgb::new;
    vec![
        moving("Rainbow", 0x01, B_75, S_FAST).with_random_colors(),
        effect("Rainbow Morph", 0x02, B_75, S_SLOW).with_random_colors(),
        ModeInfo::new("Direct", u32::from(MODE_STATIC_COLOR))
            .with_per_led_colors()
            .with_brightness(B_OFF, B_100, B_50),
        colored(
            effect("Breathing Color", 0x04, B_100, S_MODERATE),
            &[rgb(255, 255, 255), rgb(255, 0, 0)],
        ),
        colored(
            effect("Runway", 0x05, B_50, S_FAST),
            &[rgb(0, 0, 0), rgb(255, 255, 255)],
        ),
        colored(
            moving("Meteor", 0x06, B_100, S_VERY_FAST),
            &[
                rgb(50, 50, 50),
                rgb(100, 100, 100),
                rgb(180, 180, 180),
                rgb(255, 0, 0),
            ],
        ),
        colored(
            moving("Vortex", 0x07, B_75, S_VERY_FAST),
            &[
                rgb(100, 100, 100),
                rgb(0, 100, 0),
                rgb(255, 255, 255),
                rgb(255, 0, 0),
            ],
        ),
        colored(
            moving("Crossing Over", 0x08, B_75, S_FAST),
            &[
                rgb(255, 0, 0),
                rgb(0, 255, 0),
                rgb(0, 0, 255),
                rgb(255, 255, 0),
            ],
        ),
        colored(
            moving("Tai Chi", 0x09, B_75, S_MODERATE),
            &[rgb(255, 0, 0), rgb(0, 255, 0)],
        ),
        effect("Colorful Starry Night", 0x0A, B_50, S_SLOW).with_random_colors(),
        colored(
            effect("Static Starry Night", 0x0B, B_50, S_VERY_SLOW),
            &[rgb(255, 255, 0)],
        ),
        colored(
            effect("Voice", 0x0C, B_100, S_SLOW),
            &[rgb(255, 255, 255), rgb(130, 130, 130)],
        ),
        colored(
            effect("Big Bang", 0x0D, B_75, S_FAST),
            &[
                rgb(255, 255, 255),
                rgb(255, 0, 0),
                rgb(255, 255, 255),
                rgb(0, 255, 0),
            ],
        ),
        colored(
            moving("Pump", 0x0E, B_75, S_FAST),
            &[rgb(0, 255, 0), rgb(150, 150, 150)],
        ),
        moving("Colors Morph", 0x0F, B_100, S_MODERATE).with_random_colors(),
    ]
}

/// `GetRGBControlPacketTemplate()` for both rings with mode and brightness.
fn template(mode: u8, brightness: u8) -> Vec<u8> {
    let mut report = vec![0u8; PACKET_SIZE];
    report[0] = REPORT_ID;
    report[BA_PACKET_TYPE] = PT_RGB_CONTROL;
    report[0x05] = 0x13;
    report[BA_RING] = RING_BOTH;
    report[BA_MODE] = mode;
    report[BA_BRIGHTNESS] = brightness;
    report
}

/// `SetRGB()`: up to four colours from `BA_R0` on.
fn set_rgb(report: &mut [u8], colors: &[Rgb]) {
    for (slot, color) in report[BA_R0..BA_R0 + 12]
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .zip(colors)
    {
        *slot = [color.r, color.g, color.b];
    }
}

/// The `SetMode_*()` report `DeviceUpdateLEDs()` sends for an effect: the
/// speed for every effect, the direction for the moving ones
/// (`OpenRGBDirection2GAIIDirection`: left is `D_LEFT`, anything else
/// `D_RIGHT`) and the mode colours.
pub(super) fn effect_report(mode: &ModeInfo, settings: &ModeSettings) -> Vec<u8> {
    let mut report = template(mode.value as u8, settings.brightness as u8);
    report[BA_SPEED] = settings.speed as u8;

    if mode.has(ModeFlags::DIRECTION_LR) {
        report[BA_DIRECTION] = if settings.direction == Direction::Left {
            D_LEFT
        } else {
            D_RIGHT
        };
    }

    if mode.has_mode_colors() {
        set_rgb(&mut report, &settings.colors);
    }

    report
}

/// `SetMode_StaticColor(brightness, inner, outer)`.
pub(super) fn static_color_report(brightness: u8, inner: Rgb, outer: Rgb) -> Vec<u8> {
    let mut report = template(MODE_STATIC_COLOR, brightness);
    report[BA_R0..BA_R0 + 3].copy_from_slice(&[inner.r, inner.g, inner.b]);
    report[BA_R1..BA_R1 + 3].copy_from_slice(&[outer.r, outer.g, outer.b]);
    report
}

/// The two ring colours of `zones[0].colors`.
fn ring_colors(colors: &[Rgb]) -> (Rgb, Rgb) {
    let inner = colors.first().copied().unwrap_or(Rgb::BLACK);
    let outer = colors.get(1).copied().unwrap_or(inner);
    (inner, outer)
}

fn is_trinity(info: &HidDeviceInfo) -> bool {
    PRODUCT_IDS
        .iter()
        .any(|&product_id| info.matches(NUVOTON_VID, product_id))
        && info.interface_number == Some(INTERFACE)
}

struct Ga2Trinity {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for Ga2Trinity {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let (inner, outer) = ring_colors(colors);
        let report = static_color_report(BRIGHTNESS_DIRECT, inner, outer);
        write_reports(&mut self.device, &self.info.name, &[report], None)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        trinity_modes()
    }

    /// `DeviceUpdateMode()` = `DeviceUpdateLEDs()`: one report.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = trinity_modes().into_iter().nth(index) else {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };

        let report = if settings.color_mode == ColorMode::PerLed {
            let (inner, outer) = ring_colors(colors);
            static_color_report(settings.brightness as u8, inner, outer)
        } else {
            effect_report(&mode, settings)
        };
        write_reports(&mut self.device, &self.info.name, &[report], None)
    }
}

/// OpenRGB `DetectLianLiGAIITrinity` ("Lian Li GA II Trinity" and
/// "... Performance").
pub(super) struct Ga2TrinityDriver;

impl Driver for Ga2TrinityDriver {
    fn name(&self) -> &'static str {
        "lian_li_ga2_trinity"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_trinity(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in nodes {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let Some(device) = open_hid(ctx, &info, NAME) else {
                continue;
            };

            devices.push(Box::new(Ga2Trinity {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::Cooler,
                    location: info.location(),
                    driver: self.name().into(),
                    zones: vec![ZoneInfo::fixed("GAII Trinity", 2)],
                },
                device,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let ids = PRODUCT_IDS.map(|product_id| (NUVOTON_VID, product_id));
        import_hid(controller, &[NAME], &ids, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    fn settings(name: &str, choice: impl FnOnce(&mut ModeChoice)) -> (ModeInfo, ModeSettings) {
        let modes = trinity_modes();
        let mode = modes[find_mode(&modes, name).unwrap()].clone();
        let mut chosen = ModeChoice::new(name);
        choice(&mut chosen);
        let settings = mode.settings(&chosen);
        (mode, settings)
    }

    #[test]
    fn mode_list() {
        let modes = trinity_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 15);
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, (1..=15).collect::<Vec<u32>>());
        assert_eq!(modes[2].name, "Direct");
        assert_eq!(modes[2].defaults.brightness, B_50);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::Random);
        assert_eq!(modes[0].defaults.direction, Direction::Right);
        assert_eq!(modes[5].defaults.colors.len(), 4);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn effect_reports() {
        // Rainbow: brightness, speed, direction; no colours.
        let (mode, rainbow) = settings("Rainbow", |choice| {
            choice.direction = Some(Direction::Left);
            choice.speed = Some(S_SLOW);
        });
        let report = effect_report(&mode, &rainbow);
        assert_eq!(
            &report[..0x17],
            &[
                0x01, 0x83, 0, 0, 0, 0x13, 0x02, 0x01, 0x03, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                0, 0x01
            ]
        );

        // Meteor: four colours, default direction right (0).
        let (mode, meteor) = settings("Meteor", |choice| choice.brightness = Some(B_OFF));
        let report = effect_report(&mode, &meteor);
        assert_eq!(&report[0x07..0x0A], &[0x06, 0x00, 0x04]);
        assert_eq!(
            &report[BA_R0..BA_R0 + 12],
            &[50, 50, 50, 100, 100, 100, 180, 180, 180, 255, 0, 0]
        );
        assert_eq!(report[BA_DIRECTION], D_RIGHT);

        // Static Starry Night: one colour, no direction byte.
        let (mode, starry) = settings("Static Starry Night", |choice| {
            choice.colors = Some(vec![Rgb::new(1, 2, 3)]);
        });
        let report = effect_report(&mode, &starry);
        assert_eq!(&report[0x07..0x0D], &[0x0B, 0x02, 0x00, 1, 2, 3]);
        assert!(report[0x0D..].iter().all(|&byte| byte == 0));

        // Direct uses the static colour report with the chosen brightness.
        let (_, direct) = settings("Direct", |choice| choice.brightness = Some(B_100));
        assert_eq!(direct.color_mode, ColorMode::PerLed);
        let report = static_color_report(direct.brightness as u8, Rgb::WHITE, Rgb::BLACK);
        assert_eq!(&report[0x07..0x0D], &[0x03, 0x04, 0x00, 255, 255, 255]);
    }

    /// The device keeps no state (and owns a hidraw node, so it cannot be
    /// built here): `set_colors` is one static-colour report that selects
    /// the static mode again, whatever effect ran before.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let (inner, outer) = ring_colors(&colors);
        let colour_report = static_color_report(BRIGHTNESS_DIRECT, inner, outer);

        for mode in trinity_modes().iter().filter(|mode| mode.name != "Direct") {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            let effect = effect_report(mode, &settings);

            assert_ne!(effect[BA_MODE], MODE_STATIC_COLOR, "{}", mode.name);
            assert_eq!(colour_report[BA_MODE], MODE_STATIC_COLOR);
            assert_eq!(colour_report[BA_RING], RING_BOTH);
            assert_eq!(&colour_report[BA_R0..BA_R0 + 3], &[1, 2, 3]);
            assert_eq!(&colour_report[BA_R1..BA_R1 + 3], &[4, 5, 6]);
        }
    }

    #[test]
    fn static_colour_packet() {
        let report = static_color_report(
            BRIGHTNESS_DIRECT,
            Rgb::new(0x10, 0x20, 0x30),
            Rgb::new(0x40, 0x50, 0x60),
        );

        assert_eq!(report.len(), 64);
        assert_eq!(
            &report[..0x10],
            &[
                0x01, 0x83, 0x00, 0x00, 0x00, 0x13, 0x02, 0x03, 0x02, 0x00, 0x10, 0x20, 0x30, 0x40,
                0x50, 0x60
            ]
        );
        assert!(report[0x10..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn matching() {
        let info = |product_id, interface| {
            super::super::tests::hid_info(0x0416, product_id, Some(interface), &[], "")
        };

        assert!(is_trinity(&info(0x7373, 2)));
        assert!(is_trinity(&info(0x7371, 2)));
        assert!(!is_trinity(&info(0x7371, 0)));
        assert!(!is_trinity(&info(0x8050, 2)));
    }
}
