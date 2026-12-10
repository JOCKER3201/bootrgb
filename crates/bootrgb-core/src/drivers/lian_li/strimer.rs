// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lian Li Strimer L Connect (0cf2:a200), OpenRGB
//! `LianLiStrimerLConnectController`: six 20-LED strips of the 24-pin ATX
//! cable and six 27-LED strips of the 8-pin GPU cable. Every packet is a
//! 255-byte output report with id 0xE0; colours are in R, B, G order.
//!
//! Modes: OpenRGB's 26 modes. Every mode is sent per strip (colours where
//! the mode has some, then the mode packet with speed, direction and
//! brightness) followed by one "apply"; "Direct" is [`Device::set_colors`].
//! OpenRGB's 90 ms rate limit is not needed for single updates.

use super::{import_hid, is_hub_interface, open_hid, write_reports, zone_colors, ENE_VID, VENDOR};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const STRIMER_PID: u16 = 0xA200;
const NAME: &str = "Lian Li Strimer L Connect";

const PACKET_SIZE: usize = 255;
const REPORT_ID: u8 = 0xE0;
const MODE_COMMAND: u8 = 0x10;
const COLOUR_COMMAND: u8 = 0x30;
const MODE_DIRECT: u8 = 0x01;
/// `speed_data[0]`: OpenRGB's Direct mode keeps speed 0.
const SPEED_DIRECT: u8 = 0x02;
/// Direction byte for OpenRGB direction 0.
const DIRECTION_DIRECT: u8 = 0x01;
/// `brightness_data[4]`, 100 % (see the module header of `lian_li`).
const BRIGHTNESS_100: u8 = 0x00;

/// OpenRGB `speed_data`, slowest to fastest.
const SPEED_DATA: [u8; 5] = [0x02, 0x01, 0x00, 0xFE, 0xFF];
/// OpenRGB `brightness_data`: 0 %, 25 %, 50 %, 75 %, 100 %.
const BRIGHTNESS_DATA: [u8; 5] = [0x08, 0x03, 0x02, 0x01, 0x00];
const SPEED_NORMAL: u32 = 2;
const SPEED_FASTEST: u32 = 4;
const BRIGHTNESS_MAX: u32 = 4;

const STRIPS: usize = 12;
const ATX_STRIP_LEDS: usize = 20;
const GPU_STRIP_LEDS: usize = 27;

/// OpenRGB `Init_Controller()`: `24 Pin ATX Strip 0..5`, `8 Pin GPU Strip
/// 0..5`.
fn zones() -> Vec<ZoneInfo> {
    let split = STRIPS / 2;
    (0..split)
        .map(|index| ZoneInfo::fixed(format!("24 Pin ATX Strip {index}"), ATX_STRIP_LEDS))
        .chain(
            (0..split)
                .map(|index| ZoneInfo::fixed(format!("8 Pin GPU Strip {index}"), GPU_STRIP_LEDS)),
        )
        .collect()
}

/// `CreateMode()`: speed and brightness, `colors` black mode colours.
fn effect(name: &str, value: u8, colors: usize) -> ModeInfo {
    let mode = ModeInfo::new(name, u32::from(value))
        .with_speed(0, SPEED_FASTEST, SPEED_NORMAL)
        .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX);

    if colors > 0 {
        mode.with_mode_colors(colors, colors, &vec![Rgb::BLACK; colors])
    } else {
        mode
    }
}

/// The modes `RGBController_LianLiStrimerLConnect` pushes, in its order.
fn strimer_modes() -> Vec<ModeInfo> {
    let lr = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    vec![
        // OpenRGB's "Off" is Direct mode at 0 % brightness without flags.
        ModeInfo::new("Off", u32::from(MODE_DIRECT)),
        ModeInfo::new("Direct", u32::from(MODE_DIRECT))
            .with_per_led_colors()
            .with_speed(0, 0, 0),
        effect("Breathing", 0x02, 0).with_per_led_colors(),
        effect("Flashing", 0x03, 0).with_per_led_colors(),
        effect("Breathing Cycle", 0x06, 0),
        lr(effect("Rainbow", 0x05, 0)),
        effect("Rainbow Morph", 0x04, 0),
        effect("Snooker", 0x19, 6),
        effect("Mixing", 0x1A, 2),
        effect("Ping Pong", 0x1B, 6),
        effect("Runway", 0x1C, 2),
        effect("Painting", 0x1D, 6),
        effect("Tide", 0x1E, 6),
        effect("Blow Up", 0x1F, 6),
        lr(effect("Meteor", 0x20, 6)),
        lr(effect("Color Transfer", 0x27, 6)),
        effect("Fade Out", 0x26, 6),
        lr(effect("Contest", 0x2A, 6)),
        lr(effect("Cross Over", 0x28, 6)),
        lr(effect("Bullet Stack", 0x24, 0)),
        effect("Twinkle", 0x29, 0),
        lr(effect("Parallel", 0x2B, 6)),
        lr(effect("Shock Wave", 0x21, 6)),
        effect("Ripple", 0x22, 6),
        effect("Voice", 0x23, 6),
        lr(effect("Drizzling", 0x25, 6)),
    ]
}

fn packet(head: &[u8]) -> Vec<u8> {
    let mut packet = vec![0u8; PACKET_SIZE];
    packet[..head.len()].copy_from_slice(head);
    packet
}

/// The bytes `SetMode()` sends after the zone: mode, speed, direction and
/// brightness.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct ModeBytes {
    pub mode: u8,
    pub speed: u8,
    pub direction: u8,
    pub brightness: u8,
}

impl ModeBytes {
    /// OpenRGB's `SetMode()` conversions: `speed_data[speed]`, direction 0
    /// (left) is 1 and anything else 0, `brightness_data[brightness]`.
    fn from_settings(mode: &ModeInfo, settings: &ModeSettings) -> ModeBytes {
        let index = |value: u32| (value as usize).min(SPEED_DATA.len() - 1);
        ModeBytes {
            mode: mode.value as u8,
            speed: SPEED_DATA[index(settings.speed)],
            direction: u8::from(settings.direction == Direction::Left),
            brightness: BRIGHTNESS_DATA[index(settings.brightness)],
        }
    }
}

/// What `set_colors` sends: Direct mode at 100 % (see the module header of
/// `lian_li`).
const DIRECT_BYTES: ModeBytes = ModeBytes {
    mode: MODE_DIRECT,
    speed: SPEED_DIRECT,
    direction: DIRECTION_DIRECT,
    brightness: BRIGHTNESS_100,
};

/// Per strip `SetLedsDirect()` (when that strip has colours) and
/// `SetMode()`, then `SendApply()`.
pub(super) fn mode_reports(strips: &[Option<&[Rgb]>], bytes: ModeBytes) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    for (zone, leds) in strips.iter().take(STRIPS).enumerate() {
        if let Some(leds) = leds {
            let mut colours = packet(&[REPORT_ID, COLOUR_COMMAND | zone as u8]);
            for (slot, color) in colours[2..].as_chunks_mut::<3>().0.iter_mut().zip(*leds) {
                slot.copy_from_slice(&[color.r, color.b, color.g]);
            }
            reports.push(colours);
        }
        reports.push(packet(&[
            REPORT_ID,
            MODE_COMMAND | zone as u8,
            bytes.mode,
            bytes.speed,
            bytes.direction,
            bytes.brightness,
        ]));
    }

    reports.push(packet(&[REPORT_ID, 0x2C, 0x0F, 0xFF]));
    reports
}

/// `DeviceUpdateLEDs()` in Direct mode: per strip `SetLedsDirect()` and
/// `SetMode()`, then `SendApply()`.
pub(super) fn reports(strips: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    let strips: Vec<Option<&[Rgb]>> = strips.iter().map(|leds| Some(leds.as_slice())).collect();
    mode_reports(&strips, DIRECT_BYTES)
}

/// `DeviceUpdateMode()` (plus `DeviceUpdateLEDs()` for the per-LED modes)
/// for every one of the twelve strips: per-LED colours, the mode colours or
/// no colours, depending on the colour mode.
pub(super) fn strimer_mode_reports(
    mode: &ModeInfo,
    settings: &ModeSettings,
    strips: &[Vec<Rgb>],
) -> Vec<Vec<u8>> {
    let bytes = ModeBytes::from_settings(mode, settings);
    let colours: Vec<Option<&[Rgb]>> = (0..STRIPS)
        .map(|zone| match settings.color_mode {
            ColorMode::PerLed => Some(strips.get(zone).map_or(&[][..], Vec::as_slice)),
            ColorMode::ModeSpecific => Some(settings.colors.as_slice()),
            ColorMode::None | ColorMode::Random => None,
        })
        .collect();
    mode_reports(&colours, bytes)
}

struct StrimerLConnect {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for StrimerLConnect {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let reports = reports(&zone_colors(&self.info, colors));
        write_reports(&mut self.device, &self.info.name, &reports, None)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        strimer_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = strimer_modes().into_iter().nth(index) else {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };

        if mode.name == "Direct" {
            return self.set_colors(colors);
        }

        let strips = zone_colors(&self.info, colors);
        let reports = strimer_mode_reports(&mode, settings, &strips);
        write_reports(&mut self.device, &self.info.name, &reports, None)
    }
}

/// OpenRGB `DetectLianLiStrimerControllers`.
pub(super) struct StrimerLConnectDriver;

impl Driver for StrimerLConnectDriver {
    fn name(&self) -> &'static str {
        "lian_li_strimer_l_connect"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_hub_interface(info, STRIMER_PID))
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

            devices.push(Box::new(StrimerLConnect {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::LedStrip,
                    location: info.location(),
                    driver: self.name().into(),
                    zones: zones(),
                },
                device,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &[NAME], &[(ENE_VID, STRIMER_PID)], false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    fn mode_and_settings(
        name: &str,
        choice: impl FnOnce(&mut ModeChoice),
    ) -> (ModeInfo, ModeSettings) {
        let modes = strimer_modes();
        let mode = modes[find_mode(&modes, name).unwrap()].clone();
        let mut chosen = ModeChoice::new(name);
        choice(&mut chosen);
        let settings = mode.settings(&chosen);
        (mode, settings)
    }

    fn strips() -> Vec<Vec<Rgb>> {
        zones()
            .iter()
            .map(|zone| vec![Rgb::new(9, 8, 7); zone.led_count])
            .collect()
    }

    #[test]
    fn mode_list() {
        let modes = strimer_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 26);
        assert_eq!(modes[0].name, "Off");
        assert_eq!(modes[1].name, "Direct");
        assert_eq!(modes[25].name, "Drizzling");
        assert_eq!(modes[7].colors_min, 6);
        assert_eq!(modes[8].defaults.colors, [Rgb::BLACK; 2]);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[2].defaults.speed, SPEED_NORMAL);
        assert_eq!(modes[2].defaults.brightness, BRIGHTNESS_MAX);
    }

    #[test]
    fn off_and_no_colour_modes() {
        let (mode, off) = mode_and_settings("Off", |_| {});
        let reports = strimer_mode_reports(&mode, &off, &strips());
        assert_eq!(reports.len(), 13);
        assert_eq!(&reports[0][..6], &[0xE0, 0x10, 0x01, 0x02, 0x01, 0x08]);
        assert_eq!(&reports[11][..6], &[0xE0, 0x1B, 0x01, 0x02, 0x01, 0x08]);
        assert_eq!(&reports[12][..4], &[0xE0, 0x2C, 0x0F, 0xFF]);

        // Rainbow: speed 4 (0xFF), right (0), brightness 1 (0x03).
        let (mode, rainbow) = mode_and_settings("Rainbow", |choice| {
            choice.speed = Some(4);
            choice.direction = Some(Direction::Right);
            choice.brightness = Some(1);
        });
        let reports = strimer_mode_reports(&mode, &rainbow, &strips());
        assert_eq!(reports.len(), 13);
        assert_eq!(&reports[3][..6], &[0xE0, 0x13, 0x05, 0xFF, 0x00, 0x03]);
    }

    #[test]
    fn mode_colour_and_per_led_modes() {
        let red = Rgb::new(255, 0, 0);
        let (mode, mixing) = mode_and_settings("Mixing", |choice| {
            choice.colors = Some(vec![red, Rgb::new(1, 2, 3)]);
        });
        let reports = strimer_mode_reports(&mode, &mixing, &strips());
        assert_eq!(reports.len(), 25);
        assert_eq!(&reports[14][..2], &[0xE0, 0x37]);
        assert_eq!(&reports[14][2..8], &[255, 0, 0, 1, 3, 2]);
        assert!(reports[14][8..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[15][..6], &[0xE0, 0x17, 0x1A, 0x00, 0x01, 0x00]);

        let (mode, breathing) = mode_and_settings("Breathing", |choice| choice.speed = Some(0));
        let reports = strimer_mode_reports(&mode, &breathing, &strips());
        assert_eq!(reports.len(), 25);
        assert_eq!(&reports[0][2..5], &[9, 7, 8]);
        assert_eq!(&reports[0][2 + 19 * 3..2 + 20 * 3], &[9, 7, 8]);
        assert_eq!(&reports[1][..6], &[0xE0, 0x10, 0x02, 0x02, 0x01, 0x00]);
    }

    /// The device keeps no state between calls (not testable on a device:
    /// it owns a hidraw node), so `set_colors` is the report builder
    /// [`reports`], which depends on the colours only.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colour_reports = reports(&strips());

        for name in ["Breathing", "Rainbow", "Mixing", "Twinkle"] {
            let (mode, settings) = mode_and_settings(name, |_| {});
            let effect_reports = strimer_mode_reports(&mode, &settings, &strips());

            // The effect leaves every strip in its mode ...
            assert_ne!(effect_reports[1][2], MODE_DIRECT, "{name}");

            // ... and the colour path writes Direct mode at full brightness
            // to every strip, whatever ran before
            for zone in 0..STRIPS {
                let report = &colour_reports[2 * zone + 1];
                assert_eq!(
                    &report[..6],
                    &[
                        REPORT_ID,
                        MODE_COMMAND | zone as u8,
                        MODE_DIRECT,
                        SPEED_DIRECT,
                        DIRECTION_DIRECT,
                        BRIGHTNESS_100
                    ],
                    "{name}, strip {zone}"
                );
            }
        }

        assert_eq!(reports(&strips()), colour_reports);
    }

    #[test]
    fn zone_layout() {
        let zones = zones();
        assert_eq!(zones.len(), 12);
        assert_eq!(zones[0], ZoneInfo::fixed("24 Pin ATX Strip 0", 20));
        assert_eq!(zones[6], ZoneInfo::fixed("8 Pin GPU Strip 0", 27));
        assert_eq!(zones[11].name, "8 Pin GPU Strip 5");
        assert_eq!(zones.iter().map(|zone| zone.led_count).sum::<usize>(), 282);
    }

    #[test]
    fn direct_reports() {
        let mut strips: Vec<Vec<Rgb>> = zones()
            .iter()
            .map(|zone| vec![Rgb::BLACK; zone.led_count])
            .collect();
        strips[7][26] = Rgb::new(1, 2, 3);
        let reports = reports(&strips);

        assert_eq!(reports.len(), 25);
        assert!(reports.iter().all(|report| report.len() == 255));
        assert_eq!(&reports[14][..2], &[0xE0, 0x37]);
        assert_eq!(&reports[14][2 + 26 * 3..2 + 27 * 3], &[1, 3, 2]);
        assert_eq!(&reports[15][..6], &[0xE0, 0x17, 0x01, 0x02, 0x01, 0x00]);
        assert_eq!(&reports[24][..5], &[0xE0, 0x2C, 0x0F, 0xFF, 0x00]);
    }
}
