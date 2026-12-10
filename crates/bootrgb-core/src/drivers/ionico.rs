// SPDX-License-Identifier: GPL-2.0-or-later
//
//! PCSpecialist Ionico-II-17 laptop lighting (four-zone keyboard and the
//! 22-LED front light bar, both ITE controllers) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/IonicoController`
//! (Lucas Strafe, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU`, any interface:
//!
//! | Name | Vendor | Product | Usage page | Usage |
//! |---|---|---|---|---|
//! | Ionico Light Bar | 0x048D | 0x6005 | 0xFF03 | 0x01 |
//! | Ionico Keyboard | 0x048D | 0xCE00 | 0xFF12 | 0x01 |
//!
//! The node is opened and nothing is written. Detection is identical in a
//! dry run.
//!
//! # Writes
//!
//! `set_colors` does what OpenRGB does when the "Direct" mode is active at
//! full brightness (50): the mode report, then the colours.
//!
//! 1. Mode report (9-byte feature report, id 0): `00 08 02 <mode> 00 32 08
//!    00 00` with mode 1 on the keyboard and 0x33 on the light bar.
//! 2. Keyboard: one feature report per zone `00 14 00 <zone 1..4> R G B 00
//!    00`.
//!    Light bar: `00 12 00 ...`, a 65-byte output report with `R B G` per LED
//!    from offset 1 (OpenRGB swaps green and blue here), then `00 12 00 01
//!    00 ...`.
//!
//! OpenRGB's 22nd bar LED does not fit the 65-byte report (its writes run
//! past the buffer); only the red byte of that LED is sent here, the rest
//! is dropped instead of corrupting memory.
//!
//! Never sent: `SaveBios` (`00 1A 00 01 04 ...`, the "Save to device"
//! command). `set_colors` never sends `TurnOff` either (black colours are
//! used instead); only the "Off" mode does.
//!
//! # Modes
//!
//! As in OpenRGB's `RGBController_Ionico`, per product:
//!
//! | Keyboard (value) | Light bar (value) |
//! |---|---|
//! | Direct (1), brightness 0-50 | Direct (1), brightness 0-50 |
//! | Breathing (2) | Breathing (2) |
//! | Wave (3) | Wave (32) |
//! | Flashing (18) | Raindrops (10) |
//! | Off (0) | Off (0) |
//!
//! Effects have speed 0-10 (default 5), brightness 0-50 (default 50) and
//! seven mode colours. OpenRGB leaves `colors_min` and `colors_max` at 0
//! and resizes the colour list to seven black entries; the effect colour
//! protocol takes exactly those seven, so the range is 7 to 7 here and the
//! initial colours are the same seven blacks. `set_mode` sends what
//! `DeviceUpdateMode()` sends:
//!
//! - Direct: the mode report with the chosen brightness (value 1, or 0x33
//!   on the light bar), then the per-LED colours as `set_colors` does.
//! - Effects: the mode report with value, speed and brightness, then the
//!   mode colours, one `00 14 00 <n> R G B` report each (the keyboard
//!   format, also on the light bar).
//! - Off: `TurnOff`, `00 09 02 ...`.
//!
//! The "Save to device" flag of OpenRGB's modes is not ported; there are
//! no zone modes.

use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "ionico";
/// OpenRGB spells it "Pcspecialist"; imports compare case-insensitively.
const VENDOR: &str = "PCSpecialist";

const IONICO_FB_VID: u16 = 0x048D;
const IONICO_FB_PID: u16 = 0x6005;
const IONICO_KB_VID: u16 = 0x048D;
const IONICO_KB_PID: u16 = 0xCE00;

const REPORT_SIZE: usize = 9;
const DIRECT_REPORT_SIZE: usize = 65;
const DIRECT_CMD: u8 = 0x14;
const KEYBOARD_LED_COUNT: usize = 4;
const BAR_LED_COUNT: usize = 22;
const DIRECT_BRIGHTNESS_MIN: u32 = 0;
const DIRECT_BRIGHTNESS_MAX: u8 = 50;
const DIRECT_SPEED_MIN: u32 = 0;
const DIRECT_SPEED_MAX: u32 = 10;
const DIRECT_SPEED_DEFAULT: u32 = 5;
/// Mode colours of the effects.
const EFFECT_COLORS: usize = 7;

/// Effect values (OpenRGB `IONICO_MODE_*`).
const MODE_OFF: u8 = 0;
const MODE_BREATHING: u8 = 2;
const MODE_WAVE: u8 = 3;
const MODE_RAIN: u8 = 10;
const MODE_FLASH: u8 = 18;
const FB_MODE_WAVE: u8 = 32;

/// Mode value of "Direct" (OpenRGB `IONICO_MODE_DIRECT`) on the keyboard;
/// the light bar uses 0x33 for its per-LED mode.
const MODE_DIRECT: u8 = 1;
const FB_MODE_DIRECT: u8 = 0x33;

/// One supported product.
struct Model {
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    usage_page: u16,
    usage: u16,
    kind: DeviceKind,
    zone: &'static str,
    leds: usize,
}

const MODELS: [Model; 2] = [
    Model {
        name: "Ionico Light Bar",
        vendor_id: IONICO_FB_VID,
        product_id: IONICO_FB_PID,
        usage_page: 0xFF03,
        usage: 0x01,
        kind: DeviceKind::LedStrip,
        zone: "Front Bar",
        leds: BAR_LED_COUNT,
    },
    Model {
        name: "Ionico Keyboard",
        vendor_id: IONICO_KB_VID,
        product_id: IONICO_KB_PID,
        usage_page: 0xFF12,
        usage: 0x01,
        kind: DeviceKind::Keyboard,
        zone: "Keyboard",
        leds: KEYBOARD_LED_COUNT,
    },
];

impl Model {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(self.vendor_id, self.product_id) && info.has_usage(self.usage_page, self.usage)
    }

    fn is_keyboard(&self) -> bool {
        self.kind == DeviceKind::Keyboard
    }
}

fn model_of(info: &HidDeviceInfo) -> Option<&'static Model> {
    MODELS.iter().find(|model| model.matches(info))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Ionico)]
}

/// One HID transaction.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Frame {
    /// Feature report, `data[0]` is the report id.
    Feature(Vec<u8>),
    /// Output report, `data[0]` is the report id.
    Output(Vec<u8>),
}

fn feature(bytes: &[(usize, u8)]) -> Frame {
    let mut report = vec![0u8; REPORT_SIZE];

    for (index, value) in bytes {
        report[*index] = *value;
    }

    Frame::Feature(report)
}

/// OpenRGB `IonicoController::SetMode`.
fn mode_frame(mode: u8, brightness: u8, speed: u8) -> Frame {
    feature(&[
        (1, 0x08),
        (2, 0x02),
        (3, mode),
        (4, speed),
        (5, brightness),
        (6, 0x08),
    ])
}

/// OpenRGB `IonicoController::TurnOff`.
fn off_frame() -> Frame {
    feature(&[(1, 0x09), (2, 0x02)])
}

/// OpenRGB `IonicoController::SetColors`: the per-LED colours of the
/// Direct mode, or with `is_mode` the colours of an effect (the keyboard
/// format on both products).
fn color_frames(keyboard: bool, is_mode: bool, colors: &[Rgb]) -> Vec<Frame> {
    if keyboard || is_mode {
        return colors
            .iter()
            .enumerate()
            .map(|(index, color)| {
                feature(&[
                    (1, DIRECT_CMD),
                    (3, (index + 1) as u8),
                    (4, color.r),
                    (5, color.g),
                    (6, color.b),
                ])
            })
            .collect();
    }

    let mut leds = vec![0u8; DIRECT_REPORT_SIZE];

    for (index, color) in colors.iter().enumerate() {
        // Green and blue are swapped on the bar; bytes past the report
        // (the last LED) are dropped
        for (offset, value) in [(1, color.r), (2, color.b), (3, color.g)] {
            if let Some(byte) = leds.get_mut(offset + 3 * index) {
                *byte = value;
            }
        }
    }

    vec![
        feature(&[(1, 0x12)]),
        Frame::Output(leds),
        feature(&[(1, 0x12), (3, 0x01)]),
    ]
}

/// The Direct mode: the mode report with `brightness`, then the colours.
fn direct_mode_frames(model: &Model, brightness: u8, colors: &[Rgb]) -> Vec<Frame> {
    let mode = if model.is_keyboard() {
        MODE_DIRECT
    } else {
        FB_MODE_DIRECT
    };

    let mut frames = vec![mode_frame(mode, brightness, 0)];
    frames.extend(color_frames(model.is_keyboard(), false, colors));
    frames
}

/// Everything `set_colors` sends.
fn direct_frames(model: &Model, colors: &[Rgb]) -> Vec<Frame> {
    direct_mode_frames(model, DIRECT_BRIGHTNESS_MAX, colors)
}

/// The lighting modes of `model`, in the order of OpenRGB's
/// `RGBController_Ionico`.
fn mode_list(model: &Model) -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value))
            .with_speed(DIRECT_SPEED_MIN, DIRECT_SPEED_MAX, DIRECT_SPEED_DEFAULT)
            .with_brightness(
                DIRECT_BRIGHTNESS_MIN,
                u32::from(DIRECT_BRIGHTNESS_MAX),
                u32::from(DIRECT_BRIGHTNESS_MAX),
            )
            .with_mode_colors(EFFECT_COLORS, EFFECT_COLORS, &[Rgb::BLACK; EFFECT_COLORS])
    };

    let mut modes = vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT))
            .with_brightness(
                DIRECT_BRIGHTNESS_MIN,
                u32::from(DIRECT_BRIGHTNESS_MAX),
                u32::from(DIRECT_BRIGHTNESS_MAX),
            )
            .with_per_led_colors(),
        effect("Breathing", MODE_BREATHING),
        effect(
            "Wave",
            if model.is_keyboard() {
                MODE_WAVE
            } else {
                FB_MODE_WAVE
            },
        ),
    ];

    if model.is_keyboard() {
        modes.push(effect("Flashing", MODE_FLASH));
    } else {
        modes.push(effect("Raindrops", MODE_RAIN));
    }

    modes.push(ModeInfo::new("Off", u32::from(MODE_OFF)));
    modes
}

/// What OpenRGB's `DeviceUpdateMode()` (and `DeviceUpdateLEDs()` for
/// Direct) sends for `mode`.
fn mode_frames(
    model: &Model,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<Frame> {
    match mode.value as u8 {
        MODE_OFF => vec![off_frame()],
        MODE_DIRECT => direct_mode_frames(model, settings.brightness as u8, colors),
        value => {
            let mut frames = vec![mode_frame(
                value,
                settings.brightness as u8,
                settings.speed as u8,
            )];
            frames.extend(color_frames(model.is_keyboard(), true, &settings.colors));
            frames
        }
    }
}

struct Ionico;

impl Driver for Ionico {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| model_of(info).is_some())
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for info in &candidates {
            let Some(model) = model_of(info) else {
                continue;
            };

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
            devices.push(Box::new(IonicoDevice::new(handle, model, info, id)));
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
    if !controller.vendor.eq_ignore_ascii_case(VENDOR) {
        return None;
    }

    let model = MODELS.iter().find(|model| model.name == controller.name)?;
    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && model.matches(node))?;
    let colors = controller.effective_colors();

    (colors.len() == model.leds).then(|| DeviceConfig::new(node.stable_id(), model.name, colors))
}

struct IonicoDevice {
    info: DeviceInfo,
    model: &'static Model,
    handle: HidDevice,
}

impl IonicoDevice {
    fn new(
        handle: HidDevice,
        model: &'static Model,
        node: &HidDeviceInfo,
        id: String,
    ) -> IonicoDevice {
        IonicoDevice {
            info: DeviceInfo {
                id,
                name: model.name.to_string(),
                vendor: VENDOR.to_string(),
                kind: model.kind,
                location: node.location(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed(model.zone, model.leds)],
            },
            model,
            handle,
        }
    }
}

impl Device for IonicoDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.model.leds {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.model.name,
                self.model.leds,
                colors.len()
            )));
        }

        self.send(&direct_frames(self.model, colors), "sending colours")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.model)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = mode_list(self.model);
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.model.name)))?;

        if mode.value as u8 == MODE_DIRECT && colors.len() != self.model.leds {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.model.name,
                self.model.leds,
                colors.len()
            )));
        }

        self.send(
            &mode_frames(self.model, mode, settings, colors),
            "sending the mode",
        )
    }
}

impl IonicoDevice {
    fn send(&mut self, frames: &[Frame], what: &str) -> Result<(), Error> {
        for frame in frames {
            let result = match frame {
                Frame::Feature(data) => self.handle.send_feature_report(data),
                Frame::Output(data) => self.handle.write(data),
            };

            result.map_err(|err| Error::io(format!("{}: {what}", self.model.name), err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::path::PathBuf;

    fn node(product_id: u16, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x048D,
            product_id,
            interface_number: Some(0),
            serial: "0".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-5/input0".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn detects_both_products() {
        assert_eq!(
            model_of(&node(0x6005, 0xFF03, 1)).map(|m| m.name),
            Some("Ionico Light Bar")
        );
        assert_eq!(
            model_of(&node(0xCE00, 0xFF12, 1)).map(|m| m.name),
            Some("Ionico Keyboard")
        );
        assert!(model_of(&node(0xCE00, 0xFF03, 1)).is_none());
        assert!(model_of(&node(0x6005, 0xFF03, 2)).is_none());
        assert!(model_of(&node(0x5711, 0xFF89, 0xCC)).is_none());
    }

    #[test]
    fn mode_report() {
        assert_eq!(
            mode_frame(1, 50, 0),
            Frame::Feature(vec![0, 0x08, 0x02, 1, 0, 50, 0x08, 0, 0])
        );
    }

    #[test]
    fn keyboard_sequence() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let frames = direct_frames(&MODELS[1], &colors);

        assert_eq!(frames.len(), 5);
        assert_eq!(
            frames[0],
            Frame::Feature(vec![0, 0x08, 0x02, 1, 0, 50, 0x08, 0, 0])
        );
        assert_eq!(
            frames[1],
            Frame::Feature(vec![0, 0x14, 0, 1, 1, 2, 3, 0, 0])
        );
        assert_eq!(
            frames[4],
            Frame::Feature(vec![0, 0x14, 0, 4, 10, 11, 12, 0, 0])
        );
    }

    #[test]
    fn light_bar_sequence() {
        let colors: Vec<Rgb> = (0..22).map(|i| Rgb::new(i + 1, 100 + i, 200 + i)).collect();
        let frames = direct_frames(&MODELS[0], &colors);

        assert_eq!(frames.len(), 4);
        assert_eq!(
            frames[0],
            Frame::Feature(vec![0, 0x08, 0x02, 0x33, 0, 50, 0x08, 0, 0])
        );
        assert_eq!(
            frames[1],
            Frame::Feature(vec![0, 0x12, 0, 0, 0, 0, 0, 0, 0])
        );
        assert_eq!(
            frames[3],
            Frame::Feature(vec![0, 0x12, 0, 1, 0, 0, 0, 0, 0])
        );

        let Frame::Output(report) = &frames[2] else {
            panic!("expected an output report");
        };
        assert_eq!(report.len(), 65);
        assert_eq!(report[0], 0);
        // First LED: R B G
        assert_eq!(&report[1..4], &[1, 200, 100]);
        // 21st LED ends the report; the 22nd only has its red byte
        assert_eq!(&report[61..64], &[21, 220, 120]);
        assert_eq!(report[64], 22);
    }

    fn names(modes: &[ModeInfo]) -> Vec<(&str, u32)> {
        modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect()
    }

    #[test]
    fn mode_lists_per_product() {
        let keyboard = mode_list(&MODELS[1]);
        let bar = mode_list(&MODELS[0]);

        assert!(check_modes(&keyboard).is_empty());
        assert!(check_modes(&bar).is_empty());
        assert_eq!(
            names(&keyboard),
            [
                ("Direct", 1),
                ("Breathing", 2),
                ("Wave", 3),
                ("Flashing", 18),
                ("Off", 0)
            ]
        );
        assert_eq!(
            names(&bar),
            [
                ("Direct", 1),
                ("Breathing", 2),
                ("Wave", 32),
                ("Raindrops", 10),
                ("Off", 0)
            ]
        );

        let breathing = &keyboard[1];
        assert_eq!((breathing.speed_min, breathing.speed_max), (0, 10));
        assert_eq!(breathing.defaults.speed, 5);
        assert_eq!(breathing.brightness_max, 50);
        assert_eq!(breathing.defaults.brightness, 50);
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(breathing.defaults.colors, vec![Rgb::BLACK; 7]);
        assert_eq!(keyboard[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!keyboard[0].has_speed());
        assert!(!keyboard[4].has_brightness());
    }

    #[test]
    fn direct_mode_matches_set_colors_at_full_brightness() {
        let colors = [Rgb::new(1, 2, 3); 4];

        for model in &MODELS {
            let leds = vec![Rgb::new(9, 8, 7); model.leds];
            let modes = mode_list(model);
            let settings = modes[0].settings(&ModeChoice::new("Direct"));

            assert_eq!(
                mode_frames(model, &modes[0], &settings, &leds),
                direct_frames(model, &leds)
            );
        }

        // A dimmer Direct changes only the mode report
        let modes = mode_list(&MODELS[1]);
        let choice = ModeChoice {
            brightness: Some(20),
            ..ModeChoice::new("Direct")
        };
        let settings = modes[0].settings(&choice);
        let frames = mode_frames(&MODELS[1], &modes[0], &settings, &colors);
        assert_eq!(frames[0], mode_frame(1, 20, 0));
        assert_eq!(frames[1..], direct_frames(&MODELS[1], &colors)[1..]);

        // The light bar's Direct uses 0x33
        let modes = mode_list(&MODELS[0]);
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        let leds = vec![Rgb::WHITE; 22];
        let frames = mode_frames(&MODELS[0], &modes[0], &settings, &leds);
        assert_eq!(frames[0], mode_frame(0x33, 50, 0));
    }

    #[test]
    fn effects_send_mode_then_seven_colours() {
        let keyboard = mode_list(&MODELS[1]);
        let palette: Vec<Rgb> = (1..=7).map(|n| Rgb::new(n, n * 2, n * 3)).collect();
        let choice = ModeChoice {
            speed: Some(8),
            brightness: Some(30),
            colors: Some(palette.clone()),
            ..ModeChoice::new("Flashing")
        };
        let settings = keyboard[3].settings(&choice);
        let frames = mode_frames(&MODELS[1], &keyboard[3], &settings, &[Rgb::BLACK; 4]);

        assert_eq!(frames.len(), 8);
        assert_eq!(
            frames[0],
            Frame::Feature(vec![0, 0x08, 0x02, 18, 8, 30, 0x08, 0, 0])
        );
        assert_eq!(
            frames[1],
            Frame::Feature(vec![0, 0x14, 0, 1, 1, 2, 3, 0, 0])
        );
        assert_eq!(
            frames[7],
            Frame::Feature(vec![0, 0x14, 0, 7, 7, 14, 21, 0, 0])
        );

        // The light bar's wave: value 32, colours in the keyboard format
        let bar = mode_list(&MODELS[0]);
        let settings = bar[2].settings(&ModeChoice::new("Wave"));
        let frames = mode_frames(&MODELS[0], &bar[2], &settings, &[Rgb::BLACK; 22]);
        assert_eq!(frames.len(), 8);
        assert_eq!(
            frames[0],
            Frame::Feature(vec![0, 0x08, 0x02, 32, 5, 50, 0x08, 0, 0])
        );
        assert_eq!(
            frames[1],
            Frame::Feature(vec![0, 0x14, 0, 1, 0, 0, 0, 0, 0])
        );
    }

    #[test]
    fn off_mode_sends_turn_off_only() {
        for model in &MODELS {
            let modes = mode_list(model);
            let off = modes.len() - 1;
            let settings = modes[off].settings(&ModeChoice::new("Off"));
            let frames = mode_frames(model, &modes[off], &settings, &vec![Rgb::WHITE; model.leds]);

            assert_eq!(
                frames,
                vec![Frame::Feature(vec![0, 0x09, 0x02, 0, 0, 0, 0, 0, 0])]
            );
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The device keeps no state: set_colors opens with the Direct mode
        // report, then the colours, so it sends the same frames after any
        // effect or Off as on a fresh instance. The report is what ends the
        // effect, and the effects never send it.
        for model in &MODELS {
            let colors: Vec<Rgb> = (0..model.leds)
                .map(|led| Rgb::new(led as u8, 3, 7))
                .collect();
            let direct = direct_frames(model, &colors);
            let direct_value = if model.is_keyboard() { 1 } else { 0x33 };

            assert_eq!(direct[0], mode_frame(direct_value, 50, 0));

            for mode in mode_list(model).iter().skip(1) {
                let settings = mode.settings(&ModeChoice::new(&mode.name));
                let frames = mode_frames(model, mode, &settings, &colors);

                assert!(!frames.contains(&direct[0]), "{}", mode.name);
                assert_ne!(frames, direct, "{}", mode.name);
            }
        }
    }

    #[test]
    fn imports_both_products() {
        let controller = OpenRgbController {
            name: "Ionico Keyboard".into(),
            vendor: "Pcspecialist".into(),
            location: "HID: /dev/hidraw2".into(),
            colors: vec![Rgb::new(1, 2, 3); 4],
            ..Default::default()
        };
        let nodes = [node(0xCE00, 0xFF12, 1)];
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.name, "Ionico Keyboard");
        assert_eq!(config.colors.len(), 4);

        // A bar controller cannot be mapped to the keyboard node
        let bar = OpenRgbController {
            name: "Ionico Light Bar".into(),
            colors: vec![Rgb::BLACK; 22],
            ..controller
        };
        assert!(import_with(&bar, &nodes).is_none());
        assert!(import_with(&bar, &[node(0x6005, 0xFF03, 1)]).is_some());
    }

    #[test]
    fn ids_are_made_unique() {
        let mut taken = Vec::new();
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#2");
    }
}
