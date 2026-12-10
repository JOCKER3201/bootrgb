// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte AORUS WATERFORCE X II 360 AIO coolers (Castor3 USB HID
//! controller, VID 0x0414 PID 0x7A5E): the LED ring on the pump head, which
//! the fans' lighting follows.
//!
//! Ported from OpenRGB 1.1 `Controllers/GigabyteCastor3Controller`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). The LCD
//! of the cooler is not handled by OpenRGB and not here either.
//!
//! Matching, as OpenRGB's
//! `REGISTER_HID_DETECTOR_IPU(0x0414, 0x7A5E, interface 0, usage page 0x0000,
//! usage 0x0002)`: one device per matching hidraw node.
//!
//! # Detection
//!
//! The node is opened (as `hid_open_path` does) and nothing is sent.
//! OpenRGB's controller constructor also sends a firmware version request
//! (`DE 00`, answer read for up to two seconds); the version is only a
//! label there, so bootrgb skips the request.
//!
//! # Writing colours
//!
//! The controller has no per-LED or direct mode; every lighting change is a
//! hardware effect. The colour is shown with OpenRGB's `Static` mode: three
//! 6144-byte output reports (report id `0x99`, payload zero-padded):
//!
//! 1. `C9 01 <speed*20> <brightness> 02 01` effect select, with OpenRGB's
//!    defaults speed 5 and brightness 10;
//! 2. `CD R G B` the colour;
//! 3. `B6` apply.
//!
//! Black uses OpenRGB's `Off` mode instead (`C9 01 00 0A 02 01`, `CD 00 00
//! 00`, `B6`). OpenRGB does not mark the Castor3 modes as saved, and bootrgb
//! sends nothing else for colours (no palette registers, no other effects);
//! whether the firmware keeps the last effect over a power cycle is not
//! documented.
//!
//! # Lighting modes
//!
//! `modes()` lists OpenRGB's 13 modes (Off, Static, Pulse, Flash, Double
//! Flash, Spectrum Cycle, Gradient, Color Shift, Wave, Rainbow, Tri-Color,
//! Spin, Switch). `set_mode` sends what `DeviceUpdateMode()` sends: the
//! `C9` effect select, then either the `CD` colour (single-colour effects)
//! or the four palette registers `B0` to `B3` (palette effects, padded to
//! eight colours with the last one), then the `B6` apply. There is no
//! per-LED colour mode, no zone mode, no save command and no automatic-save
//! flag. "Off" is `Off` (style 0xFF is OpenRGB's own sentinel).

use std::path::PathBuf;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_castor3";
const DEVICE_NAME: &str = "Gigabyte Aorus Waterforce X II 360";
const VENDOR: &str = "Gigabyte";

const VENDOR_ID: u16 = 0x0414;
const PRODUCT_ID: u16 = 0x7A5E;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0x0000;
const USAGE: u16 = 0x0002;

const REPORT_ID: u8 = 0x99;
/// Report id plus 6143 payload bytes.
const REPORT_LEN: usize = 6144;

const CMD_EFFECT: u8 = 0xC9;
const CMD_COLOR: u8 = 0xCD;
const CMD_APPLY: u8 = 0xB6;

const STYLE_STATIC: u8 = 0x01;
/// OpenRGB's default speed (1 to 5, sent as `speed * 20`).
const SPEED_DEFAULT: u8 = 5;
/// OpenRGB's default brightness (1 to 10).
const BRIGHTNESS_DEFAULT: u8 = 10;
/// The `b4`/`b5` bytes of the single-colour effects.
const EFFECT_B4: u8 = 0x02;
const EFFECT_B5: u8 = 0x01;

const CMD_PALETTE: [u8; 4] = [0xB0, 0xB1, 0xB2, 0xB3];

const STYLE_PULSE: u8 = 0x02;
const STYLE_CYCLE: u8 = 0x03;
const STYLE_FLASH: u8 = 0x04;
const STYLE_DOUBLE_FLASH: u8 = 0x05;
const STYLE_GRADIENT: u8 = 0x06;
const STYLE_COLOR_SHIFT: u8 = 0x07;
const STYLE_WAVE: u8 = 0x08;
const STYLE_RAINBOW: u8 = 0x0A;
const STYLE_TRI_COLOR: u8 = 0x0B;
const STYLE_SPIN: u8 = 0x0C;
const STYLE_SWITCH: u8 = 0x0D;
/// OpenRGB's sentinel value of the "Off" mode (not a wire value).
const MODE_OFF: u32 = 0xFF;

const SPEED_MIN: u32 = 1;
const SPEED_MAX: u32 = 5;
const BRIGHTNESS_MIN: u32 = 1;
const BRIGHTNESS_MAX: u32 = 10;

/// How an effect takes its colours (OpenRGB `castor3_color_type`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ColorType {
    None,
    Single,
    Palette,
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteCastor3)]
}

/// An effect with speed and brightness (OpenRGB's constructor).
fn effect(name: &str, style: u8) -> ModeInfo {
    ModeInfo::new(name, u32::from(style))
        .with_speed(SPEED_MIN, SPEED_MAX, u32::from(SPEED_DEFAULT))
        .with_brightness(
            BRIGHTNESS_MIN,
            BRIGHTNESS_MAX,
            u32::from(BRIGHTNESS_DEFAULT),
        )
}

/// The modes of the Castor3, in OpenRGB's order.
fn castor_modes() -> Vec<ModeInfo> {
    let single = [Rgb::BLACK];
    let color_shift = [
        Rgb::new(0xFF, 0x00, 0x00),
        Rgb::new(0xFF, 0x72, 0x00),
        Rgb::new(0xFF, 0xFF, 0x00),
        Rgb::new(0x00, 0xFF, 0x00),
        Rgb::new(0x00, 0xFF, 0xFF),
        Rgb::new(0x00, 0x00, 0xFF),
        Rgb::new(0xFF, 0x00, 0xFF),
        Rgb::new(0xFF, 0x80, 0x80),
    ];

    vec![
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Static", u32::from(STYLE_STATIC))
            .with_brightness(
                BRIGHTNESS_MIN,
                BRIGHTNESS_MAX,
                u32::from(BRIGHTNESS_DEFAULT),
            )
            .with_mode_colors(1, 1, &single),
        effect("Pulse", STYLE_PULSE).with_mode_colors(1, 1, &single),
        effect("Flash", STYLE_FLASH).with_mode_colors(1, 1, &single),
        effect("Double Flash", STYLE_DOUBLE_FLASH).with_mode_colors(1, 1, &single),
        effect("Spectrum Cycle", STYLE_CYCLE),
        effect("Gradient", STYLE_GRADIENT).with_mode_colors(1, 1, &single),
        effect("Color Shift", STYLE_COLOR_SHIFT).with_mode_colors(1, 8, &color_shift),
        effect("Wave", STYLE_WAVE),
        effect("Rainbow", STYLE_RAINBOW),
        effect("Tri-Color", STYLE_TRI_COLOR).with_mode_colors(
            1,
            3,
            &[
                Rgb::new(0x00, 0x00, 0xFF),
                Rgb::new(0x7D, 0x00, 0xFF),
                Rgb::new(0xFF, 0x00, 0xFF),
            ],
        ),
        effect("Spin", STYLE_SPIN).with_mode_colors(
            1,
            3,
            &[
                Rgb::new(0xFF, 0x00, 0xFE),
                Rgb::new(0x00, 0xFF, 0xFB),
                Rgb::new(0xFF, 0xFF, 0x00),
            ],
        ),
        effect("Switch", STYLE_SWITCH).with_mode_colors(
            1,
            2,
            &[Rgb::new(0xFF, 0x00, 0xFE), Rgb::new(0x00, 0xFF, 0xFB)],
        ),
    ]
}

/// The `b4`, `b5` bytes and colour type of a style (OpenRGB
/// `DeviceUpdateMode`); `brightness` is the Gradient's `b4`.
fn style_layout(style: u8, brightness: u8) -> (u8, u8, ColorType) {
    match style {
        STYLE_STATIC | STYLE_PULSE | STYLE_FLASH | STYLE_DOUBLE_FLASH => {
            (EFFECT_B4, EFFECT_B5, ColorType::Single)
        }
        STYLE_GRADIENT => (brightness, EFFECT_B5, ColorType::Single),
        STYLE_CYCLE | STYLE_WAVE | STYLE_RAINBOW => (EFFECT_B4, EFFECT_B5, ColorType::None),
        STYLE_COLOR_SHIFT => (0x08, 0x02, ColorType::Palette),
        _ => (EFFECT_B4, EFFECT_B5, ColorType::Palette),
    }
}

/// The reports of OpenRGB `SetEffect`.
fn effect_reports(
    style: u8,
    speed: u8,
    brightness: u8,
    layout: (u8, u8, ColorType),
    colors: &[Rgb],
) -> Vec<Vec<u8>> {
    let (b4, b5, color_type) = layout;
    let mut reports = vec![report(&[
        CMD_EFFECT,
        style,
        speed.wrapping_mul(20),
        brightness,
        b4,
        b5,
    ])];

    match color_type {
        ColorType::Single => {
            let color = colors
                .first()
                .copied()
                .unwrap_or(Rgb::new(0xFF, 0x66, 0x00));
            reports.push(report(&[CMD_COLOR, color.r, color.g, color.b]));
        }
        ColorType::Palette => {
            let fallback = Rgb::new(0xFF, 0x00, 0x00);
            let palette: Vec<Rgb> = (0..8)
                .map(|index| {
                    colors
                        .get(index)
                        .or(colors.last())
                        .copied()
                        .unwrap_or(fallback)
                })
                .collect();

            for (register, pair) in CMD_PALETTE.iter().zip(palette.chunks(2)) {
                reports.push(report(&[
                    *register, style, pair[0].r, pair[0].g, pair[0].b, pair[1].r, pair[1].g,
                    pair[1].b, 0x00,
                ]));
            }
        }
        ColorType::None => {}
    }

    reports.push(report(&[CMD_APPLY]));
    reports
}

/// The reports `set_mode` sends for `mode` (OpenRGB `DeviceUpdateMode`).
fn mode_reports(mode: &ModeInfo, settings: &ModeSettings) -> Vec<Vec<u8>> {
    if mode.value == MODE_OFF {
        // OpenRGB `SetOff`: Static, speed 0, black.
        return static_reports(Rgb::BLACK);
    }

    let style = mode.value as u8;
    // Modes without a parameter use OpenRGB's defaults.
    let speed = if mode.has_speed() {
        settings.speed as u8
    } else {
        SPEED_DEFAULT
    };
    let brightness = if mode.has_brightness() {
        settings.brightness as u8
    } else {
        BRIGHTNESS_DEFAULT
    };

    effect_reports(
        style,
        speed,
        brightness,
        style_layout(style, brightness),
        &settings.colors,
    )
}

/// One 6144-byte output report carrying `payload`.
fn report(payload: &[u8]) -> Vec<u8> {
    let mut data = vec![0u8; REPORT_LEN];
    data[0] = REPORT_ID;
    let length = payload.len().min(REPORT_LEN - 1);
    data[1..=length].copy_from_slice(&payload[..length]);
    data
}

/// The reports that show `color` (OpenRGB `SetEffect` for `Static`, or
/// `SetOff` for black).
fn static_reports(color: Rgb) -> Vec<Vec<u8>> {
    let off = color == Rgb::BLACK;
    let speed = if off { 0 } else { SPEED_DEFAULT * 20 };

    vec![
        report(&[
            CMD_EFFECT,
            STYLE_STATIC,
            speed,
            BRIGHTNESS_DEFAULT,
            EFFECT_B4,
            EFFECT_B5,
        ]),
        report(&[CMD_COLOR, color.r, color.g, color.b]),
        report(&[CMD_APPLY]),
    ]
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct GigabyteCastor3;

impl Driver for GigabyteCastor3 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut taken: Vec<String> = Vec::new();

        for node in nodes {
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

            let base_id = node.stable_id();
            let count = taken.iter().filter(|id| **id == base_id).count();
            taken.push(base_id.clone());
            let id = if count == 0 {
                base_id
            } else {
                format!("{base_id}#{}", count + 1)
            };

            ctx.log(format!("{DEVICE_NAME} on {path}"));
            devices.push(Box::new(CastorDevice::new(build_info(&node, id), io)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("LED Ring", 1)],
    }
}

/// The colour an OpenRGB profile shows: the `Static` mode's colour, or
/// black for `Off`. Hardware effects have no static equivalent.
fn import_color(controller: &OpenRgbController) -> Option<Rgb> {
    match controller.active_mode_name()? {
        "Off" => Some(Rgb::BLACK),
        "Static" => controller
            .modes
            .get(controller.active_mode?)?
            .colors
            .first()
            .copied(),
        _ => None,
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = PathBuf::from(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_candidate(node))?;
    let color = import_color(controller)?;

    Some(DeviceConfig::new(
        node.stable_id(),
        DEVICE_NAME,
        vec![color],
    ))
}

struct CastorDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl CastorDevice {
    fn new(info: DeviceInfo, io: HidDevice) -> CastorDevice {
        CastorDevice { info, io }
    }
}

impl Device for CastorDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        for data in static_reports(color) {
            self.io
                .write(&data)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        castor_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = castor_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        for data in mode_reports(&mode, settings) {
            self.io
                .write(&data)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    fn node(path: &str, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "ABC123".into(),
            name: "Castor3".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input0".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn reports_are_padded_to_6144_bytes() {
        let data = report(&[0xB6]);
        assert_eq!(data.len(), 6144);
        assert_eq!(&data[..3], &[0x99, 0xB6, 0x00]);
        assert!(data[2..].iter().all(|&byte| byte == 0));

        let long = report(&[0xAA; 7000]);
        assert_eq!(long.len(), 6144);
        assert!(long[1..].iter().all(|&byte| byte == 0xAA));
    }

    #[test]
    fn static_colour_sequence() {
        let reports = static_reports(Rgb::new(0x12, 0x34, 0x56));

        assert_eq!(reports.len(), 3);
        assert_eq!(
            &reports[0][..8],
            &[0x99, 0xC9, 0x01, 100, 10, 0x02, 0x01, 0x00]
        );
        assert_eq!(&reports[1][..6], &[0x99, 0xCD, 0x12, 0x34, 0x56, 0x00]);
        assert_eq!(&reports[2][..3], &[0x99, 0xB6, 0x00]);
    }

    #[test]
    fn black_is_openrgb_off() {
        let reports = static_reports(Rgb::BLACK);

        assert_eq!(&reports[0][..7], &[0x99, 0xC9, 0x01, 0, 10, 0x02, 0x01]);
        assert_eq!(&reports[1][..5], &[0x99, 0xCD, 0, 0, 0]);
        assert_eq!(&reports[2][..2], &[0x99, 0xB6]);
    }

    #[test]
    fn matches_openrgb_registration() {
        assert!(is_candidate(&node("/dev/hidraw3", Some(0), &[(0, 2)])));
        assert!(!is_candidate(&node("/dev/hidraw3", Some(1), &[(0, 2)])));
        assert!(!is_candidate(&node("/dev/hidraw3", None, &[(0, 2)])));
        assert!(!is_candidate(&node(
            "/dev/hidraw3",
            Some(0),
            &[(0xFF00, 2)]
        )));

        let mut other = node("/dev/hidraw3", Some(0), &[(0, 2)]);
        other.product_id = 0x7A5F;
        assert!(!is_candidate(&other));
    }

    fn profile_controller(mode: &str, mode_color: Option<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: VENDOR.into(),
            description: "Gigabyte Aorus Waterforce X II 360 AIO Cooler".into(),
            location: "HID: /dev/hidraw3".into(),
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Off".into(),
                    colors: Vec::new(),
                },
                OpenRgbMode {
                    name: mode.into(),
                    colors: mode_color.into_iter().collect(),
                },
            ],
            zones: vec![OpenRgbZone {
                name: "LED Ring".into(),
                leds_count: 1,
                leds_min: 1,
                leds_max: 1,
            }],
            colors: vec![Rgb::BLACK],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_static_and_off_only() {
        let nodes = [node("/dev/hidraw3", Some(0), &[(0, 2)])];
        let blue = Rgb::new(0, 0, 255);

        let config = import_with(&profile_controller("Static", Some(blue)), &nodes).unwrap();
        assert_eq!(config.id, "hid:0414:7a5e:ABC123");
        assert_eq!(config.colors, vec![blue]);

        assert!(import_with(&profile_controller("Wave", Some(blue)), &nodes).is_none());

        let mut off = profile_controller("Static", Some(blue));
        off.active_mode = Some(0);
        assert_eq!(import_with(&off, &nodes).unwrap().colors, vec![Rgb::BLACK]);

        // Another hidraw node, or a different controller
        assert!(import_with(&profile_controller("Static", Some(blue)), &[]).is_none());
        let mut foreign = profile_controller("Static", Some(blue));
        foreign.name = "Something else".into();
        assert!(import_with(&foreign, &nodes).is_none());
    }

    #[test]
    fn device_info_has_one_led() {
        let info = build_info(
            &node("/dev/hidraw3", Some(0), &[(0, 2)]),
            "hid:0414:7a5e:ABC123".into(),
        );

        assert_eq!(info.led_count(), 1);
        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.location, "HID: /dev/hidraw3");
        assert_eq!(info.driver, "gigabyte_castor3");
    }

    fn mode_named(name: &str) -> (usize, ModeInfo) {
        let modes = castor_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].clone())
    }

    fn payload(data: &[u8], len: usize) -> Vec<u8> {
        assert_eq!(data.len(), 6144);
        assert_eq!(data[0], 0x99);
        data[1..=len].to_vec()
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = castor_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Off",
                "Static",
                "Pulse",
                "Flash",
                "Double Flash",
                "Spectrum Cycle",
                "Gradient",
                "Color Shift",
                "Wave",
                "Rainbow",
                "Tri-Color",
                "Spin",
                "Switch"
            ]
        );
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn static_mode_sends_colour_with_brightness() {
        let (_, mode) = mode_named("Static");
        let mut settings = mode.defaults.clone();
        settings.brightness = 4;
        settings.colors = vec![Rgb::new(1, 2, 3)];
        let reports = mode_reports(&mode, &settings);

        assert_eq!(reports.len(), 3);
        // A mode without a speed parameter uses the default speed 5.
        assert_eq!(payload(&reports[0], 6), [0xC9, 0x01, 100, 4, 0x02, 0x01]);
        assert_eq!(payload(&reports[1], 4), [0xCD, 1, 2, 3]);
        assert_eq!(payload(&reports[2], 1), [0xB6]);
    }

    #[test]
    fn pulse_uses_speed_and_brightness() {
        let (_, mode) = mode_named("Pulse");
        let mut settings = mode.defaults.clone();
        settings.speed = 3;
        settings.brightness = 7;
        settings.colors = vec![Rgb::new(9, 8, 7)];
        let reports = mode_reports(&mode, &settings);

        assert_eq!(payload(&reports[0], 6), [0xC9, 0x02, 60, 7, 0x02, 0x01]);
        assert_eq!(payload(&reports[1], 4), [0xCD, 9, 8, 7]);
    }

    #[test]
    fn spectrum_cycle_sends_no_colour() {
        let (_, mode) = mode_named("Spectrum Cycle");
        let mut settings = mode.defaults.clone();
        settings.speed = 1;
        let reports = mode_reports(&mode, &settings);

        assert_eq!(reports.len(), 2);
        assert_eq!(payload(&reports[0], 6), [0xC9, 0x03, 20, 10, 0x02, 0x01]);
        assert_eq!(payload(&reports[1], 1), [0xB6]);
    }

    #[test]
    fn gradient_puts_brightness_in_b4() {
        let (_, mode) = mode_named("Gradient");
        let mut settings = mode.defaults.clone();
        settings.brightness = 6;
        let reports = mode_reports(&mode, &settings);

        assert_eq!(payload(&reports[0], 6), [0xC9, 0x06, 100, 6, 6, 0x01]);
        assert_eq!(payload(&reports[1], 4), [0xCD, 0, 0, 0]);
    }

    #[test]
    fn color_shift_sends_palette_padded_with_last_colour() {
        let (_, mode) = mode_named("Color Shift");
        let mut settings = mode.defaults.clone();
        settings.colors = vec![Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)];
        let reports = mode_reports(&mode, &settings);

        assert_eq!(reports.len(), 6);
        assert_eq!(payload(&reports[0], 6), [0xC9, 0x07, 100, 10, 0x08, 0x02]);
        assert_eq!(payload(&reports[1], 9), [0xB0, 7, 1, 1, 1, 2, 2, 2, 0]);
        assert_eq!(payload(&reports[2], 9), [0xB1, 7, 3, 3, 3, 3, 3, 3, 0]);
        assert_eq!(payload(&reports[3], 9), [0xB2, 7, 3, 3, 3, 3, 3, 3, 0]);
        assert_eq!(payload(&reports[4], 9), [0xB3, 7, 3, 3, 3, 3, 3, 3, 0]);
        assert_eq!(payload(&reports[5], 1), [0xB6]);
    }

    #[test]
    fn switch_default_palette() {
        let (_, mode) = mode_named("Switch");
        let reports = mode_reports(&mode, &mode.defaults);

        assert_eq!(payload(&reports[0], 6), [0xC9, 0x0D, 100, 10, 0x02, 0x01]);
        assert_eq!(
            payload(&reports[1], 9),
            [0xB0, 0x0D, 0xFF, 0x00, 0xFE, 0x00, 0xFF, 0xFB, 0]
        );
        assert_eq!(
            payload(&reports[4], 9),
            [0xB3, 0x0D, 0x00, 0xFF, 0xFB, 0x00, 0xFF, 0xFB, 0]
        );
    }

    /// `set_colors` keeps no mode state: it always sends the effect select of
    /// the Static style, the colour and the apply report, so it replaces any
    /// effect. `CastorDevice` wraps a hidraw node, so the report builders it
    /// uses are tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);
        let colour_path = static_reports(color);
        assert_eq!(colour_path.len(), 3);
        assert_eq!(
            payload(&colour_path[0], 6),
            [0xC9, 0x01, 100, 10, 0x02, 0x01]
        );
        assert_eq!(payload(&colour_path[1], 4), [0xCD, 1, 2, 3]);
        assert_eq!(payload(&colour_path[2], 1), [0xB6]);

        // The Static mode is the colour path
        let (_, static_mode) = mode_named("Static");
        let mut settings = static_mode.defaults.clone();
        settings.colors = vec![color];
        assert_eq!(mode_reports(&static_mode, &settings), colour_path);

        for mode in castor_modes()
            .iter()
            .filter(|mode| mode.value != u32::from(STYLE_STATIC))
        {
            let effect = mode_reports(mode, &mode.defaults);
            // Off is Static with speed 0 and black, the others another style
            assert_ne!(effect[0], colour_path[0], "{}", mode.name);
        }
    }

    #[test]
    fn off_mode_matches_set_off() {
        let (_, mode) = mode_named("Off");
        let reports = mode_reports(&mode, &mode.defaults);

        assert_eq!(reports, static_reports(Rgb::BLACK));
        assert_eq!(payload(&reports[0], 6), [0xC9, 0x01, 0, 10, 0x02, 0x01]);
    }
}
