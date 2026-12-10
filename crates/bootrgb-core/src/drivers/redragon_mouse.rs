// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Redragon mice with the 16-byte feature report protocol
//! (USB 04D9:xxxx): M711 Cobra, M715 Dagger, M716 Inquisitor, M908 Impact,
//! M602 Griffin, M808 Storm, M801 Sniper, M810 Taipan, M987 Reaping, M921
//! Azzinoth and M711-FPS-1 Cobra FPS.
//!
//! Ported from OpenRGB's `RedragonController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; original
//! driver by Adam Honse): the eleven detector registrations and the write
//! and apply packets. (The M914 NIX wireless mice use a different chip and
//! are handled by the `areson_mouse` driver.)
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_IP`): vendor 0x04D9, one of the
//! product ids below, interface 2, any usage on usage page 0xFFA0.
//! Detection only opens the node.
//!
//! Every packet is a 16-byte feature report with report id 0x02. A "write"
//! packet is `02 F3 <address lo> <address hi> <size> 00 00 00 <data>`, the
//! "apply" packet is `02 F1 02 04 00 ...`. Writing colours (`set_colors`)
//! shows OpenRGB's Static mode (there is no direct mode):
//!
//! 1. the first time only: write 1 byte `00` to 0x002C (select profile 0)
//!    and apply; OpenRGB does this when it opens the mouse;
//! 2. write 6 bytes to 0x0449: `R G B 01 <speed 00> <mode 02>`;
//! 3. apply.
//!
//! OpenRGB marks the modes "automatic save", i.e. the mouse's firmware may
//! keep the lighting settings in its profile memory; no separate save
//! command exists and none is sent.
//!
//! Differences from OpenRGB: the profile selection and its apply are sent
//! before the first colour write, not while the node is opened during
//! detection, so detection sends nothing.
//!
//! Modes (OpenRGB's five, in its order, all flagged "automatic save"):
//! Static (0x02), Wave (0x00), Breathing (0x04, with a random colour option
//! that sends mode 0x01), Rainbow (0x08) and Flashing (0x10). None has a
//! speed, brightness or direction. `set_mode` ports `DeviceUpdateMode`
//! exactly: the colour/mode write of step 2 with the LED's colour (every
//! mode sends it, Rainbow too) and speed 0, then the apply report. The
//! profile selection of step 1 runs before the first write of any kind.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "redragon_mouse";

const REDRAGON_MOUSE_VID: u16 = 0x04D9;
const INTERFACE: u8 = 2;
const USAGE_PAGE: u16 = 0xFFA0;

const REPORT_ID: u8 = 0x02;
const REPORT_SIZE: usize = 16;

const ADDRESS_PROFILE: u16 = 0x002C;
const ADDRESS_COLOR_MODE: u16 = 0x0449;

const MODE_WAVE: u8 = 0x00;
const MODE_RANDOM_BREATHING: u8 = 0x01;
const MODE_STATIC: u8 = 0x02;
const MODE_BREATHING: u8 = 0x04;
const MODE_RAINBOW: u8 = 0x08;
const MODE_FLASHING: u8 = 0x10;
const SPEED_NONE: u8 = 0x00;

/// One mouse the OpenRGB detector registers.
struct Model {
    name: &'static str,
    product_id: u16,
}

const MODELS: [Model; 11] = [
    Model {
        name: "Redragon M711 Cobra",
        product_id: 0xFC30,
    },
    Model {
        name: "Redragon M715 Dagger",
        product_id: 0xFC39,
    },
    Model {
        name: "Redragon M716 Inquisitor",
        product_id: 0xFC3A,
    },
    Model {
        name: "Redragon M908 Impact",
        product_id: 0xFC4D,
    },
    Model {
        name: "Redragon M602 Griffin",
        product_id: 0xFC38,
    },
    Model {
        name: "Redragon M808 Storm",
        product_id: 0xFC5F,
    },
    Model {
        name: "Redragon M801 Sniper",
        product_id: 0xFC58,
    },
    Model {
        name: "Redragon M810 Taipan",
        product_id: 0xFA7E,
    },
    Model {
        name: "Redragon M987 Reaping",
        product_id: 0xFC69,
    },
    Model {
        name: "Redragon M921 Azzinoth",
        product_id: 0xFC40,
    },
    Model {
        name: "Redragon M711-FPS-1 Cobra FPS",
        product_id: 0xFC62,
    },
];

impl Model {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(REDRAGON_MOUSE_VID, self.product_id)
            && info.interface_number == Some(INTERFACE)
            && info.has_usage_page(USAGE_PAGE)
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RedragonMouse)]
}

/// Where feature reports go; the hidraw node, or a recorder in tests.
trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

/// OpenRGB `SendMouseApply`.
fn apply_report() -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];

    report[0x00] = REPORT_ID;
    report[0x01] = 0xF1;
    report[0x02] = 0x02;
    report[0x03] = 0x04;
    report
}

/// OpenRGB `SendWritePacket`; at most 8 data bytes fit.
fn write_report(address: u16, data: &[u8]) -> [u8; REPORT_SIZE] {
    assert!(
        data.len() <= REPORT_SIZE - 8,
        "too much data for one packet"
    );

    let mut report = [0u8; REPORT_SIZE];

    report[0x00] = REPORT_ID;
    report[0x01] = 0xF3;
    report[0x02] = (address & 0xFF) as u8;
    report[0x03] = (address >> 8) as u8;
    report[0x04] = data.len() as u8;
    report[0x08..0x08 + data.len()].copy_from_slice(data);
    report
}

/// OpenRGB `SendMouseMode(mode, speed, red, green, blue)`.
fn color_mode_report(mode: u8, speed: u8, color: Rgb) -> [u8; REPORT_SIZE] {
    write_report(
        ADDRESS_COLOR_MODE,
        &[color.r, color.g, color.b, 0x01, speed, mode],
    )
}

/// The profile selection OpenRGB sends when it opens the mouse.
fn select_profile(sink: &mut dyn Sink) -> io::Result<()> {
    sink.send_feature(&write_report(ADDRESS_PROFILE, &[0x00]))?;
    sink.send_feature(&apply_report())
}

/// OpenRGB's Static mode with `color`, then apply.
fn show(sink: &mut dyn Sink, color: Rgb) -> io::Result<()> {
    sink.send_feature(&color_mode_report(MODE_STATIC, SPEED_NONE, color))?;
    sink.send_feature(&apply_report())
}

/// OpenRGB's mode list (`RGBController_RedragonMouse`).
fn mode_list() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;

    vec![
        ModeInfo::new("Static", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_flags(save),
        ModeInfo::new("Wave", u32::from(MODE_WAVE))
            .with_per_led_colors()
            .with_flags(save),
        ModeInfo::new("Breathing", u32::from(MODE_BREATHING))
            .with_per_led_colors()
            .with_random_colors()
            .with_flags(save),
        ModeInfo::new("Rainbow", u32::from(MODE_RAINBOW)).with_flags(save),
        ModeInfo::new("Flashing", u32::from(MODE_FLASHING))
            .with_per_led_colors()
            .with_flags(save),
    ]
}

/// OpenRGB `DeviceUpdateMode` for the mode `index` of [`mode_list`]: the
/// mode write with the LED's colour, then the apply report.
fn send_mode(
    sink: &mut dyn Sink,
    index: usize,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode number {index}")))?;
    let mut value = mode.value as u8;

    if value == MODE_BREATHING && settings.color_mode == ColorMode::Random {
        value = MODE_RANDOM_BREATHING;
    }

    let color = colors.first().copied().unwrap_or(Rgb::BLACK);

    sink.send_feature(&color_mode_report(value, SPEED_NONE, color))
        .and_then(|()| sink.send_feature(&apply_report()))
        .map_err(|err| Error::io(format!("setting the {} mode", mode.name), err))
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: "Redragon".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
    }
}

struct RedragonMouse;

impl Driver for RedragonMouse {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let Some(model) = MODELS.iter().find(|model| model.matches(&node)) else {
                continue;
            };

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

            devices.push(Box::new(Mouse {
                info: build_info(&node, model),
                io,
                profile_selected: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        import_with(controller, &info)
    }
}

fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.matches(node))?;

    if controller.name != model.name {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

struct Mouse {
    info: DeviceInfo,
    io: HidDevice,
    /// Profile 0 was selected by this process.
    profile_selected: bool,
}

impl Device for Mouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Some(&color) = colors.first() else {
            return Err(Error::protocol(format!(
                "{} takes one colour",
                self.info.name
            )));
        };

        let name = &self.info.name;

        if !self.profile_selected {
            select_profile(&mut self.io)
                .map_err(|err| Error::io(format!("selecting the profile of {name}"), err))?;
            self.profile_selected = true;
        }

        show(&mut self.io, color)
            .map_err(|err| Error::io(format!("writing the colour to {name}"), err))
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
        let name = &self.info.name;

        if !self.profile_selected {
            select_profile(&mut self.io)
                .map_err(|err| Error::io(format!("selecting the profile of {name}"), err))?;
            self.profile_selected = true;
        }

        send_mode(&mut self.io, index, settings, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
    use crate::openrgb;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(product_id: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw2".into(),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x04D9,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-2/input2".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let pids: Vec<u16> = MODELS.iter().map(|model| model.product_id).collect();
        assert_eq!(
            pids,
            [
                0xFC30, 0xFC39, 0xFC3A, 0xFC4D, 0xFC38, 0xFC5F, 0xFC58, 0xFA7E, 0xFC69, 0xFC40,
                0xFC62
            ]
        );

        for model in &MODELS {
            // Any usage on page 0xFFA0
            assert!(model.matches(&node(model.product_id, Some(2), &[(0xFFA0, 0x01)])));
            assert!(model.matches(&node(model.product_id, Some(2), &[(0xFFA0, 0x77)])));
            assert!(!model.matches(&node(model.product_id, Some(1), &[(0xFFA0, 0x01)])));
            assert!(!model.matches(&node(model.product_id, Some(2), &[(0xFF00, 0x01)])));
        }

        assert!(!MODELS[0].matches(&node(0xFC39, Some(2), &[(0xFFA0, 0x01)])));
    }

    #[test]
    fn apply_packet() {
        let report = apply_report();
        assert_eq!(report.len(), 16);
        assert_eq!(&report[..4], [0x02, 0xF1, 0x02, 0x04]);
        assert!(report[4..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn write_packet() {
        let report = write_report(0x0449, &[1, 2, 3]);
        assert_eq!(
            report,
            [0x02, 0xF3, 0x49, 0x04, 3, 0, 0, 0, 1, 2, 3, 0, 0, 0, 0, 0]
        );

        let report = write_report(0x002C, &[0x00]);
        assert_eq!(&report[..9], [0x02, 0xF3, 0x2C, 0x00, 1, 0, 0, 0, 0]);
    }

    #[test]
    fn static_mode_packet() {
        let report = color_mode_report(MODE_STATIC, 0, Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(
            report,
            [0x02, 0xF3, 0x49, 0x04, 6, 0, 0, 0, 0x11, 0x22, 0x33, 0x01, 0x00, 0x02, 0, 0]
        );
    }

    #[test]
    fn profile_selection_is_separate_from_the_colour() {
        let mut recorder = Recorder::default();
        select_profile(&mut recorder).unwrap();
        assert_eq!(recorder.reports.len(), 2);
        assert_eq!(recorder.reports[0][2], 0x2C);
        assert_eq!(recorder.reports[1][1], 0xF1);

        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::WHITE).unwrap();
        assert_eq!(recorder.reports.len(), 2);
        assert_eq!(recorder.reports[0][1], 0xF3);
        assert_eq!(recorder.reports[1][1], 0xF1);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let mouse = node(0xFC4D, Some(2), &[(0xFFA0, 0x01)]);
        let profile = r#"{"controllers": [
            {"name": "Redragon M908 Impact", "active_mode": 0, "modes": [{"name": "Static"}],
             "location": "HID: /dev/hidraw2", "colors": [16711935]},
            {"name": "Redragon M711 Cobra", "location": "HID: /dev/hidraw2", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &mouse).unwrap();
        assert_eq!(config.id, "hid:04d9:fc4d:usb-0000:00:14.0-2");
        assert_eq!(config.colors, vec![Rgb::new(255, 0, 255)]);

        // The node belongs to another model
        assert!(import_with(&controllers[1], &mouse).is_none());
    }

    fn sent(index: usize, color_mode: Option<ColorMode>, colors: &[Rgb]) -> Vec<Vec<u8>> {
        let mut settings = mode_list()[index].defaults.clone();

        if let Some(color_mode) = color_mode {
            settings.color_mode = color_mode;
        }

        let mut recorder = Recorder::default();
        send_mode(&mut recorder, index, &settings, colors).unwrap();
        recorder.reports
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            ["Static", "Wave", "Breathing", "Rainbow", "Flashing"]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0x02, 0x00, 0x04, 0x08, 0x10]);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert!(modes
            .iter()
            .all(|mode| !mode.has_speed() && !mode.has_brightness()));

        // Per-LED colour except Rainbow; random colours only for Breathing
        assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
        assert_eq!(
            modes[2].color_modes(),
            [ColorMode::PerLed, ColorMode::Random]
        );
        assert_eq!(modes[2].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[3].color_modes(), [ColorMode::None]);
    }

    #[test]
    fn static_mode_equals_the_colour_path() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(sent(0, None, &[Rgb::new(1, 2, 3)]), recorder.reports);
    }

    #[test]
    fn modes_send_their_value_with_the_led_colour() {
        let color = [Rgb::new(0x11, 0x22, 0x33)];

        for (index, value) in [(1, 0x00u8), (2, 0x04), (3, 0x08), (4, 0x10)] {
            let reports = sent(index, None, &color);

            assert_eq!(
                reports,
                [
                    vec![
                        0x02, 0xF3, 0x49, 0x04, 6, 0, 0, 0, 0x11, 0x22, 0x33, 0x01, 0x00, value, 0,
                        0
                    ],
                    apply_report().to_vec(),
                ]
            );
        }
    }

    #[test]
    fn random_breathing_is_mode_one() {
        let reports = sent(2, Some(ColorMode::Random), &[Rgb::new(5, 6, 7)]);

        assert_eq!(reports[0][13], 0x01);
        assert_eq!(&reports[0][8..11], [5, 6, 7]);
        assert_eq!(reports[1], apply_report());

        // Random colours only change Breathing
        assert_eq!(sent(4, Some(ColorMode::Random), &[Rgb::WHITE])[0][13], 0x10);
    }

    /// The colour path keeps no mode state: after any mode, `show` sends the
    /// same Static write and apply as on a fresh device (the profile selection
    /// of the first write is not a mode switch). `Mouse` wraps a hidraw node,
    /// so the sink-level functions it calls are tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);
        let mut fresh = Recorder::default();
        show(&mut fresh, color).unwrap();
        assert_eq!(fresh.reports.len(), 2);
        assert_eq!(fresh.reports[0][0x0D], MODE_STATIC);

        for (index, mode) in mode_list().iter().enumerate() {
            if mode.value == u32::from(MODE_STATIC) {
                continue;
            }

            let mut recorder = Recorder::default();
            let settings = mode_list()[index].defaults.clone();
            send_mode(&mut recorder, index, &settings, &[color]).unwrap();
            let before = recorder.reports.len();
            show(&mut recorder, color).unwrap();

            assert_eq!(
                recorder.reports[before..],
                fresh.reports[..],
                "{} must be ended by the next colour write",
                mode.name
            );
        }
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut recorder = Recorder::default();
        let settings = mode_list()[0].defaults.clone();
        assert!(send_mode(&mut recorder, 5, &settings, &[]).is_err());
        assert!(recorder.reports.is_empty());
    }
}
