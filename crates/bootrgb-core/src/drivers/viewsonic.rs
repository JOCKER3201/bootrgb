// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ViewSonic Elite gaming monitors with RGB lighting: XG270QG, XG271QG and
//! XG270QC.
//!
//! Ported from OpenRGB 1.1 `Controllers/ViewSonicController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Matching, as the three OpenRGB registrations (each needs interface 0):
//!
//! | Monitor | Id | Usage page / usage | Driver |
//! |---|---|---|---|
//! | XG270QG | 0416:5020 (Winbond) | 0xFF00 / 1 | `viewsonic_qg` |
//! | XG271QG | 0543:A004 | 0x0001 / any | `viewsonic_qg` |
//! | XG270QC | 0543:A002 | 0x0001 / 0 | `viewsonic_qc` |
//!
//! Detection only opens the node; nothing is sent.
//!
//! The monitor has two lighting zones, a downward facing "Base" light and
//! a back facing "Rear" light, one colour each. Colours are sent as
//! OpenRGB's "Custom" (QG) / "Static" (QC) mode, mode value 1, in one
//! feature report with report id 2: the XG270QG/XG271QG take 32 bytes, the
//! XG270QC 167 bytes. Per zone the report holds the mode, R, G, B, 0,
//! 0x0A, 0 (bytes 1-7 for Base, 8-14 for Rear) and byte 15 is 1; the rest
//! is zero.
//!
//! Lighting modes, as OpenRGB's two RGBControllers. XG270QG and XG271QG:
//! Off, Custom, Rainbow Wave, Breathing, Waterfall, Elite. XG270QC: Off,
//! Static, Breathing, Rainbow, Warp Speed, Stack. Every mode is the same
//! report with the mode value in both zones; the modes that take colours
//! (OpenRGB's per-LED ones) send the Base and Rear colours, the others
//! send black. The monitor's mode has no speed, brightness or direction.
//! OpenRGB's audio-reactive modes (QG: Jazz Wave, Elite Global; QC: Music,
//! Music Pulse) are commented out or unsupported upstream and left out.
//! There are no zone modes.
//!
//! The monitor remembers its last mode (OpenRGB marks every mode of this
//! device "automatic save"); there is no save command and none is sent.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "ViewSonic";

const WINBOND_VID: u16 = 0x0416;
const VIEWSONIC_VID: u16 = 0x0543;

const REPORT_ID: u8 = 0x02;
/// Report size of the XG270QG and XG271QG (OpenRGB sends the first 0x20
/// bytes of a 64-byte buffer).
const QG_REPORT_LEN: usize = 0x20;
/// Report size of the XG270QC.
const QC_REPORT_LEN: usize = 167;

/// Mode value of Custom (QG) / Static (QC).
const MODE_STATIC: u8 = 0x01;
/// Index of the end marker byte.
const END_MARKER: usize = 15;
const ZONE_NAMES: [&str; 2] = ["Base", "Rear"];

/// One OpenRGB registration.
struct Model {
    /// The detector name, which OpenRGB uses as the device name.
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    usage_page: u16,
    /// `None` = any usage (`REGISTER_HID_DETECTOR_IP`).
    usage: Option<u16>,
}

impl Model {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(self.vendor_id, self.product_id)
            && info.interface_number == Some(0)
            && match self.usage {
                Some(usage) => info.has_usage(self.usage_page, usage),
                None => info.has_usage_page(self.usage_page),
            }
    }
}

/// A protocol variant with the models that use it.
struct Family {
    driver: &'static str,
    report_len: usize,
    models: &'static [Model],
    /// OpenRGB's mode list of the variant.
    modes: fn() -> Vec<ModeInfo>,
}

const QG: Family = Family {
    driver: "viewsonic_qg",
    report_len: QG_REPORT_LEN,
    modes: qg_modes,
    models: &[
        Model {
            name: "ViewSonic Monitor XG270QG",
            vendor_id: WINBOND_VID,
            product_id: 0x5020,
            usage_page: 0xFF00,
            usage: Some(1),
        },
        Model {
            name: "ViewSonic Monitor XG271QG",
            vendor_id: VIEWSONIC_VID,
            product_id: 0xA004,
            usage_page: 0x0001,
            usage: None,
        },
    ],
};

const QC: Family = Family {
    driver: "viewsonic_qc",
    report_len: QC_REPORT_LEN,
    modes: qc_modes,
    models: &[Model {
        name: "ViewSonic Monitor XG270QC",
        vendor_id: VIEWSONIC_VID,
        product_id: 0xA002,
        usage_page: 0x0001,
        usage: Some(0),
    }],
};

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ViewSonic(&QG)), Box::new(ViewSonic(&QC))]
}

/// Mode values of XG270QG/XG271QG.
const QG_OFF: u32 = 0x00;
const QG_STATIC: u32 = 0x01;
const QG_BREATHING: u32 = 0x02;
const QG_RAINBOW: u32 = 0x07;
const QG_ELITE: u32 = 0x0A;
const QG_WATERFALL: u32 = 0x12;

/// Mode values of XG270QC.
const QC_OFF: u32 = 0x00;
const QC_STATIC: u32 = 0x01;
const QC_BREATHING: u32 = 0x02;
const QC_WARP_SPEED: u32 = 0x06;
const QC_RAINBOW: u32 = 0x07;
const QC_STACK: u32 = 0x09;

/// A mode that takes the zone colours; `colors` is OpenRGB's `colors_min`
/// and `colors_max` (it has no effect on per-LED colours).
fn colored(name: &str, value: u32, colors: usize) -> ModeInfo {
    let mut mode = ModeInfo::new(name, value)
        .with_per_led_colors()
        .with_flags(ModeFlags::AUTOMATIC_SAVE);

    mode.colors_min = colors;
    mode.colors_max = colors;
    mode
}

/// A mode that brings its own colours.
fn plain(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value).with_flags(ModeFlags::AUTOMATIC_SAVE)
}

/// `RGBController_XG270QG`'s modes.
fn qg_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", QG_OFF),
        colored("Custom", QG_STATIC, 1),
        plain("Rainbow Wave", QG_RAINBOW),
        colored("Breathing", QG_BREATHING, 1),
        plain("Waterfall", QG_WATERFALL),
        colored("Elite", QG_ELITE, 1),
    ]
}

/// `RGBController_XG270QC`'s modes.
fn qc_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", QC_OFF),
        colored("Static", QC_STATIC, 2),
        colored("Breathing", QC_BREATHING, 2),
        plain("Rainbow", QC_RAINBOW),
        plain("Warp Speed", QC_WARP_SPEED),
        colored("Stack", QC_STACK, 2),
    ]
}

/// `SendModeComplete`: one report with the same mode for both zones.
fn mode_report(len: usize, mode: u8, base: Rgb, rear: Rgb) -> Vec<u8> {
    let mut report = vec![0u8; len.max(END_MARKER + 1)];

    report[0] = REPORT_ID;
    report[END_MARKER] = 0x01;

    for (offset, color) in [(1, base), (8, rear)] {
        report[offset] = mode;
        report[offset + 1] = color.r;
        report[offset + 2] = color.g;
        report[offset + 3] = color.b;
        report[offset + 5] = 0x0A;
    }

    report.truncate(len);
    report
}

/// The feature report channel, so the report can be checked in the tests.
trait Port {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Port for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

struct MonitorDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    family: &'static Family,
}

impl<P: Port + Send> Device for MonitorDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);
        let report = mode_report(self.family.report_len, MODE_STATIC, color(0), color(1));

        self.port
            .send_feature(&report)
            .map_err(|err| Error::io(format!("{}: setting colours", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        (self.family.modes)()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = (self.family.modes)()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        let color = |zone: usize| colors.get(zone).copied().unwrap_or(Rgb::BLACK);
        // `DeviceUpdateMode`: the zone colours only for the modes that take
        // them, black otherwise
        let (base, rear) = if mode.has(ModeFlags::PER_LED_COLOR) {
            (color(0), color(1))
        } else {
            (Rgb::BLACK, Rgb::BLACK)
        };
        let report = mode_report(self.family.report_len, mode.value as u8, base, rear);

        self.port.send_feature(&report).map_err(|err| {
            Error::io(
                format!("{}: setting mode {}", self.info.name, mode.name),
                err,
            )
        })
    }
}

struct ViewSonic(&'static Family);

impl ViewSonic {
    fn model_of(&self, node: &HidDeviceInfo) -> Option<&'static Model> {
        self.0.models.iter().find(|model| model.matches(node))
    }
}

fn device_info(driver: &str, model: &Model, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: driver.to_string(),
        zones: ZONE_NAMES
            .iter()
            .map(|name| ZoneInfo::fixed(*name, 1))
            .collect(),
    }
}

impl Driver for ViewSonic {
    fn name(&self) -> &'static str {
        self.0.driver
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| self.model_of(node).map(|model| (node.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, model) in candidates {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(port) => devices.push(Box::new(MonitorDevice {
                    info: device_info(self.0.driver, model, &node),
                    port,
                    family: self.0,
                })),
                Err(err) => ctx.log(format!("cannot open {}: {err}", node.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self, controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB ViewSonic monitor to the id of the node its location
/// names on the running system.
fn import_with(
    driver: &ViewSonic,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let model = driver
        .0
        .models
        .iter()
        .find(|model| model.name == controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && model.matches(node))?;
    let colors = controller.effective_colors();

    if colors.len() != ZONE_NAMES.len() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Port for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(vid: u16, pid: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: vid,
            product_id: pid,
            interface_number: interface,
            serial: "ABC123".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn qg_report_layout() {
        let report = mode_report(
            QG_REPORT_LEN,
            1,
            Rgb::new(0x11, 0x22, 0x33),
            Rgb::new(0xAA, 0xBB, 0xCC),
        );

        assert_eq!(report.len(), 32);
        assert_eq!(
            &report[..16],
            &[
                0x02, 0x01, 0x11, 0x22, 0x33, 0x00, 0x0A, 0x00, 0x01, 0xAA, 0xBB, 0xCC, 0x00, 0x0A,
                0x00, 0x01
            ]
        );
        assert!(report[16..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn qc_report_is_the_same_layout_at_167_bytes() {
        let qg = mode_report(QG_REPORT_LEN, 1, Rgb::new(1, 2, 3), Rgb::new(4, 5, 6));
        let qc = mode_report(QC_REPORT_LEN, 1, Rgb::new(1, 2, 3), Rgb::new(4, 5, 6));

        assert_eq!(qc.len(), 167);
        assert_eq!(&qc[..32], &qg[..]);
        assert!(qc[32..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn device_sends_one_report_for_both_zones() {
        let info = device_info(
            "viewsonic_qg",
            &QG.models[0],
            &node(0x0416, 0x5020, Some(0), &[(0xFF00, 1)]),
        );
        let mut device = MonitorDevice {
            info,
            port: Recorder::default(),
            family: &QG,
        };

        assert_eq!(device.info().led_count(), 2);
        assert_eq!(device.info().zones[0].name, "Base");
        assert_eq!(device.info().zones[1].name, "Rear");

        device
            .set_colors(&[Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)])
            .unwrap();

        assert_eq!(device.port.reports.len(), 1);
        let report = &device.port.reports[0];
        assert_eq!(&report[1..5], &[1, 255, 0, 0]);
        assert_eq!(&report[8..12], &[1, 0, 0, 255]);
    }

    #[test]
    fn detection_follows_the_three_registrations() {
        let xg270qg = node(0x0416, 0x5020, Some(0), &[(0xFF00, 1)]);
        let xg271qg = node(0x0543, 0xA004, Some(0), &[(0x0001, 0x02)]);
        let xg270qc = node(0x0543, 0xA002, Some(0), &[(0x0001, 0)]);

        let qg = ViewSonic(&QG);
        let qc = ViewSonic(&QC);

        assert_eq!(
            qg.model_of(&xg270qg).unwrap().name,
            "ViewSonic Monitor XG270QG"
        );
        assert_eq!(
            qg.model_of(&xg271qg).unwrap().name,
            "ViewSonic Monitor XG271QG"
        );
        assert!(qg.model_of(&xg270qc).is_none());
        assert_eq!(
            qc.model_of(&xg270qc).unwrap().name,
            "ViewSonic Monitor XG270QC"
        );
        assert!(qc.model_of(&xg270qg).is_none());

        // Wrong interface, wrong usage page, wrong usage
        assert!(qg
            .model_of(&node(0x0416, 0x5020, Some(1), &[(0xFF00, 1)]))
            .is_none());
        assert!(qg
            .model_of(&node(0x0416, 0x5020, Some(0), &[(0x0001, 1)]))
            .is_none());
        assert!(qg
            .model_of(&node(0x0416, 0x5020, Some(0), &[(0xFF00, 2)]))
            .is_none());
        assert!(qc
            .model_of(&node(0x0543, 0xA002, Some(0), &[(0x0001, 2)]))
            .is_none());
        assert!(qg
            .model_of(&node(0x0543, 0x5020, Some(0), &[(0xFF00, 1)]))
            .is_none());
    }

    #[test]
    fn driver_names_are_unique_and_snake_case() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();

        assert_eq!(names, ["viewsonic_qg", "viewsonic_qc"]);
    }

    #[test]
    fn imports_a_profile_controller() {
        let nodes = [node(0x0543, 0xA002, Some(0), &[(0x0001, 0)])];
        let controller = OpenRgbController {
            name: "ViewSonic Monitor XG270QC".to_string(),
            vendor: "ViewSonic".to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            colors: vec![Rgb::new(9, 8, 7), Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };

        let qc = ViewSonic(&QC);
        let config = import_with(&qc, &controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:0543:a002:ABC123");
        assert_eq!(config.colors, [Rgb::new(9, 8, 7), Rgb::new(1, 2, 3)]);

        // The other driver does not claim it
        assert!(import_with(&ViewSonic(&QG), &controller, &nodes).is_none());
    }

    fn device(family: &'static Family) -> MonitorDevice<Recorder> {
        let model = &family.models[0];

        MonitorDevice {
            info: device_info(
                family.driver,
                model,
                &node(model.vendor_id, model.product_id, Some(0), &[]),
            ),
            port: Recorder::default(),
            family,
        }
    }

    fn family_modes(family: &'static Family) -> Vec<ModeInfo> {
        (family.modes)()
    }

    fn send_mode(device: &mut MonitorDevice<Recorder>, name: &str, colors: &[Rgb]) -> Vec<u8> {
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&crate::mode::ModeChoice::new(name));

        device.set_mode(index, &settings, colors).unwrap();
        device.port.reports.last().unwrap().clone()
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let qg = qg_modes();
        let qc = qc_modes();

        assert!(check_modes(&qg).is_empty());
        assert!(check_modes(&qc).is_empty());

        let names = |modes: &[ModeInfo]| -> Vec<String> {
            modes.iter().map(|mode| mode.name.clone()).collect()
        };
        assert_eq!(
            names(&qg),
            [
                "Off",
                "Custom",
                "Rainbow Wave",
                "Breathing",
                "Waterfall",
                "Elite"
            ]
        );
        assert_eq!(
            names(&qc),
            [
                "Off",
                "Static",
                "Breathing",
                "Rainbow",
                "Warp Speed",
                "Stack"
            ]
        );

        let values = |modes: &[ModeInfo]| -> Vec<u32> { modes.iter().map(|m| m.value).collect() };
        assert_eq!(values(&qg), [0x00, 0x01, 0x07, 0x02, 0x12, 0x0A]);
        assert_eq!(values(&qc), [0x00, 0x01, 0x02, 0x07, 0x06, 0x09]);

        // Off is the only mode without automatic save
        assert!(!qg[0].saves_automatically() && !qc[0].saves_automatically());
        assert!(qg[1..].iter().all(ModeInfo::saves_automatically));
        assert!(qc[1..].iter().all(ModeInfo::saves_automatically));

        assert_eq!(qg[1].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(qg[2].defaults.color_mode, ColorMode::None);
        assert_eq!((qc[1].colors_min, qc[1].colors_max), (2, 2));
        assert_eq!((qg[1].colors_min, qg[1].colors_max), (1, 1));
        assert!(qg.iter().chain(&qc).all(|mode| !mode.has_speed()
            && !mode.has_brightness()
            && mode.directions().is_empty()));
    }

    #[test]
    fn devices_list_their_family_modes() {
        assert_eq!(device(&QG).modes(), qg_modes());
        assert_eq!(device(&QC).modes(), qc_modes());
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors = [Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)];

        for family in [&QG, &QC] {
            let mut fresh = device(family);

            fresh.set_colors(&colors).unwrap();

            // Every report names its mode, so the colours are the
            // Custom/Static report whatever ran before
            for index in 0..family_modes(family).len() {
                let mut dev = device(family);
                let mode = dev.modes()[index].clone();
                let settings = mode.settings(&crate::mode::ModeChoice::new(&mode.name));

                dev.set_colors(&colors).unwrap();
                dev.set_mode(index, &settings, &colors).unwrap();
                dev.set_colors(&colors).unwrap();

                assert_eq!(dev.port.reports.len(), 3);
                assert_eq!(dev.port.reports[2], fresh.port.reports[0], "{}", mode.name);
                assert_eq!(dev.port.reports[2][1], MODE_STATIC, "{}", mode.name);
            }
        }
    }

    #[test]
    fn custom_and_static_are_what_set_colors_sends() {
        let colors = [Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)];

        let mut qg = device(&QG);
        qg.set_colors(&colors).unwrap();
        let direct = qg.port.reports[0].clone();
        assert_eq!(send_mode(&mut qg, "Custom", &colors), direct);

        let mut qc = device(&QC);
        qc.set_colors(&colors).unwrap();
        let direct = qc.port.reports[0].clone();
        assert_eq!(send_mode(&mut qc, "Static", &colors), direct);
        assert_eq!(direct.len(), 167);
    }

    #[test]
    fn coloured_modes_send_both_zone_colours() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut qg = device(&QG);

        let breathing = send_mode(&mut qg, "Breathing", &colors);
        assert_eq!(breathing.len(), 32);
        assert_eq!(
            &breathing[..16],
            &[0x02, 0x02, 1, 2, 3, 0x00, 0x0A, 0x00, 0x02, 4, 5, 6, 0x00, 0x0A, 0x00, 0x01]
        );

        let elite = send_mode(&mut qg, "Elite", &colors);
        assert_eq!((elite[1], elite[8]), (0x0A, 0x0A));
        assert_eq!(&elite[2..5], &[1, 2, 3]);

        let mut qc = device(&QC);
        let stack = send_mode(&mut qc, "Stack", &colors);
        assert_eq!(stack.len(), 167);
        assert_eq!((stack[1], stack[8]), (0x09, 0x09));
        assert_eq!(&stack[9..12], &[4, 5, 6]);
    }

    #[test]
    fn colourless_modes_send_black() {
        let colors = [Rgb::WHITE, Rgb::WHITE];
        let mut qg = device(&QG);

        let waterfall = send_mode(&mut qg, "Waterfall", &colors);
        assert_eq!(
            &waterfall[..16],
            &[0x02, 0x12, 0, 0, 0, 0x00, 0x0A, 0x00, 0x12, 0, 0, 0, 0x00, 0x0A, 0x00, 0x01]
        );

        let off = send_mode(&mut qg, "Off", &colors);
        assert_eq!((off[1], off[8]), (0, 0));
        assert!(off[2..5].iter().all(|&byte| byte == 0));

        let mut qc = device(&QC);
        let warp = send_mode(&mut qc, "Warp Speed", &colors);
        assert_eq!((warp[1], warp[8]), (0x06, 0x06));
        assert!(warp[2..5].iter().all(|&byte| byte == 0));
        let rainbow = send_mode(&mut qc, "Rainbow", &colors);
        assert_eq!((rainbow[1], rainbow[8]), (0x07, 0x07));
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut qg = device(&QG);

        assert!(qg.set_mode(6, &ModeSettings::default(), &[]).is_err());
        assert!(qg.port.reports.is_empty());
    }
}
