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
//! is zero. OpenRGB's other modes (breathing, rainbow, waterfall, elite,
//! warp speed, stack; music is disabled upstream) are effects the monitor
//! runs itself and are not ported.
//!
//! The monitor remembers its last mode (OpenRGB marks every mode of this
//! device "automatic save"); there is no save command and none is sent.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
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
}

const QG: Family = Family {
    driver: "viewsonic_qg",
    report_len: QG_REPORT_LEN,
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
    report_len: usize,
}

impl<P: Port + Send> Device for MonitorDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);
        let report = mode_report(self.report_len, MODE_STATIC, color(0), color(1));

        self.port
            .send_feature(&report)
            .map_err(|err| Error::io(format!("{}: setting colours", self.info.name), err))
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
                    report_len: self.0.report_len,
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
            report_len: QG_REPORT_LEN,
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
}
