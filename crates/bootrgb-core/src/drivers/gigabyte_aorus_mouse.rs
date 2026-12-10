//! Gigabyte Aorus M2 mouse (Holtek controller, USB feature reports).
//!
//! Ported from OpenRGB's `GigabyteAorusMouseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detector registration and the colour frames.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor id 0x1044,
//! product id 0x7A40, USB interface 3, usage page 0xFF01, usage 1.
//! Detection only opens the hidraw node; it sends nothing.
//!
//! The mouse has one LED. [`Device::set_colors`] sends what OpenRGB sends
//! when its Direct mode is chosen and a colour is set, as two 8-byte
//! feature reports (the first byte is the report id):
//!
//! 1. `CC 01 64 R G B 00 00`: the hardware Static effect at full
//!    brightness (100) in the colour. OpenRGB's Direct mode cannot change
//!    the brightness through the direct frame, so it sets it this way.
//! 2. `CD 00 R G B 00 00 00`: the direct colour frame.
//!
//! OpenRGB lists none of its modes for this mouse as "save", and no frame
//! here is a save or flash command, but frame 1 is a hardware effect: the
//! mouse may keep showing it after a power cycle. See the risks reported
//! with the driver.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const HOLTEK_VID: u16 = 0x1044;
const AORUS_M2_PID: u16 = 0x7A40;
const INTERFACE: u8 = 3;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

const NAME: &str = "Gigabyte Aorus M2";

const REPORT_SIZE: usize = 8;
const DIRECT_CMD: u8 = 0xCD;
const HARDWARE_CMD: u8 = 0xCC;

const STATIC_MODE_VALUE: u8 = 0x01;
const BRIGHTNESS_MAX: u8 = 0x64;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteAorusMouse)]
}

/// OpenRGB `SetMode`.
fn mode_report(color: Rgb, mode: u8, brightness: u8, speed: u8) -> [u8; REPORT_SIZE] {
    [
        HARDWARE_CMD,
        mode,
        brightness,
        color.r,
        color.g,
        color.b,
        speed,
        0x00,
    ]
}

/// OpenRGB `SendDirect`.
fn direct_report(color: Rgb) -> [u8; REPORT_SIZE] {
    [
        DIRECT_CMD, 0x00, color.r, color.g, color.b, 0x00, 0x00, 0x00,
    ]
}

/// Where reports go, so the protocol can be tested without hardware.
trait Sink {
    fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, report).map(|_| ())
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(HOLTEK_VID, AORUS_M2_PID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

struct GigabyteAorusMouse;

impl Driver for GigabyteAorusMouse {
    fn name(&self) -> &'static str {
        "gigabyte_aorus_mouse"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let handle = match node.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            devices.push(Box::new(Mouse {
                info: DeviceInfo {
                    id: node.stable_id(),
                    name: NAME.to_string(),
                    vendor: "Gigabyte".to_string(),
                    kind: DeviceKind::Mouse,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Mouse", 1)],
                },
                sink: handle,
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
    if controller.name != NAME || controller.vendor != "Gigabyte" {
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

struct Mouse<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

impl<S: Sink + Send> Device for Mouse<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{NAME} takes 1 colour, got {}",
                colors.len()
            )));
        };

        let context = |err| Error::io(format!("{NAME}: cannot send a feature report"), err);

        // OpenRGB sets the brightness with the effect frame when the
        // Direct mode is chosen, then streams the direct frame
        self.sink
            .send_feature_report(&mode_report(*color, STATIC_MODE_VALUE, BRIGHTNESS_MAX, 0))
            .map_err(context)?;
        self.sink
            .send_feature_report(&direct_report(*color))
            .map_err(context)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.push(report.to_vec());
            Ok(())
        }
    }

    fn node(interface: Option<u8>, usage: (u16, u16)) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw6".into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: HOLTEK_VID,
            product_id: AORUS_M2_PID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input3".into(),
            usages: vec![HidUsage {
                page: usage.0,
                usage: usage.1,
            }],
        }
    }

    fn mouse() -> Mouse<Recorder> {
        Mouse {
            info: DeviceInfo {
                id: "hid:1044:7a40:x".into(),
                name: NAME.into(),
                vendor: "Gigabyte".into(),
                kind: DeviceKind::Mouse,
                location: String::new(),
                driver: "gigabyte_aorus_mouse".into(),
                zones: vec![ZoneInfo::fixed("Mouse", 1)],
            },
            sink: Recorder::default(),
        }
    }

    #[test]
    fn matches_interface_three_with_the_vendor_usage() {
        assert!(is_candidate(&node(Some(3), (0xFF01, 0x01))));
        assert!(!is_candidate(&node(Some(2), (0xFF01, 0x01))));
        assert!(!is_candidate(&node(Some(3), (0xFF01, 0x02))));
        assert!(!is_candidate(&node(Some(3), (0xFF00, 0x01))));
        assert!(!is_candidate(&node(None, (0xFF01, 0x01))));
    }

    #[test]
    fn report_layouts_are_openrgbs() {
        assert_eq!(
            mode_report(Rgb::new(1, 2, 3), 0x01, 0x64, 0),
            [0xCC, 0x01, 0x64, 1, 2, 3, 0, 0]
        );
        assert_eq!(
            direct_report(Rgb::new(4, 5, 6)),
            [0xCD, 0x00, 4, 5, 6, 0, 0, 0]
        );
    }

    #[test]
    fn sends_the_effect_frame_then_the_direct_frame() {
        let mut mouse = mouse();
        mouse.set_colors(&[Rgb::new(10, 20, 30)]).unwrap();

        assert_eq!(mouse.sink.0.len(), 2);
        assert_eq!(mouse.sink.0[0], [0xCC, 0x01, 0x64, 10, 20, 30, 0, 0]);
        assert_eq!(mouse.sink.0[1], [0xCD, 0x00, 10, 20, 30, 0, 0, 0]);
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let mut mouse = mouse();
        assert!(mouse.set_colors(&[]).is_err());
        assert!(mouse.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(mouse.sink.0.is_empty());
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = vec![node(Some(3), (0xFF01, 0x01))];
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: "Gigabyte".into(),
            location: "HID: /dev/hidraw6".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).expect("import");

        assert_eq!(config.id, "hid:1044:7a40:usb-0000:0d:00.0-4");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
        assert!(import_with(&controller, &[]).is_none());
    }
}
