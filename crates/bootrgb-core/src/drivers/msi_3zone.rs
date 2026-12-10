// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI 3-zone laptop keyboards (SteelSeries based, USB 1770:FF00).
//!
//! Ported from OpenRGB's `MSI3ZoneController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB), which in turn credits
//! bparker06's msi-keyboard for the protocol: the detector registration,
//! the zone layout and the feature reports.
//!
//! Matching (`REGISTER_HID_DETECTOR`): vendor 0x1770, product 0xFF00, any
//! interface and usage. When the keyboard shows up on several hidraw nodes,
//! each node becomes a device (ids `...#2`, `...#3`), like in OpenRGB.
//!
//! Detection only opens the hidraw node; nothing is written. The zones are
//! "Keyboard" (3 LEDs: left, middle, right) and "Aux" (1 LED). Colours go
//! out as seven 8-byte feature reports `01 02 40 <zone> <r> <g> <b> EC`
//! with zone 1-4 carrying left, middle, right and aux, and zones 5-7
//! repeating the aux colour, exactly as OpenRGB sends them. The protocol
//! has no save command.
//!
//! Modes: OpenRGB offers only "Direct" (value 0, per-LED colours); its `DeviceUpdateMode()` does nothing, so
//! [`Device::set_mode`] only sends the colours like [`Device::set_colors`].

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x1770;
const PRODUCT_ID: u16 = 0xFF00;

const NAME: &str = "MSI 3-Zone Keyboard";
/// The OpenRGB detector name.
const DETECTOR_NAME: &str = "MSI 3-Zone Laptop";

/// LEDs: keyboard left, middle, right, aux.
const LED_COUNT: usize = 4;
const REPORT_COUNT: usize = 7;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Msi3Zone)]
}

fn matches(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
}

/// The seven feature reports of `SetLEDs`; `colors` holds the four LEDs.
fn feature_reports(colors: &[Rgb; LED_COUNT]) -> [[u8; 8]; REPORT_COUNT] {
    let mut reports = [[0u8; 8]; REPORT_COUNT];

    for (index, report) in reports.iter_mut().enumerate() {
        // Zones 5-7 keep the colour of zone 4
        let color = colors[index.min(LED_COUNT - 1)];

        *report = [1, 2, 64, index as u8 + 1, color.r, color.g, color.b, 236];
    }

    reports
}

trait Transport: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

struct Msi3Zone;

impl Driver for Msi3Zone {
    fn name(&self) -> &'static str {
        "msi_3zone"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| matches(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("{DETECTOR_NAME}: cannot open {path}: {err}"));
                    continue;
                }
            };

            devices.push(Box::new(Keyboard {
                info: info_for(&node, self.name(), &mut ids),
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn info_for(node: &HidDeviceInfo, driver: &str, ids: &mut Vec<String>) -> DeviceInfo {
    DeviceInfo {
        id: unique_id(node.stable_id(), ids),
        name: NAME.to_string(),
        vendor: "MSI".to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: driver.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", 3), ZoneInfo::fixed("Aux", 1)],
    }
}

/// `base`, or `base#2`, `base#3`, ... when a device already took it.
fn unique_id(base: String, taken: &mut Vec<String>) -> String {
    let mut id = base.clone();
    let mut number = 1;

    while taken.contains(&id) {
        number += 1;
        id = format!("{base}#{number}");
    }

    taken.push(id.clone());
    id
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && matches(node))?;
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

/// OpenRGB's only mode for this controller, `Direct` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

struct Keyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Keyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Ok(colors) = <&[Rgb; LED_COUNT]>::try_from(colors) else {
            return Err(Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        };

        for report in feature_reports(colors) {
            self.io.send_feature_report(&report).map_err(|err| {
                Error::io(format!("writing the colours to {}", self.info.name), err)
            })?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // OpenRGB's DeviceUpdateMode() sends the LED colours, like set_colors
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        reports: Vec<Vec<u8>>,
    }

    impl Transport for Fake {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    fn node(path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-2/input0".to_string(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn reports_follow_openrgb() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let reports = feature_reports(&colors);

        assert_eq!(reports[0], [1, 2, 64, 1, 1, 2, 3, 236]);
        assert_eq!(reports[1], [1, 2, 64, 2, 4, 5, 6, 236]);
        assert_eq!(reports[2], [1, 2, 64, 3, 7, 8, 9, 236]);
        assert_eq!(reports[3], [1, 2, 64, 4, 10, 11, 12, 236]);
        assert_eq!(reports[4], [1, 2, 64, 5, 10, 11, 12, 236]);
        assert_eq!(reports[5], [1, 2, 64, 6, 10, 11, 12, 236]);
        assert_eq!(reports[6], [1, 2, 64, 7, 10, 11, 12, 236]);
    }

    #[test]
    fn sends_seven_reports_for_four_colours_only() {
        let mut keyboard = Keyboard {
            info: info_for(&node("/dev/hidraw1"), "msi_3zone", &mut Vec::new()),
            io: Fake::default(),
        };

        assert_eq!(keyboard.info().led_count(), 4);
        assert!(keyboard.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(keyboard.io.reports.is_empty());

        keyboard.set_colors(&[Rgb::WHITE; 4]).unwrap();
        assert_eq!(keyboard.io.reports.len(), 7);
        assert!(keyboard.io.reports.iter().all(|report| report.len() == 8));
    }

    #[test]
    fn several_nodes_get_numbered_ids() {
        let mut ids = Vec::new();
        let first = info_for(&node("/dev/hidraw1"), "msi_3zone", &mut ids);
        let second = info_for(&node("/dev/hidraw2"), "msi_3zone", &mut ids);

        assert_eq!(first.id, "hid:1770:ff00:usb-0000:00:14.0-2");
        assert_eq!(second.id, "hid:1770:ff00:usb-0000:00:14.0-2#2");
    }

    #[test]
    fn imports_by_hidraw_path() {
        let nodes = [node("/dev/hidraw1")];
        let mut controller = OpenRgbController {
            name: NAME.into(),
            location: "HID: /dev/hidraw1".into(),
            colors: vec![Rgb::new(1, 1, 1); 4],
            ..OpenRgbController::default()
        };

        assert_eq!(
            import_with(&controller, &nodes).unwrap().id,
            "hid:1770:ff00:usb-0000:00:14.0-2"
        );
        controller.colors.pop();
        assert!(import_with(&controller, &nodes).is_none());
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
    }

    #[test]
    fn direct_mode_sends_the_seven_reports() {
        let mut keyboard = Keyboard {
            info: info_for(&node("/dev/hidraw1"), "msi_3zone", &mut Vec::new()),
            io: Fake::default(),
        };
        let modes = keyboard.modes();
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];

        keyboard.set_mode(0, &modes[0].defaults, &colors).unwrap();

        assert_eq!(keyboard.io.reports.len(), 7);
        assert_eq!(keyboard.io.reports[0], [1, 2, 64, 1, 1, 2, 3, 236]);
        assert_eq!(keyboard.io.reports[6], [1, 2, 64, 7, 10, 11, 12, 236]);
        assert!(keyboard.set_mode(1, &modes[0].defaults, &colors).is_err());
        assert_eq!(keyboard.io.reports.len(), 7);
    }
}
