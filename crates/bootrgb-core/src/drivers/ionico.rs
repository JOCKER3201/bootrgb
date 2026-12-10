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
//! command) and `TurnOff` (the "Off" mode; black colours are used instead).

use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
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
const DIRECT_BRIGHTNESS_MAX: u8 = 50;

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

/// OpenRGB `IonicoController::SetColors` for the Direct mode.
fn color_frames(keyboard: bool, colors: &[Rgb]) -> Vec<Frame> {
    if keyboard {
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

/// Everything `set_colors` sends.
fn direct_frames(model: &Model, colors: &[Rgb]) -> Vec<Frame> {
    let mode = if model.is_keyboard() {
        MODE_DIRECT
    } else {
        FB_MODE_DIRECT
    };

    let mut frames = vec![mode_frame(mode, DIRECT_BRIGHTNESS_MAX, 0)];
    frames.extend(color_frames(model.is_keyboard(), colors));
    frames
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

        for frame in direct_frames(self.model, colors) {
            let result = match &frame {
                Frame::Feature(data) => self.handle.send_feature_report(data),
                Frame::Output(data) => self.handle.write(data),
            };

            result
                .map_err(|err| Error::io(format!("{}: sending colours", self.model.name), err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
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
