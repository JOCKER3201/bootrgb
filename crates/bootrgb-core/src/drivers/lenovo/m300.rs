//! Lenovo Legion M300 mouse: OpenRGB `LenovoM300Controller` and
//! `RGBController_LenovoM300`.
//!
//! Matching: Lenovo 0x17EF, product 0x60E4, usage page 0xFF01 usage 0x01
//! (OpenRGB `REGISTER_HID_DETECTOR_PU`). Detection sends nothing.
//!
//! One LED, no direct mode; `set_colors` selects OpenRGB's "Static" mode
//! with its default (maximum) brightness: a 65-byte output report
//! `[0x00, 0x25, 0, 0x01, 0x01, 0x0C, 0x03, 0x64, 0, R, G, B, 0 ...,
//! checksum]` where the last byte is the sum of bytes 0..0x0C.
//!
//! OpenRGB marks every M300 mode "automatic save": the mouse keeps the
//! last mode itself. No separate save command exists or is sent.

use super::{
    check_color_count, device_info, import_hid, open_matching, write_output, HidIo, Registration,
    LENOVO_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_m300";

/// OpenRGB `LenovoM300ControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[Registration {
    name: "Lenovo Legion M300",
    vendor_id: LENOVO_VID,
    product_id: 0x60E4,
    interface: None,
    usage: Some((0xFF01, 0x01)),
}];

pub const DATA_SIZE: usize = 0x41;
const MODE_STATIC: u8 = 0x03;
const MAX_BRIGHTNESS: u8 = 0x64;

/// OpenRGB `CalculateFinalByte`.
fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte))
}

/// OpenRGB `LenovoM300Controller::SetMode` for Static.
pub fn static_report(color: Rgb, brightness: u8) -> [u8; DATA_SIZE] {
    let mut report = [0u8; DATA_SIZE];
    report[0x01] = 0x25;
    report[0x03] = 0x01;
    report[0x04] = 0x01;
    report[0x05] = 0x0C;
    report[0x06] = MODE_STATIC;
    report[0x07] = brightness;
    report[0x09] = color.r;
    report[0x0A] = color.g;
    report[0x0B] = color.b;
    report[0x40] = checksum(&report[..0x0C]);
    report
}

pub(super) struct LenovoM300;

impl Driver for LenovoM300 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Mouse", 1)];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(M300Device {
                info: device_info(&node, entry.name, DeviceKind::Mouse, DRIVER_NAME, zones),
                io: Box::new(hid),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, REGISTRATIONS)
    }
}

struct M300Device {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for M300Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;
        write_output(
            self.io.as_mut(),
            &static_report(colors[0], MAX_BRIGHTNESS),
            "M300 mode",
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;

    #[test]
    fn static_report_layout_and_checksum() {
        let report = static_report(Rgb::new(0xFF, 0x80, 0x01), MAX_BRIGHTNESS);

        assert_eq!(
            &report[..0x0D],
            &[0, 0x25, 0, 1, 1, 0x0C, 3, 0x64, 0, 0xFF, 0x80, 0x01, 0]
        );
        // 0x25 + 1 + 1 + 0x0C + 3 + 0x64 + 0xFF + 0x80 + 0x01 = 0x21A
        assert_eq!(report[0x40], 0x1A);
        assert_eq!(report.len(), 65);
    }

    #[test]
    fn set_colors_writes_one_report() {
        let mock = MockIo::default();
        let node = super::super::tests::node(LENOVO_VID, 0x60E4, Some(0), &[(0xFF01, 0x01)]);
        let mut device = M300Device {
            info: device_info(
                &node,
                "Lenovo Legion M300",
                DeviceKind::Mouse,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Mouse", 1)],
            ),
            io: Box::new(mock.clone()),
        };

        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![Sent::Output(static_report(Rgb::WHITE, 0x64).to_vec())]
        );
    }
}
