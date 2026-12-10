// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! Modes (OpenRGB order): "Static" (brightness 1-100, one colour), "Off",
//! "Breathing" (two colours, always sent at brightness 100) and "Spectrum
//! Cycle". `set_mode` sends the one report OpenRGB's `SetMode` builds for
//! the mode; "Off" is the Static report with brightness 0 and no colour.
//! OpenRGB resizes the mode colours without setting `colors_min` and
//! `colors_max`; here both are the resized count (1 for Static, 2 for
//! Breathing), which the protocol needs.
//!
//! OpenRGB marks every M300 mode "automatic save": the mouse keeps the
//! last mode itself, so every `set_colors` and `set_mode` write is retained
//! by the firmware. No separate save command exists or is sent.

use super::{
    check_color_count, device_info, import_hid, mode_at, open_matching, write_output, HidIo,
    Registration, LENOVO_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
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
const MODE_OFF: u8 = 0x00;
const MODE_RAINBOW: u8 = 0x01;
const MODE_BREATHING: u8 = 0x02;
const MODE_STATIC: u8 = 0x03;
const MIN_BRIGHTNESS: u8 = 0x01;
const MAX_BRIGHTNESS: u8 = 0x64;

/// OpenRGB `CalculateFinalByte`.
fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte))
}

/// OpenRGB `LenovoM300Controller::SetMode`: one report for `mode`, with
/// the mode colours (missing ones are black) and the brightness.
pub fn mode_report(mode: u8, colors: &[Rgb], brightness: u8) -> [u8; DATA_SIZE] {
    let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);
    let mut report = [0u8; DATA_SIZE];
    report[0x01] = 0x25;
    report[0x03] = 0x01;
    report[0x04] = 0x01;
    report[0x05] = 0x0C;

    match mode {
        MODE_RAINBOW => {
            report[0x06] = 0x01;
            report[0x07] = 0x64;
            report[0x09] = 0x0A;
            report[0x40] = checksum(&report[..0x0A]);
        }
        MODE_BREATHING => {
            let (first, second) = (color(0), color(1));
            report[0x06] = 0x02;
            report[0x07] = 0x64;
            report[0x09] = 0x02;
            report[0x0A] = 0x03;
            report[0x0C..0x12]
                .copy_from_slice(&[first.r, first.g, first.b, second.r, second.g, second.b]);
            report[0x40] = checksum(&report[..0x12]);
        }
        MODE_STATIC => {
            let first = color(0);
            report[0x06] = MODE_STATIC;
            report[0x07] = brightness;
            report[0x09..0x0C].copy_from_slice(&[first.r, first.g, first.b]);
            report[0x40] = checksum(&report[..0x0C]);
        }
        // MODE_OFF and anything else
        _ => {
            report[0x06] = 0x03;
            report[0x40] = 0x36;
        }
    }

    report
}

/// OpenRGB `LenovoM300Controller::SetMode` for Static.
pub fn static_report(color: Rgb, brightness: u8) -> [u8; DATA_SIZE] {
    mode_report(MODE_STATIC, &[color], brightness)
}

/// OpenRGB `RGBController_LenovoM300`'s modes.
fn m300_modes() -> Vec<ModeInfo> {
    let max = u32::from(MAX_BRIGHTNESS);
    let min = u32::from(MIN_BRIGHTNESS);

    vec![
        ModeInfo::new("Static", MODE_STATIC.into())
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(min, max, max)
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        ModeInfo::new("Off", MODE_OFF.into()).with_flags(ModeFlags::AUTOMATIC_SAVE),
        ModeInfo::new("Breathing", MODE_BREATHING.into())
            .with_mode_colors(2, 2, &[Rgb::BLACK, Rgb::BLACK])
            .with_brightness(min, max, max)
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        ModeInfo::new("Spectrum Cycle", MODE_RAINBOW.into()).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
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

    fn modes(&self) -> Vec<ModeInfo> {
        m300_modes()
    }

    /// OpenRGB `DeviceUpdateMode` (= `DeviceUpdateLEDs`): one `SetMode`
    /// report with the mode colours.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let report = mode_report(
            mode.value as u8,
            &settings.colors,
            settings.brightness as u8,
        );

        write_output(self.io.as_mut(), &report, "M300 mode")
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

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

    fn device(mock: &MockIo) -> M300Device {
        let node = super::super::tests::node(LENOVO_VID, 0x60E4, Some(0), &[(0xFF01, 0x01)]);
        M300Device {
            info: device_info(
                &node,
                "Lenovo Legion M300",
                DeviceKind::Mouse,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Mouse", 1)],
            ),
            io: Box::new(mock.clone()),
        }
    }

    #[test]
    fn set_colors_writes_one_report() {
        let mock = MockIo::default();
        let mut device = device(&mock);

        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![Sent::Output(static_report(Rgb::WHITE, 0x64).to_vec())]
        );
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);
        let fresh = MockIo::default();
        device(&fresh).set_colors(&[color]).unwrap();

        // Including "Off": the colour comes back at full brightness
        for name in ["Off", "Breathing", "Spectrum Cycle"] {
            let mock = MockIo::default();
            let mut device = device(&mock);
            let modes = device.modes();
            let index = modes.iter().position(|mode| mode.name == name).unwrap();
            let settings = modes[index].defaults.clone();

            device.set_mode(index, &settings, &[color]).unwrap();
            mock.record.lock().unwrap().sent.clear();
            device.set_colors(&[color]).unwrap();

            // Static (brightness 100) with the colour
            assert_eq!(mock.sent(), fresh.sent(), "{name}");
            let Sent::Output(data) = &mock.sent()[0] else {
                panic!("expected an output report");
            };
            assert_eq!((data[0x06], data[0x07]), (MODE_STATIC, MAX_BRIGHTNESS));
        }
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = m300_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(names, ["Static", "Off", "Breathing", "Spectrum Cycle"]);
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (1, 100));
        assert_eq!(modes[0].defaults.brightness, 100);
        assert_eq!(modes[2].defaults.colors.len(), 2);
    }

    fn run(index: usize, choice: &ModeChoice) -> Vec<Sent> {
        let mock = MockIo::default();
        let mut device = device(&mock);
        let settings = device.modes()[index].settings(choice);

        device.set_mode(index, &settings, &[Rgb::WHITE]).unwrap();
        mock.sent()
    }

    fn output(sent: &[Sent]) -> Vec<u8> {
        match sent {
            [Sent::Output(data)] => data.clone(),
            other => panic!("expected one output report, got {other:?}"),
        }
    }

    #[test]
    fn static_mode_sends_colour_and_brightness() {
        let mut choice = ModeChoice::new("Static");
        choice.brightness = Some(0x32);
        choice.colors = Some(vec![Rgb::new(1, 2, 3)]);
        let data = output(&run(0, &choice));

        assert_eq!(
            &data[..0x0D],
            &[0, 0x25, 0, 1, 1, 0x0C, 3, 0x32, 0, 1, 2, 3, 0]
        );
        // 0x25 + 1 + 1 + 0x0C + 3 + 0x32 + 1 + 2 + 3 = 0x6E
        assert_eq!(data[0x40], 0x6E);
    }

    #[test]
    fn off_breathing_and_spectrum_follow_openrgb() {
        let off = output(&run(1, &ModeChoice::new("Off")));
        assert_eq!(&off[..0x08], &[0, 0x25, 0, 1, 1, 0x0C, 3, 0]);
        assert_eq!(off[0x40], 0x36);

        let mut choice = ModeChoice::new("Breathing");
        choice.brightness = Some(1); // not sent: Breathing always uses 0x64
        choice.colors = Some(vec![Rgb::new(0x10, 0x20, 0x30), Rgb::new(0x40, 0x50, 0x60)]);
        let breathing = output(&run(2, &choice));
        assert_eq!(
            &breathing[..0x13],
            &[0, 0x25, 0, 1, 1, 0x0C, 2, 0x64, 0, 2, 3, 0, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0]
        );
        let sum = breathing[..0x12]
            .iter()
            .fold(0u8, |sum, &byte| sum.wrapping_add(byte));
        assert_eq!(breathing[0x40], sum);

        let spectrum = output(&run(3, &ModeChoice::new("Spectrum Cycle")));
        assert_eq!(
            &spectrum[..0x0B],
            &[0, 0x25, 0, 1, 1, 0x0C, 1, 0x64, 0, 0x0A, 0]
        );
        // checksum over bytes 0..0x0A: 0x25 + 1 + 1 + 0x0C + 1 + 0x64 + 0x0A = 0xA2
        assert_eq!(spectrum[0x40], 0xA2);
    }
}
