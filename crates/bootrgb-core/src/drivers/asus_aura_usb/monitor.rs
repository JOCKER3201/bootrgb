// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG monitors with Aura backlight (OpenRGB `AuraMonitorController`,
//! `RGBController_AuraMonitor`): Strix XG27AQ, XG27AQM, XG279Q, XG27W,
//! XG32VC, PG32UQ.
//!
//! One "Backlight" zone of 3 LEDs; the only mode is OpenRGB's "Direct" (the
//! colours below). Detection sends nothing. Colours, all as 8-byte feature
//! reports `[0x03, 0x02, 0xA1, 0x80, register, value, 0, 0]`:
//! 1. PG32UQ and XG32VC only: registers 0x20 and 0x30 with value 0
//!    (`BeginUpdate`);
//! 2. per LED: registers `base + 3 * led` (red), `+ 1` (blue), `+ 2`
//!    (green), base 0 on the XG279Q and 16 on the others;
//! 3. register 0xA0 = 0x01 (`ApplyChanges`, which shows the colours).

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{
    detect_nodes, device_info, direct_only_modes, import_hid, no_such_mode, open, pu, send_feature,
    Entry, Transport,
};

const NAME: &str = "asus_aura_usb_monitor";
const LEDS: usize = 3;

const PID_XG279Q: u16 = 0x1919;
const PID_XG32VC: u16 = 0x1968;
const PID_PG32UQ: u16 = 0x19B9;

pub(super) const ENTRIES: [Entry; 6] = [
    pu("ASUS ROG Strix XG27AQ", 0x198C, 0xFFA0, 1),
    pu("ASUS ROG Strix XG27AQM", 0x19BB, 0xFFA0, 1),
    pu("ASUS ROG Strix XG279Q", PID_XG279Q, 0xFFA0, 1),
    pu("ASUS ROG Strix XG27W", 0x1933, 0xFFA0, 1),
    pu("ASUS ROG Strix XG32VC", PID_XG32VC, 0xFFA0, 1),
    pu("ASUS ROG PG32UQ", PID_PG32UQ, 0xFFA0, 1),
];

fn register(register: u8, value: u8) -> [u8; 8] {
    [0x03, 0x02, 0xA1, 0x80, register, value, 0x00, 0x00]
}

/// Every feature report of one colour update.
fn reports(pid: u16, colors: &[Rgb]) -> Vec<[u8; 8]> {
    let mut reports = Vec::new();

    if pid == PID_PG32UQ || pid == PID_XG32VC {
        reports.push(register(0x20, 0x00));
        reports.push(register(0x30, 0x00));
    }

    let base: u8 = if pid == PID_XG279Q { 0 } else { 16 };

    for (led, color) in colors.iter().take(LEDS).enumerate() {
        let start = base + led as u8 * 3;
        reports.push(register(start, color.r));
        reports.push(register(start + 1, color.b));
        reports.push(register(start + 2, color.g));
    }

    reports.push(register(0xA0, 0x01));
    reports
}

struct Monitor<T: Transport> {
    info: DeviceInfo,
    io: T,
    pid: u16,
}

impl<T: Transport> Device for Monitor<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < LEDS {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        for report in reports(self.pid, colors) {
            send_feature(&mut self.io, &report, "ASUS monitor: backlight")?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        direct_only_modes(0)
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != 0 {
            return Err(no_such_mode(index));
        }

        self.set_colors(colors)
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, entry: &Entry) -> Monitor<T> {
    let zones = vec![ZoneInfo::fixed("Backlight", LEDS)];

    Monitor {
        info: device_info(node, id, entry.name, DeviceKind::Other, NAME, zones),
        io,
        pid: entry.pid,
    }
}

struct AsusAuraMonitor;

impl Driver for AsusAuraMonitor {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraMonitor)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn register_order_is_red_blue_green() {
        let colors = [Rgb::new(1, 2, 3); 3];
        let xg279q = reports(PID_XG279Q, &colors);
        assert_eq!(xg279q.len(), 10);
        assert_eq!(xg279q[0], [0x03, 0x02, 0xA1, 0x80, 0, 1, 0, 0]);
        assert_eq!(xg279q[1][4..6], [1, 3]);
        assert_eq!(xg279q[2][4..6], [2, 2]);
        assert_eq!(xg279q[9][4..6], [0xA0, 0x01]);

        let pg32uq = reports(PID_PG32UQ, &colors);
        assert_eq!(pg32uq.len(), 12);
        assert_eq!(pg32uq[0][4], 0x20);
        assert_eq!(pg32uq[1][4], 0x30);
        assert_eq!(pg32uq[2][4], 16);
    }

    #[test]
    fn set_colors_uses_feature_reports() {
        let io = Recorder::default();
        let node = hid_info(0x198C, None, &[(0xFFA0, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[0]);

        device.set_colors(&[Rgb::WHITE; 3]).unwrap();
        assert_eq!(io.features().len(), 10);
        assert!(io.writes().is_empty());
    }
}
