//! `RazerHanboController`: the Hanbo Chroma AIO (pump and three fans),
//! 65-byte output reports without a report id, colours in G, R, B order.

use std::thread;
use std::time::Duration;

use super::{check_count, io_error, Port};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;

/// `razer_hanbo_report`: report id 0, command, 63 argument bytes.
pub(super) const HANBO_REPORT_LEN: usize = 65;
/// Zone order of OpenRGB's `PUMP`, `FAN1`, `FAN2`, `FAN3`.
const HANBO_ZONES: usize = 4;

fn hanbo_report(command: u8, args: &[u8]) -> [u8; HANBO_REPORT_LEN] {
    let mut report = [0u8; HANBO_REPORT_LEN];
    report[1] = command;
    let len = args.len().min(HANBO_REPORT_LEN - 2);
    report[2..2 + len].copy_from_slice(&args[..len]);
    report
}

/// `SetDirectMode`: the four request reports, each answered by the cooler.
pub(super) fn hanbo_direct_mode() -> [[u8; HANBO_REPORT_LEN]; 4] {
    [
        hanbo_report(0x82, &[0x01]),
        hanbo_report(0x80, &[0x01, 0x00, 0x01]),
        hanbo_report(0x80, &[0x01, 0x01, 0x01]),
        hanbo_report(0x82, &[0x01]),
    ]
}

/// `SetZoneLeds`: command 0x32 for the pump, 0x40 for the fans, the
/// header `01 07 00 00 00 00 <zone>` and the colours as G, R, B.
pub(super) fn hanbo_zone(zone: u8, colors: &[Rgb]) -> [u8; HANBO_REPORT_LEN] {
    let command = if zone > 0 { 0x40 } else { 0x32 };
    let mut args = vec![0x01, 0x07, 0x00, 0x00, 0x00, 0x00, zone];

    for color in colors {
        args.extend_from_slice(&[color.g, color.r, color.b]);
    }

    hanbo_report(command, &args)
}

pub(super) struct HanboDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    direct_mode_set: bool,
}

impl<P: Port> HanboDevice<P> {
    pub(super) fn new(info: DeviceInfo, port: P) -> HanboDevice<P> {
        HanboDevice {
            info,
            port,
            direct_mode_set: false,
        }
    }

    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        self.port
            .write(report)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, "writing a report", err))
    }

    /// `UsbReceive`: the answer is read and dropped, like in OpenRGB.
    fn receive(&mut self) {
        let mut buffer = [0u8; HANBO_REPORT_LEN];
        let _ = self
            .port
            .read_timeout(&mut buffer, Duration::from_millis(2));
    }
}

impl<P: Port> Device for HanboDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// OpenRGB's constructor switches to direct mode; bootrgb does it with
    /// the first colours. Then one report per zone.
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_count(&self.info, colors)?;

        if !self.direct_mode_set {
            for report in hanbo_direct_mode() {
                self.write(&report)?;
                self.receive();
            }
            self.direct_mode_set = true;
        }

        for zone in 0..HANBO_ZONES.min(self.info.zones.len()) {
            let offset = self.info.zone_offset(zone);
            let count = self.info.zones[zone].led_count;
            let report = hanbo_zone(zone as u8, &colors[offset..offset + count]);
            self.write(&report)?;
            thread::sleep(Duration::from_millis(2));
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::spec_for;
    use super::super::tests::FakePort;
    use super::*;
    use crate::device::DeviceKind;

    #[test]
    fn builds_zone_reports() {
        let report = hanbo_zone(0, &[Rgb::new(1, 2, 3)]);
        assert_eq!(&report[..12], &[0, 0x32, 1, 7, 0, 0, 0, 0, 0, 2, 1, 3]);
        let report = hanbo_zone(2, &[Rgb::new(1, 2, 3)]);
        assert_eq!(&report[..12], &[0, 0x40, 1, 7, 0, 0, 0, 0, 2, 2, 1, 3]);
        assert_eq!(&hanbo_direct_mode()[1][..5], &[0, 0x80, 1, 0, 1]);
    }

    #[test]
    fn sets_direct_mode_once() {
        let spec = spec_for(super::super::devices::HANBO_CHROMA_PID).unwrap();
        let info = DeviceInfo {
            id: "hid:test".to_string(),
            name: "Hanbo".to_string(),
            vendor: "Razer".to_string(),
            kind: DeviceKind::Cooler,
            location: String::new(),
            driver: "razer_hanbo".to_string(),
            zones: spec.zone_infos(),
        };
        let leds = info.led_count();
        assert_eq!(leds, 70);
        let (port, log) = FakePort::new();
        let mut device = HanboDevice::new(info, port);
        device.set_colors(&vec![Rgb::WHITE; leds]).unwrap();
        device.set_colors(&vec![Rgb::WHITE; leds]).unwrap();
        let writes = log.lock().unwrap().len();
        assert_eq!(writes, 4 + 4 + 4);
        // Fan 3: 18 LEDs end inside the report
        let last = log.lock().unwrap().last().unwrap().1.clone();
        assert_eq!(last[2 + 7 + 18 * 3 - 1], 0xFF);
    }
}
