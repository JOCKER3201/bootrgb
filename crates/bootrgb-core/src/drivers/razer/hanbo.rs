// SPDX-License-Identifier: GPL-2.0-or-later
//
//! `RazerHanboController`: the Hanbo Chroma AIO (pump and three fans),
//! 65-byte output reports without a report id, colours in G, R, B order.
//!
//! Lighting modes are `RGBController_RazerHanbo`'s: Direct, Off (which
//! OpenRGB implements as the direct-mode switch) and Spectrum Cycle.

use std::thread;
use std::time::Duration;

use super::{check_count, io_error, mode_at, Port};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};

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

/// `SetModeSpectrumCycle`: three request reports, each answered.
fn hanbo_spectrum_cycle() -> [[u8; HANBO_REPORT_LEN]; 3] {
    [
        hanbo_report(0x82, &[0x01]),
        hanbo_report(0x80, &[0x01]),
        hanbo_report(0x80, &[0x01, 0x01]),
    ]
}

// `RAZER_HANBO_MODE_*`
const HANBO_MODE_DIRECT: u32 = 0;
const HANBO_MODE_OFF: u32 = 1;
const HANBO_MODE_SPECTRUM_CYCLE: u32 = 2;
/// `MAX_BRIGHTNESS`.
const HANBO_MAX_BRIGHTNESS: u32 = 0x64;

/// `RGBController_RazerHanbo`'s mode list. "Direct" carries a brightness
/// range and value without offering brightness, as in OpenRGB.
fn hanbo_modes() -> Vec<ModeInfo> {
    let mut direct = ModeInfo::new("Direct", HANBO_MODE_DIRECT).with_per_led_colors();
    direct.brightness_min = 0;
    direct.brightness_max = HANBO_MAX_BRIGHTNESS;
    direct.defaults.brightness = HANBO_MAX_BRIGHTNESS / 2;

    vec![
        direct,
        ModeInfo::new("Off", HANBO_MODE_OFF),
        ModeInfo::new("Spectrum Cycle", HANBO_MODE_SPECTRUM_CYCLE),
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

    /// Request reports that the cooler answers.
    fn request(&mut self, reports: &[[u8; HANBO_REPORT_LEN]]) -> Result<(), Error> {
        for report in reports {
            self.write(report)?;
            self.receive();
        }

        Ok(())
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
            self.request(&hanbo_direct_mode())?;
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

    fn modes(&self) -> Vec<ModeInfo> {
        hanbo_modes()
    }

    /// `RGBController_RazerHanbo::DeviceUpdateMode`. Like OpenRGB's
    /// `local_mode`, leaving Off or Spectrum Cycle makes the next colours
    /// switch to direct mode again.
    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;

        match mode.value {
            HANBO_MODE_DIRECT => self.set_colors(colors),
            HANBO_MODE_OFF => {
                self.request(&hanbo_direct_mode())?;
                self.direct_mode_set = false;
                Ok(())
            }
            _ => {
                self.request(&hanbo_spectrum_cycle())?;
                self.direct_mode_set = false;
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::spec_for;
    use super::super::tests::{apply, choice, names, FakePort};
    use super::*;
    use crate::device::DeviceKind;
    use crate::mode::check_modes;

    #[test]
    fn builds_zone_reports() {
        let report = hanbo_zone(0, &[Rgb::new(1, 2, 3)]);
        assert_eq!(&report[..12], &[0, 0x32, 1, 7, 0, 0, 0, 0, 0, 2, 1, 3]);
        let report = hanbo_zone(2, &[Rgb::new(1, 2, 3)]);
        assert_eq!(&report[..12], &[0, 0x40, 1, 7, 0, 0, 0, 0, 2, 2, 1, 3]);
        assert_eq!(&hanbo_direct_mode()[1][..5], &[0, 0x80, 1, 0, 1]);
    }

    fn info() -> DeviceInfo {
        let spec = spec_for(super::super::devices::HANBO_CHROMA_PID).unwrap();
        DeviceInfo {
            id: "hid:test".to_string(),
            name: "Hanbo".to_string(),
            vendor: "Razer".to_string(),
            kind: DeviceKind::Cooler,
            location: String::new(),
            driver: "razer_hanbo".to_string(),
            zones: spec.zone_infos(),
        }
    }

    #[test]
    fn sets_direct_mode_once() {
        let info = info();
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

    #[test]
    fn modes_match_openrgb() {
        let modes = hanbo_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(names(&modes), ["Direct", "Off", "Spectrum Cycle"]);
        assert!(!modes[0].has_brightness());
        assert_eq!(
            (modes[0].brightness_max, modes[0].defaults.brightness),
            (100, 50)
        );

        let (port, log) = FakePort::new();
        let mut device = HanboDevice::new(info(), port);
        apply(&mut device, &choice("Spectrum Cycle"));
        let writes: Vec<Vec<u8>> = log.lock().unwrap().iter().map(|e| e.1.clone()).collect();
        assert_eq!(writes.len(), 3);
        assert_eq!(&writes[0][..3], &[0, 0x82, 0x01]);
        assert_eq!(&writes[1][..5], &[0, 0x80, 0x01, 0x00, 0x00]);
        assert_eq!(&writes[2][..5], &[0, 0x80, 0x01, 0x01, 0x00]);

        // Off is the direct-mode switch; Direct then switches again
        apply(&mut device, &choice("Off"));
        apply(&mut device, &choice("Direct"));
        let writes: Vec<Vec<u8>> = log.lock().unwrap().iter().map(|e| e.1.clone()).collect();
        assert_eq!(writes.len(), 3 + 4 + 4 + 4);
        assert_eq!(&writes[4][..5], &[0, 0x80, 0x01, 0x00, 0x01]);
        assert_eq!(&writes[8][..5], &[0, 0x80, 0x01, 0x00, 0x01]);
        assert_eq!(writes[11][1], 0x32);
    }

    #[test]
    fn set_colors_after_mode_switches_to_direct_mode_again() {
        let colors = vec![Rgb::new(1, 2, 3); 70];
        let (port, fresh_log) = FakePort::new();
        let mut fresh = HanboDevice::new(info(), port);
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_log.lock().unwrap().clone();
        assert_eq!(expected.len(), 4 + 4);

        let (port, log) = FakePort::new();
        let mut device = HanboDevice::new(info(), port);
        device.set_colors(&colors).unwrap();

        for name in ["Spectrum Cycle", "Off", "Direct"] {
            apply(&mut device, &choice(name));
            log.lock().unwrap().clear();

            // After an effect (or Off) the colours bring the direct mode
            // with them, as on a fresh device; after Direct they do not
            device.set_colors(&colors).unwrap();
            let sent = log.lock().unwrap().clone();

            if name == "Direct" {
                assert_eq!(sent, expected[4..], "{name}");
            } else {
                assert_eq!(sent, expected, "{name}");
            }
        }
    }
}
