//! The Kraken headset protocols: `RazerKrakenController` (memory writes
//! through output report 0x04), `RazerKrakenV3Controller` (output report
//! 0x40) and `RazerKrakenV4Controller` (64-byte report 0x02 in the
//! standard Razer layout plus a wireless flag).

use super::devices::*;
use super::{check_count, io_error, Port};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;

// ---------------------------------------------------------------------------
// Kraken (7.1, 7.1 Chroma, 7.1 V2, Kitty Black Edition V2, Ultimate)
// ---------------------------------------------------------------------------

/// `razer_kraken_request_report`: report id, destination, length, address
/// (big endian), 32 argument bytes.
pub(super) const KRAKEN_REPORT_LEN: usize = 37;
/// Destination of the colour and effect writes (device RAM).
const KRAKEN_WRITE_RAM: u8 = 0x40;
/// `razer_kraken_effect_byte` with only `on_off_static` set.
const KRAKEN_EFFECT_STATIC: u8 = 0x01;

/// `razer_kraken_create_report`.
pub(super) fn kraken_report(
    destination: u8,
    length: u8,
    address: u16,
    args: &[u8],
) -> [u8; KRAKEN_REPORT_LEN] {
    let mut report = [0u8; KRAKEN_REPORT_LEN];
    report[0] = 0x04;
    report[1] = destination;
    report[2] = length;
    report[3..5].copy_from_slice(&address.to_be_bytes());
    let len = args.len().min(32);
    report[5..5 + len].copy_from_slice(&args[..len]);
    report
}

/// LED mode and custom colour addresses per product.
fn kraken_addresses(pid: u16) -> (u16, u16) {
    match pid {
        KRAKEN_V2_PID | KRAKEN_KITTY_BLACK_EDITION_V2_PID | KRAKEN_ULTIMATE_PID => (0x172D, 0x1189),
        _ => (0x1008, 0x1189),
    }
}

/// Products whose custom colour can be set (the classic Kraken 7.1 is
/// green only).
fn kraken_has_color(pid: u16) -> bool {
    matches!(
        pid,
        KRAKEN_PID | KRAKEN_V2_PID | KRAKEN_KITTY_BLACK_EDITION_V2_PID | KRAKEN_ULTIMATE_PID
    )
}

pub(super) struct KrakenDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    pid: u16,
}

impl<P: Port> KrakenDevice<P> {
    pub(super) fn new(info: DeviceInfo, port: P, pid: u16) -> KrakenDevice<P> {
        KrakenDevice { info, port, pid }
    }

    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        self.port
            .write(report)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, "writing a report", err))
    }
}

impl<P: Port> Device for KrakenDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// `SetModeCustom` with the first LED's colour (OpenRGB "Direct").
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_count(&self.info, colors)?;
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        let (led_mode_address, custom_address) = kraken_addresses(self.pid);

        if kraken_has_color(self.pid) {
            let rgb = kraken_report(
                KRAKEN_WRITE_RAM,
                3,
                custom_address,
                &[color.r, color.g, color.b],
            );
            self.write(&rgb)?;
        }

        let effect = kraken_report(
            KRAKEN_WRITE_RAM,
            1,
            led_mode_address,
            &[KRAKEN_EFFECT_STATIC],
        );
        self.write(&effect)
    }
}

// ---------------------------------------------------------------------------
// Kraken V3 (V3, V3 X, V3 HyperSense, Kitty V2 Pro)
// ---------------------------------------------------------------------------

/// `razer_kraken_v3_request_report`: report id 0x40, command, 13 bytes.
pub(super) const KRAKEN_V3_REPORT_LEN: usize = 15;
const KRAKEN_V3_REPORT_ID: u8 = 0x40;
const KRAKEN_V3_SET_MODE: u8 = 0x01;
const KRAKEN_V3_SET_BRIGHTNESS: u8 = 0x02;
const KRAKEN_V3_SET_COLOR: u8 = 0x03;
const KRAKEN_V3_MODE_DIRECT: u8 = 0x08;

fn kraken_v3_report(command: u8, args: &[(usize, u8)]) -> [u8; KRAKEN_V3_REPORT_LEN] {
    let mut report = [0u8; KRAKEN_V3_REPORT_LEN];
    report[0] = KRAKEN_V3_REPORT_ID;
    report[1] = command;

    for &(index, value) in args {
        report[2 + index] = value;
    }

    report
}

/// `SetModeDirect`.
pub(super) fn kraken_v3_mode_direct() -> [u8; KRAKEN_V3_REPORT_LEN] {
    kraken_v3_report(KRAKEN_V3_SET_MODE, &[(1, 0x0F), (2, KRAKEN_V3_MODE_DIRECT)])
}

/// `SetBrightness`.
pub(super) fn kraken_v3_brightness(brightness: u8) -> [u8; KRAKEN_V3_REPORT_LEN] {
    kraken_v3_report(KRAKEN_V3_SET_BRIGHTNESS, &[(2, brightness)])
}

/// `SetDirect`: up to four LEDs.
pub(super) fn kraken_v3_direct(colors: &[Rgb], leds: usize) -> [u8; KRAKEN_V3_REPORT_LEN] {
    let mut report = kraken_v3_report(KRAKEN_V3_SET_COLOR, &[]);

    for index in 0..leds.min(4) {
        let color = colors.get(index).copied().unwrap_or(Rgb::BLACK);
        report[3 + index * 3] = color.r;
        report[4 + index * 3] = color.g;
        report[5 + index * 3] = color.b;
    }

    report
}

pub(super) struct KrakenV3Device<P: Port> {
    info: DeviceInfo,
    port: P,
    leds: usize,
}

impl<P: Port> KrakenV3Device<P> {
    pub(super) fn new(info: DeviceInfo, port: P, leds: usize) -> KrakenV3Device<P> {
        KrakenV3Device { info, port, leds }
    }

    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        self.port
            .write(report)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, "writing a report", err))
    }
}

impl<P: Port> Device for KrakenV3Device<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// OpenRGB "Direct": direct mode, full brightness, the colours.
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_count(&self.info, colors)?;
        self.write(&kraken_v3_mode_direct())?;
        self.write(&kraken_v3_brightness(255))?;
        let report = kraken_v3_direct(colors, self.leds);
        self.write(&report)
    }
}

// ---------------------------------------------------------------------------
// Kraken V4 (V4, Kitty V3 Pro; wired and wireless)
// ---------------------------------------------------------------------------

/// `razer_kraken_v4_report`: report id, status, transaction id, remaining
/// packets (2), protocol type, data size, class, command, wireless flag,
/// 52 argument bytes, CRC, reserved.
pub(super) const KRAKEN_V4_REPORT_LEN: usize = 64;
const KRAKEN_V4_REPORT_ID: u8 = 0x02;
const KRAKEN_V4_ARGS: usize = 10;
const KRAKEN_V4_ARGS_LEN: usize = 52;

/// `SetDirect`: one custom-frame row. Like OpenRGB, the CRC byte stays 0
/// (its `razer_usb_send` for the V4 does not compute one).
pub(super) fn kraken_v4_direct(
    transaction_id: u8,
    wireless_flag: u8,
    colors: &[Rgb],
    leds: usize,
) -> [u8; KRAKEN_V4_REPORT_LEN] {
    let leds = leds.clamp(1, (KRAKEN_V4_ARGS_LEN - 5) / 3);
    let mut report = [0u8; KRAKEN_V4_REPORT_LEN];
    report[0] = KRAKEN_V4_REPORT_ID;
    report[2] = transaction_id;
    report[6] = (5 + 3 * leds) as u8;
    report[7] = 0x0F;
    report[8] = 0x03;
    report[9] = wireless_flag;
    let args = &mut report[KRAKEN_V4_ARGS..KRAKEN_V4_ARGS + KRAKEN_V4_ARGS_LEN];
    args[4] = (leds - 1) as u8;

    for index in 0..leds {
        let color = colors.get(index).copied().unwrap_or(Rgb::BLACK);
        args[5 + index * 3] = color.r;
        args[6 + index * 3] = color.g;
        args[7 + index * 3] = color.b;
    }

    report
}

pub(super) struct KrakenV4Device<P: Port> {
    info: DeviceInfo,
    port: P,
    transaction_id: u8,
    wireless_flag: u8,
    leds: usize,
}

impl<P: Port> KrakenV4Device<P> {
    pub(super) fn new(
        info: DeviceInfo,
        port: P,
        pid: u16,
        transaction_id: u8,
        leds: usize,
    ) -> KrakenV4Device<P> {
        let wireless_flag = match pid {
            KRAKEN_V4_WIRELESS_PID | KRAKEN_KITTY_V3_PRO_WIRELESS_PID => 0x80,
            _ => 0x00,
        };

        KrakenV4Device {
            info,
            port,
            transaction_id,
            wireless_flag,
            leds,
        }
    }
}

impl<P: Port> Device for KrakenV4Device<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// OpenRGB "Direct" only sends the colours.
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_count(&self.info, colors)?;
        let report = kraken_v4_direct(self.transaction_id, self.wireless_flag, colors, self.leds);
        self.port
            .write(&report)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, "writing a report", err))
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::FakePort;
    use super::*;
    use crate::device::{DeviceKind, ZoneInfo};

    fn info(leds: usize) -> DeviceInfo {
        DeviceInfo {
            id: "hid:test".to_string(),
            name: "Kraken".to_string(),
            vendor: "Razer".to_string(),
            kind: DeviceKind::Headset,
            location: String::new(),
            driver: "razer_kraken".to_string(),
            zones: vec![ZoneInfo::fixed("Headset", leds)],
        }
    }

    fn written(log: &super::super::tests::Log) -> Vec<Vec<u8>> {
        log.lock()
            .unwrap()
            .iter()
            .map(|(_, bytes)| bytes.clone())
            .collect()
    }

    #[test]
    fn kraken_writes_color_then_effect() {
        let (port, log) = FakePort::new();
        let mut device = KrakenDevice::new(info(1), port, KRAKEN_ULTIMATE_PID);
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        let reports = written(&log);
        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0].len(), KRAKEN_REPORT_LEN);
        assert_eq!(&reports[0][..8], &[0x04, 0x40, 3, 0x11, 0x89, 1, 2, 3]);
        assert_eq!(&reports[1][..6], &[0x04, 0x40, 1, 0x17, 0x2D, 0x01]);

        // The classic Kraken only gets the effect byte
        let (port, log) = FakePort::new();
        let mut classic = KrakenDevice::new(info(1), port, KRAKEN_CLASSIC_PID);
        classic.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        let reports = written(&log);
        assert_eq!(reports.len(), 1);
        assert_eq!(&reports[0][..6], &[0x04, 0x40, 1, 0x10, 0x08, 0x01]);
    }

    #[test]
    fn kraken_v3_reports() {
        assert_eq!(
            &kraken_v3_mode_direct()[..5],
            &[0x40, 0x01, 0x00, 0x0F, 0x08]
        );
        assert_eq!(
            &kraken_v3_brightness(255)[..5],
            &[0x40, 0x02, 0x00, 0x00, 0xFF]
        );
        let direct = kraken_v3_direct(&[Rgb::new(0xFF, 0xFF, 0xFF)], 1);
        assert_eq!(direct.len(), 15);
        assert_eq!(&direct[..7], &[0x40, 0x03, 0x00, 0xFF, 0xFF, 0xFF, 0x00]);

        let (port, log) = FakePort::new();
        let mut device = KrakenV3Device::new(info(1), port, 1);
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(written(&log).len(), 3);
    }

    #[test]
    fn kraken_v4_report() {
        let colors: Vec<Rgb> = (0..9).map(|i| Rgb::new(i, i, i)).collect();
        let report = kraken_v4_direct(0x60, 0x80, &colors, 9);
        assert_eq!(report.len(), 64);
        assert_eq!(
            &report[..10],
            &[0x02, 0, 0x60, 0, 0, 0, 32, 0x0F, 0x03, 0x80]
        );
        assert_eq!(&report[10..18], &[0, 0, 0, 0, 8, 0, 0, 0]);
        assert_eq!(&report[39..42], &[8, 8, 8]);
        assert_eq!(report[62], 0);
    }
}
