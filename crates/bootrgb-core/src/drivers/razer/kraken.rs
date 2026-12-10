// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The Kraken headset protocols: `RazerKrakenController` (memory writes
//! through output report 0x04), `RazerKrakenV3Controller` (output report
//! 0x40) and `RazerKrakenV4Controller` (64-byte report 0x02 in the
//! standard Razer layout plus a wireless flag).
//!
//! Lighting modes: `RGBController_RazerKraken` (Direct, Off, Static,
//! Breathing with up to three colours, Spectrum Cycle),
//! `RGBController_RazerKrakenV3` (Wave, Direct, and Breathing on the V3
//! HyperSense) and `RGBController_RazerKrakenV4` (Direct, Wave). The
//! Kraken writes go to device RAM (destination 0x40) like the colours.
//!
//! Colours after a mode. The Kraken sets its static effect byte, the V3 its
//! direct mode, with every `set_colors`, which ends an effect. The V4 has no
//! direct-mode command in OpenRGB: its Direct mode is only the custom-frame
//! report, so `set_colors` sends nothing that switches away from a running
//! Wave (that the frame replaces it is OpenRGB's assumption, not verified
//! here). A Wave with a brightness below the maximum makes the next
//! `set_colors` of the same instance send the brightness report with 255
//! first.

use super::devices::*;
use super::{brightness_byte, check_count, io_error, mode_at, with_initial_direction, Port};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::mode::{ColorMode, Direction, ModeInfo, ModeSettings};

// ---------------------------------------------------------------------------
// Kraken (7.1, 7.1 Chroma, 7.1 V2, Kitty Black Edition V2, Ultimate)
// ---------------------------------------------------------------------------

/// `razer_kraken_request_report`: report id, destination, length, address
/// (big endian), 32 argument bytes.
pub(super) const KRAKEN_REPORT_LEN: usize = 37;
/// Destination of the colour and effect writes (device RAM).
const KRAKEN_WRITE_RAM: u8 = 0x40;
/// `razer_kraken_effect_byte` bits (`on_off_static`,
/// `single_colour_breathing`, `spectrum_cycling`, `sync`,
/// `two_colour_breathing`, `three_colour_breathing`).
const KRAKEN_EFFECT_STATIC: u8 = 0x01;
const KRAKEN_EFFECT_BREATHING_ONE: u8 = 0x02;
const KRAKEN_EFFECT_SPECTRUM: u8 = 0x04;
const KRAKEN_EFFECT_SYNC: u8 = 0x08;
const KRAKEN_EFFECT_BREATHING_TWO: u8 = 0x10;
const KRAKEN_EFFECT_BREATHING_THREE: u8 = 0x20;

// `RAZER_KRAKEN_MODE_*`
const KRAKEN_MODE_DIRECT: u32 = 0;
const KRAKEN_MODE_OFF: u32 = 1;
const KRAKEN_MODE_STATIC: u32 = 2;
const KRAKEN_MODE_BREATHING: u32 = 3;
const KRAKEN_MODE_SPECTRUM_CYCLE: u32 = 4;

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

/// `breathing_address[0..3]` per product.
fn kraken_breathing_addresses(pid: u16) -> [u16; 3] {
    match pid {
        KRAKEN_V2_PID | KRAKEN_KITTY_BLACK_EDITION_V2_PID | KRAKEN_ULTIMATE_PID => {
            [0x1741, 0x1745, 0x174D]
        }
        _ => [0x15DE; 3],
    }
}

/// `RGBController_RazerKraken`'s mode list. Breathing takes one colour on
/// the Kraken 7.1 Chroma and up to three elsewhere (the classic Kraken 7.1
/// has no table entry, so OpenRGB's check never matches it).
fn kraken_modes(pid: u16) -> Vec<ModeInfo> {
    let breathing_colors = if pid == KRAKEN_PID { 1 } else { 3 };

    vec![
        ModeInfo::new("Direct", KRAKEN_MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Off", KRAKEN_MODE_OFF),
        ModeInfo::new("Static", KRAKEN_MODE_STATIC).with_mode_colors(1, 1, &[Rgb::BLACK]),
        ModeInfo::new("Breathing", KRAKEN_MODE_BREATHING).with_mode_colors(
            1,
            breathing_colors,
            &[Rgb::BLACK],
        ),
        ModeInfo::new("Spectrum Cycle", KRAKEN_MODE_SPECTRUM_CYCLE),
    ]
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

    /// A colour at `address`.
    fn write_color(&mut self, address: u16, color: Rgb) -> Result<(), Error> {
        self.write(&kraken_report(
            KRAKEN_WRITE_RAM,
            3,
            address,
            &[color.r, color.g, color.b],
        ))
    }

    /// The effect byte at the LED mode address.
    fn write_effect(&mut self, effect: u8) -> Result<(), Error> {
        let (led_mode_address, _) = kraken_addresses(self.pid);
        self.write(&kraken_report(
            KRAKEN_WRITE_RAM,
            1,
            led_mode_address,
            &[effect],
        ))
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

    fn modes(&self) -> Vec<ModeInfo> {
        kraken_modes(self.pid)
    }

    /// `RGBController_RazerKraken::DeviceUpdateMode`.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let breathing = kraken_breathing_addresses(self.pid);
        let specific = settings.color_mode == ColorMode::ModeSpecific;

        match (mode.value, settings.colors.as_slice()) {
            (KRAKEN_MODE_DIRECT, _) => self.set_colors(colors),
            (KRAKEN_MODE_OFF, _) => self.write_effect(0x00),
            // `razer_set_mode_static`: the colour goes to the first
            // breathing address
            (KRAKEN_MODE_STATIC, &[color]) if specific => {
                if kraken_has_color(self.pid) {
                    self.write_color(breathing[0], color)?;
                }
                self.write_effect(KRAKEN_EFFECT_STATIC)
            }
            (KRAKEN_MODE_BREATHING, &[color]) if specific => {
                self.write_color(breathing[0], color)?;
                self.write_effect(
                    KRAKEN_EFFECT_STATIC | KRAKEN_EFFECT_BREATHING_ONE | KRAKEN_EFFECT_SYNC,
                )
            }
            (KRAKEN_MODE_BREATHING, &[first, second]) if specific => {
                self.write_color(breathing[1], first)?;
                self.write_color(breathing[1] + 4, second)?;
                self.write_effect(
                    KRAKEN_EFFECT_STATIC | KRAKEN_EFFECT_BREATHING_TWO | KRAKEN_EFFECT_SYNC,
                )
            }
            (KRAKEN_MODE_BREATHING, &[first, second, third]) if specific => {
                self.write_color(breathing[1], first)?;
                self.write_color(breathing[1] + 4, second)?;
                self.write_color(breathing[1] + 8, third)?;
                self.write_effect(
                    KRAKEN_EFFECT_STATIC | KRAKEN_EFFECT_BREATHING_THREE | KRAKEN_EFFECT_SYNC,
                )
            }
            (KRAKEN_MODE_SPECTRUM_CYCLE, _) => {
                self.write_effect(KRAKEN_EFFECT_STATIC | KRAKEN_EFFECT_SPECTRUM)
            }
            // A colour count OpenRGB does not handle: nothing is sent
            _ => Ok(()),
        }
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
const KRAKEN_V3_MODE_WAVE: u8 = 0x03;

// `RAZER_KRAKEN_V3_MODE_*`
const KRAKEN_V3_MODE_VALUE_DIRECT: u32 = 0;
const KRAKEN_V3_MODE_VALUE_WAVE: u32 = 1;
const KRAKEN_V3_MODE_VALUE_BREATHING: u32 = 2;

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

/// `SetModeWave`.
fn kraken_v3_mode_wave() -> [u8; KRAKEN_V3_REPORT_LEN] {
    kraken_v3_report(KRAKEN_V3_SET_MODE, &[(1, 0x0F), (2, KRAKEN_V3_MODE_WAVE)])
}

/// `SetModeBreathing`: the colour count twice, then the colours.
fn kraken_v3_mode_breathing(colors: &[Rgb]) -> [u8; KRAKEN_V3_REPORT_LEN] {
    let count = colors.len().min(3);
    let mut report = kraken_v3_report(
        KRAKEN_V3_SET_MODE,
        &[(0, 0x01), (2, count as u8), (3, count as u8)],
    );

    for (index, color) in colors.iter().take(count).enumerate() {
        report[6 + index * 3] = color.r;
        report[7 + index * 3] = color.g;
        report[8 + index * 3] = color.b;
    }

    report
}

/// `RGBController_RazerKrakenV3`'s mode list: Breathing only on the V3
/// HyperSense.
fn kraken_v3_modes(pid: u16) -> Vec<ModeInfo> {
    let mut modes = vec![
        with_initial_direction(
            ModeInfo::new("Wave", KRAKEN_V3_MODE_VALUE_WAVE).with_brightness(0, 255, 255),
            Direction::Right,
        ),
        ModeInfo::new("Direct", KRAKEN_V3_MODE_VALUE_DIRECT)
            .with_per_led_colors()
            .with_brightness(0, 255, 255),
    ];

    if pid == KRAKEN_V3_HYPERSENSE_PID {
        modes.push(
            ModeInfo::new("Breathing", KRAKEN_V3_MODE_VALUE_BREATHING).with_mode_colors(
                1,
                2,
                &[Rgb::BLACK],
            ),
        );
    }

    modes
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
    pid: u16,
    leds: usize,
}

impl<P: Port> KrakenV3Device<P> {
    pub(super) fn new(info: DeviceInfo, port: P, pid: u16, leds: usize) -> KrakenV3Device<P> {
        KrakenV3Device {
            info,
            port,
            pid,
            leds,
        }
    }

    /// OpenRGB "Direct": `SetModeDirect`, `SetBrightness`, then `SetDirect`.
    fn write_direct(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        check_count(&self.info, colors)?;
        self.write(&kraken_v3_mode_direct())?;
        self.write(&kraken_v3_brightness(brightness))?;
        let report = kraken_v3_direct(colors, self.leds);
        self.write(&report)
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
        self.write_direct(colors, u8::MAX)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        kraken_v3_modes(self.pid)
    }

    /// `RGBController_RazerKrakenV3::DeviceUpdateMode`: the mode, then the
    /// mode's brightness. Breathing has no brightness setting, so it sends
    /// OpenRGB's initial value 0, as OpenRGB does.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let brightness = brightness_byte(settings.brightness);

        match mode.value {
            KRAKEN_V3_MODE_VALUE_DIRECT => return self.write_direct(colors, brightness),
            KRAKEN_V3_MODE_VALUE_WAVE => self.write(&kraken_v3_mode_wave())?,
            _ => self.write(&kraken_v3_mode_breathing(&settings.colors))?,
        }

        self.write(&kraken_v3_brightness(brightness))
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
const KRAKEN_V4_SET_MODE: u8 = 0xC0;
const KRAKEN_V4_SET_BRIGHTNESS: u8 = 0xC1;
/// The lighting mode `SetModeWave` selects.
const KRAKEN_V4_WAVE: u8 = 0x04;

// `RAZER_KRAKEN_V4_MODE_*`
const KRAKEN_V4_MODE_DIRECT: u32 = 0;
const KRAKEN_V4_MODE_WAVE: u32 = 1;

/// `razer_kraken_v4_create_report` (the CRC byte stays 0, see
/// [`kraken_v4_direct`]).
fn kraken_v4_report(
    transaction_id: u8,
    wireless_flag: u8,
    class: u8,
    command: u8,
    data_size: u8,
) -> [u8; KRAKEN_V4_REPORT_LEN] {
    let mut report = [0u8; KRAKEN_V4_REPORT_LEN];
    report[0] = KRAKEN_V4_REPORT_ID;
    report[2] = transaction_id;
    report[6] = data_size;
    report[7] = class;
    report[8] = command;
    report[9] = wireless_flag;
    report
}

/// `SetModeWave` and `SetBrightness`: lighting command `command` with
/// value `value`.
fn kraken_v4_lighting(
    transaction_id: u8,
    wireless_flag: u8,
    command: u8,
    value: u8,
) -> [u8; KRAKEN_V4_REPORT_LEN] {
    let mut report = kraken_v4_report(transaction_id, wireless_flag, 0x00, 0x00, 0x05);
    report[KRAKEN_V4_ARGS] = command;
    report[KRAKEN_V4_ARGS + 2] = 0x01;
    report[KRAKEN_V4_ARGS + 3] = value;
    report
}

/// `RGBController_RazerKrakenV4`'s mode list.
fn kraken_v4_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", KRAKEN_V4_MODE_DIRECT).with_per_led_colors(),
        with_initial_direction(
            ModeInfo::new("Wave", KRAKEN_V4_MODE_WAVE).with_brightness(0, 255, 255),
            Direction::Right,
        ),
    ]
}

/// `SetDirect`: one custom-frame row. Like OpenRGB, the CRC byte stays 0
/// (its `razer_usb_send` for the V4 does not compute one).
pub(super) fn kraken_v4_direct(
    transaction_id: u8,
    wireless_flag: u8,
    colors: &[Rgb],
    leds: usize,
) -> [u8; KRAKEN_V4_REPORT_LEN] {
    let leds = leds.clamp(1, (KRAKEN_V4_ARGS_LEN - 5) / 3);
    let mut report = kraken_v4_report(
        transaction_id,
        wireless_flag,
        0x0F,
        0x03,
        (5 + 3 * leds) as u8,
    );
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
    /// A Wave mode left the brightness below the maximum, which the colour
    /// path (OpenRGB sends no brightness there) has to restore.
    dimmed: bool,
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
            dimmed: false,
        }
    }

    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        self.port
            .write(report)
            .map(|_| ())
            .map_err(|err| io_error(&self.info.name, "writing a report", err))
    }
}

impl<P: Port> Device for KrakenV4Device<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// OpenRGB "Direct" only sends the colours. After a dimmed Wave mode the
    /// brightness goes back to the maximum first, the value the Wave mode
    /// starts with.
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_count(&self.info, colors)?;

        if self.dimmed {
            let (tid, flag) = (self.transaction_id, self.wireless_flag);
            self.write(&kraken_v4_lighting(
                tid,
                flag,
                KRAKEN_V4_SET_BRIGHTNESS,
                u8::MAX,
            ))?;
            self.dimmed = false;
        }

        let report = kraken_v4_direct(self.transaction_id, self.wireless_flag, colors, self.leds);
        self.write(&report)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        kraken_v4_modes()
    }

    /// `RGBController_RazerKrakenV4::DeviceUpdateMode`: Wave sends the
    /// mode and its brightness; "Direct" sends nothing but the colours.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;

        if mode.value == KRAKEN_V4_MODE_DIRECT {
            return self.set_colors(colors);
        }

        let (tid, flag) = (self.transaction_id, self.wireless_flag);
        self.write(&kraken_v4_lighting(
            tid,
            flag,
            KRAKEN_V4_SET_MODE,
            KRAKEN_V4_WAVE,
        ))?;
        let brightness = brightness_byte(settings.brightness);
        self.dimmed = brightness != u8::MAX;
        self.write(&kraken_v4_lighting(
            tid,
            flag,
            KRAKEN_V4_SET_BRIGHTNESS,
            brightness,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{apply, apply_with, choice, names, FakePort};
    use super::super::{Detector, REGISTRATIONS};
    use super::*;
    use crate::device::{DeviceKind, ZoneInfo};
    use crate::mode::check_modes;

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
        let mut device = KrakenV3Device::new(info(1), port, KRAKEN_V3_PID, 1);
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

    /// The product ids a detector registers.
    fn pids(detector: Detector) -> Vec<u16> {
        REGISTRATIONS
            .iter()
            .filter(|reg| reg.detector == detector)
            .map(|reg| reg.pid)
            .collect()
    }

    #[test]
    fn kraken_modes_match_openrgb() {
        for pid in pids(Detector::Kraken) {
            assert!(check_modes(&kraken_modes(pid)).is_empty());
        }
        let modes = kraken_modes(KRAKEN_ULTIMATE_PID);
        assert_eq!(
            names(&modes),
            ["Direct", "Off", "Static", "Breathing", "Spectrum Cycle"]
        );
        assert_eq!(modes[3].colors_max, 3);
        assert_eq!(kraken_modes(KRAKEN_PID)[3].colors_max, 1);
        assert_eq!(kraken_modes(KRAKEN_CLASSIC_PID)[3].colors_max, 3);
    }

    #[test]
    fn kraken_mode_reports() {
        let (port, log) = FakePort::new();
        let mut device = KrakenDevice::new(info(1), port, KRAKEN_ULTIMATE_PID);
        let mut three = choice("Breathing");
        three.colors = Some(vec![
            Rgb::new(1, 1, 1),
            Rgb::new(2, 2, 2),
            Rgb::new(3, 3, 3),
        ]);
        apply(&mut device, &three);
        let mut static_color = choice("Static");
        static_color.colors = Some(vec![Rgb::new(9, 8, 7)]);
        apply(&mut device, &static_color);
        apply(&mut device, &choice("Off"));
        apply(&mut device, &choice("Spectrum Cycle"));
        let reports = written(&log);
        assert_eq!(reports.len(), 4 + 2 + 1 + 1);
        assert_eq!(&reports[0][..8], &[0x04, 0x40, 3, 0x17, 0x45, 1, 1, 1]);
        assert_eq!(&reports[1][..8], &[0x04, 0x40, 3, 0x17, 0x49, 2, 2, 2]);
        assert_eq!(&reports[2][..8], &[0x04, 0x40, 3, 0x17, 0x4D, 3, 3, 3]);
        assert_eq!(&reports[3][..6], &[0x04, 0x40, 1, 0x17, 0x2D, 0x29]);
        assert_eq!(&reports[4][..8], &[0x04, 0x40, 3, 0x17, 0x41, 9, 8, 7]);
        assert_eq!(&reports[5][..6], &[0x04, 0x40, 1, 0x17, 0x2D, 0x01]);
        assert_eq!(&reports[6][..6], &[0x04, 0x40, 1, 0x17, 0x2D, 0x00]);
        assert_eq!(&reports[7][..6], &[0x04, 0x40, 1, 0x17, 0x2D, 0x05]);
        assert!(reports
            .iter()
            .all(|report| report.len() == KRAKEN_REPORT_LEN));

        // The classic Kraken: no static colour, breathing colour at 0x15DE
        let (port, log) = FakePort::new();
        let mut classic = KrakenDevice::new(info(1), port, KRAKEN_CLASSIC_PID);
        apply(&mut classic, &static_color);
        let mut one = choice("Breathing");
        one.colors = Some(vec![Rgb::new(5, 6, 7)]);
        apply(&mut classic, &one);
        let reports = written(&log);
        assert_eq!(reports.len(), 1 + 2);
        assert_eq!(&reports[0][..6], &[0x04, 0x40, 1, 0x10, 0x08, 0x01]);
        assert_eq!(&reports[1][..8], &[0x04, 0x40, 3, 0x15, 0xDE, 5, 6, 7]);
        assert_eq!(&reports[2][..6], &[0x04, 0x40, 1, 0x10, 0x08, 0x0B]);

        // Direct is `set_colors`
        apply_with(&mut classic, &choice("Direct"), &[Rgb::new(1, 2, 3)]);
        assert_eq!(&written(&log)[3][..6], &[0x04, 0x40, 1, 0x10, 0x08, 0x01]);
    }

    #[test]
    fn kraken_v3_modes_and_reports() {
        for pid in pids(Detector::KrakenV3) {
            assert!(check_modes(&kraken_v3_modes(pid)).is_empty());
        }
        assert_eq!(names(&kraken_v3_modes(KRAKEN_V3_X_PID)), ["Wave", "Direct"]);
        let modes = kraken_v3_modes(KRAKEN_V3_HYPERSENSE_PID);
        assert_eq!(names(&modes), ["Wave", "Direct", "Breathing"]);
        assert_eq!(modes[0].defaults.direction, Direction::Right);
        assert!(modes[0].directions().is_empty());

        let (port, log) = FakePort::new();
        let mut device = KrakenV3Device::new(info(1), port, KRAKEN_V3_HYPERSENSE_PID, 1);
        let mut wave = choice("Wave");
        wave.brightness = Some(0x80);
        apply(&mut device, &wave);
        let mut breathing = choice("Breathing");
        breathing.colors = Some(vec![Rgb::new(0xFF, 0, 0), Rgb::new(0, 0xFF, 0)]);
        apply(&mut device, &breathing);
        let mut direct = choice("Direct");
        direct.brightness = Some(7);
        apply_with(&mut device, &direct, &[Rgb::new(1, 2, 3)]);
        let reports = written(&log);
        assert_eq!(reports.len(), 2 + 2 + 3);
        assert_eq!(&reports[0][..5], &[0x40, 0x01, 0x00, 0x0F, 0x03]);
        assert_eq!(&reports[1][..5], &[0x40, 0x02, 0x00, 0x00, 0x80]);
        assert_eq!(
            &reports[2][..13],
            &[0x40, 0x01, 0x01, 0x00, 0x02, 0x02, 0xFF, 0, 0, 0, 0xFF, 0, 0]
        );
        // Breathing has no brightness setting: OpenRGB sends 0
        assert_eq!(&reports[3][..5], &[0x40, 0x02, 0x00, 0x00, 0x00]);
        assert_eq!(&reports[4][..5], &[0x40, 0x01, 0x00, 0x0F, 0x08]);
        assert_eq!(&reports[5][..5], &[0x40, 0x02, 0x00, 0x00, 7]);
        assert_eq!(&reports[6][..6], &[0x40, 0x03, 0x00, 1, 2, 3]);
    }

    #[test]
    fn kraken_v4_modes_and_reports() {
        assert!(check_modes(&kraken_v4_modes()).is_empty());
        assert_eq!(names(&kraken_v4_modes()), ["Direct", "Wave"]);

        let (port, log) = FakePort::new();
        let mut device = KrakenV4Device::new(info(9), port, KRAKEN_V4_WIRELESS_PID, 0x60, 9);
        let mut wave = choice("Wave");
        wave.brightness = Some(0x40);
        apply(&mut device, &wave);
        let reports = written(&log);
        assert_eq!(reports.len(), 2);
        assert_eq!(
            &reports[0][..14],
            &[0x02, 0, 0x60, 0, 0, 0, 0x05, 0x00, 0x00, 0x80, 0xC0, 0, 0x01, 0x04]
        );
        assert_eq!(
            &reports[1][..14],
            &[0x02, 0, 0x60, 0, 0, 0, 0x05, 0x00, 0x00, 0x80, 0xC1, 0, 0x01, 0x40]
        );
        assert!(reports.iter().all(|report| report.len() == 64));

        // Direct sends only the colours, after the brightness of the dimmed
        // Wave mode went back to the maximum
        apply(&mut device, &choice("Direct"));
        let reports = written(&log);
        assert_eq!(reports.len(), 4);
        assert_eq!(
            &reports[2][..14],
            &[0x02, 0, 0x60, 0, 0, 0, 0x05, 0x00, 0x00, 0x80, 0xC1, 0, 0x01, 0xFF]
        );
        assert_eq!(&reports[3][6..9], &[32, 0x0F, 0x03]);

        // Only the first colour write after the Wave mode restores it
        apply(&mut device, &choice("Direct"));
        assert_eq!(written(&log).len(), 5);
    }

    /// The reports of a device after `modes`, then `set_colors`, must be
    /// those of a fresh device's `set_colors`.
    fn assert_colors_after_mode<D: Device>(
        build: impl Fn() -> (D, super::super::tests::Log),
        colors: &[Rgb],
    ) {
        let (mut fresh, fresh_log) = build();
        fresh.set_colors(colors).unwrap();
        let expected = written(&fresh_log);

        let (mut device, log) = build();
        let mode_names = names(&device.modes())
            .into_iter()
            .map(String::from)
            .collect::<Vec<_>>();

        for name in mode_names {
            let mut dim = choice(&name);
            dim.brightness = Some(3);
            apply_with(&mut device, &dim, colors);
            log.lock().unwrap().clear();

            device.set_colors(colors).unwrap();
            assert_eq!(written(&log), expected, "{name}");
            log.lock().unwrap().clear();
        }
    }

    #[test]
    fn kraken_set_colors_after_mode_matches_a_fresh_device() {
        let colors = [Rgb::new(1, 2, 3)];

        for pid in [KRAKEN_ULTIMATE_PID, KRAKEN_CLASSIC_PID] {
            assert_colors_after_mode(
                || {
                    let (port, log) = FakePort::new();
                    (KrakenDevice::new(info(1), port, pid), log)
                },
                &colors,
            );
        }

        for pid in [KRAKEN_V3_PID, KRAKEN_V3_HYPERSENSE_PID] {
            assert_colors_after_mode(
                || {
                    let (port, log) = FakePort::new();
                    (KrakenV3Device::new(info(1), port, pid, 1), log)
                },
                &colors,
            );
        }
    }

    #[test]
    fn kraken_v4_set_colors_after_mode_restores_the_brightness() {
        let colors = vec![Rgb::new(1, 2, 3); 9];
        let build = || {
            let (port, log) = FakePort::new();
            (
                KrakenV4Device::new(info(9), port, KRAKEN_V4_WIRELESS_PID, 0x60, 9),
                log,
            )
        };

        // A Wave at full brightness leaves nothing to restore
        let (mut device, log) = build();
        let mut full = choice("Wave");
        full.brightness = Some(255);
        apply_with(&mut device, &full, &colors);
        log.lock().unwrap().clear();
        let (mut fresh, fresh_log) = build();
        fresh.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        assert_eq!(written(&log), written(&fresh_log));

        // A dim Wave: the brightness report, then what a fresh device sends
        let mut dim = choice("Wave");
        dim.brightness = Some(3);
        apply_with(&mut device, &dim, &colors);
        log.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        let sent = written(&log);
        let fresh_sent = written(&fresh_log);
        assert_eq!(sent.len(), 1 + fresh_sent.len());
        assert_eq!(sent[0][10..14], [KRAKEN_V4_SET_BRIGHTNESS, 0, 0x01, 0xFF]);
        assert_eq!(sent[1..], fresh_sent);
    }
}
