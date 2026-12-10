// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NZXT Hue 1 (Smart Device V1, USB 1E71:1714) over hidraw: Hue+ LED strips
//! (10 LEDs each) or Aer RGB fans (8 LEDs each) on its single channel.
//!
//! Ported from OpenRGB release 1.1, `Controllers/NZXTHue1Controller` (Adam
//! Honse, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR("NZXT Smart Device V1", ..., 0x1E71,
//! 0x1714)`: vendor and product id, every hidraw node. To learn how many
//! accessories are attached, OpenRGB's `Initialize()` is repeated exactly:
//!
//! 1. write the 65-byte report `01 5C 00 ...` (initialise),
//! 2. write `01 5D 00 ...` (start reporting),
//! 3. read input reports until one of 21 bytes arrives. OpenRGB loops
//!    forever; here the wait ends after five seconds and the node is
//!    skipped.
//!
//! That report holds the firmware version (bytes 0x0B and 0x0E), the
//! accessory type (byte 0x10 >> 3: 0 strip, otherwise fan) and the accessory
//! count (byte 0x11). The two writes start the device's status reports and
//! change no lighting; they are sent in a dry run too because the LED count
//! cannot be read otherwise.
//!
//! # Colours
//!
//! One zone, `Hue 1 Channel`, resizable between 0 and 40 LEDs, starting at
//! the detected count (accessories x 10 or x 8, at most 40 as the protocol
//! carries 40 colours). `resize_zone` only changes the count bootrgb sends;
//! nothing is written to the device.
//!
//! `set_colors` is OpenRGB's "Direct" mode (`SetLEDs`): fixed mode 0x00 with
//! per-LED colours, in green, red, blue byte order, as two 65-byte reports:
//! `02 4B <mode> <direction bit 4> <colour index << 5 | speed>` followed by
//! up to 20 colours, then `03` followed by the rest. Nothing is saved.
//!
//! One deliberate difference from OpenRGB: its second report copies the
//! colour bytes from the start of the buffer again, so LEDs 20 and up would
//! repeat LEDs 0 to 19; here the second report carries LEDs 20 to 39, which
//! is what the protocol (and liquidctl) defines.

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const NZXT_VID: u16 = 0x1E71;
const NZXT_SMART_DEVICE_V1_PID: u16 = 0x1714;

const NAME: &str = "NZXT Smart Device V1";
const OPENRGB_DESCRIPTION: &str = "NZXT Hue 1 Device";

const PACKET_LEN: usize = 65;
const STATUS_REPORT_LEN: usize = 21;
const READ_ATTEMPTS: usize = 50;
const READ_TIMEOUT: Duration = Duration::from_millis(100);

const ACCESSORY_STRIP: u8 = 0x00;
const LEDS_PER_STRIP: usize = 10;
const LEDS_PER_FAN: usize = 8;
/// A report carries 20 colours, two reports 40.
const MAX_LEDS: usize = 40;
const LEDS_PER_REPORT: usize = 20;

const MODE_FIXED: u8 = 0x00;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NzxtHue1)]
}

// ---------------------------------------------------------------------------
// Protocol
// ---------------------------------------------------------------------------

fn command(code: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = 0x01;
    packet[1] = code;
    packet
}

/// What the 21-byte status report says.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Status {
    firmware: (u8, u8),
    accessory_type: u8,
    accessory_count: u8,
}

impl Status {
    fn parse(report: &[u8]) -> Option<Status> {
        if report.len() < STATUS_REPORT_LEN {
            return None;
        }

        Some(Status {
            firmware: (report[0x0B], report[0x0E]),
            accessory_type: report[0x10] >> 3,
            accessory_count: report[0x11],
        })
    }

    /// OpenRGB: strips have 10 LEDs, everything else 8; clamped to what the
    /// protocol can carry.
    fn led_count(&self) -> usize {
        let per_accessory = if self.accessory_type == ACCESSORY_STRIP {
            LEDS_PER_STRIP
        } else {
            LEDS_PER_FAN
        };

        (usize::from(self.accessory_count) * per_accessory).min(MAX_LEDS)
    }

    fn accessory_name(&self) -> &'static str {
        if self.accessory_type == ACCESSORY_STRIP {
            "Hue+ Strip"
        } else {
            "Aer RGB Fan"
        }
    }
}

/// OpenRGB `SendPacket()` for per-LED colours: two reports. Colours go out
/// as G, R, B.
fn colour_reports(
    mode: u8,
    direction: bool,
    color_index: u8,
    speed: u8,
    colors: &[Rgb],
) -> [[u8; PACKET_LEN]; 2] {
    let colors = &colors[..colors.len().min(MAX_LEDS)];
    let mut first = [0u8; PACKET_LEN];
    let mut second = [0u8; PACKET_LEN];

    first[0] = 0x02;
    first[1] = 0x4B;
    first[2] = mode;
    first[3] = if direction { 1 << 4 } else { 0 };
    first[4] = (color_index << 5) | speed;
    second[0] = 0x03;

    for (index, color) in colors.iter().enumerate() {
        let (packet, slot) = if index < LEDS_PER_REPORT {
            (&mut first, 0x05 + index * 3)
        } else {
            (&mut second, 0x01 + (index - LEDS_PER_REPORT) * 3)
        };

        packet[slot] = color.g;
        packet[slot + 1] = color.r;
        packet[slot + 2] = color.b;
    }

    [first, second]
}

// ---------------------------------------------------------------------------
// Driver and device
// ---------------------------------------------------------------------------

struct NzxtHue1;

impl Driver for NzxtHue1 {
    fn name(&self) -> &'static str {
        "nzxt_hue1"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !node.matches(NZXT_VID, NZXT_SMART_DEVICE_V1_PID) {
                continue;
            }

            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let mut hid = match node.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            let status = match initialize(&mut hid) {
                Ok(status) => status,
                Err(err) => {
                    ctx.log(format!("{}: {err}", node.path.display()));
                    continue;
                }
            };

            ctx.log(format!(
                "{}: firmware {}.{}, {} x {}",
                node.path.display(),
                status.firmware.0,
                status.firmware.1,
                status.accessory_count,
                status.accessory_name()
            ));

            let info = DeviceInfo {
                id: node.stable_id(),
                name: NAME.to_string(),
                vendor: "NZXT".to_string(),
                kind: DeviceKind::LedStrip,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::resizable(
                    "Hue 1 Channel",
                    status.led_count(),
                    0,
                    MAX_LEDS,
                )],
            };

            devices.push(Box::new(HueDevice { info, hid }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB `Initialize()`: the two commands, then the first status report.
fn initialize(hid: &mut HidDevice) -> Result<Status, Error> {
    hid.write(&command(0x5C))
        .map_err(|err| Error::io("Hue 1 initialise", err))?;
    hid.write(&command(0x5D))
        .map_err(|err| Error::io("Hue 1 start reporting", err))?;

    for _ in 0..READ_ATTEMPTS {
        let mut report = [0u8; 64];
        let len = hid
            .read_timeout(&mut report, READ_TIMEOUT)
            .map_err(|err| Error::io("Hue 1 status report", err))?;

        if len >= STATUS_REPORT_LEN {
            if let Some(status) = Status::parse(&report[..len]) {
                return Ok(status);
            }
        }
    }

    Err(Error::protocol("no status report"))
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "NZXT" || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && node.matches(NZXT_VID, NZXT_SMART_DEVICE_V1_PID)
    })?;
    let colors = controller.effective_colors();

    let mut config = DeviceConfig::new(node.stable_id(), NAME, colors);
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

struct HueDevice {
    info: DeviceInfo,
    hid: HidDevice,
}

impl Device for HueDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if colors.is_empty() {
            return Ok(());
        }

        for report in colour_reports(MODE_FIXED, false, 0, 0, colors) {
            self.hid
                .write(&report)
                .map_err(|err| Error::io("Hue 1 colour report", err))?;
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get_mut(zone) else {
            return Err(Error::unsupported(format!("{}: no zone {zone}", NAME)));
        };

        match info.resizable {
            Some((min, max)) if (min..=max).contains(&leds) => {
                info.led_count = leds;
                Ok(())
            }
            Some((min, max)) => Err(Error::config(format!(
                "{NAME}: {leds} LEDs is outside {min}..={max}"
            ))),
            None => Err(Error::unsupported(format!(
                "{NAME}: zone {zone} cannot be resized"
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status_report(kind: u8, count: u8) -> Vec<u8> {
        let mut report = vec![0u8; STATUS_REPORT_LEN];
        report[0x0B] = 1;
        report[0x0E] = 7;
        report[0x10] = kind << 3;
        report[0x11] = count;
        report
    }

    #[test]
    fn commands_are_65_bytes() {
        let init = command(0x5C);
        assert_eq!(init.len(), 65);
        assert_eq!(&init[..3], &[0x01, 0x5C, 0x00]);
        assert_eq!(command(0x5D)[1], 0x5D);
    }

    #[test]
    fn status_gives_led_counts() {
        let strips = Status::parse(&status_report(0, 3)).unwrap();
        assert_eq!(strips.firmware, (1, 7));
        assert_eq!(strips.led_count(), 30);
        assert_eq!(strips.accessory_name(), "Hue+ Strip");

        let fans = Status::parse(&status_report(1, 5)).unwrap();
        assert_eq!(fans.led_count(), 40);
        assert_eq!(fans.accessory_name(), "Aer RGB Fan");

        // More than the protocol carries.
        assert_eq!(Status::parse(&status_report(0, 9)).unwrap().led_count(), 40);
        assert_eq!(Status::parse(&status_report(0, 0)).unwrap().led_count(), 0);
        assert_eq!(Status::parse(&[0u8; 20]), None);
    }

    #[test]
    fn colour_reports_use_grb_and_split_after_20_leds() {
        let colors: Vec<Rgb> = (0..30)
            .map(|index| Rgb::new(index as u8, 100 + index as u8, 200))
            .collect();
        let [first, second] = colour_reports(MODE_FIXED, false, 0, 0, &colors);

        assert_eq!(&first[..5], &[0x02, 0x4B, 0x00, 0x00, 0x00]);
        // LED 0: G, R, B
        assert_eq!(&first[5..8], &[100, 0, 200]);
        // LED 19 ends the first report at byte 64
        assert_eq!(&first[62..65], &[119, 19, 200]);

        assert_eq!(second[0], 0x03);
        // LED 20 starts the second report
        assert_eq!(&second[1..4], &[120, 20, 200]);
        assert_eq!(&second[28..31], &[129, 29, 200]);
        assert!(second[31..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn mode_options_are_packed_like_openrgb() {
        let [first, _] = colour_reports(0x03, true, 2, 4, &[Rgb::WHITE]);
        assert_eq!(first[2], 0x03);
        assert_eq!(first[3], 0x10);
        assert_eq!(first[4], (2 << 5) | 4);
    }

    #[test]
    fn at_most_40_colours_are_sent() {
        let colors = vec![Rgb::new(1, 2, 3); 60];
        let [first, second] = colour_reports(MODE_FIXED, false, 0, 0, &colors);
        assert_eq!(&second[58..61], &[2, 1, 3]);
        assert_eq!(first.len(), 65);
        assert_eq!(second.len(), 65);
    }

    #[test]
    fn imports_only_hue1_controllers() {
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: "NZXT".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw4".into(),
            colors: vec![Rgb::WHITE; 10],
            ..OpenRgbController::default()
        };
        assert_eq!(import_with(&controller, &[]), None);

        let other = OpenRgbController {
            description: "NZXT Hue 2 Device".into(),
            ..controller
        };
        assert_eq!(import_with(&other, &[]), None);
    }
}
