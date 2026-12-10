// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Intel Arc A770 Limited Edition lighting (a Cooler Master controller on
//! the card's USB header) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/IntelArcA770LEController`
//! (Adam Honse; GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP`: vendor 0x2516, product 0x01B5,
//! interface 1, usage page 0xFF00. The node is opened and, like OpenRGB's
//! constructor, the firmware version is requested with `00 12 20 ...`
//! (answered by a report whose bytes 8, 10, ... hold a UTF-16LE string).
//! The query is not sent in a dry run. The version only goes into the
//! location text.
//!
//! # Writes
//!
//! OpenRGB's constructor also sends the "enable" command `41 03` and the
//! "apply" command `51 28` once. Here they are sent before the first
//! [`Device::set_colors`] instead of during detection. Every command is
//! one 64-byte output report (report id 0) followed by one read of the
//! answer.
//!
//! The Direct mode sends up to 15 LEDs per packet:
//! `C0 01 <count> 00 [<led id> <r> <g> <b>] x count`. The logo LED (id
//! 0x96) is white only and takes the largest colour channel in its red
//! byte. Nothing is saved to the card.
//!
//! # Modes
//!
//! OpenRGB has a single "Direct" mode (value 0, per-LED colours, and a
//! brightness flag whose range is 0..0 with the value 0, which the card
//! ignores). OpenRGB's `DeviceUpdateMode` sends nothing; here
//! [`Device::set_mode`] sends the colours like [`Device::set_colors`], as
//! the porting rules ask for "Direct". There are no hardware effects and no
//! zone modes.
//!
//! # Layout
//!
//! 91 LEDs: Fan 1 (16), Fan 2 (16), Back (8), Ring (50), Logo (1). The
//! LED ids interleave (fan 1 uses 0x01, 0x04, ..., fan 2 0x31, 0x34, ...,
//! back 0x02, 0x05, ..., ring 0x00, 0x03, ..., 0x93, logo 0x96).

use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x2516;
const PRODUCT_ID: u16 = 0x01B5;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF00;

const NAME: &str = "Intel Arc A770 Limited Edition";

/// Report id 0 plus 64 bytes.
const WRITE_SIZE: usize = 65;
const READ_SIZE: usize = 64;
const ANSWER_TIMEOUT: Duration = Duration::from_millis(500);

const LEDS_PER_PACKET: usize = 15;
const LOGO_LED_ID: u8 = 0x96;

const FAN_1: [u8; 16] = [
    0x01, 0x04, 0x07, 0x0A, 0x0D, 0x10, 0x13, 0x16, 0x19, 0x1C, 0x1F, 0x22, 0x25, 0x28, 0x2B, 0x2E,
];
const FAN_2: [u8; 16] = [
    0x31, 0x34, 0x37, 0x3A, 0x3D, 0x40, 0x43, 0x46, 0x49, 0x4C, 0x4F, 0x52, 0x55, 0x58, 0x5B, 0x5E,
];
const BACK: [u8; 8] = [0x02, 0x05, 0x08, 0x0B, 0x0E, 0x11, 0x14, 0x17];
const RING: [u8; 50] = [
    0x00, 0x03, 0x06, 0x09, 0x0C, 0x0F, 0x12, 0x15, 0x18, 0x1B, 0x1E, 0x21, 0x24, 0x27, 0x2A, 0x2D,
    0x30, 0x33, 0x36, 0x39, 0x3C, 0x3F, 0x42, 0x45, 0x48, 0x4B, 0x4E, 0x51, 0x54, 0x57, 0x5A, 0x5D,
    0x60, 0x63, 0x66, 0x69, 0x6C, 0x6F, 0x72, 0x75, 0x78, 0x7B, 0x7E, 0x81, 0x84, 0x87, 0x8A, 0x8D,
    0x90, 0x93,
];
const LOGO: [u8; 1] = [LOGO_LED_ID];

/// The zones in OpenRGB's order, with the controller's id of each LED.
const ZONES: [(&str, &[u8]); 5] = [
    ("Fan 1", &FAN_1),
    ("Fan 2", &FAN_2),
    ("Back", &BACK),
    ("Ring", &RING),
    ("Logo", &LOGO),
];

/// All LED ids in colour order.
fn led_ids() -> Vec<u8> {
    ZONES
        .iter()
        .flat_map(|(_, ids)| ids.iter().copied())
        .collect()
}

/// The report I/O the driver needs, so the sequence can be tested.
trait Link {
    fn write(&mut self, report: &[u8; WRITE_SIZE]) -> io::Result<()>;
    /// One input report; the number of bytes read, 0 on timeout.
    fn read(&mut self, buffer: &mut [u8; READ_SIZE], timeout: Duration) -> io::Result<usize>;
}

impl Link for HidDevice {
    fn write(&mut self, report: &[u8; WRITE_SIZE]) -> io::Result<()> {
        HidDevice::write(self, report).map(|_| ())
    }

    fn read(&mut self, buffer: &mut [u8; READ_SIZE], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// A command report with two command bytes (OpenRGB's enable, apply and
/// firmware requests).
fn command_report(first: u8, second: u8) -> [u8; WRITE_SIZE] {
    let mut report = [0u8; WRITE_SIZE];
    report[1] = first;
    report[2] = second;
    report
}

/// OpenRGB `SendDirectPacket`: up to 15 LEDs.
fn direct_report(ids: &[u8], colors: &[Rgb]) -> [u8; WRITE_SIZE] {
    let mut report = [0u8; WRITE_SIZE];
    report[1] = 0xC0;
    report[2] = 0x01;
    report[3] = ids.len() as u8;

    for (slot, (&id, color)) in ids.iter().zip(colors).enumerate() {
        let at = 5 + slot * 4;
        report[at] = id;

        if id == LOGO_LED_ID {
            // A white LED on the red channel
            report[at + 1] = color.r.max(color.g).max(color.b);
        } else {
            report[at + 1] = color.r;
            report[at + 2] = color.g;
            report[at + 3] = color.b;
        }
    }

    report
}

/// OpenRGB `GetFirmwareVersionString`: every second byte from offset 8,
/// up to the first zero, at most 8 characters.
fn parse_firmware(answer: &[u8; READ_SIZE]) -> String {
    (0..16)
        .step_by(2)
        .map(|offset| answer[offset + 8])
        .take_while(|&byte| byte != 0)
        .map(char::from)
        .collect()
}

/// Sends one report and reads (and ignores) its answer, like OpenRGB's
/// write/read pairs. A missing answer is not an error there either.
fn command(link: &mut dyn Link, report: &[u8; WRITE_SIZE]) -> io::Result<[u8; READ_SIZE]> {
    link.write(report)?;

    let mut answer = [0u8; READ_SIZE];
    link.read(&mut answer, ANSWER_TIMEOUT)?;
    Ok(answer)
}

/// The one-time "enable" and "apply" commands of OpenRGB's constructor.
fn initialize(link: &mut dyn Link) -> io::Result<()> {
    command(link, &command_report(0x41, 0x03))?;
    command(link, &command_report(0x51, 0x28))?;
    Ok(())
}

/// OpenRGB `DeviceUpdateLEDs`: 15 LEDs per packet.
fn send_colors(link: &mut dyn Link, colors: &[Rgb]) -> io::Result<()> {
    let ids = led_ids();

    for (ids, colors) in ids
        .chunks(LEDS_PER_PACKET)
        .zip(colors.chunks(LEDS_PER_PACKET))
    {
        command(link, &direct_report(ids, colors))?;
    }

    Ok(())
}

fn matches(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage_page(USAGE_PAGE)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(IntelArcA770le)]
}

struct IntelArcA770le;

impl Driver for IntelArcA770le {
    fn name(&self) -> &'static str {
        "intel_arc_a770le"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| matches(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut link = match node.open() {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let firmware = if ctx.dry_run {
                String::new()
            } else {
                match command(&mut link, &command_report(0x12, 0x20)) {
                    Ok(answer) => parse_firmware(&answer),
                    Err(err) => {
                        ctx.log(format!("{path}: firmware query failed: {err}"));
                        String::new()
                    }
                }
            };

            let mut info = build_info(&node, self.name(), &firmware);
            let same = devices
                .iter()
                .filter(|device| device.info().id == info.id)
                .count();

            if same > 0 {
                info.id = format!("{}#{}", info.id, same + 1);
            }

            devices.push(Box::new(ArcCard {
                info,
                link,
                initialized: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, driver: &str, firmware: &str) -> DeviceInfo {
    let location = if firmware.is_empty() {
        node.location()
    } else {
        format!("{}, firmware {firmware}", node.location())
    };

    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: "Cooler Master".to_string(),
        kind: DeviceKind::Gpu,
        location,
        driver: driver.to_string(),
        zones: ZONES
            .iter()
            .map(|(name, ids)| ZoneInfo::fixed(*name, ids.len()))
            .collect(),
    }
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

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct ArcCard<L: Link> {
    info: DeviceInfo,
    link: L,
    /// The enable and apply commands have been sent.
    initialized: bool,
}

impl<L: Link + Send> Device for ArcCard<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                self.info.led_count(),
                colors.len()
            )));
        }

        if !self.initialized {
            initialize(&mut self.link)
                .map_err(|err| Error::io("enabling the lighting of the Arc card", err))?;
            self.initialized = true;
        }

        send_colors(&mut self.link, colors)
            .map_err(|err| Error::io("writing the colours to the Arc card", err))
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
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

/// OpenRGB's constructor list: "Direct" with a brightness range of 0..0.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0)
        .with_brightness(0, 0, 0)
        .with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        written: Vec<[u8; WRITE_SIZE]>,
        answer: Option<[u8; READ_SIZE]>,
    }

    impl Link for Fake {
        fn write(&mut self, report: &[u8; WRITE_SIZE]) -> io::Result<()> {
            self.written.push(*report);
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8; READ_SIZE], _timeout: Duration) -> io::Result<usize> {
            match self.answer {
                Some(answer) => {
                    *buffer = answer;
                    Ok(READ_SIZE)
                }
                None => Ok(0),
            }
        }
    }

    #[test]
    fn layout_has_91_unique_leds() {
        let ids = led_ids();
        assert_eq!(ids.len(), 91);

        let mut sorted = ids.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), 91);

        assert_eq!(ids[0], 0x01);
        assert_eq!(ids[16], 0x31);
        assert_eq!(ids[32], 0x02);
        assert_eq!(ids[40], 0x00);
        assert_eq!(ids[90], 0x96);
    }

    #[test]
    fn command_reports() {
        let enable = command_report(0x41, 0x03);
        assert_eq!(enable.len(), 65);
        assert_eq!(&enable[..4], &[0, 0x41, 0x03, 0]);

        assert_eq!(&command_report(0x51, 0x28)[..3], &[0, 0x51, 0x28]);
        assert_eq!(&command_report(0x12, 0x20)[..3], &[0, 0x12, 0x20]);
    }

    #[test]
    fn direct_report_layout() {
        let ids = [0x01, 0x04];
        let colors = [Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)];
        let report = direct_report(&ids, &colors);

        assert_eq!(&report[..5], &[0, 0xC0, 0x01, 2, 0]);
        assert_eq!(&report[5..9], &[0x01, 10, 20, 30]);
        assert_eq!(&report[9..13], &[0x04, 40, 50, 60]);
        assert!(report[13..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn logo_uses_the_brightest_channel_on_red() {
        let report = direct_report(&[LOGO_LED_ID], &[Rgb::new(10, 200, 30)]);
        assert_eq!(&report[5..9], &[0x96, 200, 0, 0]);
    }

    #[test]
    fn full_packet_fits_the_report() {
        let ids: Vec<u8> = (0..15).collect();
        let colors = vec![Rgb::new(1, 2, 3); 15];
        let report = direct_report(&ids, &colors);

        assert_eq!(report[3], 15);
        assert_eq!(&report[61..65], &[14, 1, 2, 3]);
    }

    #[test]
    fn firmware_string() {
        let mut answer = [0u8; READ_SIZE];

        for (i, byte) in b"1.2.3".iter().enumerate() {
            answer[8 + 2 * i] = *byte;
        }

        assert_eq!(parse_firmware(&answer), "1.2.3");
        assert_eq!(parse_firmware(&[0u8; READ_SIZE]), "");
    }

    #[test]
    fn sends_enable_and_apply_once_then_seven_packets() {
        let info = DeviceInfo {
            id: "hid:2516:01b5:x".into(),
            name: NAME.into(),
            vendor: "Cooler Master".into(),
            kind: DeviceKind::Gpu,
            location: String::new(),
            driver: "intel_arc_a770le".into(),
            zones: ZONES
                .iter()
                .map(|(name, ids)| ZoneInfo::fixed(*name, ids.len()))
                .collect(),
        };
        let mut card = ArcCard {
            info,
            link: Fake::default(),
            initialized: false,
        };
        let colors = vec![Rgb::new(9, 8, 7); 91];

        card.set_colors(&colors).unwrap();
        // enable, apply, then ceil(91 / 15) = 7 packets
        assert_eq!(card.link.written.len(), 2 + 7);
        assert_eq!(card.link.written[0][1], 0x41);
        assert_eq!(card.link.written[1][1], 0x51);
        assert_eq!(card.link.written[8][3], 1);

        card.set_colors(&colors).unwrap();
        assert_eq!(card.link.written.len(), 2 + 7 + 7);

        assert!(card.set_colors(&colors[..5]).is_err());
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert!(modes[0]
            .flags
            .contains(ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS));
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[0].defaults.brightness, 0);
    }

    #[test]
    fn direct_mode_sends_the_colours() {
        let info = DeviceInfo {
            id: "hid:2516:01b5:x".into(),
            name: NAME.into(),
            vendor: "Cooler Master".into(),
            kind: DeviceKind::Gpu,
            location: String::new(),
            driver: "intel_arc_a770le".into(),
            zones: ZONES
                .iter()
                .map(|(name, ids)| ZoneInfo::fixed(*name, ids.len()))
                .collect(),
        };
        let mut card = ArcCard {
            info,
            link: Fake::default(),
            initialized: false,
        };
        let settings = mode_list()[0].settings(&ModeChoice::new("Direct"));
        let colors = vec![Rgb::new(9, 8, 7); 91];

        card.set_mode(0, &settings, &colors).unwrap();
        assert_eq!(card.link.written.len(), 2 + 7);
        assert_eq!(card.link.written[2][1], 0xC0);
        assert!(card.set_mode(1, &settings, &colors).is_err());
    }

    #[test]
    fn detector_conditions() {
        let node = |interface: Option<u8>, page: u16| HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input1".into(),
            usages: vec![HidUsage { page, usage: 1 }],
        };

        assert!(matches(&node(Some(1), 0xFF00)));
        assert!(!matches(&node(Some(0), 0xFF00)));
        assert!(!matches(&node(Some(1), 0x0001)));
    }
}
