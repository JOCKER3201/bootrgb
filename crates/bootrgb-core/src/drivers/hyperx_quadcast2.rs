// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HyperX QuadCast 2 S microphone over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/HyperXMicrophoneV2Controller`
//! (Morgan Guimard, Logan Phillips; GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU`: vendor 0x03F0, product 0x02B5,
//! interface 1, usage page 0xFF13, usage 0xFF00. The node is opened and
//! nothing is sent (OpenRGB does the same).
//!
//! # Protocol
//!
//! 64-byte output reports, report id 0x44, each answered by a 64-byte input
//! report that echoes the command bytes at offsets 14 and 15.
//!
//! 1. Direct-mode header: `44 01 06 00 ...`.
//! 2. Six colour packets `44 02 <n> 00 <r g b> x 20`, `n` = 0..5, 20 LEDs
//!    per packet, 108 LEDs in total (the last packet carries 8).
//!
//! The 108 LEDs are the 12 x 9 matrix of the microphone, front half first
//! then rear half; the colours go out in LED index order, as in OpenRGB.
//! Colours are plain R, G, B.
//!
//! The device only keeps a direct-mode image while it is refreshed (OpenRGB
//! resends it every second); bootrgb sets it once. OpenRGB's "Save to
//! device" sequence (`44 03 01 06`, `44 04 ...`, `42 02 ...`, `40 01 ...`)
//! writes the image to the microphone's memory and is never sent.
//!
//! # Modes
//!
//! OpenRGB has a single "Direct" mode (value 0, per-LED colours, 108
//! colours; its `MODE_FLAG_MANUAL_SAVE` is not ported because bootrgb never
//! saves). [`Device::set_mode`] does what `DeviceUpdateMode` does: send the
//! direct image like [`Device::set_colors`]. There are no hardware effects
//! and no zone modes.
//!
//! Differences from OpenRGB: a missing answer aborts [`Device::set_colors`]
//! with an error instead of waiting 2 s for each of the remaining packets,
//! and a wrong echo is reported after the sequence has been sent. Stale
//! input reports are flushed before the header (OpenRGB flushes after
//! repeated errors).

use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x03F0;
const PRODUCT_ID: u16 = 0x02B5;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF13;
const USAGE: u16 = 0xFF00;

const NAME: &str = "HyperX QuadCast 2 S";

const PACKET_SIZE: usize = 64;
const REPORT_ID: u8 = 0x44;
const LEDS_PER_PACKET: usize = 20;
const TOTAL_LEDS: usize = 108;
const COLOR_PACKETS: usize = 6;

const RESPONSE_TIMEOUT: Duration = Duration::from_millis(2000);
const FLUSH_TIMEOUT: Duration = Duration::from_millis(10);
const COMMAND_DIRECT_HEADER: u8 = 0x01;
const COMMAND_DIRECT_COLORS: u8 = 0x02;

/// The report I/O the driver needs, so the sequence can be tested.
trait Link {
    fn write(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()>;
    /// Reads one input report; 0 means nothing arrived in time.
    fn read(&mut self, buffer: &mut [u8; PACKET_SIZE], timeout: Duration) -> io::Result<usize>;
}

impl Link for HidDevice {
    fn write(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
        HidDevice::write(self, packet).map(|_| ())
    }

    fn read(&mut self, buffer: &mut [u8; PACKET_SIZE], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// The direct-mode header packet.
fn header_packet() -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = COMMAND_DIRECT_HEADER;
    packet[2] = 0x06;
    packet
}

/// Colour packet number `index` (OpenRGB `SendColorPackets`).
fn color_packet(colors: &[Rgb], index: usize, command: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = command;
    packet[2] = index as u8;

    let first = index * LEDS_PER_PACKET;
    let last = (first + LEDS_PER_PACKET).min(TOTAL_LEDS);

    for (slot, led) in (first..last).enumerate() {
        let color = colors.get(led).copied().unwrap_or(Rgb::BLACK);
        packet[4 + 3 * slot] = color.r;
        packet[5 + 3 * slot] = color.g;
        packet[6 + 3 * slot] = color.b;
    }

    packet
}

/// OpenRGB `WaitForResponse`: the answer echoes bytes 0 and 1 of the
/// request at offsets 14 and 15.
fn exchange(link: &mut dyn Link, packet: &[u8; PACKET_SIZE]) -> Result<(), Error> {
    link.write(packet)
        .map_err(|err| Error::io("writing a report to the microphone", err))?;

    let mut response = [0u8; PACKET_SIZE];
    let read = link
        .read(&mut response, RESPONSE_TIMEOUT)
        .map_err(|err| Error::io("reading the microphone's answer", err))?;

    if read == 0 {
        return Err(Error::protocol(
            "no answer from the microphone (is another program controlling it?)",
        ));
    }

    if response[14] != packet[0] || response[15] != packet[1] {
        return Err(Error::protocol(format!(
            "unexpected answer: expected the echo [{:#04x} {:#04x}], got [{:#04x} {:#04x}]",
            packet[0], packet[1], response[14], response[15]
        )));
    }

    Ok(())
}

/// Discards pending input reports.
fn flush(link: &mut dyn Link) {
    let mut discard = [0u8; PACKET_SIZE];

    while matches!(link.read(&mut discard, FLUSH_TIMEOUT), Ok(read) if read > 0) {}
}

/// OpenRGB `SendDirect`. All packets are sent while the answers are
/// valid; the first answer problem is returned after the sequence, except
/// for a missing answer, which stops it.
fn send_direct(link: &mut dyn Link, colors: &[Rgb]) -> Result<(), Error> {
    flush(link);
    exchange(link, &header_packet())?;

    let mut first_error: Option<Error> = None;

    for index in 0..COLOR_PACKETS {
        let packet = color_packet(colors, index, COMMAND_DIRECT_COLORS);

        if let Err(err) = exchange(link, &packet) {
            if matches!(&err, Error::Protocol(text) if text.starts_with("no answer")) {
                return Err(err);
            }

            first_error.get_or_insert(err);
        }
    }

    first_error.map_or(Ok(()), Err)
}

fn matches(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyperxQuadcast2)]
}

struct HyperxQuadcast2;

impl Driver for HyperxQuadcast2 {
    fn name(&self) -> &'static str {
        "hyperx_quadcast2"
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

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let mut info = build_info(&node, self.name());

            // Two microphones without serial numbers differ by port
            let same = devices
                .iter()
                .filter(|device| device.info().id == info.id)
                .count();

            if same > 0 {
                info.id = format!("{}#{}", info.id, same + 1);
            }

            devices.push(Box::new(Microphone { info, link: io }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, driver: &str) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: "HyperX".to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: driver.to_string(),
        zones: vec![ZoneInfo::fixed("Microphone", TOTAL_LEDS)],
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME || controller.vendor != "HyperX" {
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

struct Microphone<L: Link> {
    info: DeviceInfo,
    link: L,
}

impl<L: Link + Send> Device for Microphone<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != TOTAL_LEDS {
            return Err(Error::protocol(format!(
                "{NAME} takes {TOTAL_LEDS} colours, got {}",
                colors.len()
            )));
        }

        send_direct(&mut self.link, colors)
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
            // OpenRGB `DeviceUpdateMode` is `DeviceUpdateLEDs`
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

/// OpenRGB's constructor list: "Direct" only, with `colors_min` and
/// `colors_max` set to the LED count.
fn mode_list() -> Vec<ModeInfo> {
    let mut direct = ModeInfo::new("Direct", 0).with_per_led_colors();
    direct.colors_min = TOTAL_LEDS;
    direct.colors_max = TOTAL_LEDS;
    vec![direct]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::collections::VecDeque;
    use std::path::PathBuf;

    enum Answer {
        Echo,
        Raw([u8; 2]),
    }

    #[derive(Default)]
    struct Fake {
        written: Vec<[u8; PACKET_SIZE]>,
        /// Answers for the next writes; the request is echoed after them.
        answers: VecDeque<Answer>,
        pending: Option<[u8; 2]>,
        silent: bool,
        stale: usize,
    }

    impl Link for Fake {
        fn write(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
            self.written.push(*packet);
            self.pending = if self.silent {
                None
            } else {
                match self.answers.pop_front() {
                    Some(Answer::Raw(echo)) => Some(echo),
                    Some(Answer::Echo) | None => Some([packet[0], packet[1]]),
                }
            };
            Ok(())
        }

        fn read(
            &mut self,
            buffer: &mut [u8; PACKET_SIZE],
            _timeout: Duration,
        ) -> io::Result<usize> {
            if self.stale > 0 {
                self.stale -= 1;
                return Ok(PACKET_SIZE);
            }

            match self.pending.take() {
                Some(echo) => {
                    buffer[14] = echo[0];
                    buffer[15] = echo[1];
                    Ok(PACKET_SIZE)
                }
                None => Ok(0),
            }
        }
    }

    fn node(interface: Option<u8>, usages: Vec<HidUsage>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "ABC123".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".to_string(),
            usages,
        }
    }

    #[test]
    fn detector_conditions() {
        let usage = HidUsage {
            page: USAGE_PAGE,
            usage: USAGE,
        };
        assert!(matches(&node(Some(1), vec![usage])));
        assert!(!matches(&node(Some(0), vec![usage])));
        assert!(!matches(&node(None, vec![usage])));
        assert!(!matches(&node(
            Some(1),
            vec![HidUsage { page: 1, usage: 6 }]
        )));
    }

    #[test]
    fn header_and_color_packets() {
        let header = header_packet();
        assert_eq!(&header[..4], &[0x44, 0x01, 0x06, 0x00]);
        assert!(header[4..].iter().all(|&byte| byte == 0));

        let colors: Vec<Rgb> = (0..TOTAL_LEDS)
            .map(|i| Rgb::new(i as u8, 100 + i as u8 % 100, 200))
            .collect();
        let first = color_packet(&colors, 0, 0x02);
        assert_eq!(&first[..4], &[0x44, 0x02, 0, 0]);
        assert_eq!(&first[4..7], &[0, 100, 200]);
        assert_eq!(&first[61..64], &[19, 119, 200]);

        let last = color_packet(&colors, 5, 0x02);
        assert_eq!(&last[..3], &[0x44, 0x02, 5]);
        // LED 100 is the first of the last packet, LED 107 the last one
        assert_eq!(&last[4..7], &[100, 100, 200]);
        assert_eq!(&last[25..28], &[107, 107, 200]);
        assert!(last[28..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!((modes[0].colors_min, modes[0].colors_max), (108, 108));
    }

    #[test]
    fn direct_mode_sends_the_direct_image() {
        let colors = vec![Rgb::new(1, 2, 3); TOTAL_LEDS];
        let mut mic = Microphone {
            info: build_info(&node(Some(1), Vec::new()), "hyperx_quadcast2"),
            link: Fake::default(),
        };
        let settings = mode_list()[0].settings(&ModeChoice::new("Direct"));
        mic.set_mode(0, &settings, &colors).unwrap();

        assert_eq!(mic.link.written.len(), 7);
        assert_eq!(mic.link.written[0][1], 0x01);
        assert!(mic.set_mode(1, &settings, &colors).is_err());
    }

    #[test]
    fn sends_header_then_six_packets() {
        let colors = vec![Rgb::new(1, 2, 3); TOTAL_LEDS];
        let mut link = Fake::default();
        send_direct(&mut link, &colors).unwrap();

        assert_eq!(link.written.len(), 7);
        assert_eq!(link.written[0][1], 0x01);

        for (index, packet) in link.written[1..].iter().enumerate() {
            assert_eq!(packet[1], 0x02);
            assert_eq!(packet[2] as usize, index);
        }

        // Nothing of the save sequence
        assert!(link
            .written
            .iter()
            .all(|packet| packet[0] == 0x44 && packet[1] < 0x03));
    }

    #[test]
    fn flushes_stale_reports_first() {
        let colors = vec![Rgb::WHITE; TOTAL_LEDS];
        let mut link = Fake {
            stale: 3,
            ..Fake::default()
        };
        send_direct(&mut link, &colors).unwrap();
        assert_eq!(link.stale, 0);
    }

    #[test]
    fn silent_device_stops_after_the_header() {
        let colors = vec![Rgb::WHITE; TOTAL_LEDS];
        let mut link = Fake {
            silent: true,
            ..Fake::default()
        };

        assert!(send_direct(&mut link, &colors).is_err());
        assert_eq!(link.written.len(), 1);
    }

    #[test]
    fn wrong_echo_is_reported_after_the_sequence() {
        let colors = vec![Rgb::WHITE; TOTAL_LEDS];
        let mut link = Fake::default();
        link.answers.push_back(Answer::Echo);
        link.answers.push_back(Answer::Raw([0x44, 0x09]));

        assert!(send_direct(&mut link, &colors).is_err());
        assert_eq!(link.written.len(), 7);
    }

    #[test]
    fn device_requires_the_full_colour_list() {
        let node = node(Some(1), Vec::new());
        let mut device = Microphone {
            info: build_info(&node, "hyperx_quadcast2"),
            link: Fake::default(),
        };

        assert_eq!(device.info().id, "hid:03f0:02b5:ABC123");
        assert_eq!(device.info().led_count(), 108);
        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(device.set_colors(&[Rgb::WHITE; 108]).is_ok());
    }
}
