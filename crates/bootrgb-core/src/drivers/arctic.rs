// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Arctic 4-channel RGB controller (USB serial bridge, 4 single-colour LED
//! strip channels).
//!
//! Ported from OpenRGB's `ArcticController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the serial framing, the
//! identification handshake and the channel layout.
//!
//! Endpoints need no configuration: ports are found through sysfs, as
//! OpenRGB does, by the USB ids 1A86:7523 of the CH340/CH341 bridge. Those
//! ids are shared by many unrelated serial devices (the Skydimo bridges
//! use them too), so a candidate is only taken for an Arctic controller
//! after its identification answer checks out.
//!
//! Detection (OpenRGB `DetectArcticControllers` and
//! `ArcticController::IsPresent`):
//!
//! 1. Every tty node of a USB device 1A86:7523 is a candidate. Nothing is
//!    sent in a dry run: the candidates are only logged.
//! 2. The port is opened at 250000 baud, 8N2, with an exclusive advisory
//!    lock (a running OpenRGB, or another bootrgb driver that already took
//!    the device, keeps the port and the candidate is skipped). DTR is
//!    raised, as OpenRGB does.
//! 3. One identification frame (command 0x5C) is written, 100 ms later a
//!    15-byte answer is read. It must start with 0x5C and carry the XOR and
//!    the 8-bit sum of its 12 data bytes at offsets 13 and 14.
//!
//!    This frame is the only write detection does, and it is OpenRGB's.
//!
//! [`Device::set_colors`] sends one frame: the 8-byte header
//! `01 02 03 FF 05 FF 02 03`, the command 0x00 and the R, G, B bytes of the
//! four channels, each value capped at 254 (255 is reserved by the
//! protocol). Nothing is stored in the device; there is no save command.
//!
//! Modes: OpenRGB has a single "Direct" mode (per-LED colours) and its
//! `DeviceUpdateMode` does nothing, so [`Device::modes`] lists "Direct" and
//! [`Device::set_mode`] sends the colour frame, like `set_colors`.
//!
//! Deviations from OpenRGB:
//!
//! - OpenRGB 1.1 passes `sizeof(buffer)` of a heap pointer as the length of
//!   the colour frame (`ArcticController::SetChannels`), so the code as
//!   released would only send the first 8 bytes. This driver sends the
//!   whole 21-byte frame, which is evidently what the code means to do.
//! - bootrgb exits after applying the configuration: DTR is not lowered
//!   when the driver is dropped (OpenRGB does), and the line is not left in
//!   hang-up-on-close mode.
//! - OpenRGB repeats the frame every 500 ms because the device needs a
//!   frame at least every second. A one-shot boot run cannot do that; see
//!   the risks reported with the driver.

pub(crate) mod serial;

use std::io;
use std::thread;
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use serial::{SerialPort, UsbSerialPort};

const VENDOR_ID: u16 = 0x1A86;
const PRODUCT_ID: u16 = 0x7523;

const BAUD_RATE: u32 = 250_000;

const COMMAND_SET_RGB: u8 = 0x00;
const COMMAND_IDENTIFY: u8 = 0x5C;

/// Frame header, followed by the command byte and the payload.
const HEADER: [u8; 8] = [0x01, 0x02, 0x03, 0xFF, 0x05, 0xFF, 0x02, 0x03];
const IDENTIFY_PAYLOAD: [u8; 4] = [0x01, 0xFE, 0x01, 0xFE];

const RESPONSE_LEN: usize = 15;
const RESPONSE_DATA_OFFSET: usize = 1;
const RESPONSE_DATA_LEN: usize = 12;
const RESPONSE_XOR_OFFSET: usize = 13;
const RESPONSE_ADD_OFFSET: usize = 14;

/// OpenRGB sleeps 100 ms between the question and the (single) read.
const IDENTIFY_WAIT: Duration = Duration::from_millis(100);
/// How long the rest of a slow answer may take to arrive.
const IDENTIFY_READ_WINDOW: Duration = Duration::from_millis(300);

const CHANNELS: usize = 4;
/// 255 is reserved in the colour frame.
const MAX_LEVEL: u8 = 254;

const NAME: &str = "Arctic RGB Controller";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Arctic)]
}

/// A frame: header, command, payload.
fn command_frame(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(HEADER.len() + 1 + payload.len());
    frame.extend_from_slice(&HEADER);
    frame.push(command);
    frame.extend_from_slice(payload);
    frame
}

/// The colour frame: one R, G, B triple per channel, capped at 254.
fn color_frame(colors: &[Rgb]) -> Vec<u8> {
    let payload: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.r, color.g, color.b])
        .map(|level| level.min(MAX_LEVEL))
        .collect();

    command_frame(COMMAND_SET_RGB, &payload)
}

fn xor_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |sum, byte| sum ^ byte)
}

fn add_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

/// OpenRGB `IsPresent`'s checks on the answer to the identification frame.
fn identify_response_valid(response: &[u8]) -> bool {
    if response.len() != RESPONSE_LEN || response[0] != COMMAND_IDENTIFY {
        return false;
    }

    let data = &response[RESPONSE_DATA_OFFSET..RESPONSE_DATA_OFFSET + RESPONSE_DATA_LEN];

    response[RESPONSE_XOR_OFFSET] == xor_checksum(data)
        && response[RESPONSE_ADD_OFFSET] == add_checksum(data)
}

/// The serial operations the protocol needs, so it can be tested without
/// hardware.
trait Line {
    fn flush_input(&mut self) -> io::Result<()>;
    fn write_all(&mut self, data: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Line for SerialPort {
    fn flush_input(&mut self) -> io::Result<()> {
        SerialPort::flush_input(self)
    }

    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        SerialPort::write_all(self, data)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        SerialPort::read(self, buffer, timeout)
    }
}

/// OpenRGB `IsPresent`: asks the device to identify itself.
fn identify(line: &mut dyn Line, wait: Duration) -> io::Result<bool> {
    line.flush_input()?;
    line.write_all(&command_frame(COMMAND_IDENTIFY, &IDENTIFY_PAYLOAD))?;
    thread::sleep(wait);

    let mut response = [0u8; RESPONSE_LEN];
    let mut length = 0;
    let started = Instant::now();

    while length < RESPONSE_LEN {
        let left = IDENTIFY_READ_WINDOW.saturating_sub(started.elapsed());

        if left.is_zero() {
            break;
        }

        let count = line.read(&mut response[length..], left.min(Duration::from_millis(50)))?;
        length += count;
    }

    Ok(length == RESPONSE_LEN && identify_response_valid(&response))
}

/// `serial:<vid>:<pid>:<USB port path>`: the bridge has no serial number,
/// so the socket it sits in names it.
fn device_id(usb_port: &str) -> String {
    format!("serial:{VENDOR_ID:04x}:{PRODUCT_ID:04x}:{usb_port}")
}

struct Arctic;

impl Arctic {
    fn open(&self, ctx: &mut DetectContext, candidate: &UsbSerialPort) -> Option<ArcticDevice> {
        let mut port = match SerialPort::open(&candidate.path, BAUD_RATE, true) {
            Ok(port) => port,
            Err(err) => {
                ctx.log(format!("cannot open {}: {err}", candidate.path.display()));
                return None;
            }
        };

        if let Err(err) = port.set_dtr(true) {
            ctx.log(format!(
                "{}: cannot raise DTR: {err}",
                candidate.path.display()
            ));
            return None;
        }

        match identify(&mut port, IDENTIFY_WAIT) {
            Ok(true) => {}
            Ok(false) => return None,
            Err(err) => {
                ctx.log(format!("{}: {err}", candidate.path.display()));
                return None;
            }
        }

        ctx.log(format!("{NAME} at {}", candidate.path.display()));

        Some(ArcticDevice {
            info: DeviceInfo {
                id: device_id(&candidate.usb_port),
                name: NAME.to_string(),
                vendor: "Arctic".to_string(),
                kind: DeviceKind::LedStrip,
                location: candidate.path.display().to_string(),
                driver: self.name().to_string(),
                zones: (0..CHANNELS)
                    .map(|channel| ZoneInfo::fixed(format!("LED Strip {channel}"), 1))
                    .collect(),
            },
            line: Box::new(port),
        })
    }
}

impl Driver for Arctic {
    fn name(&self) -> &'static str {
        "arctic"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates = serial::find_usb_serial_ports(VENDOR_ID, PRODUCT_ID);

        if ctx.dry_run {
            for candidate in &candidates {
                ctx.log(format!(
                    "{} has the USB ids of an Arctic bridge; not probed in a dry run",
                    candidate.path.display()
                ));
            }

            return Vec::new();
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for candidate in &candidates {
            // A private key: other drivers probe the same bridge ids and
            // must not lose the port to an Arctic probe that failed
            if !ctx.claim(format!("arctic:{}", candidate.path.display())) {
                continue;
            }

            if let Some(device) = self.open(ctx, candidate) {
                devices.push(Box::new(device));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, serial::usb_port_of)
    }
}

/// Maps an OpenRGB controller to the id `detect()` would give the device.
/// `usb_port_of` resolves a tty name (`ttyUSB0`) to its USB port path.
fn import_with(
    controller: &OpenRgbController,
    usb_port_of: impl Fn(&str) -> Option<String>,
) -> Option<DeviceConfig> {
    if controller.name != NAME || controller.vendor != "Arctic" {
        return None;
    }

    // OpenRGB's location is the bare port name
    let tty_name = controller.location.trim().rsplit('/').next()?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        device_id(&usb_port_of(tty_name)?),
        NAME,
        colors,
    ))
}

struct ArcticDevice {
    info: DeviceInfo,
    line: Box<dyn Line + Send>,
}

impl Device for ArcticDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != CHANNELS {
            return Err(Error::protocol(format!(
                "{NAME} takes {CHANNELS} colours, got {}",
                colors.len()
            )));
        }

        self.line
            .write_all(&color_frame(colors))
            .map_err(|err| Error::io(format!("{NAME}: cannot write the colour frame"), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        arctic_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // OpenRGB's only mode; its DeviceUpdateMode() sends nothing
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

/// `RGBController_Arctic`: "Direct" (value 0, per-LED colours) only.
fn arctic_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    /// A line that records writes and answers reads from a script.
    struct Fake {
        written: Arc<Mutex<Vec<Vec<u8>>>>,
        answer: Vec<u8>,
        chunk: usize,
    }

    impl Fake {
        fn new(answer: Vec<u8>) -> (Fake, Arc<Mutex<Vec<Vec<u8>>>>) {
            let written = Arc::new(Mutex::new(Vec::new()));
            let fake = Fake {
                written: written.clone(),
                answer,
                chunk: usize::MAX,
            };
            (fake, written)
        }
    }

    impl Line for Fake {
        fn flush_input(&mut self) -> io::Result<()> {
            Ok(())
        }

        fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
            self.written.lock().unwrap().push(data.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            let count = self.answer.len().min(buffer.len()).min(self.chunk);
            buffer[..count].copy_from_slice(&self.answer[..count]);
            self.answer.drain(..count);
            Ok(count)
        }
    }

    fn valid_response() -> Vec<u8> {
        let data: Vec<u8> = (1..=12).collect();
        let mut response = vec![COMMAND_IDENTIFY];
        response.extend(&data);
        response.push(xor_checksum(&data));
        response.push(add_checksum(&data));
        response
    }

    #[test]
    fn frames_have_header_command_payload() {
        assert_eq!(
            command_frame(COMMAND_IDENTIFY, &IDENTIFY_PAYLOAD),
            [1, 2, 3, 0xFF, 5, 0xFF, 2, 3, 0x5C, 1, 0xFE, 1, 0xFE]
        );
    }

    #[test]
    fn colour_frame_covers_all_channels_and_caps_at_254() {
        let frame = color_frame(&[
            Rgb::new(255, 254, 0),
            Rgb::new(1, 2, 3),
            Rgb::BLACK,
            Rgb::WHITE,
        ]);

        assert_eq!(frame.len(), 8 + 1 + 12);
        assert_eq!(&frame[..8], &HEADER);
        assert_eq!(frame[8], COMMAND_SET_RGB);
        assert_eq!(&frame[9..], [254, 254, 0, 1, 2, 3, 0, 0, 0, 254, 254, 254]);
    }

    #[test]
    fn checks_the_identification_answer() {
        assert!(identify_response_valid(&valid_response()));

        let mut wrong_command = valid_response();
        wrong_command[0] = 0x5D;
        assert!(!identify_response_valid(&wrong_command));

        let mut wrong_xor = valid_response();
        wrong_xor[13] ^= 1;
        assert!(!identify_response_valid(&wrong_xor));

        let mut wrong_sum = valid_response();
        wrong_sum[14] = wrong_sum[14].wrapping_add(1);
        assert!(!identify_response_valid(&wrong_sum));

        assert!(!identify_response_valid(&valid_response()[..14]));
        assert!(!identify_response_valid(&[]));
    }

    #[test]
    fn identification_sends_one_frame_and_reads_the_answer() {
        let (mut fake, written) = Fake::new(valid_response());
        assert!(identify(&mut fake, Duration::ZERO).unwrap());

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 1);
        assert_eq!(written[0].len(), 13);
        assert_eq!(written[0][8], COMMAND_IDENTIFY);
    }

    #[test]
    fn identification_collects_a_split_answer_and_rejects_silence() {
        let (mut fake, _) = Fake::new(valid_response());
        fake.chunk = 4;
        assert!(identify(&mut fake, Duration::ZERO).unwrap());

        let (mut silent, _) = Fake::new(Vec::new());
        assert!(!identify(&mut silent, Duration::ZERO).unwrap());

        let mut garbage = valid_response();
        garbage[3] ^= 0x40;
        let (mut fake, _) = Fake::new(garbage);
        assert!(!identify(&mut fake, Duration::ZERO).unwrap());
    }

    fn device() -> (ArcticDevice, Arc<Mutex<Vec<Vec<u8>>>>) {
        let (fake, written) = Fake::new(Vec::new());
        let device = ArcticDevice {
            info: DeviceInfo {
                id: device_id("1-2.3"),
                name: NAME.to_string(),
                vendor: "Arctic".to_string(),
                kind: DeviceKind::LedStrip,
                location: "/dev/ttyUSB0".to_string(),
                driver: "arctic".to_string(),
                zones: (0..CHANNELS)
                    .map(|channel| ZoneInfo::fixed(format!("LED Strip {channel}"), 1))
                    .collect(),
            },
            line: Box::new(fake),
        };
        (device, written)
    }

    #[test]
    fn writes_one_frame_per_update() {
        let (mut device, written) = device();
        device.set_colors(&[Rgb::new(10, 20, 30); 4]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 1);
        assert_eq!(written[0].len(), 21);
        assert_eq!(&written[0][9..12], [10, 20, 30]);
        assert_eq!(device.info().led_count(), 4);
    }

    #[test]
    fn has_only_the_direct_mode() {
        let (mut device, written) = device();
        let modes = device.modes();
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, crate::ColorMode::PerLed);

        device
            .set_mode(0, &modes[0].defaults, &[Rgb::new(10, 20, 30); 4])
            .unwrap();
        assert_eq!(
            written.lock().unwrap().as_slice(),
            [color_frame(&[Rgb::new(10, 20, 30); 4])]
        );
        assert!(device
            .set_mode(1, &modes[0].defaults, &[Rgb::BLACK; 4])
            .is_err());
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let (mut device, written) = device();
        assert!(device.set_colors(&[Rgb::BLACK; 3]).is_err());
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn ids_and_import() {
        assert_eq!(device_id("1-2.3"), "serial:1a86:7523:1-2.3");

        let controller = OpenRgbController {
            name: NAME.to_string(),
            vendor: "Arctic".to_string(),
            location: "/dev/ttyUSB3".to_string(),
            colors: vec![Rgb::new(1, 2, 3); 4],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, |tty| {
            (tty == "ttyUSB3").then(|| "1-2.3".to_string())
        })
        .expect("import");

        assert_eq!(config.id, "serial:1a86:7523:1-2.3");
        assert_eq!(config.colors.len(), 4);
        assert!(import_with(&controller, |_| None).is_none());

        let other = OpenRgbController {
            name: "Skydimo SK0L32".to_string(),
            ..controller
        };
        assert!(import_with(&other, |_| Some("1-1".into())).is_none());
    }
}
