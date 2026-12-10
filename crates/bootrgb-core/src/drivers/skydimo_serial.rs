// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Skydimo serial LED devices (monitor, TV and desk backlight strips with a
//! CH340 USB serial bridge).
//!
//! Ported from OpenRGB's `SkydimoSerialController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the model table, the
//! identification handshake and the Adalight-style frame.
//!
//! Endpoints need no configuration: ports are found through sysfs, as OpenRGB
//! does, by the USB ids 1A86:7523 of the bridge.
//!
//! Detection (OpenRGB `DetectSkydimoSerialControllers`):
//!
//! 1. Every tty node of a USB device 1A86:7523 is a candidate. The ids are
//!    shared by many unrelated CH340 devices, so nothing is sent in a dry run:
//!    the candidates are only logged.
//! 2. The port is opened at 115200 8N1 with an exclusive advisory lock (a
//!    running OpenRGB keeps the port and the device is skipped).
//! 3. The six bytes `Moni-A` are written and up to ten reads (100 ms each,
//!    OpenRGB's attempt count; its reads are non-blocking, so a wait is added
//!    here) collect the answer until a CR/LF or 63 bytes. The answer must be
//!    at least six bytes long and begin with `SK` (any case); the first six
//!    bytes, upper-cased, are the model id (`SK0L32`). Everything after a
//!    comma, as upper-case hex, is the device serial (`000000` when absent).
//!    A comma inside the first six bytes rejects the device.
//!
//!    This query is the only write detection does, and it is OpenRGB's.
//!
//! The model id selects the LED layout. Models in the table have a fixed LED
//! count and their LEDs are split into the edges OpenRGB places them on in
//! its matrix map, in wire order. Models without a layout (`SK0410`) and
//! unknown models have one resizable zone `Output 1`, 0 to 300 (`SK0410`) or
//! 0 to 150 LEDs, and start with 0 LEDs: configure a size before colours
//! have any effect.
//!
//! [`Device::set_colors`] sends one frame: the header `41 64 61 00`
//! ("Ada\0"), the 16-bit big-endian index of the last LED (Adalight
//! convention) and three bytes R, G, B per LED. Nothing is stored in the
//! device; there is no save command.
//!
//! Lighting modes: the single "Direct" mode of OpenRGB (value 0, per-LED
//! colours). Its `DeviceUpdateMode()` is empty, so `set_mode` sends the same
//! frame as [`Device::set_colors`]. The device has no hardware effects.
//!
//! Deviations from OpenRGB:
//!
//! - bootrgb exits after applying the configuration, so the device is not
//!   blackened when the driver is dropped (OpenRGB sends black on exit).
//! - OpenRGB repeats the frame every 1.5 s because the SK0L32 turns its
//!   output off without frames. A one-shot boot run cannot do that; see the
//!   risks reported with the driver.
//! - A frame for a zone with 0 LEDs is not sent.

mod tty;

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use tty::{SerialPort, UsbSerialPort};

const VENDOR_ID: u16 = 0x1A86;
const PRODUCT_ID: u16 = 0x7523;
const BAUD_RATE: u32 = 115_200;

const QUERY: &[u8] = b"Moni-A";
const MODEL_ID_LENGTH: usize = 6;
const READ_BUFFER_SIZE: usize = 64;
const MAX_RESPONSE_SIZE: usize = 63;
const QUERY_ATTEMPTS: usize = 10;
const READ_TIMEOUT: Duration = Duration::from_millis(100);
const NO_SERIAL: &str = "000000";

const DEFAULT_MAX_LEDS: usize = 150;
const FRAME_HEADER: [u8; 4] = [0x41, 0x64, 0x61, 0x00];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    /// No fixed layout: a resizable output.
    None,
    /// One straight strip.
    Strip,
    /// Right, top and left edge.
    Perimeter3,
    /// Right, top, left and bottom edge.
    Perimeter4,
    /// Left and right edge.
    Sides2,
}

/// One row of OpenRGB's `skydimo_model_entries`.
struct Entry {
    model: &'static str,
    layout: Layout,
    /// LEDs per edge, in wire order.
    zone_leds: [usize; 4],
    total_leds: usize,
    /// Upper limit of a resizable output; 0 = default.
    max_leds: usize,
}

impl Entry {
    const fn new(
        model: &'static str,
        layout: Layout,
        zone_leds: [usize; 4],
        total_leds: usize,
        max_leds: usize,
    ) -> Entry {
        Entry {
            model,
            layout,
            zone_leds,
            total_leds,
            max_leds,
        }
    }
}

const MODELS: [Entry; 42] = [
    Entry::new("SK0121", Layout::Perimeter3, [13, 25, 13, 0], 51, 0),
    Entry::new("SK0124", Layout::Perimeter3, [14, 26, 14, 0], 54, 0),
    Entry::new("SK0127", Layout::Perimeter3, [17, 31, 17, 0], 65, 0),
    Entry::new("SK0132", Layout::Perimeter3, [20, 37, 20, 0], 77, 0),
    Entry::new("SK0134", Layout::Perimeter3, [15, 41, 15, 0], 71, 0),
    Entry::new("SK0149", Layout::Perimeter3, [19, 69, 19, 0], 107, 0),
    Entry::new("SK0201", Layout::Sides2, [20, 20, 0, 0], 40, 0),
    Entry::new("SK0202", Layout::Sides2, [30, 30, 0, 0], 60, 0),
    Entry::new("SK0204", Layout::Sides2, [25, 25, 0, 0], 50, 0),
    Entry::new("SK0402", Layout::Strip, [72, 0, 0, 0], 72, 0),
    Entry::new("SK0403", Layout::Strip, [96, 0, 0, 0], 96, 0),
    Entry::new("SK0404", Layout::Strip, [144, 0, 0, 0], 144, 0),
    Entry::new("SK0410", Layout::None, [0, 0, 0, 0], 0, 300),
    Entry::new("SK0801", Layout::Strip, [2, 0, 0, 0], 2, 0),
    Entry::new("SK0802", Layout::Strip, [18, 0, 0, 0], 18, 0),
    Entry::new("SK0803", Layout::Strip, [10, 0, 0, 0], 10, 0),
    Entry::new("SK0901", Layout::Strip, [14, 0, 0, 0], 14, 0),
    Entry::new("SK0E01", Layout::Strip, [16, 0, 0, 0], 16, 0),
    Entry::new("SK0F01", Layout::Sides2, [29, 29, 0, 0], 58, 0),
    Entry::new("SK0F02", Layout::Sides2, [25, 25, 0, 0], 50, 0),
    Entry::new("SK0H01", Layout::Strip, [2, 0, 0, 0], 2, 0),
    Entry::new("SK0H02", Layout::Strip, [4, 0, 0, 0], 4, 0),
    Entry::new("SK0K01", Layout::Strip, [120, 0, 0, 0], 120, 0),
    Entry::new("SK0K02", Layout::Strip, [15, 0, 0, 0], 15, 0),
    Entry::new("SK0L21", Layout::Perimeter4, [13, 25, 13, 25], 76, 0),
    Entry::new("SK0L24", Layout::Perimeter4, [14, 26, 14, 26], 80, 0),
    Entry::new("SK0L27", Layout::Perimeter4, [17, 31, 17, 31], 96, 0),
    Entry::new("SK0L32", Layout::Perimeter4, [20, 37, 20, 37], 114, 0),
    Entry::new("SK0L34", Layout::Perimeter4, [15, 41, 15, 41], 112, 0),
    Entry::new("SK0M01", Layout::Strip, [24, 0, 0, 0], 24, 0),
    Entry::new("SK0N01", Layout::Strip, [256, 0, 0, 0], 256, 0),
    Entry::new("SK0N02", Layout::Strip, [1024, 0, 0, 0], 1024, 0),
    Entry::new("SK0N03", Layout::Strip, [253, 0, 0, 0], 253, 0),
    Entry::new("SK0S01", Layout::Strip, [32, 0, 0, 0], 32, 0),
    Entry::new("SKA124", Layout::Perimeter3, [18, 34, 18, 0], 70, 0),
    Entry::new("SKA127", Layout::Perimeter3, [20, 41, 20, 0], 81, 0),
    Entry::new("SKA132", Layout::Perimeter3, [25, 45, 25, 0], 95, 0),
    Entry::new("SKA134", Layout::Perimeter3, [21, 51, 21, 0], 93, 0),
    Entry::new("SKB124", Layout::Perimeter4, [18, 34, 18, 34], 104, 0),
    Entry::new("SKB127", Layout::Perimeter4, [20, 41, 20, 41], 122, 0),
    Entry::new("SKB132", Layout::Perimeter4, [25, 44, 25, 44], 138, 0),
    Entry::new("SKB134", Layout::Perimeter4, [21, 50, 21, 50], 142, 0),
];

fn find_entry(model: &str) -> Option<&'static Entry> {
    MODELS.iter().find(|entry| entry.model == model)
}

/// The output of a model as it is exposed to users.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Output {
    zones: Vec<ZoneInfo>,
    /// `Some((min, max))` for the single resizable zone.
    resizable: Option<(usize, usize)>,
}

/// OpenRGB `ConfigureOutput`, with the edges of the matrix map as zones.
fn output_for(model: &str) -> Output {
    let entry = find_entry(model);
    let max = entry
        .map(|entry| entry.max_leds)
        .filter(|&max| max != 0)
        .unwrap_or(DEFAULT_MAX_LEDS);

    let Some(entry) = entry.filter(|entry| entry.layout != Layout::None) else {
        return Output {
            zones: vec![ZoneInfo::resizable("Output 1", 0, 0, max)],
            resizable: Some((0, max)),
        };
    };

    // Names follow the order OpenRGB places the LEDs on its matrix map.
    let names: &[&str] = match entry.layout {
        Layout::Strip | Layout::None => &["Output 1"],
        Layout::Perimeter3 => &[
            "Right (bottom to top)",
            "Top (right to left)",
            "Left (top to bottom)",
        ],
        Layout::Perimeter4 => &[
            "Right (bottom to top)",
            "Top (right to left)",
            "Left (top to bottom)",
            "Bottom (left to right)",
        ],
        Layout::Sides2 => &["Left (bottom to top)", "Right (top to bottom)"],
    };

    let zones = if entry.layout == Layout::Strip {
        vec![ZoneInfo::fixed(names[0], entry.total_leds)]
    } else {
        names
            .iter()
            .zip(entry.zone_leds)
            .map(|(name, leds)| ZoneInfo::fixed(*name, leds))
            .collect()
    };

    Output {
        zones,
        resizable: None,
    }
}

/// The identity a device announces.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Identity {
    /// `SK0L32`.
    model_id: String,
    /// Upper-case hex, or `000000`.
    serial: String,
}

/// OpenRGB's end-of-answer test: CR or LF last, or CR second to last.
fn response_complete(response: &[u8]) -> bool {
    let Some(&last) = response.last() else {
        return false;
    };
    let previous = response
        .len()
        .checked_sub(2)
        .map_or(0, |index| response[index]);

    last == b'\r' || last == b'\n' || previous == b'\r'
}

/// OpenRGB `QueryInfo`'s parsing of the collected answer.
fn parse_identity(response: &[u8]) -> Option<Identity> {
    let mut end = response.len();

    while end > 0 && matches!(response[end - 1], b'\r' | b'\n') {
        end -= 1;
    }

    let response = &response[..end];

    if response.len() < MODEL_ID_LENGTH
        || !response[0].eq_ignore_ascii_case(&b'S')
        || !response[1].eq_ignore_ascii_case(&b'K')
    {
        return None;
    }

    let model_id: Vec<u8> = response[..MODEL_ID_LENGTH]
        .iter()
        .map(u8::to_ascii_uppercase)
        .collect();
    let mut serial = NO_SERIAL.to_string();

    if let Some(comma) = response.iter().position(|&byte| byte == b',') {
        if comma < MODEL_ID_LENGTH {
            return None;
        }

        if comma + 1 < response.len() {
            serial = response[comma + 1..]
                .iter()
                .map(|byte| format!("{byte:02X}"))
                .collect();
        }
    }

    Some(Identity {
        model_id: String::from_utf8_lossy(&model_id).into_owned(),
        serial,
    })
}

/// The port operations of the handshake and of the frame writes.
trait Port {
    fn flush_input(&mut self) -> std::io::Result<()>;
    fn write_all(&mut self, data: &[u8]) -> std::io::Result<()>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> std::io::Result<usize>;
}

impl Port for SerialPort {
    fn flush_input(&mut self) -> std::io::Result<()> {
        SerialPort::flush_input(self)
    }

    fn write_all(&mut self, data: &[u8]) -> std::io::Result<()> {
        SerialPort::write_all(self, data)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
        SerialPort::read(self, buffer, timeout)
    }
}

/// Sends the identification query and parses the answer. `Ok(None)` means
/// the port answered like something that is not a Skydimo device.
fn identify(port: &mut dyn Port) -> std::io::Result<Option<Identity>> {
    port.flush_input()?;
    port.write_all(QUERY)?;

    let mut response: Vec<u8> = Vec::new();

    for _ in 0..QUERY_ATTEMPTS {
        let mut buffer = [0u8; READ_BUFFER_SIZE];
        let count = port.read(&mut buffer, READ_TIMEOUT)?;
        response.extend_from_slice(&buffer[..count]);

        if response.len() >= MAX_RESPONSE_SIZE || response_complete(&response) {
            break;
        }
    }

    Ok(parse_identity(&response))
}

/// The frame for `colors`: header, last LED index, RGB triplets.
fn frame(colors: &[Rgb]) -> Vec<u8> {
    let last_index = colors.len().saturating_sub(1);
    let mut packet = Vec::with_capacity(FRAME_HEADER.len() + 2 + colors.len() * 3);

    packet.extend_from_slice(&FRAME_HEADER);
    packet.push((last_index >> 8) as u8);
    packet.push(last_index as u8);

    for color in colors {
        packet.extend_from_slice(&[color.r, color.g, color.b]);
    }

    packet
}

/// `serial:<vid>:<pid>:<serial or USB port path>`: the device's own serial
/// when it announces one, else the socket it sits in.
fn device_id(serial: &str, usb_port: &str) -> String {
    let suffix = if serial == NO_SERIAL || serial.is_empty() {
        usb_port
    } else {
        serial
    };

    format!("serial:{VENDOR_ID:04x}:{PRODUCT_ID:04x}:{suffix}")
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SkydimoSerial)]
}

struct SkydimoSerial;

impl SkydimoSerial {
    fn open(
        &self,
        ctx: &mut DetectContext,
        candidate: &UsbSerialPort,
    ) -> Option<SkydimoDevice<SerialPort>> {
        let mut port = match SerialPort::open(&candidate.path, BAUD_RATE) {
            Ok(port) => port,
            Err(err) => {
                ctx.log(format!("cannot open {}: {err}", candidate.path.display()));
                return None;
            }
        };

        let identity = match identify(&mut port) {
            Ok(Some(identity)) => identity,
            Ok(None) => return None,
            Err(err) => {
                ctx.log(format!("{}: {err}", candidate.path.display()));
                return None;
            }
        };

        let output = output_for(&identity.model_id);
        let name = format!("Skydimo {}", identity.model_id);

        ctx.log(format!("{name} at {}", candidate.path.display()));

        Some(SkydimoDevice {
            info: DeviceInfo {
                id: device_id(&identity.serial, &candidate.usb_port),
                name,
                vendor: "Skydimo".to_string(),
                kind: DeviceKind::LedStrip,
                location: format!("Serial: {}", candidate.path.display()),
                driver: self.name().to_string(),
                zones: output.zones,
            },
            resizable: output.resizable,
            port,
        })
    }
}

impl Driver for SkydimoSerial {
    fn name(&self) -> &'static str {
        "skydimo_serial"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates = tty::find_usb_serial_ports(VENDOR_ID, PRODUCT_ID);

        if ctx.dry_run {
            for candidate in &candidates {
                ctx.log(format!(
                    "{} has the USB ids of a Skydimo bridge; not probed in a dry run",
                    candidate.path.display()
                ));
            }

            return Vec::new();
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for candidate in &candidates {
            if !ctx.claim(candidate.path.display().to_string()) {
                continue;
            }

            if let Some(device) = self.open(ctx, candidate) {
                devices.push(Box::new(device));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, tty::usb_port_of)
    }
}

/// Maps an OpenRGB controller to the id `detect()` would give the device.
/// `usb_port_of` resolves a tty name (`ttyUSB0`) to its USB port path.
fn import_with(
    controller: &OpenRgbController,
    usb_port_of: impl Fn(&str) -> Option<String>,
) -> Option<DeviceConfig> {
    let model_id = controller.name.strip_prefix("Skydimo ")?;

    if controller.vendor != "Skydimo" || !model_id.starts_with("SK") {
        return None;
    }

    let tty_path = controller.location.strip_prefix("Serial: ")?.trim();
    let tty_name = tty_path.rsplit('/').next()?;
    let serial = controller.serial.trim();

    let id = if serial.is_empty() || serial == NO_SERIAL {
        device_id(NO_SERIAL, &usb_port_of(tty_name)?)
    } else {
        device_id(serial, "")
    };

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let mut config = DeviceConfig::new(id, controller.name.clone(), colors);

    if output_for(model_id).resizable.is_some() {
        config.zone_sizes = controller.zone_sizes();
    }

    Some(config)
}

/// `direct_mode.value` of OpenRGB's `RGBController_SkydimoSerial`.
const MODE_DIRECT: u32 = 0;

/// The mode list of OpenRGB's `RGBController_SkydimoSerial` constructor.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

/// A detected Skydimo device.
struct SkydimoDevice<P: Port> {
    info: DeviceInfo,
    /// `Some((min, max))` while the single output can be resized.
    resizable: Option<(usize, usize)>,
    port: P,
}

impl<P: Port + Send> Device for SkydimoDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        if colors.is_empty() {
            return Ok(());
        }

        self.port
            .write_all(&frame(colors))
            .map_err(|err| Error::io(format!("writing a frame to {}", self.info.name), err))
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
        if index >= mode_list().len() {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        }

        // Direct: DeviceUpdateMode() is empty; the frame is the update
        self.set_colors(colors)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some((min, max)) = self.resizable.filter(|_| zone == 0) else {
            return Err(Error::unsupported(format!(
                "{}: zone {zone} cannot be resized",
                self.info.name
            )));
        };

        if !(min..=max).contains(&leds) {
            return Err(Error::unsupported(format!(
                "{}: {leds} LEDs is outside the valid range {min}-{max}",
                self.info.name
            )));
        }

        self.info.zones[0].led_count = leds;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};
    use crate::openrgb;
    use std::collections::{HashSet, VecDeque};
    use std::io;

    /// A scripted port: answers to successive reads, records the writes.
    #[derive(Default)]
    struct Fake {
        answers: VecDeque<io::Result<Vec<u8>>>,
        writes: Vec<Vec<u8>>,
        flushed: bool,
        reads: usize,
    }

    impl Port for Fake {
        fn flush_input(&mut self) -> io::Result<()> {
            self.flushed = true;
            Ok(())
        }

        fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            self.reads += 1;

            match self.answers.pop_front() {
                Some(Ok(bytes)) => {
                    buffer[..bytes.len()].copy_from_slice(&bytes);
                    Ok(bytes.len())
                }
                Some(Err(err)) => Err(err),
                None => Ok(0),
            }
        }
    }

    fn fake_answering(parts: &[&[u8]]) -> Fake {
        Fake {
            answers: parts.iter().map(|part| Ok(part.to_vec())).collect(),
            ..Fake::default()
        }
    }

    #[test]
    fn model_table_is_consistent() {
        assert_eq!(MODELS.len(), 42);

        let names: HashSet<&str> = MODELS.iter().map(|entry| entry.model).collect();
        assert_eq!(names.len(), MODELS.len());

        for entry in &MODELS {
            assert_eq!(entry.model.len(), MODEL_ID_LENGTH);
            assert!(entry.model.starts_with("SK"));

            match entry.layout {
                Layout::None => assert_eq!(entry.total_leds, 0),
                Layout::Strip => {
                    assert_eq!(entry.zone_leds[0], entry.total_leds);
                    assert_eq!(entry.zone_leds[1..], [0, 0, 0]);
                }
                _ => assert_eq!(
                    entry.zone_leds.iter().sum::<usize>(),
                    entry.total_leds,
                    "{}",
                    entry.model
                ),
            }

            // Every layout fills exactly its LED count
            let output = output_for(entry.model);
            let leds: usize = output.zones.iter().map(|zone| zone.led_count).sum();
            assert_eq!(leds, entry.total_leds, "{}", entry.model);
        }

        assert_eq!(find_entry("SK0410").unwrap().max_leds, 300);
        assert_eq!(find_entry("SK0N02").unwrap().total_leds, 1024);
    }

    #[test]
    fn outputs() {
        let sk0l32 = output_for("SK0L32");
        assert_eq!(sk0l32.resizable, None);
        assert_eq!(
            sk0l32
                .zones
                .iter()
                .map(|zone| zone.led_count)
                .collect::<Vec<_>>(),
            [20, 37, 20, 37]
        );

        let sk0121 = output_for("SK0121");
        assert_eq!(sk0121.zones.len(), 3);
        assert_eq!(sk0121.zones[1].name, "Top (right to left)");

        let sides = output_for("SK0F01");
        assert_eq!(sides.zones.len(), 2);
        assert_eq!(sides.zones[1].led_count, 29);

        let strip = output_for("SK0402");
        assert_eq!(strip.zones, vec![ZoneInfo::fixed("Output 1", 72)]);

        // No layout: resizable up to the entry's maximum
        let free = output_for("SK0410");
        assert_eq!(free.resizable, Some((0, 300)));
        assert_eq!(free.zones, vec![ZoneInfo::resizable("Output 1", 0, 0, 300)]);

        // Unknown models too, with the default maximum
        let unknown = output_for("SKZZZZ");
        assert_eq!(unknown.resizable, Some((0, 150)));
    }

    #[test]
    fn answers_complete_on_line_ends() {
        assert!(!response_complete(b""));
        assert!(!response_complete(b"SK0L32"));
        assert!(response_complete(b"SK0L32\n"));
        assert!(response_complete(b"SK0L32\r"));
        assert!(response_complete(b"SK0L32\r\n"));
        // CR as second to last byte
        assert!(response_complete(b"SK0L32\rx"));
        assert!(!response_complete(b"x"));
    }

    #[test]
    fn parses_identities() {
        assert_eq!(
            parse_identity(b"SK0L32\r\n"),
            Some(Identity {
                model_id: "SK0L32".into(),
                serial: "000000".into()
            })
        );
        // Case is normalised, the serial is the hex of the bytes after the
        // comma
        assert_eq!(
            parse_identity(b"sk0l32,\x01\xAB\xff\n"),
            Some(Identity {
                model_id: "SK0L32".into(),
                serial: "01ABFF".into()
            })
        );
        // A trailing comma has no serial
        assert_eq!(parse_identity(b"SK0402,\r\n").unwrap().serial, "000000");
        // Longer model strings are cut at six bytes
        assert_eq!(parse_identity(b"SKB134X").unwrap().model_id, "SKB134");

        assert_eq!(parse_identity(b""), None);
        assert_eq!(parse_identity(b"SK0L3"), None);
        assert_eq!(parse_identity(b"OK0L32"), None);
        assert_eq!(
            parse_identity(b"SK0L32\r\n\r\n").unwrap().model_id,
            "SK0L32"
        );
        assert_eq!(parse_identity(b"SK,0L32"), None);
        assert_eq!(parse_identity(b"\r\n"), None);
    }

    #[test]
    fn handshake_sends_the_query_and_reads_until_the_line_end() {
        let mut fake = fake_answering(&[b"", b"SK0L", b"32,\x12\x34\r\n", b"never read"]);
        let identity = identify(&mut fake).unwrap().expect("identity");

        assert!(fake.flushed);
        assert_eq!(fake.writes, vec![b"Moni-A".to_vec()]);
        assert_eq!(fake.reads, 3);
        assert_eq!(identity.model_id, "SK0L32");
        assert_eq!(identity.serial, "1234");
    }

    #[test]
    fn handshake_gives_up_after_ten_silent_reads() {
        let mut fake = Fake::default();
        assert_eq!(identify(&mut fake).unwrap(), None);
        assert_eq!(fake.reads, QUERY_ATTEMPTS);
    }

    #[test]
    fn handshake_stops_at_63_bytes_and_propagates_errors() {
        let long = [b'X'; 64];
        let mut fake = fake_answering(&[&long]);
        assert_eq!(identify(&mut fake).unwrap(), None);
        assert_eq!(fake.reads, 1);

        let mut broken = Fake::default();
        broken
            .answers
            .push_back(Err(io::Error::other("device vanished")));
        assert!(identify(&mut broken).is_err());
    }

    #[test]
    fn frames_use_the_adalight_index_convention() {
        assert_eq!(
            frame(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
            [0x41, 0x64, 0x61, 0x00, 0x00, 0x01, 1, 2, 3, 4, 5, 6]
        );
        assert_eq!(
            frame(&[Rgb::new(9, 8, 7)]),
            [0x41, 0x64, 0x61, 0x00, 0x00, 0x00, 9, 8, 7]
        );

        let big = frame(&vec![Rgb::BLACK; 1024]);
        assert_eq!(big.len(), 6 + 1024 * 3);
        assert_eq!(&big[4..6], [0x03, 0xFF]);
    }

    fn device(model: &str) -> SkydimoDevice<Fake> {
        let output = output_for(model);

        SkydimoDevice {
            info: DeviceInfo {
                id: device_id("000000", "1-2.3"),
                name: format!("Skydimo {model}"),
                vendor: "Skydimo".into(),
                kind: DeviceKind::LedStrip,
                location: "Serial: /dev/ttyUSB0".into(),
                driver: "skydimo_serial".into(),
                zones: output.zones,
            },
            resizable: output.resizable,
            port: Fake::default(),
        }
    }

    #[test]
    fn direct_is_the_only_mode() {
        let mut dev = device("SK0801");
        let modes = dev.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, crate::ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        // The same frame set_colors writes
        let settings = modes[0].settings(&Default::default());
        dev.set_mode(0, &settings, &[Rgb::new(10, 20, 30), Rgb::WHITE])
            .unwrap();
        assert_eq!(
            dev.port.writes,
            vec![vec![
                0x41, 0x64, 0x61, 0x00, 0, 1, 10, 20, 30, 255, 255, 255
            ]]
        );
        assert!(dev.set_mode(1, &settings, &[Rgb::WHITE; 2]).is_err());
        assert_eq!(dev.port.writes.len(), 1);
    }

    #[test]
    fn writes_one_frame_per_update() {
        let mut dev = device("SK0801");
        dev.set_colors(&[Rgb::new(10, 20, 30), Rgb::WHITE]).unwrap();
        assert_eq!(
            dev.port.writes,
            vec![vec![
                0x41, 0x64, 0x61, 0x00, 0, 1, 10, 20, 30, 255, 255, 255
            ]]
        );

        // Wrong colour count
        assert!(dev.set_colors(&[Rgb::WHITE]).is_err());
        assert_eq!(dev.port.writes.len(), 1);
    }

    #[test]
    fn resizing_follows_the_model_limits() {
        let mut fixed = device("SK0801");
        assert!(fixed.resize_zone(0, 3).is_err());

        let mut free = device("SK0410");
        assert_eq!(free.info.led_count(), 0);

        // Nothing is sent for an empty output
        free.set_colors(&[]).unwrap();
        assert!(free.port.writes.is_empty());

        free.resize_zone(0, 300).unwrap();
        assert_eq!(free.info.led_count(), 300);
        assert!(free.resize_zone(0, 301).is_err());
        assert!(free.resize_zone(1, 5).is_err());
        assert_eq!(free.info.led_count(), 300);

        free.set_colors(&vec![Rgb::new(1, 1, 1); 300]).unwrap();
        assert_eq!(free.port.writes[0].len(), 6 + 900);
        assert_eq!(&free.port.writes[0][4..6], [0x01, 0x2B]);
    }

    #[test]
    fn device_ids_prefer_the_serial() {
        assert_eq!(device_id("0123ABCD", "1-2.3"), "serial:1a86:7523:0123ABCD");
        assert_eq!(device_id("000000", "1-2.3"), "serial:1a86:7523:1-2.3");
        assert_eq!(device_id("", "1-4"), "serial:1a86:7523:1-4");
    }

    fn profile(name: &str, serial: &str, size: usize) -> OpenRgbController {
        let text = format!(
            r#"{{"controllers": [{{"name": "{name}", "vendor": "Skydimo", "serial": "{serial}",
            "location": "Serial: /dev/ttyUSB3", "active_mode": 0,
            "modes": [{{"name": "Direct"}}],
            "zones": [{{"name": "Output 1", "leds_count": {size}}}],
            "colors": [255, 65280]}}]}}"#
        );
        openrgb::parse_profile(&text).unwrap().remove(0)
    }

    #[test]
    fn imports_with_serial_or_port_path() {
        let by_serial = import_with(&profile("Skydimo SK0402", "AB12", 0), |_| None).unwrap();
        assert_eq!(by_serial.id, "serial:1a86:7523:AB12");
        assert_eq!(by_serial.name, "Skydimo SK0402");
        assert_eq!(
            by_serial.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
        // Fixed layout: no sizes
        assert!(by_serial.zone_sizes.is_empty());

        let by_port = import_with(&profile("Skydimo SK0410", "000000", 12), |tty| {
            assert_eq!(tty, "ttyUSB3");
            Some("1-6".to_string())
        })
        .unwrap();
        assert_eq!(by_port.id, "serial:1a86:7523:1-6");
        assert_eq!(by_port.zone_sizes, vec![12]);

        // The port cannot be resolved
        assert!(import_with(&profile("Skydimo SK0410", "000000", 12), |_| None).is_none());
        assert!(import_with(&profile("Corsair Strip", "AB12", 0), |_| None).is_none());
    }
}
