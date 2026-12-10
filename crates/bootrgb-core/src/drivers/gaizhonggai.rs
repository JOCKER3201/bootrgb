// SPDX-License-Identifier: GPL-2.0-or-later
//
//! GaiZhongGai open-hardware keyboards, key pads, a dial, a "Cololight"
//! style light board and WS2812 RGB hubs (USB vendor id 0x3061).
//!
//! Ported from OpenRGB 1.1 `Controllers/GaiZongGaiKeyboardController`
//! (An Yang, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `GaiZhongGaiControllerDetect.cpp`, `GaiZhongGaiController.cpp` and the
//! zone/LED layouts of `RGBController_GaiZhongGai.cpp`.
//!
//! # Matching
//!
//! Nine `REGISTER_HID_DETECTOR_I(..., 0x3061, <pid>, 3)` entries: USB
//! interface 3 of the products below, any usage.
//!
//! | PID | Product | Kind |
//! |---|---|---|
//! | 0x4700 | GaiZhongGai 68+4 PRO | keyboard, 68 keys |
//! | 0x4701 | GaiZhongGai 42 PRO | keyboard, 42 keys |
//! | 0x4770 | GaiZhongGai 17+4+Touch PRO | key pad, 20 LEDs |
//! | 0x4771 | GaiZhongGai 17 PRO | key pad, 17 LEDs |
//! | 0x4772 | GaiZhongGai 20 PRO | key pad, 20 LEDs |
//! | 0x4710 | GaiZhongGai LightBoard | modular light board |
//! | 0x4711 | GaiZhongGai RGB HUB Green | 4 resizable WS2812 channels |
//! | 0x4712 | GaiZhongGai RGB HUB Blue | 8 resizable WS2812 channels |
//! | 0x4720 | GaiZhongGai Dial | 4 LEDs |
//!
//! # Protocol
//!
//! Output reports of 65 bytes (report id 0, payload at offset 1), colours in
//! G, R, B order:
//!
//! - 68 key keyboard: commands 0x10, 0x11, 0x12 carry 21 LEDs each, 0x13
//!   the last 5, 2 ms apart; 42 key keyboard: 0x10 and 0x11 (21 LEDs each).
//! - Pads and the dial: one 0x10 packet, with the LEDs of the lower part of
//!   the keyboard layout skipped (OpenRGB addresses all of them; only the
//!   LEDs the firmware is sent are exposed here: 20, 17 and 4).
//! - Light board and hubs: packet `i` (command byte = `i`) carries 20 LEDs
//!   (60 bytes) of one linear stream, up to 32 packets; the hubs distribute
//!   the stream over their channels in channel order.
//!
//! # Detection
//!
//! The light board reads its 128 byte layout description with three 0x85
//! "read flash" requests, the hubs read their channel lengths with one 0x87
//! request. These requests only read. The light board's LED count comes from
//! the layout tree (hexagon, square and triangle tiles) exactly like
//! OpenRGB walks it; the coordinates OpenRGB computes for its matrix view
//! are not needed and left out. A device that does not answer is skipped.
//! Detection is identical in a dry run.
//!
//! # Modes
//!
//! OpenRGB gives every product one mode, "Direct" (value 0xFFFF, per-LED
//! colours), and its `DeviceUpdateMode()` is empty. `set_mode` therefore
//! sends the colours like `set_colors`. There are no zone modes.
//!
//! # Writing
//!
//! `set_colors` sends the colour packets above and nothing else.
//! `resize_zone` (hubs) sends command 0x86 with the 16 channel lengths and
//! reads them back with 0x87, as OpenRGB's `SetChannelLen` does; the hub
//! firmware reports its lengths again after every start, so it very likely
//! keeps them in its own non-volatile memory. Setting channel 4 of the
//! Green hub to 637 is OpenRGB's magic value for "measure the strips"
//! (command 0x88) and is kept.
//!
//! Differences from OpenRGB, all on the safe side:
//! - the "restore built-in light effect" report (0xFF) OpenRGB sends when it
//!   closes the device is never sent;
//! - the dial's 21-LED packet is padded with black instead of whatever was
//!   on the stack behind OpenRGB's colour buffer;
//! - the firmware version OpenRGB shows (USB release number) is not
//!   available from hidraw and not shown;
//! - the layout walk stops at byte 120 of the description for all nodes
//!   (OpenRGB only checks for equality and could run into the calibration
//!   bytes of a malformed description).

use std::io;
use std::path::Path;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gaizhonggai";
const VENDOR: &str = "Yang";
const VENDOR_ID: u16 = 0x3061;
const INTERFACE: u8 = 3;

/// Output report length including the report id.
const REPORT_LEN: usize = 65;
/// Input report buffer length.
const READ_LEN: usize = 65;
/// How long one answer may take.
const READ_TIMEOUT: Duration = Duration::from_millis(1000);
/// The strip measurement of the Green hub scans the strips first.
const MEASURE_TIMEOUT: Duration = Duration::from_millis(5000);
const PACKET_GAP: Duration = Duration::from_millis(2);
const RESIZE_SETTLE: Duration = Duration::from_millis(50);

/// OpenRGB's value of the "Direct" mode.
const MODE_DIRECT: u32 = 0xFFFF;

const CMD_SET_LENGTHS: u8 = 0x86;
const CMD_GET_LENGTHS: u8 = 0x87;
const CMD_MEASURE: u8 = 0x88;
const CMD_READ_FLASH: u8 = 0x85;

/// OpenRGB's "measure the strips" request: channel 4 of the Green hub set
/// to this length.
const MEASURE_CHANNEL: usize = 3;
const MEASURE_LENGTH: usize = 637;

/// The light board and the hubs send at most 32 packets of 20 LEDs.
const MAX_STREAM_LEDS: usize = 32 * 20;
const FLASH_LEN: usize = 128;
const LAYOUT_END: usize = 120;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    Keyboard68,
    Keyboard42,
    Pad17Touch,
    Pad17,
    Pad20,
    Dial,
    LightBoard,
    HubGreen,
    HubBlue,
}

/// `(product id, model, name)`, in OpenRGB's registration order.
const PRODUCTS: [(u16, Model, &str); 9] = [
    (0x4700, Model::Keyboard68, "GaiZhongGai 68+4 PRO"),
    (0x4701, Model::Keyboard42, "GaiZhongGai 42 PRO"),
    (0x4720, Model::Dial, "GaiZhongGai Dial"),
    (0x4710, Model::LightBoard, "GaiZhongGai LightBoard"),
    (0x4711, Model::HubGreen, "GaiZhongGai RGB HUB Green"),
    (0x4712, Model::HubBlue, "GaiZhongGai RGB HUB Blue"),
    (0x4770, Model::Pad17Touch, "GaiZhongGai 17+4+Touch PRO"),
    (0x4771, Model::Pad17, "GaiZhongGai 17 PRO"),
    (0x4772, Model::Pad20, "GaiZhongGai 20 PRO"),
];

/// OpenRGB's LED name list for the 68 key keyboard, the number pad and the
/// four strip LEDs of the dial (indices as in `led_names_general`).
const GENERAL_LEDS: [&str; 91] = [
    "Left Control",
    "Left Windows",
    "Left Alt",
    "Space",
    "Right Alt",
    "Menu",
    "Right Fn",
    "Left Arrow",
    "Down Arrow",
    "Right Arrow",
    "Left Shift",
    "Z",
    "X",
    "C",
    "V",
    "B",
    "N",
    "M",
    ",",
    ".",
    "/",
    "Right Shift",
    "Up Arrow",
    "Caps Lock",
    "A",
    "S",
    "D",
    "F",
    "G",
    "H",
    "J",
    "K",
    "L",
    ";",
    "'",
    "Enter",
    "Tab",
    "Q",
    "W",
    "E",
    "R",
    "T",
    "Y",
    "U",
    "I",
    "O",
    "P",
    "[",
    "]",
    "\\",
    "Delete",
    "Page Down",
    "Escape",
    "1",
    "2",
    "3",
    "4",
    "5",
    "6",
    "7",
    "8",
    "9",
    "0",
    "-",
    "=",
    "Backspace",
    "Print Screen",
    "Page Up",
    "Number Pad Enter",
    "Number Pad .",
    "Number Pad 0",
    "Number Pad 3",
    "Number Pad 2",
    "Number Pad 1",
    "Number Pad 6",
    "Number Pad 5",
    "Number Pad 4",
    "Number Pad +",
    "Number Pad 9",
    "Number Pad 8",
    "Number Pad 7",
    "Number Pad -",
    "Number Pad *",
    "Number Pad /",
    "Num Lock",
    "RGB Strip 1",
    "RGB Strip 2",
    "RGB Strip 3",
    "RGB Strip 4",
    "RGB Strip 5",
    "RGB Strip 6",
];

/// OpenRGB's `led_names_42key`.
const KEYBOARD_42_LEDS: [&str; 42] = [
    "Right Arrow",
    "Down Arrow",
    "Left Arrow",
    "Right Fn",
    "Space",
    "Left Alt",
    "Left Windows",
    "Left Control",
    "Right Shift",
    "Up Arrow",
    "/",
    "M",
    "N",
    "B",
    "V",
    "C",
    "X",
    "Z",
    "Left Shift",
    "Enter",
    "L",
    "K",
    "J",
    "H",
    "G",
    "F",
    "D",
    "S",
    "A",
    "Caps Lock",
    "Backspace",
    "P",
    "O",
    "I",
    "U",
    "Y",
    "T",
    "R",
    "E",
    "W",
    "Q",
    "Escape",
];

impl Model {
    fn from_product_id(product_id: u16) -> Option<(Model, &'static str)> {
        PRODUCTS
            .iter()
            .find(|(pid, _, _)| *pid == product_id)
            .map(|(_, model, name)| (*model, *name))
    }

    fn kind(self) -> DeviceKind {
        match self {
            Model::Keyboard68
            | Model::Keyboard42
            | Model::Pad17Touch
            | Model::Pad17
            | Model::Pad20 => DeviceKind::Keyboard,
            Model::HubGreen | Model::HubBlue => DeviceKind::LedStrip,
            Model::Dial | Model::LightBoard => DeviceKind::Other,
        }
    }

    /// Number of WS2812 channels; 0 for devices without resizable zones.
    fn channels(self) -> usize {
        match self {
            Model::HubGreen => 4,
            Model::HubBlue => 8,
            _ => 0,
        }
    }

    /// Longest strip of one channel (OpenRGB `leds_max`).
    fn channel_max(self) -> usize {
        match self {
            Model::HubGreen => 637,
            Model::HubBlue => 633,
            _ => 0,
        }
    }

    /// For the fixed layouts: the key names of the exposed LEDs and how many
    /// LEDs OpenRGB's colour buffer has in front of them.
    fn fixed_layout(self) -> Option<(&'static [&'static str], usize)> {
        match self {
            Model::Keyboard68 => Some((&GENERAL_LEDS[0..68], 0)),
            Model::Keyboard42 => Some((&KEYBOARD_42_LEDS, 0)),
            Model::Pad17Touch | Model::Pad20 => Some((&GENERAL_LEDS[68..88], 68)),
            Model::Pad17 => Some((&GENERAL_LEDS[68..85], 68)),
            Model::Dial => Some((&GENERAL_LEDS[85..89], 85)),
            Model::LightBoard | Model::HubGreen | Model::HubBlue => None,
        }
    }
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.vendor_id == VENDOR_ID
        && info.interface_number == Some(INTERFACE)
        && Model::from_product_id(info.product_id).is_some()
}

/// What the report I/O needs, so the packet logic can be tested.
trait Transport: Send {
    /// Writes one output report (`data[0]` is the report id).
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
    /// Reads one input report; `Ok(0)` means nothing arrived in time.
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn pause(&mut self, duration: Duration);
}

struct HidTransport(HidDevice);

impl Transport for HidTransport {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        let written = self.0.write(data)?;

        if written < data.len() {
            return Err(io::Error::new(
                io::ErrorKind::WriteZero,
                format!("short write ({written} of {} bytes)", data.len()),
            ));
        }

        Ok(())
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.0.read_timeout(buffer, timeout)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// One output report with the pause to make after it.
#[derive(Debug, PartialEq, Eq)]
struct Packet {
    data: [u8; REPORT_LEN],
    pause: Duration,
}

/// `length` bytes of `data` from `start`, black where the data ends.
fn window(data: &[u8], start: usize, length: usize) -> Vec<u8> {
    let mut bytes = vec![0u8; length];

    for (index, byte) in bytes.iter_mut().enumerate() {
        if let Some(&value) = data.get(start + index) {
            *byte = value;
        }
    }

    bytes
}

fn packet(command: u8, payload: &[u8], pause: Duration) -> Packet {
    let mut data = [0u8; REPORT_LEN];
    data[1] = command;
    data[2..2 + payload.len()].copy_from_slice(payload);
    Packet { data, pause }
}

/// OpenRGB `SendColors`: `data` holds G, R, B for every LED of OpenRGB's
/// colour buffer (including the LEDs in front of the exposed ones).
fn color_packets(model: Model, data: &[u8]) -> Vec<Packet> {
    match model {
        Model::Keyboard68 => vec![
            packet(0x10, &window(data, 0, 63), PACKET_GAP),
            packet(0x11, &window(data, 21 * 3, 63), PACKET_GAP),
            packet(0x12, &window(data, 42 * 3, 63), PACKET_GAP),
            packet(0x13, &window(data, 63 * 3, 15), Duration::ZERO),
        ],
        Model::Keyboard42 => vec![
            packet(0x10, &window(data, 0, 63), PACKET_GAP),
            packet(0x11, &window(data, 21 * 3, 63), Duration::ZERO),
        ],
        Model::Pad17Touch | Model::Pad20 => {
            vec![packet(0x10, &window(data, 68 * 3, 60), Duration::ZERO)]
        }
        Model::Pad17 => vec![packet(0x10, &window(data, 68 * 3, 51), Duration::ZERO)],
        Model::Dial => vec![packet(0x10, &window(data, 85 * 3, 63), Duration::ZERO)],
        Model::LightBoard | Model::HubGreen | Model::HubBlue => {
            let mut packets = Vec::new();

            for index in 0..32usize {
                if index > data.len() / 60 {
                    break;
                }

                packets.push(packet(
                    index as u8,
                    &window(data, index * 60, 60),
                    Duration::ZERO,
                ));
            }

            packets
        }
    }
}

/// G, R, B bytes of the exposed LEDs, behind `skipped` unexposed black LEDs.
fn grb_stream(colors: &[Rgb], skipped: usize) -> Vec<u8> {
    let mut data = vec![0u8; skipped * 3];

    for color in colors {
        data.extend_from_slice(&[color.g, color.r, color.b]);
    }

    data
}

/// Number of LEDs of a light board layout description (OpenRGB
/// `board_led_xy_self_call` without the coordinates).
fn light_board_led_count(flash: &[u8; FLASH_LEN]) -> usize {
    fn walk(flash: &[u8; FLASH_LEN], offset: &mut usize) -> usize {
        if *offset >= LAYOUT_END {
            return 0;
        }

        let node = flash[*offset];
        let range = match node >> 5 {
            0x01 => 12,
            0x00 => match node >> 3 {
                0x01 => 8,
                0x00 if node >> 2 == 1 => 6,
                _ => 0,
            },
            _ => 0,
        };
        let mut leds = 0;

        for step in 1..range {
            if step & 1 == 1 {
                leds += 1;
            } else if node & (1 << (step / 2 - 1)) != 0 {
                *offset += 1;
                leds += walk(flash, offset);
            }
        }

        leds
    }

    let mut offset = 0;
    walk(flash, &mut offset)
}

/// Channel `index` (big endian) of the 16 byte length table.
fn channel_length(table: &[u8; 16], index: usize) -> usize {
    usize::from(u16::from_be_bytes([table[index * 2], table[index * 2 + 1]]))
}

fn io_error(context: &str, source: io::Error) -> Error {
    Error::io(context.to_string(), source)
}

/// Sends a request that is answered by one input report and returns the
/// answer.
fn request<T: Transport>(
    transport: &mut T,
    packet: &Packet,
    timeout: Duration,
) -> Result<[u8; READ_LEN], Error> {
    transport
        .write(&packet.data)
        .map_err(|err| io_error("GaiZhongGai request", err))?;

    let mut answer = [0u8; READ_LEN];
    let length = transport
        .read(&mut answer, timeout)
        .map_err(|err| io_error("GaiZhongGai answer", err))?;

    if length == 0 {
        return Err(Error::protocol("GaiZhongGai: no answer"));
    }

    Ok(answer)
}

/// The 16 channel lengths (command 0x87).
fn read_lengths<T: Transport>(transport: &mut T) -> Result<[u8; 16], Error> {
    let answer = request(
        transport,
        &packet(CMD_GET_LENGTHS, &[], Duration::ZERO),
        READ_TIMEOUT,
    )?;
    let mut table = [0u8; 16];
    table.copy_from_slice(&answer[2..18]);
    Ok(table)
}

/// The 128 byte layout description of a light board (three 0x85 reads).
fn read_layout<T: Transport>(transport: &mut T) -> Result<[u8; FLASH_LEN], Error> {
    let mut flash = [0u8; FLASH_LEN];

    for (offset, length) in [(0usize, 60usize), (60, 60), (120, 8)] {
        let answer = request(
            transport,
            &packet(
                CMD_READ_FLASH,
                &[offset as u8, length as u8],
                Duration::ZERO,
            ),
            READ_TIMEOUT,
        )?;
        flash[offset..offset + length].copy_from_slice(&answer[3..3 + length]);
    }

    Ok(flash)
}

/// The zones of a device. Keys become one single-LED zone each so that the
/// front ends can show their names.
fn build_zones(model: Model, lengths: &[u8; 16], light_board_leds: usize) -> Vec<ZoneInfo> {
    if let Some((names, _)) = model.fixed_layout() {
        return names.iter().map(|name| ZoneInfo::fixed(*name, 1)).collect();
    }

    match model {
        Model::LightBoard => vec![ZoneInfo::fixed("Light Board", light_board_leds)],
        _ => (0..model.channels())
            .map(|channel| {
                ZoneInfo::resizable(
                    format!("RGB HUB CH{}", channel + 1),
                    channel_length(lengths, channel),
                    0,
                    model.channel_max(),
                )
            })
            .collect(),
    }
}

struct GaiZhongGaiDevice<T: Transport> {
    info: DeviceInfo,
    model: Model,
    transport: T,
    /// The hub's channel length table (OpenRGB `data_flash`).
    lengths: [u8; 16],
}

impl<T: Transport> GaiZhongGaiDevice<T> {
    fn refresh_zones(&mut self) {
        for channel in 0..self.model.channels() {
            if let Some(zone) = self.info.zones.get_mut(channel) {
                zone.led_count = channel_length(&self.lengths, channel);
            }
        }
    }

    fn send_all(&mut self, packets: &[Packet]) -> Result<(), Error> {
        for packet in packets {
            self.transport
                .write(&packet.data)
                .map_err(|err| io_error("GaiZhongGai colour write", err))?;

            if !packet.pause.is_zero() {
                self.transport.pause(packet.pause);
            }
        }

        Ok(())
    }
}

impl<T: Transport> Device for GaiZhongGaiDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let leds = self.info.led_count();
        let mut colors = colors[..colors.len().min(leds)].to_vec();
        colors.resize(leds, Rgb::BLACK);

        let skipped = self.model.fixed_layout().map_or(0, |(_, skipped)| skipped);
        let mut data = grb_stream(&colors, skipped);

        if self.model.fixed_layout().is_none() {
            data.truncate(MAX_STREAM_LEDS * 3);
        }

        let packets = color_packets(self.model, &data);
        self.send_all(&packets)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != 0 {
            return Err(Error::unsupported("no such mode"));
        }

        // OpenRGB's DeviceUpdateMode() is empty: "Direct" is the colours.
        self.set_colors(colors)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let channels = self.model.channels();

        if zone >= channels {
            return Err(Error::unsupported(format!(
                "{}: zones cannot be resized",
                self.info.name
            )));
        }

        if leds > self.model.channel_max() {
            return Err(Error::config(format!(
                "{}: channel {} takes at most {} LEDs",
                self.info.name,
                zone + 1,
                self.model.channel_max()
            )));
        }

        if self.model == Model::HubGreen && zone == MEASURE_CHANNEL && leds == MEASURE_LENGTH {
            let answer = request(
                &mut self.transport,
                &packet(CMD_MEASURE, &[], Duration::ZERO),
                MEASURE_TIMEOUT,
            )?;
            self.lengths.copy_from_slice(&answer[2..18]);
        } else {
            self.lengths[zone * 2] = (leds >> 8) as u8;
            self.lengths[zone * 2 + 1] = leds as u8;

            let mut payload = [0u8; 17];
            payload[1..17].copy_from_slice(&self.lengths);
            self.transport
                .write(&packet(CMD_SET_LENGTHS, &payload, Duration::ZERO).data)
                .map_err(|err| io_error("GaiZhongGai set channel lengths", err))?;
            self.transport.pause(RESIZE_SETTLE);
            self.lengths = read_lengths(&mut self.transport)?;
        }

        self.refresh_zones();
        Ok(())
    }
}

struct GaiZhongGaiDriver;

impl GaiZhongGaiDriver {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let (model, name) = Model::from_product_id(info.product_id)?;

        let hid = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("cannot open {}: {err}", info.path.display()));
                return None;
            }
        };

        match build_device(model, name, id, info.location(), HidTransport(hid)) {
            Ok(device) => Some(Box::new(device)),
            Err(err) => {
                ctx.log(format!("{name} at {}: {err}", info.path.display()));
                None
            }
        }
    }
}

/// Reads what the model needs to know about itself and builds the device.
fn build_device<T: Transport>(
    model: Model,
    name: &str,
    id: String,
    location: String,
    mut transport: T,
) -> Result<GaiZhongGaiDevice<T>, Error> {
    let mut lengths = [0u8; 16];
    let mut light_board_leds = 0;

    match model {
        Model::LightBoard => {
            light_board_leds = light_board_led_count(&read_layout(&mut transport)?);
        }
        Model::HubGreen | Model::HubBlue => lengths = read_lengths(&mut transport)?,
        _ => {}
    }

    let zones = build_zones(model, &lengths, light_board_leds);

    Ok(GaiZhongGaiDevice {
        info: DeviceInfo {
            id,
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            kind: model.kind(),
            location,
            driver: DRIVER_NAME.to_string(),
            zones,
        },
        model,
        transport,
        lengths,
    })
}

impl Driver for GaiZhongGaiDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let base_id = info.stable_id();
            let taken = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            if let Some(device) = self.probe(ctx, info, id) {
                devices.push(device);
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(&Path::new("/sys/class/hidraw").join(node), path.into())?;

        if !is_candidate(&info) {
            return None;
        }

        let (model, name) = Model::from_product_id(info.product_id)?;

        if controller.name != name {
            return None;
        }

        import_colors(model, controller)
            .map(|colors| DeviceConfig::new(info.stable_id(), name, colors))
            .map(|config| DeviceConfig {
                zone_sizes: if model.channels() > 0 {
                    controller.zone_sizes()
                } else {
                    Vec::new()
                },
                ..config
            })
    }
}

/// OpenRGB's per-LED colours restricted to the LEDs bootrgb exposes.
fn import_colors(model: Model, controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let colors = controller.effective_colors();

    match model.fixed_layout() {
        Some((names, skipped)) => colors
            .get(skipped..skipped + names.len())
            .map(<[Rgb]>::to_vec),
        None => (!colors.is_empty()).then_some(colors),
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GaiZhongGaiDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    #[derive(Default)]
    struct Mock {
        written: Vec<Vec<u8>>,
        pauses: Vec<Duration>,
        answers: Vec<Vec<u8>>,
    }

    impl Transport for Mock {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.written.push(data.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            if self.answers.is_empty() {
                return Ok(0);
            }

            let answer = self.answers.remove(0);
            buffer[..answer.len()].copy_from_slice(&answer);
            Ok(answer.len())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn device(model: Model, mock: Mock) -> GaiZhongGaiDevice<Mock> {
        let name = PRODUCTS.iter().find(|p| p.1 == model).unwrap().2;
        build_device(model, name, "hid:test".into(), String::new(), mock).unwrap()
    }

    fn hub_answer(lengths: &[u16]) -> Vec<u8> {
        let mut answer = vec![0u8; READ_LEN];
        answer[0] = CMD_GET_LENGTHS;

        for (index, length) in lengths.iter().enumerate() {
            answer[2 + index * 2..4 + index * 2].copy_from_slice(&length.to_be_bytes());
        }

        answer
    }

    #[test]
    fn registers_every_openrgb_product() {
        let pids: Vec<u16> = PRODUCTS.iter().map(|p| p.0).collect();

        assert_eq!(
            pids,
            [0x4700, 0x4701, 0x4720, 0x4710, 0x4711, 0x4712, 0x4770, 0x4771, 0x4772]
        );
        assert_eq!(GENERAL_LEDS.len(), 91);
    }

    #[test]
    fn fixed_layouts_have_openrgb_led_counts() {
        let count = |model: Model| model.fixed_layout().unwrap();

        assert_eq!(count(Model::Keyboard68).0.len(), 68);
        assert_eq!(count(Model::Keyboard42).0.len(), 42);
        assert_eq!(count(Model::Pad17Touch).0.len(), 20);
        assert_eq!(count(Model::Pad20).0.len(), 20);
        assert_eq!(count(Model::Pad17).0.len(), 17);
        assert_eq!(count(Model::Dial).0.len(), 4);
        assert_eq!(count(Model::Pad17).0[0], "Number Pad Enter");
        assert_eq!(count(Model::Pad17Touch).0[19], "RGB Strip 3");
        assert_eq!(count(Model::Keyboard68).0[52], "Escape");
    }

    #[test]
    fn keyboard_68_packets() {
        let colors: Vec<Rgb> = (0..68u8).map(|i| Rgb::new(i, i + 100, 200)).collect();
        let mut device = device(Model::Keyboard68, Mock::default());
        assert_eq!(device.info().led_count(), 68);
        assert_eq!(device.info().zones[52].name, "Escape");

        device.set_colors(&colors).unwrap();

        let sent = &device.transport.written;
        assert_eq!(sent.len(), 4);
        assert!(sent.iter().all(|report| report.len() == REPORT_LEN));
        assert_eq!(sent[0][..5], [0, 0x10, 100, 0, 200]);
        assert_eq!(sent[1][1], 0x11);
        // LED 21 starts the second packet, in G, R, B order.
        assert_eq!(sent[1][2..5], [121, 21, 200]);
        assert_eq!(sent[2][1], 0x12);
        assert_eq!(sent[3][1], 0x13);
        // LED 67 is the last one, the rest of the report stays zero.
        assert_eq!(sent[3][2 + 4 * 3..5 + 4 * 3], [167, 67, 200]);
        assert!(sent[3][17..].iter().all(|byte| *byte == 0));
        assert_eq!(device.transport.pauses, [PACKET_GAP; 3]);
    }

    #[test]
    fn keyboard_42_packets() {
        let mut device = device(Model::Keyboard42, Mock::default());
        device.set_colors(&[Rgb::new(1, 2, 3); 42]).unwrap();

        let sent = &device.transport.written;
        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0][..5], [0, 0x10, 2, 1, 3]);
        assert_eq!(sent[1][1], 0x11);
        assert_eq!(device.transport.pauses, [PACKET_GAP]);
    }

    #[test]
    fn pad_packets_skip_the_keyboard_part() {
        let mut touch = device(Model::Pad17Touch, Mock::default());
        touch.set_colors(&[Rgb::new(9, 8, 7); 20]).unwrap();
        assert_eq!(touch.transport.written.len(), 1);
        assert_eq!(touch.transport.written[0][..5], [0, 0x10, 8, 9, 7]);
        assert_eq!(touch.transport.written[0][2 + 59], 7);
        assert_eq!(touch.transport.written[0][2 + 60], 0);

        let mut pad = device(Model::Pad17, Mock::default());
        pad.set_colors(&[Rgb::new(9, 8, 7); 17]).unwrap();
        assert_eq!(pad.transport.written[0][2 + 50], 7);
        assert_eq!(pad.transport.written[0][2 + 51], 0);

        let mut dial = device(Model::Dial, Mock::default());
        dial.set_colors(&[Rgb::new(9, 8, 7); 4]).unwrap();
        let report = &dial.transport.written[0];
        assert_eq!(report[..5], [0, 0x10, 8, 9, 7]);
        assert_eq!(report[2 + 11], 7);
        assert!(report[2 + 12..].iter().all(|byte| *byte == 0));
    }

    /// A device of `model` whose detection requests are answered.
    fn answered_device(model: Model) -> GaiZhongGaiDevice<Mock> {
        let mut mock = Mock::default();

        match model {
            Model::HubGreen | Model::HubBlue => {
                mock.answers.push(hub_answer(&[3, 2, 0, 0, 0, 0, 0, 0]));
            }
            Model::LightBoard => {
                for (offset, length) in [(0usize, 60usize), (60, 60), (120, 8)] {
                    let mut answer = vec![0u8; READ_LEN];
                    answer[0] = CMD_READ_FLASH;
                    answer[1] = offset as u8;
                    answer[2] = length as u8;

                    if offset == 0 {
                        answer[3] = 0x20;
                    }

                    mock.answers.push(answer);
                }
            }
            _ => {}
        }

        device(model, mock)
    }

    #[test]
    fn direct_is_the_only_mode_for_every_product() {
        for (_, model, name) in PRODUCTS {
            let device = answered_device(model);
            let modes = device.modes();

            assert!(check_modes(&modes).is_empty(), "{name}");
            assert_eq!(modes.len(), 1, "{name}");
            assert_eq!(modes[0].name, "Direct");
            assert_eq!(modes[0].value, 0xFFFF);
            assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
            assert!(device.zone_modes(0).is_empty());
        }
    }

    #[test]
    fn direct_mode_sends_what_set_colors_sends() {
        for (_, model, name) in PRODUCTS {
            let mut by_mode = answered_device(model);
            let mut by_colors = answered_device(model);
            let leds = by_mode.info().led_count();
            let colors: Vec<Rgb> = (0..leds)
                .map(|i| Rgb::new(i as u8, (i * 3) as u8, 200))
                .collect();
            let settings = by_mode.modes()[0].settings(&ModeChoice::new("Direct"));
            let detection_writes = by_mode.transport.written.len();

            by_mode.set_mode(0, &settings, &colors).unwrap();
            by_colors.set_colors(&colors).unwrap();

            assert!(by_mode.transport.written.len() > detection_writes, "{name}");
            assert_eq!(by_mode.transport.written, by_colors.transport.written);
            assert!(by_mode.set_mode(1, &settings, &colors).is_err());
        }
    }

    #[test]
    fn stream_packets_for_hubs() {
        let mut mock = Mock::default();
        mock.answers.push(hub_answer(&[30, 0, 20, 0, 0, 0, 0, 0]));
        let mut hub = device(Model::HubBlue, mock);

        assert_eq!(hub.info().zones.len(), 8);
        assert_eq!(hub.info().zones[0].led_count, 30);
        assert_eq!(hub.info().zones[2].led_count, 20);
        assert_eq!(hub.info().zones[0].resizable, Some((0, 633)));
        assert_eq!(hub.info().led_count(), 50);

        hub.set_colors(&[Rgb::new(10, 20, 30); 50]).unwrap();

        // 150 bytes: packets 0..=2 (OpenRGB sends one packet more than
        // needed when the size is not a multiple of 60 as well).
        let sent = &hub.transport.written[1..];
        assert_eq!(sent.len(), 3);
        assert_eq!(sent[0][1..5], [0, 20, 10, 30]);
        assert_eq!(sent[2][1], 2);
        assert_eq!(sent[2][2 + 29], 30);
        assert_eq!(sent[2][2 + 30], 0);
    }

    #[test]
    fn exact_multiple_sends_a_trailing_packet_like_openrgb() {
        let data = vec![1u8; 120];
        let packets = color_packets(Model::LightBoard, &data);

        assert_eq!(packets.len(), 3);
        assert!(packets[2].data[2..].iter().all(|byte| *byte == 0));
        assert_eq!(color_packets(Model::LightBoard, &vec![1u8; 3000]).len(), 32);
    }

    #[test]
    fn hub_resize_writes_lengths_and_reads_them_back() {
        let mut mock = Mock::default();
        mock.answers.push(hub_answer(&[10, 0, 0, 0]));
        mock.answers.push(hub_answer(&[10, 0, 5, 0]));
        let mut hub = device(Model::HubGreen, mock);

        assert_eq!(hub.info().zones.len(), 4);
        hub.resize_zone(2, 5).unwrap();

        let written = &hub.transport.written;
        assert_eq!(written.len(), 3);
        assert_eq!(written[1][..5], [0, CMD_SET_LENGTHS, 0, 0, 10]);
        assert_eq!(written[1][3..19], hub.lengths_for_test(&[10, 0, 5, 0]));
        assert_eq!(written[2][1], CMD_GET_LENGTHS);
        assert_eq!(hub.transport.pauses, [RESIZE_SETTLE]);
        assert_eq!(hub.info().zones[2].led_count, 5);
        assert_eq!(hub.info().led_count(), 15);

        assert!(hub.resize_zone(0, 638).is_err());
        assert!(hub.resize_zone(4, 1).is_err());
    }

    impl GaiZhongGaiDevice<Mock> {
        fn lengths_for_test(&self, lengths: &[u16]) -> [u8; 16] {
            let mut table = [0u8; 16];

            for (index, length) in lengths.iter().enumerate() {
                table[index * 2..index * 2 + 2].copy_from_slice(&length.to_be_bytes());
            }

            table
        }
    }

    #[test]
    fn green_hub_measures_on_the_magic_length() {
        let mut mock = Mock::default();
        mock.answers.push(hub_answer(&[1, 2, 3, 4]));
        mock.answers.push(hub_answer(&[1, 2, 3, 44]));
        let mut hub = device(Model::HubGreen, mock);

        hub.resize_zone(3, MEASURE_LENGTH).unwrap();

        assert_eq!(hub.transport.written[1][1], CMD_MEASURE);
        assert_eq!(hub.info().zones[3].led_count, 44);
        // The magic value only means something on channel 4 of the Green hub.
        assert_eq!(MEASURE_LENGTH, 637);
    }

    #[test]
    fn light_board_led_count_walks_the_tile_tree() {
        let mut flash = [0u8; FLASH_LEN];

        // A single hexagon: 6 LEDs; END (0xE0) terminates.
        flash[0] = 0x20;
        assert_eq!(light_board_led_count(&flash), 6);

        // A square (0x08) with a hexagon child on its first connector:
        // 4 + 6 LEDs.
        flash[0] = 0x08 | 0x01;
        flash[1] = 0x20;
        assert_eq!(light_board_led_count(&flash), 10);

        // A triangle (0x04) has 3 LEDs; a child bit with an END node adds none.
        flash[0] = 0x04 | 0x01;
        flash[1] = 0xE0;
        assert_eq!(light_board_led_count(&flash), 3);

        // Unknown tile types and an empty description have no LEDs.
        flash[0] = 0x40;
        assert_eq!(light_board_led_count(&flash), 0);
        assert_eq!(light_board_led_count(&[0u8; FLASH_LEN]), 0);
    }

    #[test]
    fn light_board_reads_its_layout() {
        let mut mock = Mock::default();

        for (offset, length) in [(0usize, 60usize), (60, 60), (120, 8)] {
            let mut answer = vec![0u8; READ_LEN];
            answer[0] = CMD_READ_FLASH;
            answer[1] = offset as u8;
            answer[2] = length as u8;

            if offset == 0 {
                answer[3] = 0x20;
            }

            mock.answers.push(answer);
        }

        let mut board = device(Model::LightBoard, mock);
        assert_eq!(board.info().zones, [ZoneInfo::fixed("Light Board", 6)]);

        let written = &board.transport.written;
        assert_eq!(written[0][1..4], [CMD_READ_FLASH, 0, 60]);
        assert_eq!(written[1][1..4], [CMD_READ_FLASH, 60, 60]);
        assert_eq!(written[2][1..4], [CMD_READ_FLASH, 120, 8]);

        board.set_colors(&[Rgb::new(1, 2, 3); 6]).unwrap();
        assert_eq!(board.transport.written.len(), 4);
    }

    #[test]
    fn missing_answers_fail_detection_of_hubs() {
        let result = build_device(
            Model::HubGreen,
            "x",
            "hid:test".into(),
            String::new(),
            Mock::default(),
        );

        assert!(result.is_err());
    }

    #[test]
    fn imports_the_exposed_leds_only() {
        let mut controller = OpenRgbController {
            name: "GaiZhongGai 17 PRO".into(),
            vendor: "Yang".into(),
            colors: (0..85u8).map(|i| Rgb::new(i, 0, 0)).collect(),
            zones: vec![OpenRgbZone {
                name: "Keyboard".into(),
                leds_count: 85,
                leds_min: 85,
                leds_max: 85,
            }],
            modes: vec![OpenRgbMode {
                name: "Direct".into(),
                colors: Vec::new(),
            }],
            active_mode: Some(0),
            ..OpenRgbController::default()
        };

        let colors = import_colors(Model::Pad17, &controller).unwrap();
        assert_eq!(colors.len(), 17);
        assert_eq!(colors[0], Rgb::new(68, 0, 0));

        controller.colors.truncate(40);
        assert_eq!(import_colors(Model::Pad17, &controller), None);
    }

    #[test]
    fn candidate_matching_follows_the_registrations() {
        let mut info = HidDeviceInfo {
            path: "/dev/hidraw3".into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: 0x4700,
            interface_number: Some(3),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        };

        assert!(is_candidate(&info));
        info.interface_number = Some(2);
        assert!(!is_candidate(&info));
        info.interface_number = Some(3);
        info.product_id = 0x4730;
        assert!(!is_candidate(&info));
        info.product_id = 0x4772;
        assert!(is_candidate(&info));
    }
}
