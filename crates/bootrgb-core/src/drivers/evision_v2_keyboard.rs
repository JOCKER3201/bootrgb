// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVision "V2" RGB keyboards over hidraw: the BYGG CSB-ICL01 (`320F:5041`)
//! and the Endorfy Omnis (`3299:0012`).
//!
//! Ported from OpenRGB release 1.1, `Controllers/EVisionKeyboardController/
//! EVisionV2KeyboardController` (Le Philousophe, GPL-2.0-or-later). The LED
//! tables live in `evision_v2_keyboard/layouts.rs`, generated from OpenRGB's
//! `evisionv2_map`, `endorfy_map`, `led_evisionv2` and `led_endorfy`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP` (interface 1, usage page 0xFF1C) for
//! `320F:5041` ("EVision Keyboard 320F:5041", layout of 106 LEDs, extra
//! Logo and Edge zones) and `3299:0012` ("Endorfy Omnis", 104 LEDs). The
//! node is opened and OpenRGB's constructor query is sent: "read
//! capabilities" (command 3, 7 bytes). The answer must carry OpenRGB's
//! `0xAA 0x55` signature (like OpenRGB, one matching byte is enough) and its
//! byte 5 is the size of the keyboard's colour map in slots. A node that
//! does not answer, or whose map is too small for the layout, is skipped
//! (OpenRGB would carry on with an uninitialised map size). Reading is all
//! the detection does, so a dry run is identical to a normal one.
//!
//! # Protocol
//!
//! 64-byte output reports with report id 4 and one 64-byte answer per
//! request:
//!
//! | byte | meaning |
//! |---|---|
//! | 0 | report id `0x04` |
//! | 1, 2 | checksum, little endian: the sum of bytes 3..64 |
//! | 3 | command |
//! | 4 | payload size (at most 56) |
//! | 5, 6 | offset, little endian |
//! | 7 | status in answers, 0 = ok |
//! | 8.. | payload |
//!
//! An answer is accepted when it has 64 bytes, the same report id, command,
//! offset and checksum bytes as the request and status 0; foreign reports
//! (another report id) are skipped. Reads and writes longer than 56 bytes
//! are split into 56-byte pieces.
//!
//! # Colours
//!
//! The keyboard zone uses the keyboard's *dynamic colour* ("Direct") mode,
//! which is volatile: `set_colors` sends `3 * map_size` bytes with command
//! `0x12`, the colour of LED `i` at slot `map[i]` (`r, g, b`). The keyboard
//! falls back to its own mode when it stops receiving frames, so, as in
//! OpenRGB, a keep-alive thread repeats a one-byte frame (command `0x12`,
//! offset 18) whenever 200 ms went by without a frame, and the device sends
//! "end dynamic colours" (command `0x13`) when it is dropped. The keyboard
//! colours are therefore shown while a bootrgb process holds the device, not
//! after it exits. The thread is only started by the first `set_colors`.
//!
//! The Logo and Edge zones (EVision layout only) have no direct mode. Each
//! is one LED shown with the hardware Static mode, as OpenRGB does when that
//! mode is chosen: with the keyboard in configuration mode (command 1 and
//! 2) the 10-byte logo block (profile offset 0x1A) or the 7-byte edge block
//! (profile offset 0x24) of the current profile is written with
//! `[mode 4, brightness, speed 0, direction 1, random 0, r, g, b, ..]` and
//! `0` as the logo on/off byte. The brightness stays what it is when the
//! zone already was in Static mode with a non-zero brightness, otherwise it
//! becomes 4 (OpenRGB's default). **These blocks are stored in the
//! keyboard's active profile**; OpenRGB marks them as automatic save and
//! there is no volatile alternative. To keep flash writes rare the block is
//! read first and nothing is written when it already holds the wanted
//! values.
//!
//! # Differences from OpenRGB
//!
//! - The current-profile index is never repaired: when it is above 2 the
//!   profile 0 offsets are used (like OpenRGB's reads) but OpenRGB's
//!   additional write of 0 to the index is not sent.
//! - Configuration mode is always ended, also after a failed read.
//! - Nothing is read from the keyboard during detection beyond the
//!   capabilities (OpenRGB's `LoadConfig` mode read, which only fills the
//!   UI, is not needed).
//! - The Endorfy edge has no colour in OpenRGB (its modes are only
//!   Freeze/Wave/Spectrum/Breathing/Static/Off and send colour 0), so the
//!   Endorfy has no Edge zone here.
//! - Custom-colourset writes (`SetLedsCustom`, command 0x0B), hardware
//!   effect modes and the Surmount colour index are not ported, bootrgb only
//!   shows static colours.
//! - Answers are waited for 500 ms instead of blocking forever, and a write
//!   acknowledged with size 0 is an error (OpenRGB stops silently).
//! - OpenRGB's `AdditionalZones` settings switch is not read: the Logo and
//!   Edge zones are always present on the EVision layout.
//!
//! # Known OpenRGB quirk, reproduced
//!
//! The edge block is 7 bytes (`EVISION_V2_PARAMETER_END` minus
//! `EVISION_V2_PARAMETER_EDGE`) while the colour sits at bytes 5 to 7, so
//! OpenRGB writes red and green of the edge but never blue. This driver does
//! the same; whether the keyboard's edge block really is 7 bytes wide is
//! unverified.

mod layouts;

use std::collections::HashSet;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "evision_v2_keyboard";

const EVISION_VID: u16 = 0x320F;
const SPCGEAR_VID: u16 = 0x3299;
const BYGG_CSB_ICL01_PID: u16 = 0x5041;
const ENDORFY_OMNIS_PID: u16 = 0x0012;
/// OpenRGB `EVISION_KEYBOARD_USAGE_PAGE`.
const USAGE_PAGE: u16 = 0xFF1C;
const INTERFACE: u8 = 1;

const REPORT_ID: u8 = 4;
const PACKET_LEN: usize = 64;
const PAYLOAD_OFFSET: usize = 8;
/// Largest payload of one packet.
const MAX_PAYLOAD: usize = PACKET_LEN - PAYLOAD_OFFSET;

const CMD_BEGIN_CONFIGURE: u8 = 0x01;
const CMD_END_CONFIGURE: u8 = 0x02;
const CMD_READ_CAPABILITIES: u8 = 0x03;
const CMD_READ_CONFIG: u8 = 0x05;
const CMD_WRITE_CONFIG: u8 = 0x06;
const CMD_SEND_DYNAMIC_COLORS: u8 = 0x12;
const CMD_END_DYNAMIC_COLORS: u8 = 0x13;

/// Config offset of the current-profile index.
const OFFSET_CURRENT_PROFILE: u16 = 0x00;
const OFFSET_FIRST_PROFILE: u16 = 0x01;
const PROFILE_SIZE: u16 = 0x40;

const PARAMETER_LOGO: u16 = 0x1A;
const PARAMETER_LOGO_ON_OFF: u16 = 0x23;
const PARAMETER_EDGE: u16 = 0x24;
/// Address after the last parameter.
const PARAMETER_END: u16 = 0x2B;

/// The Static mode of the logo and edge (OpenRGB `EVISION_V2_MODE2_STATIC`).
const MODE2_STATIC: u8 = 0x04;
const BRIGHTNESS_HIGHEST: u8 = 0x04;

/// Slot whose first byte the keep-alive frame writes (OpenRGB `BLANK_SPACE`).
const BLANK_SPACE: u16 = 6;
/// A keep-alive frame is due after this long without a frame.
const KEEPALIVE_AFTER: Duration = Duration::from_millis(200);
const KEEPALIVE_TICK: Duration = Duration::from_millis(100);
const REPLY_TIMEOUT: Duration = Duration::from_millis(500);
/// Foreign reports skipped while waiting for one answer.
const MAX_FOREIGN_REPORTS: usize = 32;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvisionV2Keyboard)]
}

// ---------------------------------------------------------------------------
// Layouts and models
// ---------------------------------------------------------------------------

/// The two LED layouts of the family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// BYGG CSB-ICL01: 106 LEDs plus Logo and Edge.
    Evision,
    /// Endorfy Omnis: 104 LEDs.
    Endorfy,
}

impl Layout {
    /// The key name of every keyboard LED, in LED order (the strings
    /// OpenRGB shows); `led_names().len()` is the LED count of the zone.
    pub fn led_names(self) -> &'static [&'static str] {
        match self {
            Layout::Evision => &layouts::EVISION_NAMES,
            Layout::Endorfy => &layouts::ENDORFY_NAMES,
        }
    }

    pub fn led_count(self) -> usize {
        self.led_names().len()
    }

    /// Hardware slot of every keyboard LED.
    fn map(self) -> &'static [u8] {
        match self {
            Layout::Evision => &layouts::EVISION_MAP,
            Layout::Endorfy => &layouts::ENDORFY_MAP,
        }
    }

    /// Slots the keyboard's colour map must hold for this layout.
    fn required_map_size(self) -> usize {
        self.map().iter().copied().max().map_or(0, usize::from) + 1
    }

    /// The single-LED hardware-mode zones after the keyboard zone.
    fn parts(self) -> &'static [Part] {
        match self {
            Layout::Evision => &[Part::Logo, Part::Edge],
            Layout::Endorfy => &[],
        }
    }
}

struct Model {
    vendor_id: u16,
    product_id: u16,
    /// OpenRGB's detector name, the controller name.
    name: &'static str,
    vendor: &'static str,
    layout: Layout,
}

const MODELS: [Model; 2] = [
    Model {
        vendor_id: EVISION_VID,
        product_id: BYGG_CSB_ICL01_PID,
        name: "EVision Keyboard 320F:5041",
        vendor: "EVision",
        layout: Layout::Evision,
    },
    Model {
        vendor_id: SPCGEAR_VID,
        product_id: ENDORFY_OMNIS_PID,
        name: "Endorfy Omnis",
        vendor: "Endorfy",
        layout: Layout::Endorfy,
    },
];

/// A zone that is driven by a hardware mode block, one LED each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    Logo,
    Edge,
}

impl Part {
    fn zone_name(self) -> &'static str {
        match self {
            Part::Logo => "Logo",
            Part::Edge => "Edge",
        }
    }

    /// Offset of the block inside a profile.
    fn parameter(self) -> u16 {
        match self {
            Part::Logo => PARAMETER_LOGO,
            Part::Edge => PARAMETER_EDGE,
        }
    }

    /// Bytes OpenRGB reads and writes for the block.
    fn size(self) -> usize {
        match self {
            Part::Logo => usize::from(PARAMETER_LOGO_ON_OFF - PARAMETER_LOGO + 1),
            Part::Edge => usize::from(PARAMETER_END - PARAMETER_EDGE),
        }
    }
}

// ---------------------------------------------------------------------------
// Packets and blocks
// ---------------------------------------------------------------------------

/// A request packet and its checksum. `data` is copied behind the header
/// (at most `size` bytes); reads and the keep-alive frame pass none.
fn build_query(
    command: u8,
    offset: u16,
    data: Option<&[u8]>,
    size: usize,
) -> ([u8; PACKET_LEN], u16) {
    let size = size.min(MAX_PAYLOAD);
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = REPORT_ID;
    packet[3] = command;
    packet[4] = size as u8;
    packet[5] = offset as u8;
    packet[6] = (offset >> 8) as u8;

    if let Some(data) = data {
        let len = data.len().min(size);
        packet[PAYLOAD_OFFSET..PAYLOAD_OFFSET + len].copy_from_slice(&data[..len]);
    }

    let checksum = packet[3..]
        .iter()
        .fold(0u16, |sum, &byte| sum.wrapping_add(u16::from(byte)));

    packet[1] = checksum as u8;
    packet[2] = (checksum >> 8) as u8;
    (packet, checksum)
}

/// The dynamic colour frame: `3 * map_size` bytes, LED `i` at slot
/// `map[i]`, unused slots black. LEDs whose slot is outside the map are
/// dropped (OpenRGB would write past its buffer).
fn direct_frame(map: &[u8], map_size: usize, colors: &[Rgb]) -> Vec<u8> {
    let mut frame = vec![0u8; 3 * map_size];

    for (&slot, color) in map.iter().zip(colors) {
        let index = usize::from(slot) * 3;

        if let Some(target) = frame.get_mut(index..index + 3) {
            target.copy_from_slice(&[color.r, color.g, color.b]);
        }
    }

    frame
}

/// The block OpenRGB writes for the Static mode of a logo or edge:
/// `[4, brightness, speed 0, direction 1, random 0, r, g, b, 0, on/off 0]`
/// cut to the part's size. The brightness stays when the zone already shows
/// Static at a non-zero brightness, else it is the highest.
fn static_block(part: Part, color: Rgb, current: &[u8]) -> Vec<u8> {
    let brightness = match current {
        [MODE2_STATIC, brightness, ..] if *brightness > 0 => *brightness,
        _ => BRIGHTNESS_HIGHEST,
    };
    let mut block = vec![
        MODE2_STATIC,
        brightness,
        0,
        1,
        0,
        color.r,
        color.g,
        color.b,
        0,
        0,
    ];

    block.truncate(part.size());
    block
}

/// What the capabilities answer says about the keyboard.
fn parse_capabilities(answer: &[u8]) -> Result<usize, Error> {
    if answer.len() < 7 {
        return Err(Error::protocol("capabilities answer is too short"));
    }

    // OpenRGB: `buffer[0] != 0xAA && buffer[1] != 0x55` aborts
    if answer[0] != 0xAA && answer[1] != 0x55 {
        return Err(Error::protocol("capabilities signature is not 0xAA 0x55"));
    }

    Ok(usize::from(answer[5]))
}

// ---------------------------------------------------------------------------
// Transport and link
// ---------------------------------------------------------------------------

/// The two operations the protocol needs from a hidraw node; a trait so
/// tests can script a device.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// Request/answer exchange with one keyboard (OpenRGB `Query`, `Read`,
/// `Write`).
struct Link<T: Transport> {
    io: T,
}

impl<T: Transport> Link<T> {
    /// One request. Returns the payload of the answer.
    fn query(
        &mut self,
        command: u8,
        offset: u16,
        data: Option<&[u8]>,
        size: usize,
    ) -> Result<Vec<u8>, Error> {
        let (request, checksum) = build_query(command, offset, data, size);

        self.io
            .write_report(&request)
            .map_err(|err| Error::io("writing to the keyboard", err))?;

        let mut reply = [0u8; PACKET_LEN];
        let mut len = 0;

        // OpenRGB: read until a report with our id (or nothing) arrives
        for _ in 0..=MAX_FOREIGN_REPORTS {
            len = self
                .io
                .read_report(&mut reply, REPLY_TIMEOUT)
                .map_err(|err| Error::io("reading from the keyboard", err))?;

            if len == 0 || reply[0] == REPORT_ID {
                break;
            }
        }

        if len == 0 {
            return Err(Error::protocol(format!(
                "no answer to command 0x{command:02x}"
            )));
        }

        let wanted = [
            (len == PACKET_LEN, "length"),
            (reply[0] == REPORT_ID, "report id"),
            (reply[1] == checksum as u8, "checksum"),
            (reply[2] == (checksum >> 8) as u8, "checksum"),
            (reply[3] == command, "command"),
            (reply[5] == offset as u8, "offset"),
            (reply[6] == (offset >> 8) as u8, "offset"),
        ];

        if let Some((_, what)) = wanted.iter().find(|(ok, _)| !ok) {
            return Err(Error::protocol(format!(
                "answer to command 0x{command:02x} has a wrong {what}"
            )));
        }

        if reply[7] != 0 {
            return Err(Error::protocol(format!(
                "command 0x{command:02x} failed with status {}",
                reply[7]
            )));
        }

        let size = usize::from(reply[4]);

        if size > MAX_PAYLOAD {
            return Err(Error::protocol(format!(
                "answer to command 0x{command:02x} claims {size} payload bytes"
            )));
        }

        Ok(reply[PAYLOAD_OFFSET..PAYLOAD_OFFSET + size].to_vec())
    }

    /// OpenRGB `Read`: `size` bytes from `offset`, in pieces of 56.
    fn read(&mut self, command: u8, mut offset: u16, size: usize) -> Result<Vec<u8>, Error> {
        let mut bytes = Vec::with_capacity(size);

        while bytes.len() < size {
            let wanted = size - bytes.len();
            let piece = self.query(command, offset, None, wanted.min(MAX_PAYLOAD))?;

            if piece.is_empty() || piece.len() > wanted {
                return Err(Error::protocol(format!(
                    "read of command 0x{command:02x} returned {} of {wanted} bytes",
                    piece.len()
                )));
            }

            offset = offset.wrapping_add(piece.len() as u16);
            bytes.extend_from_slice(&piece);
        }

        Ok(bytes)
    }

    /// OpenRGB `Write`: `data` to `offset`, in pieces of 56.
    fn write(&mut self, command: u8, mut offset: u16, data: &[u8]) -> Result<(), Error> {
        for piece in data.chunks(MAX_PAYLOAD) {
            let answer = self.query(command, offset, Some(piece), piece.len())?;

            if answer.is_empty() {
                return Err(Error::protocol(format!(
                    "write of command 0x{command:02x} was acknowledged with size 0"
                )));
            }

            offset = offset.wrapping_add(piece.len() as u16);
        }

        Ok(())
    }

    /// The size of the keyboard's colour map in slots.
    fn read_capabilities(&mut self) -> Result<usize, Error> {
        parse_capabilities(&self.read(CMD_READ_CAPABILITIES, 0, 7)?)
    }

    fn send_direct(
        &mut self,
        layout: Layout,
        map_size: usize,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let frame = direct_frame(layout.map(), map_size, colors);
        self.write(CMD_SEND_DYNAMIC_COLORS, 0, &frame)
    }

    /// OpenRGB `RefreshLedDirect`: one zero byte in the first blank slot.
    fn refresh_direct(&mut self) -> Result<(), Error> {
        self.query(CMD_SEND_DYNAMIC_COLORS, BLANK_SPACE * 3, None, 1)
            .map(|_| ())
    }

    fn end_direct(&mut self) -> Result<(), Error> {
        self.query(CMD_END_DYNAMIC_COLORS, 0, None, 0).map(|_| ())
    }

    /// The current profile index, 0 when it is out of range.
    fn current_profile(&mut self) -> Result<u16, Error> {
        let profile = self.read(CMD_READ_CONFIG, OFFSET_CURRENT_PROFILE, 1)?[0];
        Ok(if profile > 2 { 0 } else { u16::from(profile) })
    }

    /// Shows `color` on a logo or edge with the hardware Static mode.
    /// Returns whether the keyboard had to be written.
    fn show_static(&mut self, part: Part, color: Rgb) -> Result<bool, Error> {
        let offset =
            self.current_profile()? * PROFILE_SIZE + OFFSET_FIRST_PROFILE + part.parameter();
        let current = self.read(CMD_READ_CONFIG, offset, part.size())?;
        let block = static_block(part, color, &current);

        if block == current {
            return Ok(false);
        }

        self.query(CMD_BEGIN_CONFIGURE, 0, None, 0)?;

        let written = self.write(CMD_WRITE_CONFIG, offset, &block);
        let ended = self.query(CMD_END_CONFIGURE, 0, None, 0).map(|_| ());

        written.and(ended).map(|()| true)
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct Shared<T: Transport> {
    link: Link<T>,
    /// Dynamic colours are on (frames were sent).
    direct_active: bool,
    last_frame: Instant,
}

fn lock<T: Transport>(shared: &Mutex<Shared<T>>) -> MutexGuard<'_, Shared<T>> {
    shared
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// OpenRGB `KeepaliveThread`: repeat a frame while dynamic colours are on.
fn keepalive<T: Transport>(shared: &Mutex<Shared<T>>, stop: &AtomicBool) {
    while !stop.load(Ordering::Acquire) {
        thread::sleep(KEEPALIVE_TICK);

        let mut shared = lock(shared);

        if shared.direct_active && shared.last_frame.elapsed() > KEEPALIVE_AFTER {
            // A failed refresh is retried at the next tick
            let _ = shared.link.refresh_direct();
            shared.last_frame = Instant::now();
        }
    }
}

struct EvisionV2Device<T: Transport + 'static> {
    info: DeviceInfo,
    layout: Layout,
    map_size: usize,
    shared: Arc<Mutex<Shared<T>>>,
    stop: Arc<AtomicBool>,
    keepalive: Option<JoinHandle<()>>,
}

impl<T: Transport + 'static> EvisionV2Device<T> {
    fn new(info: DeviceInfo, layout: Layout, map_size: usize, link: Link<T>) -> Self {
        EvisionV2Device {
            info,
            layout,
            map_size,
            shared: Arc::new(Mutex::new(Shared {
                link,
                direct_active: false,
                last_frame: Instant::now(),
            })),
            stop: Arc::new(AtomicBool::new(false)),
            keepalive: None,
        }
    }

    fn start_keepalive(&mut self) -> Result<(), Error> {
        if self.keepalive.is_some() {
            return Ok(());
        }

        let shared = Arc::clone(&self.shared);
        let stop = Arc::clone(&self.stop);
        let handle = thread::Builder::new()
            .name("evision-keepalive".to_string())
            .spawn(move || keepalive(&shared, &stop))
            .map_err(|err| Error::io("starting the keep-alive thread", err))?;

        self.keepalive = Some(handle);
        Ok(())
    }
}

impl<T: Transport + 'static> Device for EvisionV2Device<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let keys = self.layout.led_count();
        let parts = self.layout.parts();

        if colors.len() != keys + parts.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                keys + parts.len(),
                colors.len()
            )));
        }

        let mut first_error = None;

        {
            let mut shared = lock(&self.shared);

            match shared
                .link
                .send_direct(self.layout, self.map_size, &colors[..keys])
            {
                Ok(()) => {
                    shared.direct_active = true;
                    shared.last_frame = Instant::now();
                }
                Err(err) => first_error = Some(err),
            }
        }

        if first_error.is_none() {
            if let Err(err) = self.start_keepalive() {
                first_error = Some(err);
            }
        }

        for (part, &color) in parts.iter().zip(&colors[keys..]) {
            let result = lock(&self.shared).link.show_static(*part, color);

            if let Err(err) = result {
                first_error.get_or_insert(err);
            }
        }

        first_error.map_or(Ok(()), Err)
    }
}

impl<T: Transport + 'static> Drop for EvisionV2Device<T> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);

        if let Some(handle) = self.keepalive.take() {
            let _ = handle.join();
        }

        let mut shared = lock(&self.shared);

        if shared.direct_active {
            let _ = shared.link.end_direct();
            shared.direct_active = false;
        }
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

fn model_of(info: &HidDeviceInfo) -> Option<&'static Model> {
    MODELS
        .iter()
        .find(|model| info.matches(model.vendor_id, model.product_id))
        .filter(|_| info.interface_number == Some(INTERFACE) && info.has_usage_page(USAGE_PAGE))
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    let mut zones = vec![ZoneInfo::fixed("Keyboard", model.layout.led_count())];
    zones.extend(
        model
            .layout
            .parts()
            .iter()
            .map(|part| ZoneInfo::fixed(part.zone_name(), 1)),
    );

    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: model.vendor.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

struct EvisionV2Keyboard;

impl Driver for EvisionV2Keyboard {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_of(info).map(|model| (info.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for (node, model) in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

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
            let mut link = Link { io };

            let map_size = match link.read_capabilities() {
                Ok(map_size) => map_size,
                Err(err) => {
                    ctx.log(format!("{path}: {err}"));
                    continue;
                }
            };

            if map_size < model.layout.required_map_size() {
                ctx.log(format!(
                    "{path}: colour map of {map_size} slots is too small for {}",
                    model.name
                ));
                continue;
            }

            let info = build_info(&node, model);
            ctx.log(format!(
                "{path}: {} with {} LEDs, colour map of {map_size} slots",
                info.name,
                info.led_count()
            ));
            found_ids.insert(id);
            devices.push(Box::new(EvisionV2Device::new(
                info,
                model.layout,
                map_size,
                link,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

// ---------------------------------------------------------------------------
// OpenRGB import
// ---------------------------------------------------------------------------

/// The colours OpenRGB shows for the keyboard part: per-LED colours in
/// Direct mode, the mode colour on every LED in Static mode, otherwise the
/// stored per-LED colours as the closest static equivalent. The logo and
/// edge are separate controllers in OpenRGB; they get the colour of the
/// first key.
fn import_colors(controller: &OpenRgbController, layout: Layout) -> Vec<Rgb> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));
    let mut colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; layout.led_count()]
        }
        _ => controller.effective_colors(),
    };

    if let Some(&first) = colors.first() {
        colors.resize(layout.led_count(), first);
        colors.extend(std::iter::repeat_n(first, layout.parts().len()));
    }

    colors
}

/// Maps the keyboard controller of an OpenRGB EVision V2 / Endorfy device to
/// the id of the node its location names on the running system. OpenRGB's
/// Logo and Edge controllers are recognised by their names and the Endorfy
/// edge (same name, no "Direct" mode) is ignored.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| {
        controller.name == model.name && controller.vendor.eq_ignore_ascii_case("EVision")
    })?;

    if !controller.modes.iter().any(|mode| mode.name == "Direct") {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && model_of(node).is_some_and(|m| m.name == model.name)
    })?;
    let colors = import_colors(controller, model.layout);

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::OpenRgbMode;
    use std::collections::VecDeque;
    use std::path::PathBuf;

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    const MAP_SIZE: usize = 128;

    /// A V2 keyboard: answers like the firmware (echoes the header and the
    /// checksum), serves capabilities and a config area, stores config
    /// writes, and records every request.
    struct FakeKeyboard {
        written: Written,
        queue: VecDeque<Vec<u8>>,
        config: Arc<Mutex<Vec<u8>>>,
        /// Foreign reports queued before every answer.
        noise: bool,
    }

    impl FakeKeyboard {
        fn new() -> (FakeKeyboard, Written, Arc<Mutex<Vec<u8>>>) {
            let written = Arc::new(Mutex::new(Vec::new()));
            let config = Arc::new(Mutex::new(vec![0u8; 0x100]));
            let node = FakeKeyboard {
                written: Arc::clone(&written),
                queue: VecDeque::new(),
                config: Arc::clone(&config),
                noise: false,
            };
            (node, written, config)
        }
    }

    impl Transport for FakeKeyboard {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());

            if self.noise {
                self.queue.push_back(vec![0x01, 0x00, 0x00]);
            }

            let mut reply = report.to_vec();
            let size = usize::from(report[4]);
            let offset = usize::from(report[5]) | usize::from(report[6]) << 8;
            let mut config = self.config.lock().unwrap();

            match report[3] {
                CMD_READ_CAPABILITIES => {
                    reply[8..15].copy_from_slice(&[0xAA, 0x55, 0, 0, 0, MAP_SIZE as u8, 4]);
                }
                CMD_READ_CONFIG => {
                    reply[8..8 + size].copy_from_slice(&config[offset..offset + size]);
                }
                CMD_WRITE_CONFIG => {
                    config[offset..offset + size].copy_from_slice(&report[8..8 + size]);
                }
                _ => {}
            }

            self.queue.push_back(reply);
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.queue.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }
    }

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: "ABC123".to_string(),
            name: "Keyboard".to_string(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![hid::HidUsage { page, usage: 1 }],
        }
    }

    fn device(model: &Model) -> (EvisionV2Device<FakeKeyboard>, Written, Arc<Mutex<Vec<u8>>>) {
        let (io, written, config) = FakeKeyboard::new();
        let info = build_info(
            &node(model.vendor_id, model.product_id, Some(1), USAGE_PAGE),
            model,
        );
        (
            EvisionV2Device::new(info, model.layout, MAP_SIZE, Link { io }),
            written,
            config,
        )
    }

    fn commands(written: &Written) -> Vec<u8> {
        written.lock().unwrap().iter().map(|p| p[3]).collect()
    }

    #[test]
    fn layout_tables_are_consistent() {
        for layout in [Layout::Evision, Layout::Endorfy] {
            let map = layout.map();
            let mut slots: Vec<u8> = map.to_vec();
            slots.sort_unstable();
            slots.dedup();

            assert_eq!(map.len(), layout.led_count());
            assert_eq!(slots.len(), map.len(), "slots must be unique");
            assert_eq!(layout.required_map_size(), 125);
        }

        assert_eq!(Layout::Evision.led_count(), 106);
        assert_eq!(Layout::Endorfy.led_count(), 104);
        assert_eq!(Layout::Evision.parts(), &[Part::Logo, Part::Edge]);
        assert!(Layout::Endorfy.parts().is_empty());
    }

    #[test]
    fn layout_spot_checks_follow_openrgb() {
        let names = Layout::Evision.led_names();
        let map = Layout::Evision.map();

        assert_eq!(names[0], "Key: Escape");
        assert_eq!(names[1], "Key: F1");
        assert_eq!(names[16], "Key: `");
        assert_eq!(names[71], "Key: Enter (ISO)");
        assert_eq!(names[105], "Key: Number Pad .");
        assert_eq!((map[0], map[1], map[16], map[105]), (0, 12, 1, 119));

        let endorfy = Layout::Endorfy.led_names();
        assert_eq!(endorfy[70], "Key: Enter");
        assert_eq!(endorfy[103], "Key: Number Pad .");
        assert_eq!(Layout::Endorfy.map()[103], 124);
    }

    #[test]
    fn registers_both_models() {
        let bygg = node(0x320F, 0x5041, Some(1), USAGE_PAGE);
        let endorfy = node(0x3299, 0x0012, Some(1), USAGE_PAGE);

        assert_eq!(model_of(&bygg).unwrap().layout, Layout::Evision);
        assert_eq!(model_of(&endorfy).unwrap().name, "Endorfy Omnis");
        assert!(model_of(&node(0x320F, 0x5041, Some(0), USAGE_PAGE)).is_none());
        assert!(model_of(&node(0x320F, 0x5041, Some(1), 0xFF00)).is_none());
        assert!(model_of(&node(0x320F, 0x5000, Some(1), USAGE_PAGE)).is_none());
        assert!(model_of(&node(0x3299, 0x5041, Some(1), USAGE_PAGE)).is_none());
    }

    #[test]
    fn builds_queries() {
        let (packet, checksum) = build_query(CMD_READ_CAPABILITIES, 0, None, 7);

        assert_eq!(
            &packet[..8],
            &[0x04, 0x0A, 0x00, 0x03, 0x07, 0x00, 0x00, 0x00]
        );
        assert_eq!(checksum, 10);

        let (packet, checksum) = build_query(CMD_WRITE_CONFIG, 0x0141, Some(&[0xFF, 0x80]), 2);

        assert_eq!(&packet[3..10], &[0x06, 0x02, 0x41, 0x01, 0x00, 0xFF, 0x80]);
        assert_eq!(checksum, 0x06 + 0x02 + 0x41 + 0x01 + 0xFF + 0x80);
        assert_eq!(u16::from(packet[1]) | u16::from(packet[2]) << 8, checksum);

        // Longer than a packet: clamped
        let (packet, _) = build_query(CMD_WRITE_CONFIG, 0, Some(&[1; 100]), 100);
        assert_eq!(packet[4], 56);
        assert_eq!(packet[63], 1);
    }

    #[test]
    fn places_leds_at_their_slots() {
        let colors: Vec<Rgb> = (0..106).map(|i| Rgb::new(i as u8 + 1, 2, 3)).collect();
        let frame = direct_frame(Layout::Evision.map(), MAP_SIZE, &colors);

        assert_eq!(frame.len(), 3 * MAP_SIZE);
        // LED 0 (Escape) at slot 0, LED 1 (F1) at slot 12, LED 105 at 119
        assert_eq!(&frame[0..3], &[1, 2, 3]);
        assert_eq!(&frame[36..39], &[2, 2, 3]);
        assert_eq!(&frame[357..360], &[106, 2, 3]);
        // Slot 6 is a blank space and stays black
        assert_eq!(&frame[18..21], &[0, 0, 0]);

        // A map too small for the layout drops the LEDs that do not fit
        let small = direct_frame(Layout::Evision.map(), 10, &colors);
        assert_eq!(small.len(), 30);
        assert_eq!(&small[0..3], &[1, 2, 3]);
    }

    #[test]
    fn builds_static_blocks() {
        let color = Rgb::new(0x11, 0x22, 0x33);
        let off = [5, 0, 0, 0, 0, 0, 0, 0, 0, 0];

        assert_eq!(
            static_block(Part::Logo, color, &off),
            vec![4, 4, 0, 1, 0, 0x11, 0x22, 0x33, 0, 0]
        );
        // OpenRGB's 7-byte edge block holds red and green only
        assert_eq!(
            static_block(Part::Edge, color, &off),
            vec![4, 4, 0, 1, 0, 0x11, 0x22]
        );
        // Static at brightness 2 stays at 2, brightness 0 becomes 4
        assert_eq!(static_block(Part::Edge, color, &[4, 2])[1], 2);
        assert_eq!(static_block(Part::Edge, color, &[4, 0])[1], 4);
        assert_eq!(Part::Logo.size(), 10);
        assert_eq!(Part::Edge.size(), 7);
    }

    #[test]
    fn parses_capabilities() {
        assert_eq!(
            parse_capabilities(&[0xAA, 0x55, 0, 0, 0, 125, 4]).unwrap(),
            125
        );
        // OpenRGB accepts one matching signature byte
        assert_eq!(parse_capabilities(&[0xAA, 0x00, 0, 0, 0, 7, 4]).unwrap(), 7);
        assert!(parse_capabilities(&[0x00, 0x00, 0, 0, 0, 7, 4]).is_err());
        assert!(parse_capabilities(&[0xAA, 0x55]).is_err());
    }

    #[test]
    fn queries_verify_answers() {
        let (io, written, _) = FakeKeyboard::new();
        let mut link = Link { io };

        assert_eq!(link.read_capabilities().unwrap(), MAP_SIZE);
        assert_eq!(commands(&written), vec![CMD_READ_CAPABILITIES]);

        // Foreign reports are skipped
        link.io.noise = true;
        assert_eq!(link.read_capabilities().unwrap(), MAP_SIZE);
    }

    #[test]
    fn rejects_bad_answers() {
        struct Broken(u8);

        impl Transport for Broken {
            fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
                Ok(report.len())
            }

            fn read_report(&mut self, buffer: &mut [u8], _t: Duration) -> io::Result<usize> {
                if self.0 == 0 {
                    return Ok(0);
                }

                buffer.fill(0);
                buffer[0] = REPORT_ID;
                buffer[7] = self.0;
                Ok(PACKET_LEN)
            }
        }

        // No answer
        assert!(Link { io: Broken(0) }.query(3, 0, None, 7).is_err());
        // Wrong checksum and command (the broken answer echoes nothing)
        assert!(Link { io: Broken(1) }.query(3, 0, None, 7).is_err());
    }

    #[test]
    fn splits_the_direct_frame_into_pieces() {
        let (mut device, written, _) = device(&MODELS[0]);
        let mut colors = vec![Rgb::new(0, 0, 0); 108];
        colors[1] = Rgb::new(9, 8, 7);

        device.set_colors(&colors).unwrap();

        let written = written.lock().unwrap();
        let direct: Vec<&Vec<u8>> = written
            .iter()
            .filter(|p| p[3] == CMD_SEND_DYNAMIC_COLORS)
            .collect();

        // 3 * 128 = 384 bytes: six pieces of 56 and one of 48
        assert_eq!(direct.len(), 7);
        assert!(direct[..6].iter().all(|p| p[4] == 56));
        assert_eq!(direct[6][4], 48);
        let offsets: Vec<usize> = direct
            .iter()
            .map(|p| usize::from(p[5]) | usize::from(p[6]) << 8)
            .collect();
        assert_eq!(offsets, vec![0, 56, 112, 168, 224, 280, 336]);
        // F1 is LED 1 at slot 12, byte 36 = piece 0 offset 36 + header 8
        assert_eq!(&direct[0][8 + 36..8 + 39], &[9, 8, 7]);
    }

    #[test]
    fn logo_and_edge_use_the_static_mode_and_skip_equal_blocks() {
        let (mut device, written, config) = device(&MODELS[0]);
        let mut colors = vec![Rgb::BLACK; 108];
        colors[106] = Rgb::new(1, 2, 3);
        colors[107] = Rgb::new(4, 5, 6);

        device.set_colors(&colors).unwrap();

        {
            let config = config.lock().unwrap();
            // Profile 0: logo at 1 + 0x1A, edge at 1 + 0x24
            assert_eq!(&config[0x1B..0x25], &[4, 4, 0, 1, 0, 1, 2, 3, 0, 0]);
            assert_eq!(&config[0x25..0x2C], &[4, 4, 0, 1, 0, 4, 5]);
        }

        let first = commands(&written);
        let configure = |cmd: u8| first.iter().filter(|&&c| c == cmd).count();
        assert_eq!(configure(CMD_BEGIN_CONFIGURE), 2);
        assert_eq!(configure(CMD_END_CONFIGURE), 2);
        assert_eq!(configure(CMD_WRITE_CONFIG), 2);

        // The same colours again write nothing to the profile
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        let second = commands(&written);
        assert!(!second.contains(&CMD_WRITE_CONFIG));
        assert!(!second.contains(&CMD_BEGIN_CONFIGURE));
        assert!(second.contains(&CMD_READ_CONFIG));
    }

    #[test]
    fn uses_the_current_profile_of_the_keyboard() {
        let (mut device, _, config) = device(&MODELS[0]);
        config.lock().unwrap()[0] = 2;

        let mut colors = vec![Rgb::BLACK; 108];
        colors[106] = Rgb::new(1, 2, 3);
        device.set_colors(&colors).unwrap();

        // Profile 2 starts at 1 + 2 * 0x40
        let config = config.lock().unwrap();
        assert_eq!(
            &config[0x81 + 0x1A..0x81 + 0x1A + 8],
            &[4, 4, 0, 1, 0, 1, 2, 3]
        );
        assert_eq!(config[0x1B], 0);
    }

    #[test]
    fn endorfy_has_only_the_keyboard_zone() {
        let (mut device, written, _) = device(&MODELS[1]);

        assert_eq!(device.info().zones.len(), 1);
        assert_eq!(device.info().led_count(), 104);

        device.set_colors(&vec![Rgb::WHITE; 104]).unwrap();

        let commands = commands(&written);
        assert!(commands.iter().all(|&c| c == CMD_SEND_DYNAMIC_COLORS));
        assert!(device.set_colors(&vec![Rgb::WHITE; 105]).is_err());
    }

    #[test]
    fn ends_dynamic_colors_when_dropped() {
        let (mut device, written, _) = device(&MODELS[1]);

        // Never used: nothing is sent on drop
        let (idle, idle_written, _) = self::device(&MODELS[1]);
        drop(idle);
        assert!(idle_written.lock().unwrap().is_empty());

        device.set_colors(&vec![Rgb::WHITE; 104]).unwrap();
        written.lock().unwrap().clear();
        drop(device);

        assert_eq!(commands(&written), vec![CMD_END_DYNAMIC_COLORS]);
    }

    #[test]
    fn describes_the_devices() {
        let (bygg, _, _) = device(&MODELS[0]);
        let info = bygg.info();

        assert_eq!(info.id, "hid:320f:5041:ABC123");
        assert_eq!(info.name, "EVision Keyboard 320F:5041");
        assert_eq!(info.vendor, "EVision");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        let zones: Vec<(&str, usize)> = info
            .zones
            .iter()
            .map(|zone| (zone.name.as_str(), zone.led_count))
            .collect();
        assert_eq!(zones, vec![("Keyboard", 106), ("Logo", 1), ("Edge", 1)]);

        let (endorfy, _, _) = device(&MODELS[1]);
        assert_eq!(endorfy.info().name, "Endorfy Omnis");
        assert_eq!(endorfy.info().vendor, "Endorfy");
    }

    fn controller(name: &str, modes: &[&str], colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: "Evision".to_string(),
            location: "HID: /dev/hidraw5".to_string(),
            active_mode: Some(0),
            modes: modes
                .iter()
                .map(|name| OpenRgbMode {
                    name: name.to_string(),
                    colors: vec![Rgb::new(9, 8, 7)],
                })
                .collect(),
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_the_keyboard_controller() {
        let nodes = [node(0x320F, 0x5041, Some(1), USAGE_PAGE)];
        let per_led: Vec<Rgb> = (0..106).map(|i| Rgb::new(i as u8, 0, 0)).collect();

        let config = import_with(
            &controller("EVision Keyboard 320F:5041", &["Direct", "Static"], per_led),
            &nodes,
        )
        .unwrap();

        assert_eq!(config.id, "hid:320f:5041:ABC123");
        assert_eq!(config.colors.len(), 108);
        assert_eq!(config.colors[5], Rgb::new(5, 0, 0));
        // Logo and Edge take the first key's colour
        assert_eq!(config.colors[106], Rgb::BLACK);

        let fixed = import_with(
            &controller(
                "EVision Keyboard 320F:5041",
                &["Static", "Direct"],
                vec![Rgb::WHITE; 106],
            ),
            &nodes,
        )
        .unwrap();
        assert_eq!(fixed.colors, vec![Rgb::new(9, 8, 7); 108]);
    }

    #[test]
    fn import_skips_other_controllers() {
        let nodes = [
            node(0x320F, 0x5041, Some(1), USAGE_PAGE),
            node(0x3299, 0x0012, Some(1), USAGE_PAGE),
        ];
        let colors = vec![Rgb::WHITE; 106];

        // The logo and edge controllers carry a suffix
        for name in [
            "EVision Keyboard 320F:5041 Logo",
            "EVision Keyboard 320F:5041 Edge",
        ] {
            assert!(import_with(&controller(name, &["Static"], colors.clone()), &nodes).is_none());
        }

        // The Endorfy edge shares the keyboard's name but has no Direct mode
        let edge = controller("Endorfy Omnis", &["Freeze", "Static"], colors.clone());
        assert!(import_with(&edge, &nodes).is_none());

        let keyboard = controller("Endorfy Omnis", &["Direct"], vec![Rgb::WHITE; 104]);
        let config = import_with(&keyboard, &nodes).unwrap();
        assert_eq!(config.id, "hid:3299:0012:ABC123");
        assert_eq!(config.colors.len(), 104);

        let mut moved = controller("Endorfy Omnis", &["Direct"], vec![Rgb::WHITE; 104]);
        moved.location = "HID: /dev/hidraw9".to_string();
        assert!(import_with(&moved, &nodes).is_none());

        let mut foreign = controller("Endorfy Omnis", &["Direct"], vec![Rgb::WHITE; 104]);
        foreign.vendor = "Corsair".to_string();
        assert!(import_with(&foreign, &nodes).is_none());
    }
}
