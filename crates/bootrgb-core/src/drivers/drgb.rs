// SPDX-License-Identifier: GPL-2.0-or-later
//
//! DRGB LED controllers (DeepRGB, Airgoo, NEEDMAX, JPU, YICO): USB boxes
//! that drive up to 36 addressable LED channels.
//!
//! Ported from OpenRGB 1.1 `Controllers/DRGBController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DRGBControllerDetect.cpp` (33 `REGISTER_HID_DETECTOR` entries, matched
//! on vendor and product id only), `DRGBDevices.cpp` (channel count, LEDs
//! per channel and protocol version per product), `DRGBController.cpp` and
//! `RGBController_DRGB.cpp` (channel names, the four packet formats).
//!
//! Zones are the channels of the box. Like OpenRGB, every channel starts
//! with 0 LEDs and can be resized between 0 and the model's LEDs per
//! channel (`resize_zone`, configuration `zone_sizes`); the size is only
//! kept on the host and is part of every colour frame, nothing is written
//! to the device by resizing. A channel with 0 LEDs does not take part.
//! Colours are sent in R, G, B byte order.
//!
//! Protocol versions (`DRGBDevices.cpp`):
//! - 4: one 1024-byte report per 340 LEDs (first one 316): a 72-byte
//!   header of 16-bit big-endian LED counts per channel followed by the
//!   colour bytes of all channels back to back;
//! - 3 and 1: a 64-byte header report `[0x60|0x46, 0xBB, counts...]`
//!   followed by 63-byte colour reports, 21 LEDs each;
//! - 2: per channel, 64-byte reports `[packet, packets, channel, 0xBB,
//!   60 colour bytes]`, 20 LEDs each.
//!
//! Detection does not write anything: a node is a device when its vendor
//! and product id are in the table and the hidraw node can be opened.
//!
//! The controllers fall back to their onboard effects when the host stays
//! silent. OpenRGB therefore starts a keepalive thread when the controller
//! is created that sends `[0x00, 0x65, ...]` whenever no frame went out for
//! 500 ms. bootrgb starts the same thread after the first colour frame
//! (not at detection, so detection stays silent) and stops it when the
//! device is dropped. A process that exits right after `bootrgb apply`
//! therefore cannot hold the colours; a long-running front end can.
//!
//! Modes: OpenRGB's `RGBController_DRGB` has the single mode "Direct"
//! (value 0xFFFF, per-LED colours) and its `DeviceUpdateMode()` resends the
//! LEDs, so `set_mode` does what `set_colors` does. The boxes have no
//! effects of their own to select, and nothing is saved.
//!
//! Differences from OpenRGB:
//! - zone LED counts are not truncated to 8 bits (OpenRGB casts the count
//!   to `unsigned char` although it writes a high and a low count byte, so
//!   channels of more than 255 LEDs lose LEDs there). Up to 255 LEDs per
//!   channel the frames are identical;
//! - the keepalive packet is padded with zeros (OpenRGB sends the
//!   uninitialised tail of a 65-byte stack buffer);
//! - nothing is read or written at detection (OpenRGB starts the keepalive
//!   thread in the controller constructor).

use std::io;
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRGB_V2_VID: u16 = 0x2023;
const DRGB_V3_VID: u16 = 0x2023;
const DRGB_V4_VID: u16 = 0x2486;
const YICO_VID: u16 = 0x1368;

/// LEDs in the first / in every further report of protocol 4.
const V4_FIRST_PACKET_LEDS: usize = 316;
const V4_PACKET_LEDS: usize = 340;
/// Bytes of the per-channel LED count header of protocol 4.
const V4_HEADER_LEN: usize = 72;
/// Colour bytes carried by one report of protocol 4.
const V4_PAYLOAD_LEN: usize = 1020;
const V4_MAX_LEDS: usize = 8192;
/// LEDs per colour report of protocols 3 and 1 / protocol 2.
const V3_PACKET_LEDS: usize = 21;
const V2_PACKET_LEDS: usize = 20;
const V3_MAX_LEDS: usize = 1800;

const KEEPALIVE_IDLE: Duration = Duration::from_millis(500);
const KEEPALIVE_POLL: Duration = Duration::from_millis(300);
const KEEPALIVE_COMMAND: u8 = 0x65;

/// One `REGISTER_HID_DETECTOR` entry joined with its `drgb_device`.
#[derive(Clone, Copy, Debug)]
struct Model {
    vendor_id: u16,
    product_id: u16,
    name: &'static str,
    channels: u8,
    leds_per_channel: u16,
    version: u8,
}

const fn model(
    vendor_id: u16,
    product_id: u16,
    name: &'static str,
    channels: u8,
    leds_per_channel: u16,
    version: u8,
) -> Model {
    Model {
        vendor_id,
        product_id,
        name,
        channels,
        leds_per_channel,
        version,
    }
}

const MODELS: [Model; 33] = [
    model(DRGB_V4_VID, 0x3608, "DeepRGB LED V4", 8, 512, 4),
    model(DRGB_V4_VID, 0x3616, "DeepRGB ULTRA V4F", 16, 256, 4),
    model(DRGB_V4_VID, 0x3628, "DeepRGB CORE V4F", 32, 256, 4),
    model(DRGB_V4_VID, 0x3636, "DeepRGB SIG V4F", 36, 256, 4),
    model(DRGB_V4_VID, 0x3204, "Airgoo AG-DRGB04", 4, 256, 4),
    model(DRGB_V4_VID, 0x3216, "Airgoo AG-DRGB16", 16, 256, 4),
    model(DRGB_V4_VID, 0x3F08, "Airgoo AG-DRGB08", 8, 256, 4),
    model(DRGB_V4_VID, 0x3F16, "Airgoo AG-F8-DRGB08", 8, 256, 4),
    model(DRGB_V4_VID, 0x3F28, "Airgoo AG-F12-DRGB16", 16, 256, 4),
    model(DRGB_V4_VID, 0x3208, "DeepRGB L8 V5", 8, 512, 4),
    model(DRGB_V4_VID, 0x3215, "DeepRGB U16 V5", 16, 256, 4),
    model(DRGB_V4_VID, 0x3217, "DeepRGB U16 V5F", 16, 256, 4),
    model(DRGB_V4_VID, 0x3228, "DeepRGB C16 V5", 32, 256, 4),
    model(DRGB_V4_VID, 0x3229, "DeepRGB C16 V5F", 32, 256, 4),
    model(DRGB_V4_VID, 0x3232, "DeepRGB S16 V5F", 32, 256, 4),
    model(DRGB_V3_VID, 0x1209, "DeepRGB LED", 8, 256, 3),
    model(DRGB_V3_VID, 0x1221, "DeepRGB Ultra V3", 16, 256, 3),
    model(DRGB_V3_VID, 0x1226, "DeepRGB CORE V3", 30, 256, 3),
    model(DRGB_V3_VID, 0x1408, "DeepRGB E8 F", 8, 132, 1),
    model(DRGB_V3_VID, 0x1407, "DeepRGB E8", 8, 132, 1),
    model(DRGB_V3_VID, 0x1416, "DeepRGB E16", 16, 132, 1),
    model(DRGB_V3_VID, 0x1410, "NEEDMAX 10 ELITE", 10, 132, 1),
    model(DRGB_V3_VID, 0x1412, "JPU ELITE", 12, 60, 1),
    model(DRGB_V2_VID, 0x1208, "DeepRGB LED Controller", 8, 256, 2),
    model(DRGB_V2_VID, 0x1220, "DeepRGB ULTRA", 16, 256, 2),
    model(DRGB_V2_VID, 0x1210, "DeepRGB SIG AB", 16, 256, 2),
    model(DRGB_V2_VID, 0x1211, "DeepRGB SIG CD", 6, 256, 2),
    model(DRGB_V2_VID, 0x1215, "DeepRGB Strimer Controller", 6, 256, 2),
    model(YICO_VID, 0x6077, "YICO 8 ELITE", 8, 256, 3),
    model(YICO_VID, 0x6078, "YICO 08 ELITE", 8, 256, 3),
    model(YICO_VID, 0x6079, "YICO 08 ELITE", 8, 132, 3),
    model(DRGB_V3_VID, 0x1614, "YICO 14 LCD", 14, 132, 1),
    model(DRGB_V4_VID, 0x1616, "YICO 16 ELITE", 16, 256, 4),
];

/// The model a hidraw node is, by vendor and product id.
fn model_for(info: &HidDeviceInfo) -> Option<&'static Model> {
    MODELS
        .iter()
        .find(|model| info.matches(model.vendor_id, model.product_id))
}

/// `DRGBController::GetChannelName`; empty for channels OpenRGB leaves
/// unnamed.
fn channel_name(channels: u8, channel: usize) -> String {
    let n = channel;

    if channels == 6 {
        match n {
            0 => "Strimer ATX1".to_string(),
            1 | 2 => format!("Channel C{n}"),
            3 => "Strimer GPU1".to_string(),
            4 | 5 => format!("Channel D{}", n - 3),
            _ => String::new(),
        }
    } else if channels == 10 || channels == 12 {
        format!("Channel {}", n + 1)
    } else if channels == 14 {
        match n {
            0..=3 => format!("LCD {}", n + 1),
            4 | 5 => format!("LED {}", n + 1),
            6..=15 => format!("ARGB {}", n - 5),
            _ => String::new(),
        }
    } else if n < 8 {
        format!("Channel A{}", n + 1)
    } else if n < 16 {
        format!("Channel B{}", n - 7)
    } else if channels == 30 {
        match n {
            16..=23 => format!("Channel C{}", n - 15),
            24..=29 => format!("Channel D{}", n - 23),
            _ => String::new(),
        }
    } else if n < 22 {
        format!("Channel C{}", n - 15)
    } else if n < 28 {
        format!("Channel D{}", n - 21)
    } else if n < 36 {
        format!("Channel E{}", n - 27)
    } else {
        String::new()
    }
}

fn push_rgb(buffer: &mut Vec<u8>, color: Rgb) {
    buffer.extend_from_slice(&[color.r, color.g, color.b]);
}

/// The LED counts and colour bytes of all channels, in channel order.
/// Stops after the channel that makes the total exceed `limit`, like
/// OpenRGB; channels after it keep a count of 0.
struct Frame {
    /// LED count per channel, 0 for channels that were not reached.
    counts: Vec<usize>,
    /// R, G, B per LED.
    data: Vec<u8>,
    leds: usize,
}

fn collect_frame(counts: &[usize], colors: &[Rgb], limit: usize) -> Frame {
    let mut frame = Frame {
        counts: vec![0; counts.len()],
        data: Vec::new(),
        leds: 0,
    };
    let mut offset = 0;

    for (channel, &count) in counts.iter().enumerate() {
        frame.counts[channel] = count;

        for color in colors.iter().skip(offset).take(count) {
            push_rgb(&mut frame.data, *color);
        }

        frame.leds += count;
        offset += count;

        if frame.leds > limit {
            break;
        }
    }

    frame
}

/// Protocol 4: `DRGBController::SendPacket`. Every report is 1025 bytes
/// with the report id 0 first.
fn v4_reports(counts: &[usize], colors: &[Rgb]) -> Vec<Vec<u8>> {
    let frame = collect_frame(counts, colors, V4_MAX_LEDS);
    let leds = frame.leds;
    let packets = if leds > V4_FIRST_PACKET_LEDS {
        let rest = leds - V4_FIRST_PACKET_LEDS;
        1 + rest / V4_PACKET_LEDS + usize::from(!rest.is_multiple_of(V4_PACKET_LEDS))
    } else {
        1
    };

    let mut payload = vec![0u8; V4_HEADER_LEN];

    for (channel, &count) in frame.counts.iter().enumerate().take(V4_HEADER_LEN / 2) {
        payload[channel * 2] = (count >> 8) as u8;
        payload[channel * 2 + 1] = count as u8;
    }

    payload.extend_from_slice(&frame.data);
    payload.resize(packets * V4_PAYLOAD_LEN, 0);

    // Per-report LED count, split into a high and a low byte
    let mut remaining = leds;
    let mut high = u8::from(remaining / 256 >= 1);
    let mut low = if remaining >= V4_FIRST_PACKET_LEDS {
        60
    } else {
        (remaining % 256) as u8
    };
    remaining = remaining.saturating_sub(V4_FIRST_PACKET_LEDS);

    let mut reports = Vec::with_capacity(packets);

    for index in 0..packets {
        let mut report = vec![0u8; 1025];
        report[1] = (index + 100) as u8;
        report[2] = (packets + 99) as u8;
        report[3] = high;
        report[4] = low;
        report[5..].copy_from_slice(&payload[index * V4_PAYLOAD_LEN..(index + 1) * V4_PAYLOAD_LEN]);
        reports.push(report);

        if remaining != 0 {
            high = u8::from(remaining / 256 >= 1);
            low = if remaining >= V4_PACKET_LEDS {
                84
            } else {
                (remaining % 256) as u8
            };
            remaining = remaining.saturating_sub(V4_PACKET_LEDS);
        }
    }

    reports
}

/// A 65-byte report: id 0, then `body` (at most 64 bytes) padded with 0.
fn short_report(body: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; 65];
    let length = body.len().min(64);
    report[1..=length].copy_from_slice(&body[..length]);
    report
}

/// Protocols 3 and 1 (`SendPacketFS` with 0x64 / 0x47): a header report
/// with the channel LED counts, then 21 LEDs per report. The last colour
/// report carries `array + offset + index` as its packet number, the
/// others `array + index` (as bytes, like OpenRGB).
fn fs_reports(
    counts: &[usize],
    colors: &[Rgb],
    command: u8,
    array: u8,
    last_offset: u8,
) -> Vec<Vec<u8>> {
    let frame = collect_frame(counts, colors, V3_MAX_LEDS);
    let mut header = [0u8; 64];
    header[0] = command;
    header[1] = 0xBB;

    for (channel, &count) in frame.counts.iter().enumerate() {
        if let Some(slot) = header.get_mut(channel * 2 + 2..channel * 2 + 4) {
            slot[0] = (count >> 8) as u8;
            slot[1] = count as u8;
        }
    }

    let mut reports = vec![short_report(&header)];
    let packets = frame.leds.div_ceil(V3_PACKET_LEDS);
    let mut data = frame.data;
    data.resize(packets * V3_PACKET_LEDS * 3, 0);

    for index in 0..packets {
        let packet_id = if index == packets - 1 {
            array.wrapping_add(last_offset).wrapping_add(index as u8)
        } else {
            array.wrapping_add(index as u8)
        };
        let mut report = vec![0u8; 65];
        report[1] = packet_id;
        report[2..].copy_from_slice(&data[index * 63..(index + 1) * 63]);
        reports.push(report);
    }

    reports
}

/// Protocol 2: per channel, reports of 20 LEDs.
fn v2_reports(counts: &[usize], colors: &[Rgb]) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();
    let mut offset = 0;

    for (channel, &count) in counts.iter().enumerate() {
        let count = count.min(256);
        let mut data = Vec::with_capacity(count * 3);

        for color in colors.iter().skip(offset).take(count) {
            push_rgb(&mut data, *color);
        }

        offset += counts[channel];
        let packets = count.div_ceil(V2_PACKET_LEDS);
        data.resize(packets * V2_PACKET_LEDS * 3, 0);

        for index in 0..packets {
            let mut body = [0u8; 64];
            body[0] = (index + 1) as u8;
            body[1] = packets as u8;
            body[2] = channel as u8;
            body[3] = 0xBB;
            body[4..].copy_from_slice(&data[index * 60..(index + 1) * 60]);
            reports.push(short_report(&body));
        }
    }

    reports
}

/// The reports that show `colors` (zones concatenated, `counts` LEDs per
/// zone) on a device of protocol `version`.
fn frame_reports(version: u8, counts: &[usize], colors: &[Rgb]) -> Vec<Vec<u8>> {
    match version {
        4 => v4_reports(counts, colors),
        3 => fs_reports(counts, colors, 0x60, 0x64, 100),
        2 => v2_reports(counts, colors),
        _ => fs_reports(counts, colors, 0x46, 0x47, 92),
    }
}

fn keepalive_report() -> Vec<u8> {
    short_report(&[KEEPALIVE_COMMAND])
}

/// What the device needs from the transport: output reports.
trait Output: Send + 'static {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Output for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }
}

struct Shared<T> {
    io: T,
    last_commit: Instant,
}

fn lock<T>(shared: &Mutex<Shared<T>>) -> MutexGuard<'_, Shared<T>> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The thread that keeps the controller out of its onboard effects.
struct Keepalive {
    stop: Sender<()>,
    handle: Option<JoinHandle<()>>,
}

impl Keepalive {
    fn start<T: Output>(shared: Arc<Mutex<Shared<T>>>) -> Keepalive {
        let (stop, signal) = mpsc::channel::<()>();
        let handle = thread::Builder::new()
            .name("drgb-keepalive".to_string())
            .spawn(move || {
                while let Err(RecvTimeoutError::Timeout) = signal.recv_timeout(KEEPALIVE_POLL) {
                    let mut guard = lock(&shared);

                    if guard.last_commit.elapsed() > KEEPALIVE_IDLE {
                        guard.last_commit = Instant::now();
                        // A write error ends nothing here; the next frame
                        // reports it to the caller.
                        let _ = guard.io.write_report(&keepalive_report());
                    }
                }
            })
            .ok();

        Keepalive { stop, handle }
    }
}

impl Drop for Keepalive {
    fn drop(&mut self) {
        let _ = self.stop.send(());

        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

struct DrgbDevice<T: Output> {
    info: DeviceInfo,
    version: u8,
    leds_per_channel: usize,
    shared: Arc<Mutex<Shared<T>>>,
    keepalive: Option<Keepalive>,
}

impl<T: Output> DrgbDevice<T> {
    fn new(info: DeviceInfo, model: &Model, io: T) -> DrgbDevice<T> {
        DrgbDevice {
            info,
            version: model.version,
            leds_per_channel: usize::from(model.leds_per_channel),
            shared: Arc::new(Mutex::new(Shared {
                io,
                last_commit: Instant::now(),
            })),
            keepalive: None,
        }
    }
}

/// Value of OpenRGB's "Direct" mode.
const MODE_DIRECT: u32 = 0xFFFF;

impl<T: Output> Device for DrgbDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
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
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            ))),
        }
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let counts: Vec<usize> = self.info.zones.iter().map(|zone| zone.led_count).collect();
        let total: usize = counts.iter().sum();

        if colors.len() != total {
            return Err(Error::config(format!(
                "{}: expected {total} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let reports = frame_reports(self.version, &counts, colors);
        let mut guard = lock(&self.shared);
        guard.last_commit = Instant::now();

        for report in &reports {
            guard
                .io
                .write_report(report)
                .map_err(|err| Error::io(format!("{}: writing a frame", self.info.name), err))?;
        }

        drop(guard);

        if self.keepalive.is_none() {
            self.keepalive = Some(Keepalive::start(Arc::clone(&self.shared)));
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get_mut(zone) else {
            return Err(Error::unsupported(format!(
                "{}: no zone {zone}",
                self.info.name
            )));
        };

        if leds > self.leds_per_channel {
            return Err(Error::config(format!(
                "{}: {} holds at most {} LEDs",
                self.info.name, info.name, self.leds_per_channel
            )));
        }

        info.led_count = leds;
        Ok(())
    }
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    let zones = (0..usize::from(model.channels))
        .map(|channel| {
            ZoneInfo::resizable(
                channel_name(model.channels, channel),
                0,
                0,
                usize::from(model.leds_per_channel),
            )
        })
        .collect();

    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: "DRGB".to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: "drgb".to_string(),
        zones,
    }
}

struct DrgbDriver;

impl Driver for DrgbDriver {
    fn name(&self) -> &'static str {
        "drgb"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| model_for(node).map(|model| (node.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut seen: Vec<String> = Vec::new();

        for (node, model) in nodes {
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

            let mut info = build_info(&node, model);
            let base = info.id.clone();
            let copies = seen.iter().filter(|id| **id == base).count();
            seen.push(base.clone());

            if copies > 0 {
                info.id = format!("{base}#{}", copies + 1);
            }

            ctx.log(format!(
                "{path}: {} ({} channels, protocol {})",
                model.name, model.channels, model.version
            ));
            devices.push(Box::new(DrgbDevice::new(info, model, io)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "DRGB Controller Device" to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "DRGB" || controller.description != "DRGB Controller Device" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let model = model_for(node)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let mut config = DeviceConfig::new(node.stable_id(), model.name, colors);
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

/// The drivers of this module.
pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DrgbDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::path::PathBuf;

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Vec<u8>>>>);

    impl Output for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(report.to_vec());
            Ok(())
        }
    }

    fn node(vendor_id: u16, product_id: u16, path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn mode_is_direct_only() {
        let io = Recorder::default();
        let model = model_for(&node(0x2486, 0x3616, "/dev/hidraw0")).unwrap();
        let mut device = DrgbDevice::new(
            build_info(&node(0x2486, 0x3616, "/dev/hidraw0"), model),
            model,
            io.clone(),
        );
        let modes = device.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);

        device.resize_zone(0, 2).unwrap();
        let settings = modes[0].defaults.clone();
        let colors = colors(2);
        device.set_mode(0, &settings, &colors).unwrap();
        let by_mode = io.0.lock().unwrap().clone();
        assert!(!by_mode.is_empty());

        io.0.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(*io.0.lock().unwrap(), by_mode);

        assert!(device.set_mode(1, &settings, &colors).is_err());
    }

    fn colors(count: usize) -> Vec<Rgb> {
        (0..count)
            .map(|i| Rgb::new(i as u8, (i + 1) as u8, (i + 2) as u8))
            .collect()
    }

    #[test]
    fn model_table_is_complete() {
        assert_eq!(MODELS.len(), 33);

        for (i, a) in MODELS.iter().enumerate() {
            for b in &MODELS[i + 1..] {
                assert!(
                    (a.vendor_id, a.product_id) != (b.vendor_id, b.product_id),
                    "duplicate {:04x}:{:04x}",
                    a.vendor_id,
                    a.product_id
                );
            }
        }

        let ultra = model_for(&node(0x2486, 0x3616, "/dev/hidraw0")).unwrap();
        assert_eq!(
            (ultra.name, ultra.channels, ultra.version),
            ("DeepRGB ULTRA V4F", 16, 4)
        );
        assert!(model_for(&node(0x2486, 0x1234, "/dev/hidraw0")).is_none());
        // The product ids of YICO 14 and YICO 16 sit under the DRGB ids
        assert!(model_for(&node(0x2023, 0x1614, "/dev/hidraw0")).is_some());
        assert!(model_for(&node(0x2486, 0x1616, "/dev/hidraw0")).is_some());
        assert!(model_for(&node(0x1368, 0x1616, "/dev/hidraw0")).is_none());
    }

    #[test]
    fn channel_names_follow_openrgb() {
        assert_eq!(channel_name(8, 0), "Channel A1");
        assert_eq!(channel_name(16, 15), "Channel B8");
        assert_eq!(channel_name(6, 0), "Strimer ATX1");
        assert_eq!(channel_name(6, 2), "Channel C2");
        assert_eq!(channel_name(6, 3), "Strimer GPU1");
        assert_eq!(channel_name(6, 5), "Channel D2");
        assert_eq!(channel_name(10, 9), "Channel 10");
        assert_eq!(channel_name(12, 0), "Channel 1");
        assert_eq!(channel_name(14, 3), "LCD 4");
        assert_eq!(channel_name(14, 5), "LED 6");
        assert_eq!(channel_name(14, 13), "ARGB 8");
        assert_eq!(channel_name(30, 16), "Channel C1");
        assert_eq!(channel_name(30, 29), "Channel D6");
        assert_eq!(channel_name(32, 21), "Channel C6");
        assert_eq!(channel_name(32, 22), "Channel D1");
        assert_eq!(channel_name(36, 35), "Channel E8");
    }

    #[test]
    fn v4_single_report() {
        let reports = v4_reports(&[2, 0, 1], &colors(3));
        assert_eq!(reports.len(), 1);
        let report = &reports[0];
        assert_eq!(report.len(), 1025);
        assert_eq!(&report[..5], &[0, 100, 100, 0, 3]);
        // header: counts per channel
        assert_eq!(&report[5..11], &[0, 2, 0, 0, 0, 1]);
        // LED data after the 72-byte header
        assert_eq!(&report[5 + 72..5 + 72 + 9], &[0, 1, 2, 1, 2, 3, 2, 3, 4]);
    }

    #[test]
    fn v4_multiple_reports() {
        let reports = v4_reports(&[256, 256], &colors(512));
        // 512 LEDs: 316 in the first report, 196 in the second
        assert_eq!(reports.len(), 2);
        assert_eq!(&reports[0][1..5], &[100, 101, 1, 60]);
        assert_eq!(&reports[1][1..5], &[101, 101, 0, 196]);
        // channel counts are 16 bit big endian
        assert_eq!(&reports[0][5..9], &[1, 0, 1, 0]);
        // LED 316 starts the second report
        let c = colors(512)[316];
        assert_eq!(&reports[1][5..8], &[c.r, c.g, c.b]);

        let reports = v4_reports(&[256, 256, 256, 256], &colors(1024));
        assert_eq!(reports.len(), 4);
        // (1024 - 316) = 708 = 340 + 340 + 28
        assert_eq!(&reports[0][3..5], &[1, 60]);
        assert_eq!(&reports[1][3..5], &[1, 84]);
        assert_eq!(&reports[2][3..5], &[1, 84]);
        assert_eq!(&reports[3][3..5], &[0, 28]);
    }

    #[test]
    fn v4_counts_above_255_are_kept() {
        let reports = v4_reports(&[300], &colors(300));
        assert_eq!(&reports[0][5..7], &[1, 44]);
        assert_eq!(&reports[0][3..5], &[1, 44]);
    }

    #[test]
    fn v3_header_and_packet_ids() {
        let reports = fs_reports(&[3, 22], &colors(25), 0x60, 0x64, 100);
        // header + ceil(25 / 21) = 2 colour reports
        assert_eq!(reports.len(), 3);
        assert_eq!(&reports[0][..8], &[0, 0x60, 0xBB, 0, 3, 0, 22, 0]);
        assert_eq!(reports[0].len(), 65);
        assert_eq!(reports[1][1], 0x64);
        assert_eq!(reports[2][1], 0x64 + 100 + 1);
        let c = colors(25);
        assert_eq!(&reports[1][2..5], &[c[0].r, c[0].g, c[0].b]);
        // the 22nd LED starts the second report
        assert_eq!(&reports[2][2..5], &[c[21].r, c[21].g, c[21].b]);
        // padding after the last LED
        assert!(reports[2][2 + 12..].iter().all(|&b| b == 0));
    }

    #[test]
    fn v1_uses_its_own_constants() {
        let reports = fs_reports(&[1], &colors(1), 0x46, 0x47, 92);
        assert_eq!(reports.len(), 2);
        assert_eq!(&reports[0][1..5], &[0x46, 0xBB, 0, 1]);
        assert_eq!(reports[1][1], 0x47 + 92);
    }

    #[test]
    fn v3_stops_after_the_channel_that_exceeds_1800() {
        let counts = [256usize; 10];
        let reports = fs_reports(&counts, &colors(2560), 0x60, 0x64, 100);
        // 8 channels = 2048 LEDs > 1800 stop after the 8th channel
        assert_eq!(reports[0][4], 0);
        assert_eq!(reports[0][3], 1);
        assert_eq!(&reports[0][17..19], &[1, 0]); // channel index 7
        assert_eq!(&reports[0][19..21], &[0, 0]); // channel index 8 not reached
        assert_eq!(reports.len(), 1 + 2048usize.div_ceil(21));
    }

    #[test]
    fn v2_reports_per_channel() {
        let reports = v2_reports(&[25, 0, 3], &colors(28));
        // channel 0: 2 packets, channel 1: none, channel 2: 1 packet
        assert_eq!(reports.len(), 3);
        assert_eq!(&reports[0][1..5], &[1, 2, 0, 0xBB]);
        assert_eq!(&reports[1][1..5], &[2, 2, 0, 0xBB]);
        assert_eq!(&reports[2][1..5], &[1, 1, 2, 0xBB]);
        let c = colors(28);
        assert_eq!(&reports[2][5..8], &[c[25].r, c[25].g, c[25].b]);
        // the 21st LED is the first of the second packet
        assert_eq!(&reports[1][5..8], &[c[20].r, c[20].g, c[20].b]);
    }

    #[test]
    fn keepalive_report_layout() {
        let report = keepalive_report();
        assert_eq!(report.len(), 65);
        assert_eq!(&report[..3], &[0, 0x65, 0]);
    }

    fn device(model_index: usize, recorder: &Recorder) -> DrgbDevice<Recorder> {
        let model = &MODELS[model_index];
        let info = build_info(
            &node(model.vendor_id, model.product_id, "/dev/hidraw3"),
            model,
        );
        DrgbDevice::new(info, model, recorder.clone())
    }

    #[test]
    fn device_sizes_zones_and_sends_a_frame() {
        let recorder = Recorder::default();
        // DeepRGB Ultra V3: 16 channels, 256 LEDs, protocol 3
        let mut device = device(16, &recorder);
        assert_eq!(device.info().zones.len(), 16);
        assert_eq!(device.info().led_count(), 0);
        assert_eq!(device.info().zones[0].resizable, Some((0, 256)));
        assert_eq!(device.info().zones[0].name, "Channel A1");

        device.resize_zone(0, 4).unwrap();
        device.resize_zone(9, 2).unwrap();
        assert!(device.resize_zone(1, 257).is_err());
        assert!(device.resize_zone(16, 1).is_err());
        assert_eq!(device.info().led_count(), 6);
        assert!(recorder.0.lock().unwrap().is_empty());

        assert!(device.set_colors(&colors(5)).is_err());
        device.set_colors(&colors(6)).unwrap();

        let written = recorder.0.lock().unwrap();
        assert_eq!(written.len(), 2);
        assert_eq!(&written[0][1..3], &[0x60, 0xBB]);
        assert_eq!(&written[0][3..5], &[0, 4]);
        assert_eq!(&written[0][3 + 18..5 + 18], &[0, 2]);
    }

    #[test]
    fn keepalive_runs_after_a_frame_and_stops_on_drop() {
        let recorder = Recorder::default();
        let mut device = device(0, &recorder);
        device.resize_zone(0, 1).unwrap();
        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert!(device.keepalive.is_some());
        let before = recorder.0.lock().unwrap().len();
        assert_eq!(before, 1);

        // The keepalive thread wakes every 300 ms; it sends after 500 ms
        thread::sleep(Duration::from_millis(1000));
        let sent = recorder.0.lock().unwrap().clone();
        assert!(
            sent.iter().skip(1).any(|r| r[1] == KEEPALIVE_COMMAND),
            "no keepalive in {} writes",
            sent.len()
        );

        drop(device);
        let after = recorder.0.lock().unwrap().len();
        thread::sleep(Duration::from_millis(700));
        assert_eq!(recorder.0.lock().unwrap().len(), after);
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![node(0x2486, 0x3616, "/dev/hidraw5")];
        let controller = OpenRgbController {
            name: "DeepRGB ULTRA V4F".to_string(),
            vendor: "DRGB".to_string(),
            description: "DRGB Controller Device".to_string(),
            location: "HID: /dev/hidraw5".to_string(),
            zones: vec![
                crate::openrgb::OpenRgbZone {
                    name: "Channel A1".to_string(),
                    leds_count: 2,
                    leds_min: 0,
                    leds_max: 256,
                },
                crate::openrgb::OpenRgbZone {
                    name: "Channel A2".to_string(),
                    leds_count: 1,
                    leds_min: 0,
                    leds_max: 256,
                },
            ],
            colors: colors(3),
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.zone_sizes, vec![2, 1]);
        assert_eq!(config.colors.len(), 3);

        let mut other = controller.clone();
        other.location = "HID: /dev/hidraw9".to_string();
        assert!(import_with(&other, &nodes).is_none());
        other.vendor = "Someone".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }
}
