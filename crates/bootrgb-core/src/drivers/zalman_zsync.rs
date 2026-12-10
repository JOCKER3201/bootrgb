// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Zalman Z Sync LED hub (USB `1C57:7ED0`): eight addressable RGB channels,
//! protocol of the Corsair Lighting Node Pro with eight channels.
//!
//! Ported from OpenRGB 1.1 `Controllers/ZalmanZSyncController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ZalmanZSyncController` (packets, direct and effect paths, keepalive) and
//! its RGB controller (eight "Addressable RGB Header N" zones of 0-40 LEDs).
//!
//! Detector, as `REGISTER_HID_DETECTOR("Zalman Z Sync", ..., 0x1C57,
//! 0x7ED0)`: vendor and product id only, every hidraw node of the device
//! (like OpenRGB, which also opens each of them). One detector.
//!
//! # Protocol
//!
//! 65 byte output reports (report id 0), each answered by a 17 byte input
//! report that is read and ignored: firmware request (0x02), direct colours
//! (0x32: channel, start, count, colour plane 0/1/2 for R/G/B, then the
//! bytes), commit (0x33, 0xFF), begin effect (0x34), effect config (0x35),
//! reset channel (0x37), port state (0x38: 1 = hardware effects, 2 =
//! software control).
//!
//! # LED counts
//!
//! The hub cannot report how many LEDs sit on a channel. Like OpenRGB, the
//! zones start with 0 LEDs and the size is configuration (`zone_sizes` in
//! the configuration file, `resize_zone` in the GUI); it is not written to
//! the device. Channels with 0 LEDs are not touched.
//!
//! # Colours
//!
//! A channel whose LEDs all have the same colour is shown with the hub's
//! hardware "Static" effect (reset, begin, port state 1, effect config mode
//! 0x04, commit), which the hub keeps by itself after the process ends.
//! Channels with different colours use the Direct path (port state 2,
//! planes of up to 50 LEDs, commit). The hub falls back to its rainbow if
//! it receives no commit for about 20 seconds in software mode, so a
//! keepalive thread sends a commit when the last one is older than 5 s,
//! like OpenRGB's (which checks every second) until the device is dropped.
//! After a one-shot `bootrgb apply` has exited, per-LED colours therefore
//! last only until the hub times out.
//!
//! # Modes
//!
//! The twelve modes of OpenRGB's RGB controller: Direct (dummy id 0xFFFF,
//! needs the entire device) and the hub's eleven hardware effects (Rainbow
//! Wave, Color Shift, Color Pulse, Color Wave, Static, Temperature, Visor,
//! Marquee, Blink, Sequential, Rainbow), which every channel also offers as
//! a zone mode (`zone_modes`, the same eleven). Speed 2 is slow, 1 medium
//! and 0 fast. An effect is OpenRGB's `SetChannelEffect` (reset, begin,
//! port state 1, effect config, commit) with the speed, the direction
//! (1 = right), the random flag and the mode colours (only in the
//! mode-specific colour mode; they start black as in OpenRGB); the
//! temperature thresholds stay 0. Like the colour path, channels with 0
//! LEDs are not touched, which OpenRGB would configure with an LED count of
//! 0. Hardware effects need no keepalive, so none is started for them. No
//! mode has an automatic-save flag and nothing is stored in the hub.
//!
//! Detection sends the firmware request (as OpenRGB's constructor does),
//! which does not change any state, also in a dry run.

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VID: u16 = 0x1C57;
const PID: u16 = 0x7ED0;

const PACKET_LEN: usize = 65;
const REPLY_LEN: usize = 17;
const REPLY_TIMEOUT: Duration = Duration::from_millis(100);

const PACKET_FIRMWARE: u8 = 0x02;
const PACKET_DIRECT: u8 = 0x32;
const PACKET_COMMIT: u8 = 0x33;
const PACKET_BEGIN: u8 = 0x34;
const PACKET_EFFECT_CONFIG: u8 = 0x35;
const PACKET_RESET: u8 = 0x37;
const PACKET_PORT_STATE: u8 = 0x38;

const PORT_STATE_HARDWARE: u8 = 0x01;
const PORT_STATE_SOFTWARE: u8 = 0x02;

const MODE_RAINBOW_WAVE: u8 = 0x00;
const MODE_COLOR_SHIFT: u8 = 0x01;
const MODE_COLOR_PULSE: u8 = 0x02;
const MODE_COLOR_WAVE: u8 = 0x03;
const MODE_STATIC: u8 = 0x04;
const MODE_TEMPERATURE: u8 = 0x05;
const MODE_VISOR: u8 = 0x06;
const MODE_MARQUEE: u8 = 0x07;
const MODE_BLINK: u8 = 0x08;
const MODE_SEQUENTIAL: u8 = 0x09;
const MODE_RAINBOW: u8 = 0x0A;
/// Dummy mode id of Direct (`ZALMAN_Z_SYNC_MODE_DIRECT`).
const MODE_DIRECT: u32 = 0xFFFF;

const SPEED_FAST: u32 = 0x00;
const SPEED_MEDIUM: u32 = 0x01;
const SPEED_SLOW: u32 = 0x02;

const CHANNELS: usize = 8;
const MAX_LEDS: usize = 40;
/// LEDs per direct packet.
const DIRECT_CHUNK: usize = 50;

/// Commit when the last one is older than this (the hub times out ~20 s).
const KEEPALIVE_AFTER: Duration = Duration::from_secs(5);
const KEEPALIVE_TICK: Duration = Duration::from_millis(50);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ZalmanZSync)]
}

/// Output/input report I/O, so the protocol can be tested without hardware.
trait Transport: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// Sends one packet and reads (and drops) the answer.
fn exchange(io: &mut dyn Transport, packet: &[u8; PACKET_LEN]) -> Result<[u8; REPLY_LEN], Error> {
    io.write(packet)
        .map_err(|err| Error::io("Zalman Z Sync write", err))?;

    let mut reply = [0u8; REPLY_LEN];
    io.read(&mut reply, REPLY_TIMEOUT)
        .map_err(|err| Error::io("Zalman Z Sync read", err))?;
    Ok(reply)
}

fn packet(id: u8, args: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[1] = id;
    packet[2..2 + args.len()].copy_from_slice(args);
    packet
}

fn firmware_request() -> [u8; PACKET_LEN] {
    packet(PACKET_FIRMWARE, &[])
}

/// `SendFirmwareRequest`'s interpretation of the answer.
fn firmware_version(reply: &[u8; REPLY_LEN]) -> String {
    if reply[3] < 112 {
        "0.7.1".to_string()
    } else {
        format!("{}.{}.{}", reply[2], reply[3] >> 4, reply[3] & 0x0F)
    }
}

/// The hub's effects as `SetupModes` pushes them to the device and to every
/// zone (everything but Direct).
fn effect_modes() -> Vec<ModeInfo> {
    let black = Rgb::BLACK;
    let timed = |name: &str, id: u8| {
        ModeInfo::new(name, u32::from(id)).with_speed(SPEED_SLOW, SPEED_FAST, SPEED_MEDIUM)
    };
    let sided = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Right);

    vec![
        sided(timed("Rainbow Wave", MODE_RAINBOW_WAVE)),
        timed("Color Shift", MODE_COLOR_SHIFT)
            .with_mode_colors(2, 2, &[black; 2])
            .with_random_colors(),
        timed("Color Pulse", MODE_COLOR_PULSE)
            .with_mode_colors(2, 2, &[black; 2])
            .with_random_colors(),
        sided(
            timed("Color Wave", MODE_COLOR_WAVE)
                .with_mode_colors(2, 2, &[black; 2])
                .with_random_colors(),
        ),
        ModeInfo::new("Static", u32::from(MODE_STATIC)).with_mode_colors(1, 1, &[black]),
        ModeInfo::new("Temperature", u32::from(MODE_TEMPERATURE)).with_mode_colors(
            3,
            3,
            &[black; 3],
        ),
        timed("Visor", MODE_VISOR)
            .with_mode_colors(2, 2, &[black; 2])
            .with_random_colors(),
        sided(
            timed("Marquee", MODE_MARQUEE)
                .with_mode_colors(1, 1, &[black])
                .with_random_colors(),
        ),
        timed("Blink", MODE_BLINK)
            .with_mode_colors(2, 2, &[black; 2])
            .with_random_colors(),
        sided(
            timed("Sequential", MODE_SEQUENTIAL)
                .with_mode_colors(1, 1, &[black])
                .with_random_colors(),
        ),
        timed("Rainbow", MODE_RAINBOW),
    ]
}

fn direct_packet(channel: u8, start: u8, plane: u8, values: &[u8]) -> [u8; PACKET_LEN] {
    let mut buffer = packet(PACKET_DIRECT, &[channel, start, values.len() as u8, plane]);
    buffer[6..6 + values.len()].copy_from_slice(values);
    buffer
}

fn commit_packet() -> [u8; PACKET_LEN] {
    packet(PACKET_COMMIT, &[0xFF])
}

/// `SendEffectConfig` as `SetChannelEffect` uses it: the LED count goes to
/// the `led_type` byte, the count byte stays 0.
fn effect_packet(
    channel: u8,
    num_leds: u8,
    mode: u8,
    speed: u8,
    direction: u8,
    random: bool,
    colors: [Rgb; 3],
) -> [u8; PACKET_LEN] {
    let mut buffer = packet(
        PACKET_EFFECT_CONFIG,
        &[
            channel,
            0,
            num_leds,
            mode,
            speed,
            direction,
            u8::from(random),
            0,
        ],
    );

    for (index, color) in colors.iter().enumerate() {
        buffer[0x0A + index * 3..0x0D + index * 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    // Temperatures 0, 0, 0 (0x13..0x18) stay zero
    buffer
}

/// `SetChannelEffect`.
#[allow(clippy::too_many_arguments)]
fn send_effect(
    io: &mut dyn Transport,
    shared: &Shared,
    channel: u8,
    num_leds: u8,
    mode: u8,
    speed: u8,
    direction: u8,
    random: bool,
    colors: [Rgb; 3],
) -> Result<(), Error> {
    exchange(io, &packet(PACKET_RESET, &[channel]))?;
    exchange(io, &packet(PACKET_BEGIN, &[channel]))?;
    exchange(
        io,
        &packet(PACKET_PORT_STATE, &[channel, PORT_STATE_HARDWARE]),
    )?;
    exchange(
        io,
        &effect_packet(channel, num_leds, mode, speed, direction, random, colors),
    )?;
    send_commit(io, shared)
}

/// `SetChannelEffect` with the Static mode and one colour.
fn send_static(
    io: &mut dyn Transport,
    shared: &Shared,
    channel: u8,
    num_leds: u8,
    color: Rgb,
) -> Result<(), Error> {
    send_effect(
        io,
        shared,
        channel,
        num_leds,
        MODE_STATIC,
        0,
        0,
        false,
        [color, Rgb::BLACK, Rgb::BLACK],
    )
}

/// `SetChannelLEDs`.
fn send_direct(
    io: &mut dyn Transport,
    shared: &Shared,
    channel: u8,
    colors: &[Rgb],
) -> Result<(), Error> {
    exchange(
        io,
        &packet(PACKET_PORT_STATE, &[channel, PORT_STATE_SOFTWARE]),
    )?;

    for (chunk_index, chunk) in colors.chunks(DIRECT_CHUNK).enumerate() {
        let start = (chunk_index * DIRECT_CHUNK) as u8;

        for plane in 0..3u8 {
            let values: Vec<u8> = chunk
                .iter()
                .map(|color| match plane {
                    0 => color.r,
                    1 => color.g,
                    _ => color.b,
                })
                .collect();
            exchange(io, &direct_packet(channel, start, plane, &values))?;
        }
    }

    send_commit(io, shared)
}

fn send_commit(io: &mut dyn Transport, shared: &Shared) -> Result<(), Error> {
    *shared
        .last_commit
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner()) = Instant::now();
    exchange(io, &commit_packet()).map(|_| ())
}

/// State shared with the keepalive thread.
struct Shared {
    io: Mutex<Box<dyn Transport>>,
    last_commit: Mutex<Instant>,
}

struct Keepalive {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Keepalive {
    fn start(shared: Arc<Shared>) -> Keepalive {
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let thread = thread::spawn(move || {
            while !flag.load(Ordering::Relaxed) {
                let age = shared
                    .last_commit
                    .lock()
                    .map(|last| last.elapsed())
                    .unwrap_or_default();

                if age > KEEPALIVE_AFTER {
                    if let Ok(mut io) = shared.io.lock() {
                        // A failed keepalive is retried at the next tick
                        let _ = send_commit(&mut **io, &shared);
                    }
                }

                thread::sleep(KEEPALIVE_TICK);
            }
        });

        Keepalive {
            stop,
            thread: Some(thread),
        }
    }
}

impl Drop for Keepalive {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);

        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

struct ZalmanDevice {
    info: DeviceInfo,
    shared: Arc<Shared>,
    keepalive: Option<Keepalive>,
}

impl ZalmanDevice {
    fn new(info: DeviceInfo, io: Box<dyn Transport>) -> ZalmanDevice {
        ZalmanDevice {
            info,
            shared: Arc::new(Shared {
                io: Mutex::new(io),
                last_commit: Mutex::new(Instant::now()),
            }),
            keepalive: None,
        }
    }

    /// `DeviceUpdateZoneMode` for one channel: the effect of `mode` with
    /// `settings`. Channels without LEDs are left alone.
    fn show_effect(
        &self,
        io: &mut dyn Transport,
        channel: usize,
        mode: &ModeInfo,
        settings: &ModeSettings,
    ) -> Result<(), Error> {
        let leds = self.info.zones[channel].led_count;

        if leds == 0 {
            return Ok(());
        }

        let mut colors = [Rgb::BLACK; 3];

        if settings.color_mode == ColorMode::ModeSpecific {
            for (slot, color) in colors.iter_mut().zip(&settings.colors) {
                *slot = *color;
            }
        }

        send_effect(
            io,
            &self.shared,
            channel as u8,
            leds as u8,
            mode.value as u8,
            settings.speed as u8,
            u8::from(settings.direction == Direction::Right),
            settings.color_mode == ColorMode::Random,
            colors,
        )
    }

    fn zones_info() -> Vec<ZoneInfo> {
        (1..=CHANNELS)
            .map(|channel| {
                ZoneInfo::resizable(format!("Addressable RGB Header {channel}"), 0, 0, MAX_LEDS)
            })
            .collect()
    }
}

impl Device for ZalmanDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let shared = self.shared.clone();
        let mut io = shared
            .io
            .lock()
            .map_err(|_| Error::protocol("Zalman Z Sync: the device lock is poisoned"))?;
        let mut start = 0;

        for (channel, zone) in self.info.zones.iter().enumerate() {
            let end = (start + zone.led_count).min(colors.len());
            let part = &colors[start.min(end)..end];
            start += zone.led_count;

            let Some(first) = part.first().copied() else {
                continue;
            };

            if part.iter().all(|color| *color == first) {
                send_static(&mut **io, &shared, channel as u8, part.len() as u8, first)?;
            } else {
                send_direct(&mut **io, &shared, channel as u8, part)?;
            }
        }

        drop(io);

        if self.keepalive.is_none() {
            self.keepalive = Some(Keepalive::start(self.shared.clone()));
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let mut modes = vec![ModeInfo::new("Direct", MODE_DIRECT)
            .with_per_led_colors()
            .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE)];
        modes.extend(effect_modes());
        modes
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index == 0 {
            return self.set_colors(colors);
        }

        let mode = effect_modes()
            .into_iter()
            .nth(index - 1)
            .ok_or_else(|| Error::unsupported(format!("Zalman Z Sync: no mode {index}")))?;
        let shared = self.shared.clone();
        let mut io = shared
            .io
            .lock()
            .map_err(|_| Error::protocol("Zalman Z Sync: the device lock is poisoned"))?;

        for channel in 0..self.info.zones.len() {
            self.show_effect(&mut **io, channel, &mode, settings)?;
        }

        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone < self.info.zones.len() {
            effect_modes()
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        if zone >= self.info.zones.len() {
            return Err(Error::unsupported(format!("Zalman Z Sync: no zone {zone}")));
        }

        let mode = effect_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("Zalman Z Sync: no zone mode {index}")))?;
        let shared = self.shared.clone();
        let mut io = shared
            .io
            .lock()
            .map_err(|_| Error::protocol("Zalman Z Sync: the device lock is poisoned"))?;

        self.show_effect(&mut **io, zone, &mode, settings)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let name = self.info.name.clone();
        let target = self
            .info
            .zones
            .get_mut(zone)
            .ok_or_else(|| Error::unsupported(format!("{name}: no zone {zone}")))?;

        if leds > MAX_LEDS {
            return Err(Error::unsupported(format!(
                "{name}: a channel holds at most {MAX_LEDS} LEDs"
            )));
        }

        target.led_count = leds;
        Ok(())
    }
}

struct ZalmanZSync;

impl Driver for ZalmanZSync {
    fn name(&self) -> &'static str {
        "zalman_zsync"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| info.matches(VID, PID))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            match exchange(&mut io, &firmware_request()) {
                Ok(reply) => ctx.log(format!("{path}: firmware {}", firmware_version(&reply))),
                Err(err) => ctx.log(format!("{path}: firmware request failed: {err}")),
            }

            let base = node.stable_id();
            let taken = devices
                .iter()
                .filter(|found| {
                    found.info().id == base || found.info().id.starts_with(&format!("{base}#"))
                })
                .count();
            let id = if taken == 0 {
                base
            } else {
                format!("{base}#{}", taken + 1)
            };

            devices.push(Box::new(ZalmanDevice::new(
                device_info(&node, id, self.name()),
                Box::new(io),
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn device_info(node: &HidDeviceInfo, id: String, driver: &str) -> DeviceInfo {
    DeviceInfo {
        id,
        name: "Zalman Z Sync".to_string(),
        vendor: "Zalman".to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: driver.to_string(),
        zones: ZalmanDevice::zones_info(),
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != "Zalman Z Sync" || controller.vendor != "Zalman" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && node.matches(VID, PID))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(node.stable_id(), controller.name.clone(), colors)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use std::path::PathBuf;

    type Written = Arc<Mutex<Vec<[u8; PACKET_LEN]>>>;

    struct Fake {
        written: Written,
    }

    impl Transport for Fake {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            let mut packet = [0u8; PACKET_LEN];
            packet.copy_from_slice(data);
            self.written.lock().unwrap().push(packet);
            Ok(data.len())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            buffer.fill(0);
            Ok(0)
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VID,
            product_id: PID,
            interface_number: Some(0),
            serial: String::new(),
            name: "Zalman Z Sync".into(),
            manufacturer: "Zalman".into(),
            product: "Z Sync".into(),
            physical_path: "usb-0000:0d:00.0-6/input0".into(),
            usages: Vec::new(),
        }
    }

    fn device() -> (ZalmanDevice, Written) {
        let written: Written = Arc::default();
        let device = ZalmanDevice::new(
            device_info(&node(), node().stable_id(), "zalman_zsync"),
            Box::new(Fake {
                written: written.clone(),
            }),
        );
        (device, written)
    }

    #[test]
    fn packet_layouts() {
        let request = firmware_request();
        assert_eq!(request.len(), 65);
        assert_eq!(&request[..3], &[0, 0x02, 0]);

        let direct = direct_packet(2, 50, 1, &[7, 8, 9]);
        assert_eq!(&direct[..9], &[0, 0x32, 2, 50, 3, 1, 7, 8, 9]);

        let commit = commit_packet();
        assert_eq!(&commit[..4], &[0, 0x33, 0xFF, 0]);

        let effect = effect_packet(
            3,
            12,
            MODE_STATIC,
            0,
            0,
            false,
            [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)],
        );
        assert_eq!(
            &effect[..0x13],
            &[0, 0x35, 3, 0, 12, 4, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9]
        );
        assert!(effect[0x13..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn firmware_strings() {
        let mut reply = [0u8; REPLY_LEN];
        reply[2] = 1;
        reply[3] = 100;
        assert_eq!(firmware_version(&reply), "0.7.1");
        reply[3] = 0x23 + 112;
        assert_eq!(firmware_version(&reply), "1.9.3");
    }

    fn colour_traffic(
        device: &mut ZalmanDevice,
        written: &Written,
        colors: &[Rgb],
    ) -> Vec<[u8; PACKET_LEN]> {
        written.lock().unwrap().clear();
        device.set_colors(colors).unwrap();
        std::mem::take(&mut *written.lock().unwrap())
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // Channel 1: one colour (the static effect), channel 2: per-LED
        // colours (software control)
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
        ];
        let resize = |device: &mut ZalmanDevice| {
            device.resize_zone(0, 2).unwrap();
            device.resize_zone(1, 2).unwrap();
        };

        let (mut fresh, fresh_written) = device();
        resize(&mut fresh);
        let expected = colour_traffic(&mut fresh, &fresh_written, &colors);
        assert!(!expected.is_empty());

        let (mut device, written) = device();
        resize(&mut device);
        let effects = effect_modes();

        // A device-wide effect (mode 0 is Direct, so the effects start at 1)
        let index = 1 + find_mode(&effects, "Rainbow Wave").unwrap();
        let settings = effects[index - 1].settings(&ModeChoice::new("Rainbow Wave"));
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(colour_traffic(&mut device, &written, &colors), expected);

        // A zone effect on each of the channels
        for zone in 0..2 {
            let index = find_mode(&effects, "Blink").unwrap();
            let settings = effects[index].settings(&ModeChoice::new("Blink"));
            device.set_zone_mode(zone, index, &settings, &[]).unwrap();
            assert_eq!(colour_traffic(&mut device, &written, &colors), expected);
        }

        // The colour path of channel 1 is the static effect, channel 2's is
        // software control (port state 2)
        let port_states: Vec<(u8, u8)> = expected
            .iter()
            .filter(|packet| packet[1] == PACKET_PORT_STATE)
            .map(|packet| (packet[2], packet[3]))
            .collect();
        assert_eq!(
            port_states,
            [(0, PORT_STATE_HARDWARE), (1, PORT_STATE_SOFTWARE)]
        );
    }

    #[test]
    fn set_colors_after_zone_mode_ends_the_effect() {
        // Every zone effect on one channel, each followed by colours: the
        // colour traffic must be that of a fresh instance
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        let (mut fresh, fresh_written) = device();
        fresh.resize_zone(0, 2).unwrap();
        let expected = colour_traffic(&mut fresh, &fresh_written, &colors);
        assert!(!expected.is_empty());

        let (mut device, written) = device();
        device.resize_zone(0, 2).unwrap();
        let effects = device.zone_modes(0);
        assert!(!effects.is_empty());
        for (index, mode) in effects.iter().enumerate() {
            let settings = mode.settings(&ModeChoice::new(&mode.name));
            device.set_zone_mode(0, index, &settings, &colors).unwrap();
            assert_eq!(
                colour_traffic(&mut device, &written, &colors),
                expected,
                "after zone mode {}",
                mode.name
            );
        }
    }

    #[test]
    fn zones_start_empty_and_resize() {
        let (mut device, _) = device();

        assert_eq!(device.info().zones.len(), 8);
        assert_eq!(device.info().zones[0].name, "Addressable RGB Header 1");
        assert_eq!(device.info().zones[7].resizable, Some((0, 40)));
        assert_eq!(device.info().led_count(), 0);

        device.resize_zone(2, 30).unwrap();
        assert_eq!(device.info().zones[2].led_count, 30);
        assert!(device.resize_zone(2, 41).is_err());
        assert!(device.resize_zone(8, 1).is_err());
    }

    #[test]
    fn empty_channels_are_not_touched() {
        let (mut device, written) = device();
        device.set_colors(&[]).unwrap();
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn uniform_channel_uses_static_effect() {
        let (mut device, written) = device();
        device.resize_zone(1, 10).unwrap();
        device.set_colors(&[Rgb::new(10, 20, 30); 10]).unwrap();

        let written = written.lock().unwrap();
        let ids: Vec<u8> = written.iter().map(|packet| packet[1]).collect();
        assert_eq!(ids, [0x37, 0x34, 0x38, 0x35, 0x33]);
        assert_eq!(&written[0][2..3], &[1]);
        assert_eq!(&written[2][2..4], &[1, PORT_STATE_HARDWARE]);
        assert_eq!(&written[3][2..9], &[1, 0, 10, MODE_STATIC, 0, 0, 0]);
        assert_eq!(&written[3][0x0A..0x0D], &[10, 20, 30]);
    }

    #[test]
    fn mixed_channel_uses_direct_planes() {
        let (mut device, written) = device();
        device.resize_zone(0, 3).unwrap();
        device
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)])
            .unwrap();

        let written = written.lock().unwrap();
        let ids: Vec<u8> = written.iter().map(|packet| packet[1]).collect();
        assert_eq!(ids, [0x38, 0x32, 0x32, 0x32, 0x33]);
        assert_eq!(&written[0][2..4], &[0, PORT_STATE_SOFTWARE]);
        assert_eq!(&written[1][2..9], &[0, 0, 3, 0, 1, 4, 7]);
        assert_eq!(&written[2][2..9], &[0, 0, 3, 1, 2, 5, 8]);
        assert_eq!(&written[3][2..9], &[0, 0, 3, 2, 3, 6, 9]);
    }

    #[test]
    fn long_channels_are_chunked_by_fifty() {
        let shared = Shared {
            io: Mutex::new(Box::new(Fake {
                written: Arc::default(),
            })),
            last_commit: Mutex::new(Instant::now()),
        };
        let written: Written = Arc::default();
        let mut io = Fake {
            written: written.clone(),
        };
        let colors: Vec<Rgb> = (0..120).map(|n| Rgb::new(n, 0, 0)).collect();

        send_direct(&mut io, &shared, 5, &colors).unwrap();

        let written = written.lock().unwrap();
        let direct: Vec<&[u8; PACKET_LEN]> =
            written.iter().filter(|packet| packet[1] == 0x32).collect();
        assert_eq!(direct.len(), 9);
        assert_eq!(&direct[0][2..6], &[5, 0, 50, 0]);
        assert_eq!(&direct[3][2..6], &[5, 50, 50, 0]);
        assert_eq!(&direct[6][2..6], &[5, 100, 20, 0]);
        assert_eq!(direct[6][6 + 19], 119);
    }

    fn choose(modes: &[ModeInfo], choice: ModeChoice) -> (usize, ModeSettings) {
        let index = find_mode(modes, &choice.name).unwrap();
        (index, modes[index].settings(&choice))
    }

    #[test]
    fn modes_follow_openrgb() {
        let (device, _) = device();
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert!(check_modes(&device.zone_modes(0)).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Rainbow Wave",
                "Color Shift",
                "Color Pulse",
                "Color Wave",
                "Static",
                "Temperature",
                "Visor",
                "Marquee",
                "Blink",
                "Sequential",
                "Rainbow",
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0xFFFF, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);

        let direct = &modes[0];
        assert!(direct.requires_entire_device());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);

        let wave = &modes[1];
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (2, 0, 1)
        );
        assert_eq!(wave.defaults.direction, Direction::Right);
        assert_eq!(wave.defaults.color_mode, ColorMode::None);

        let shift = &modes[2];
        assert_eq!((shift.colors_min, shift.colors_max), (2, 2));
        assert_eq!(shift.defaults.colors, vec![Rgb::BLACK; 2]);
        assert!(shift.color_modes().contains(&ColorMode::Random));
        assert_eq!(shift.defaults.color_mode, ColorMode::ModeSpecific);

        let temperature = &modes[6];
        assert_eq!((temperature.colors_min, temperature.colors_max), (3, 3));
        assert!(!temperature.has_speed());
        assert!(modes[11].color_modes() == [ColorMode::None]);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));

        // Every channel has the effects, without Direct
        let zone_modes = device.zone_modes(7);
        assert_eq!(zone_modes, modes[1..]);
        assert!(device.zone_modes(8).is_empty());
    }

    #[test]
    fn effect_sends_openrgb_sequence_to_every_channel_with_leds() {
        let (mut device, written) = device();
        device.resize_zone(1, 10).unwrap();
        device.resize_zone(3, 4).unwrap();

        let modes = device.modes();
        let (index, settings) = choose(
            &modes,
            ModeChoice {
                speed: Some(SPEED_FAST),
                direction: Some(Direction::Right),
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::new("Color Wave")
            },
        );
        device.set_mode(index, &settings, &[]).unwrap();

        let written = written.lock().unwrap();
        let ids: Vec<u8> = written.iter().map(|packet| packet[1]).collect();
        assert_eq!(
            ids,
            [0x37, 0x34, 0x38, 0x35, 0x33, 0x37, 0x34, 0x38, 0x35, 0x33]
        );
        assert_eq!(&written[2][2..4], &[1, PORT_STATE_HARDWARE]);
        // channel, count 0, LED count, mode, speed, direction, random, 0
        assert_eq!(&written[3][2..10], &[1, 0, 10, 3, 0, 1, 0, 0]);
        assert_eq!(&written[3][0x0A..0x13], &[1, 2, 3, 4, 5, 6, 0, 0, 0]);
        assert_eq!(&written[8][2..10], &[3, 0, 4, 3, 0, 1, 0, 0]);
        // No keepalive for hardware effects
        assert!(device.keepalive.is_none());
    }

    #[test]
    fn random_colors_zero_the_mode_colors() {
        let (mut device, written) = device();
        device.resize_zone(0, 5).unwrap();

        let modes = device.modes();
        let (index, settings) = choose(
            &modes,
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                colors: Some(vec![Rgb::new(9, 9, 9)]),
                ..ModeChoice::new("Sequential")
            },
        );
        device.set_mode(index, &settings, &[]).unwrap();

        let written = written.lock().unwrap();
        // Medium speed, direction right (the default), random
        assert_eq!(&written[3][2..10], &[0, 0, 5, 9, 1, 1, 1, 0]);
        assert!(written[3][0x0A..0x13].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn colorless_and_directionless_effects() {
        let (mut device, written) = device();
        device.resize_zone(2, 8).unwrap();

        let modes = device.modes();
        let (index, settings) = choose(&modes, ModeChoice::new("Rainbow"));
        device.set_mode(index, &settings, &[]).unwrap();
        assert_eq!(
            &written.lock().unwrap()[3][2..10],
            &[2, 0, 8, 10, 1, 0, 0, 0]
        );

        written.lock().unwrap().clear();
        let (index, settings) = choose(
            &modes,
            ModeChoice {
                colors: Some(vec![
                    Rgb::new(1, 1, 1),
                    Rgb::new(2, 2, 2),
                    Rgb::new(3, 3, 3),
                ]),
                ..ModeChoice::new("Temperature")
            },
        );
        device.set_mode(index, &settings, &[]).unwrap();
        let written = written.lock().unwrap();
        // No speed: 0; the three colours; the temperatures stay zero
        assert_eq!(&written[3][2..10], &[2, 0, 8, 5, 0, 0, 0, 0]);
        assert_eq!(&written[3][0x0A..0x13], &[1, 1, 1, 2, 2, 2, 3, 3, 3]);
        assert!(written[3][0x13..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn zone_mode_touches_only_its_channel() {
        let (mut device, written) = device();
        device.resize_zone(0, 6).unwrap();
        device.resize_zone(4, 12).unwrap();

        let zone_modes = device.zone_modes(4);
        let (index, settings) = choose(
            &zone_modes,
            ModeChoice {
                colors: Some(vec![Rgb::new(200, 100, 50)]),
                ..ModeChoice::new("Static")
            },
        );
        device.set_zone_mode(4, index, &settings, &[]).unwrap();

        let written = written.lock().unwrap();
        let ids: Vec<u8> = written.iter().map(|packet| packet[1]).collect();
        assert_eq!(ids, [0x37, 0x34, 0x38, 0x35, 0x33]);
        assert_eq!(&written[3][2..10], &[4, 0, 12, 4, 0, 0, 0, 0]);
        assert_eq!(&written[3][0x0A..0x0D], &[200, 100, 50]);
        drop(written);

        assert!(device
            .set_zone_mode(8, 0, &ModeSettings::default(), &[])
            .is_err());
        assert!(device
            .set_zone_mode(0, 11, &ModeSettings::default(), &[])
            .is_err());
    }

    #[test]
    fn empty_channels_get_no_effect() {
        let (mut device, written) = device();
        let modes = device.modes();
        let (index, settings) = choose(&modes, ModeChoice::new("Rainbow"));

        device.set_mode(index, &settings, &[]).unwrap();
        device.set_zone_mode(0, 10, &settings, &[]).unwrap();
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn direct_mode_follows_set_colors() {
        let (mut device, written) = device();
        device.resize_zone(0, 3).unwrap();
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

        let modes = device.modes();
        let (index, settings) = choose(&modes, ModeChoice::new("Direct"));
        device.set_mode(index, &settings, &colors).unwrap();

        let ids: Vec<u8> = written.lock().unwrap().iter().map(|p| p[1]).collect();
        assert_eq!(ids, [0x38, 0x32, 0x32, 0x32, 0x33]);
        assert!(device.keepalive.is_some());
        assert!(device.set_mode(modes.len(), &settings, &colors).is_err());
    }

    #[test]
    fn keepalive_stops_with_the_device() {
        let (mut device, _) = device();
        device.resize_zone(0, 1).unwrap();
        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert!(device.keepalive.is_some());

        let started = Instant::now();
        drop(device);
        assert!(started.elapsed() < Duration::from_secs(1));
    }

    #[test]
    fn imports_openrgb_controller() {
        let controller = OpenRgbController {
            name: "Zalman Z Sync".into(),
            vendor: "Zalman".into(),
            location: "HID: /dev/hidraw4".into(),
            zones: vec![
                crate::openrgb::OpenRgbZone {
                    leds_count: 12,
                    ..Default::default()
                };
                8
            ],
            colors: vec![Rgb::new(1, 2, 3); 96],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[node()]).unwrap();

        assert_eq!(config.id, "hid:1c57:7ed0:usb-0000:0d:00.0-6");
        assert_eq!(config.zone_sizes, vec![12; 8]);
        assert_eq!(config.colors.len(), 96);
        assert!(import_with(&controller, &[]).is_none());
    }
}
