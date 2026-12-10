// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Thermaltake Riing fan controllers: the original Riing hub (PIDs
//! 0x1FA5-0x1FB5), the Riing Quad (0x2260-0x2270, 0x232B) and the Riing Trio
//! (0x2135-0x213F, 0x2141-0x2145). Vendor id 0x264A.
//!
//! Ported from OpenRGB 1.1 `Controllers/ThermaltakeRiingController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ThermaltakeRiingController`, `ThermaltakeRiingQuadController` and
//! `ThermaltakeRiingTrioController` with their RGB controllers. All 51
//! `REGISTER_HID_DETECTOR(vid, pid)` entries are covered (no interface and
//! no usage filter, like OpenRGB).
//!
//! Layout: five fan headers per controller ("Thermaltake Fan Header N"),
//! each a resizable zone whose LED count starts at 0, exactly like OpenRGB
//! (the user sizes the zones to the attached fans: up to 20 LEDs on the
//! Riing, 60 on the Quad, 54 on the Trio). Colours go out as GRB.
//!
//! Protocol (report id 0, so byte 0 of every write is 0):
//! - Riing: 65-byte packets `00 32 52 <port> <mode + speed> <GRB ...>`
//!   followed by a read with a 100 ms timeout. Direct mode is 0x18 (per
//!   LED), speed 0.
//! - Quad: 193-byte packets with the same header (mode 0x24); the
//!   controller drops back to its own effect unless it receives a packet
//!   every few seconds, so a keep-alive thread resends all five channel
//!   buffers every 3 s as long as the device object is alive.
//! - Trio: 65-byte packets `00 32 52 <port> 24 03 <chunk> 00 <19 GRB
//!   triplets>`, two to three chunks per channel (chunk ids 1..); channels
//!   without LEDs are skipped.
//!
//! Detection is read-only: it only matches ids. OpenRGB sends the init
//! packet `00 FE 33` (and, on the Riing, a firmware version query) from the
//! controller constructor; here the init packet goes out lazily, right
//! before the first colour write, so a dry run or a plain `bootrgb list`
//! writes nothing. The firmware version query is not ported (information
//! only, nothing in the device model carries it).
//!
//! Lighting modes: the original Riing has OpenRGB's eight (Direct, Static,
//! Flow, Spectrum, Ripple, Blink, Pulse, Wave); `set_mode` sends, for every
//! channel, the packet `00 32 52 <port> <mode + speed> <GRB ...>` with the
//! channel's colours, like `DeviceUpdateMode` does (the speed is a 0-3 value
//! added to the mode byte; every mode packet repeats the colours). The Quad
//! and the Trio only have OpenRGB's "Direct" mode. Nothing is saved (the
//! protocol has no save command, OpenRGB flags the controller `@save :x:`).
//! One deviation: OpenRGB's "Static" mode (`0x19`) takes no colour from its
//! mode colour, it just sends whatever the zones hold; here the mode's own
//! colour goes to every LED so the mode shows what the user chose.
//!
//! Differences from OpenRGB, all on the safe side: the Quad's channel
//! buffer is cleared before new colours are copied in (OpenRGB leaves the
//! tail of a longer previous colour list in place), and writes are limited
//! to the zone maximum of each controller.

use std::collections::HashSet;
use std::io;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const THERMALTAKE_VID: u16 = 0x264A;

/// Fan headers of every controller.
const CHANNELS: usize = 5;

const RIING_PIDS: [u16; 17] = [
    0x1FA5, 0x1FA6, 0x1FA7, 0x1FA8, 0x1FA9, 0x1FAA, 0x1FAB, 0x1FAC, 0x1FAD, 0x1FAE, 0x1FAF, 0x1FB0,
    0x1FB1, 0x1FB2, 0x1FB3, 0x1FB4, 0x1FB5,
];

const QUAD_PIDS: [u16; 18] = [
    0x2260, 0x2261, 0x2262, 0x2263, 0x2264, 0x2265, 0x2266, 0x2267, 0x2268, 0x2269, 0x226A, 0x226B,
    0x226C, 0x226D, 0x226E, 0x226F, 0x2270, 0x232B,
];

const TRIO_PIDS: [u16; 16] = [
    0x2135, 0x2136, 0x2137, 0x2138, 0x2139, 0x213A, 0x213B, 0x213C, 0x213D, 0x213E, 0x213F, 0x2141,
    0x2142, 0x2143, 0x2144, 0x2145,
];

/// Riing mode bytes (`THERMALTAKE_MODE_*`); the speed (0-3) is added.
const RIING_MODE_FLOW: u8 = 0x00;
const RIING_MODE_SPECTRUM: u8 = 0x04;
const RIING_MODE_RIPPLE: u8 = 0x08;
const RIING_MODE_BLINK: u8 = 0x0C;
const RIING_MODE_PULSE: u8 = 0x10;
const RIING_MODE_WAVE: u8 = 0x14;
/// Riing "per LED" mode byte (`THERMALTAKE_MODE_PER_LED`).
const RIING_MODE_PER_LED: u8 = 0x18;
/// Riing "full" mode byte (`THERMALTAKE_MODE_FULL`): one colour.
const RIING_MODE_FULL: u8 = 0x19;
/// `THERMALTAKE_SPEED_*`: the slowest and fastest effect speeds and the
/// default.
const RIING_SPEED_SLOW: u32 = 0x03;
const RIING_SPEED_NORMAL: u32 = 0x02;
const RIING_SPEED_EXTREME: u32 = 0x00;
/// Quad and Trio direct mode byte.
const DIRECT_MODE: u8 = 0x24;

const RIING_PACKET: usize = 65;
const RIING_READ_TIMEOUT: Duration = Duration::from_millis(100);
const RIING_MAX_LEDS: usize = 20;

const QUAD_PACKET: usize = 193;
const QUAD_READ_TIMEOUT: Duration = Duration::from_millis(250);
const QUAD_MAX_LEDS: usize = 60;
const QUAD_KEEPALIVE: Duration = Duration::from_secs(3);
const QUAD_KEEPALIVE_TICK: Duration = Duration::from_secs(1);

const TRIO_PACKET: usize = 65;
const TRIO_READ_TIMEOUT: Duration = Duration::from_millis(250);
const TRIO_MAX_LEDS: usize = 54;
/// Colours per Trio chunk.
const TRIO_CHUNK_LEDS: usize = 19;
const TRIO_CHUNK_ID_BYTE: usize = 6;
const TRIO_DATA_BYTE: usize = 8;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(RiingDriver(Variant::Riing)),
        Box::new(RiingDriver(Variant::Quad)),
        Box::new(RiingDriver(Variant::Trio)),
    ]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Variant {
    Riing,
    Quad,
    Trio,
}

impl Variant {
    fn driver_name(self) -> &'static str {
        match self {
            Variant::Riing => "thermaltake_riing",
            Variant::Quad => "thermaltake_riing_quad",
            Variant::Trio => "thermaltake_riing_trio",
        }
    }

    fn pids(self) -> &'static [u16] {
        match self {
            Variant::Riing => &RIING_PIDS,
            Variant::Quad => &QUAD_PIDS,
            Variant::Trio => &TRIO_PIDS,
        }
    }

    /// OpenRGB's controller description, used to recognise profile entries.
    fn openrgb_description(self) -> &'static str {
        match self {
            Variant::Riing => "Thermaltake Riing Device",
            Variant::Quad => "Thermaltake Riing Quad Device",
            Variant::Trio => "Thermaltake Riing Trio Device",
        }
    }

    fn max_leds(self) -> usize {
        match self {
            Variant::Riing => RIING_MAX_LEDS,
            Variant::Quad => QUAD_MAX_LEDS,
            Variant::Trio => TRIO_MAX_LEDS,
        }
    }

    /// Product name as OpenRGB shows it.
    fn product_name(self, node: &HidDeviceInfo) -> String {
        match self {
            Variant::Riing => "Thermaltake Riing".to_string(),
            Variant::Trio => "Thermaltake Trio".to_string(),
            Variant::Quad => {
                // OpenRGB: HID manufacturer string + " " + product string
                let name = format!("{} {}", node.manufacturer, node.product);
                let name = name.trim();

                if name.is_empty() {
                    "Thermaltake Riing Quad".to_string()
                } else {
                    name.to_string()
                }
            }
        }
    }

    fn matches(self, node: &HidDeviceInfo) -> bool {
        node.vendor_id == THERMALTAKE_VID && self.pids().contains(&node.product_id)
    }
}

/// Transport abstraction so the packet builders can be tested.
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

fn write_error(err: io::Error) -> Error {
    Error::io("writing to the Thermaltake controller", err)
}

/// Writes one report of `len` bytes with `bytes` at the start and zeros after.
fn write_padded<T: Transport>(io: &mut T, len: usize, bytes: &[u8]) -> Result<(), Error> {
    let mut packet = vec![0u8; len];
    packet[..bytes.len()].copy_from_slice(bytes);
    io.write_report(&packet).map(|_| ()).map_err(write_error)
}

/// The `00 FE 33` init packet and the reply read that follows it.
fn send_init<T: Transport>(io: &mut T, len: usize, timeout: Duration) -> Result<(), Error> {
    write_padded(io, len, &[0x00, 0xFE, 0x33])?;
    let mut reply = vec![0u8; len];
    // The answer carries nothing we use; OpenRGB only drains it
    let _ = io.read_report(&mut reply, timeout);
    Ok(())
}

/// GRB bytes of a colour list (the Riing family's colour order).
fn grb_bytes(colors: &[Rgb]) -> Vec<u8> {
    colors.iter().flat_map(|c| [c.g, c.r, c.b]).collect()
}

fn zones_for(variant: Variant) -> Vec<ZoneInfo> {
    (1..=CHANNELS)
        .map(|n| {
            ZoneInfo::resizable(
                format!("Thermaltake Fan Header {n}"),
                0,
                0,
                variant.max_leds(),
            )
        })
        .collect()
}

fn build_info(variant: Variant, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: variant.product_name(node),
        vendor: "Thermaltake".to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: variant.driver_name().to_string(),
        zones: zones_for(variant),
    }
}

/// Checks a resize request against the zone limits and applies it.
fn resize(info: &mut DeviceInfo, zone: usize, leds: usize) -> Result<(), Error> {
    let entry = info
        .zones
        .get_mut(zone)
        .ok_or_else(|| Error::config(format!("{}: no zone {zone}", info.name)))?;
    let (min, max) = entry
        .resizable
        .ok_or_else(|| Error::unsupported(format!("zone `{}` cannot be resized", entry.name)))?;

    if leds < min || leds > max {
        return Err(Error::config(format!(
            "zone `{}` takes {min}-{max} LEDs, not {leds}",
            entry.name
        )));
    }

    entry.led_count = leds;
    Ok(())
}

/// Splits a flat colour list into one slice per zone.
fn zone_slices<'a>(info: &DeviceInfo, colors: &'a [Rgb]) -> Result<Vec<&'a [Rgb]>, Error> {
    if colors.len() != info.led_count() {
        return Err(Error::config(format!(
            "{}: expected {} colours, got {}",
            info.name,
            info.led_count(),
            colors.len()
        )));
    }

    let mut offset = 0;
    Ok(info
        .zones
        .iter()
        .map(|zone| {
            let slice = &colors[offset..offset + zone.led_count];
            offset += zone.led_count;
            slice
        })
        .collect())
}

// Original Riing -----------------------------------------------------------

struct Riing<T: Transport> {
    info: DeviceInfo,
    io: T,
    initialised: bool,
}

impl<T: Transport> Riing<T> {
    fn new(info: DeviceInfo, io: T) -> Riing<T> {
        Riing {
            info,
            io,
            initialised: false,
        }
    }

    /// `00 32 52 <port> <mode + speed> <GRB ...>` and the read that follows
    /// (`SendRGB`); the speed is limited to its two low bits.
    fn send_channel(
        &mut self,
        channel: usize,
        mode: u8,
        speed: u8,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mut head = vec![
            0x00,
            0x32,
            0x52,
            channel as u8 + 1,
            mode.wrapping_add(speed & 0x03),
        ];
        head.extend(grb_bytes(colors));
        write_padded(&mut self.io, RIING_PACKET, &head)?;

        let mut reply = [0u8; RIING_PACKET];
        let _ = self.io.read_report(&mut reply, RIING_READ_TIMEOUT);
        Ok(())
    }
}

impl<T: Transport> Device for Riing<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let slices = zone_slices(&self.info, colors)?;

        if !self.initialised {
            send_init(&mut self.io, RIING_PACKET, RIING_READ_TIMEOUT)?;
            self.initialised = true;
        }

        // OpenRGB updates every channel, including those without LEDs
        for (channel, zone_colors) in slices.into_iter().enumerate() {
            self.send_channel(channel, RIING_MODE_PER_LED, 0, zone_colors)?;
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        riing_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = riing_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;
        let slices = zone_slices(&self.info, colors)?;

        if !self.initialised {
            send_init(&mut self.io, RIING_PACKET, RIING_READ_TIMEOUT)?;
            self.initialised = true;
        }

        // `DeviceUpdateMode`: for every channel the mode, then its colours
        let speed = settings.speed as u8;

        for (channel, zone_colors) in slices.into_iter().enumerate() {
            if mode.value == u32::from(RIING_MODE_FULL) {
                let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
                let all = vec![color; zone_colors.len()];
                self.send_channel(channel, RIING_MODE_FULL, speed, &all)?;
            } else {
                self.send_channel(channel, mode.value as u8, speed, zone_colors)?;
            }
        }

        Ok(())
    }
}

/// The Riing's modes, in OpenRGB's order.
fn riing_modes() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value)).with_speed(
            RIING_SPEED_SLOW,
            RIING_SPEED_EXTREME,
            RIING_SPEED_NORMAL,
        )
    };

    vec![
        ModeInfo::new("Direct", u32::from(RIING_MODE_PER_LED)).with_per_led_colors(),
        ModeInfo::new("Static", u32::from(RIING_MODE_FULL)).with_mode_colors(1, 1, &[Rgb::BLACK]),
        effect("Flow", RIING_MODE_FLOW),
        effect("Spectrum", RIING_MODE_SPECTRUM),
        effect("Ripple", RIING_MODE_RIPPLE).with_per_led_colors(),
        effect("Blink", RIING_MODE_BLINK).with_per_led_colors(),
        effect("Pulse", RIING_MODE_PULSE).with_per_led_colors(),
        effect("Wave", RIING_MODE_WAVE).with_per_led_colors(),
    ]
}

/// The Quad's and the Trio's only mode.
fn direct_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", u32::from(DIRECT_MODE)).with_per_led_colors()]
}

// Riing Quad ---------------------------------------------------------------

struct QuadState<T: Transport> {
    io: T,
    buffers: [[u8; QUAD_PACKET]; CHANNELS],
    initialised: bool,
    /// Set after the first colour write; the keep-alive resends only then.
    active: bool,
    last_commit: Instant,
}

impl<T: Transport> QuadState<T> {
    fn send_buffers(&mut self) -> Result<(), Error> {
        for buffer in &self.buffers {
            self.io.write_report(buffer).map_err(write_error)?;
        }

        self.last_commit = Instant::now();
        Ok(())
    }
}

struct Quad<T: Transport + 'static> {
    info: DeviceInfo,
    state: Arc<Mutex<QuadState<T>>>,
    stop: Arc<(Mutex<bool>, Condvar)>,
    keepalive: Option<JoinHandle<()>>,
    interval: Duration,
    tick: Duration,
}

impl<T: Transport + 'static> Quad<T> {
    fn new(info: DeviceInfo, io: T) -> Quad<T> {
        Quad::with_timing(info, io, QUAD_KEEPALIVE, QUAD_KEEPALIVE_TICK)
    }

    fn with_timing(info: DeviceInfo, io: T, interval: Duration, tick: Duration) -> Quad<T> {
        let mut buffers = [[0u8; QUAD_PACKET]; CHANNELS];

        // Constant header bytes of the mode packet
        for buffer in &mut buffers {
            buffer[1] = 0x32;
            buffer[2] = 0x52;
        }

        Quad {
            info,
            state: Arc::new(Mutex::new(QuadState {
                io,
                buffers,
                initialised: false,
                active: false,
                last_commit: Instant::now(),
            })),
            stop: Arc::new((Mutex::new(false), Condvar::new())),
            keepalive: None,
            interval,
            tick,
        }
    }

    fn start_keepalive(&mut self) {
        if self.keepalive.is_some() {
            return;
        }

        let state = Arc::clone(&self.state);
        let stop = Arc::clone(&self.stop);
        let interval = self.interval;
        let tick = self.tick;

        self.keepalive = Some(thread::spawn(move || {
            let (flag, signal) = &*stop;

            loop {
                let Ok(guard) = flag.lock() else { return };
                let Ok((guard, _)) = signal.wait_timeout_while(guard, tick, |stopped| !*stopped)
                else {
                    return;
                };

                if *guard {
                    return;
                }

                drop(guard);

                let Ok(mut state) = state.lock() else { return };

                if state.active && state.last_commit.elapsed() > interval {
                    // A failed resend is retried at the next tick
                    let _ = state.send_buffers();
                }
            }
        }));
    }
}

impl<T: Transport + 'static> Device for Quad<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let slices = zone_slices(&self.info, colors)?;

        {
            let mut state = self
                .state
                .lock()
                .map_err(|_| Error::protocol("Thermaltake Quad state poisoned"))?;

            if !state.initialised {
                send_init(&mut state.io, QUAD_PACKET, QUAD_READ_TIMEOUT)?;
                state.initialised = true;
            }

            for (channel, zone_colors) in slices.into_iter().enumerate() {
                let buffer = &mut state.buffers[channel];
                buffer[3] = channel as u8 + 1;
                buffer[4] = DIRECT_MODE;
                buffer[5..].fill(0);

                let data = grb_bytes(&zone_colors[..zone_colors.len().min(QUAD_MAX_LEDS)]);
                buffer[5..5 + data.len()].copy_from_slice(&data);

                let packet = state.buffers[channel];
                state.io.write_report(&packet).map_err(write_error)?;
            }

            state.active = true;
            state.last_commit = Instant::now();
        }

        self.start_keepalive();
        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        direct_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        // Direct is the only mode: the same packets as `set_colors`
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("no lighting mode {index}"))),
        }
    }
}

impl<T: Transport + 'static> Drop for Quad<T> {
    fn drop(&mut self) {
        if let Ok(mut stopped) = self.stop.0.lock() {
            *stopped = true;
        }

        self.stop.1.notify_all();

        if let Some(handle) = self.keepalive.take() {
            let _ = handle.join();
        }
    }
}

// Riing Trio ---------------------------------------------------------------

struct Trio<T: Transport> {
    info: DeviceInfo,
    io: T,
    initialised: bool,
}

impl<T: Transport> Trio<T> {
    fn new(info: DeviceInfo, io: T) -> Trio<T> {
        Trio {
            info,
            io,
            initialised: false,
        }
    }

    /// The chunked colour packets of one channel.
    fn channel_packets(channel: usize, colors: &[Rgb]) -> Vec<[u8; TRIO_PACKET]> {
        let data = grb_bytes(colors);
        let mut packets = Vec::new();
        let mut chunk = 0;

        // At least two chunks, more while colours remain
        while colors.len() > TRIO_CHUNK_LEDS * chunk || chunk < 2 {
            let mut packet = [0u8; TRIO_PACKET];
            packet[1] = 0x32;
            packet[2] = 0x52;
            packet[3] = channel as u8 + 1;
            packet[4] = DIRECT_MODE;
            packet[5] = 0x03;
            packet[TRIO_CHUNK_ID_BYTE] = chunk as u8 + 1;

            let start = (TRIO_CHUNK_LEDS * chunk * 3).min(data.len());
            let end = (start + TRIO_CHUNK_LEDS * 3).min(data.len());
            packet[TRIO_DATA_BYTE..TRIO_DATA_BYTE + (end - start)]
                .copy_from_slice(&data[start..end]);

            packets.push(packet);
            chunk += 1;
        }

        packets
    }
}

impl<T: Transport> Device for Trio<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let slices = zone_slices(&self.info, colors)?;

        if !self.initialised {
            send_init(&mut self.io, TRIO_PACKET, TRIO_READ_TIMEOUT)?;
            self.initialised = true;
        }

        for (channel, zone_colors) in slices.into_iter().enumerate() {
            // OpenRGB skips channels without LEDs
            if zone_colors.is_empty() {
                continue;
            }

            for packet in Trio::<T>::channel_packets(channel, zone_colors) {
                self.io.write_report(&packet).map_err(write_error)?;
            }
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        direct_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        // Direct is the only mode: the same packets as `set_colors`
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("no lighting mode {index}"))),
        }
    }
}

// Detection and import -----------------------------------------------------

struct RiingDriver(Variant);

fn open_device(variant: Variant, node: &HidDeviceInfo, io: HidDevice) -> Box<dyn Device> {
    let info = build_info(variant, node);

    match variant {
        Variant::Riing => Box::new(Riing::new(info, io)),
        Variant::Quad => Box::new(Quad::new(info, io)),
        Variant::Trio => Box::new(Trio::new(info, io)),
    }
}

impl Driver for RiingDriver {
    fn name(&self) -> &'static str {
        self.0.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| self.0.matches(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found = HashSet::new();

        for node in nodes {
            if found.contains(&node.stable_id()) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => {
                    ctx.log(format!(
                        "{path}: {:04x}:{:04x} {}",
                        node.vendor_id,
                        node.product_id,
                        self.0.product_name(&node)
                    ));
                    found.insert(node.stable_id());
                    devices.push(open_device(self.0, &node, io));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.0, controller, &hid::enumerate())
    }
}

fn import_with(
    variant: Variant,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.vendor != "Thermaltake" || controller.description != variant.openrgb_description()
    {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && variant.matches(node))?;

    let mut config = DeviceConfig::new(
        node.stable_id(),
        variant.product_name(node),
        controller.effective_colors(),
    );
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};
    use crate::openrgb;
    use std::path::PathBuf;

    type Writes = Arc<Mutex<Vec<Vec<u8>>>>;

    struct Fake {
        writes: Writes,
    }

    impl Transport for Fake {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.writes.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        fn read_report(&mut self, _buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            Ok(0)
        }
    }

    fn fake() -> (Fake, Writes) {
        let writes: Writes = Arc::new(Mutex::new(Vec::new()));
        (
            Fake {
                writes: Arc::clone(&writes),
            },
            writes,
        )
    }

    fn node(pid: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: THERMALTAKE_VID,
            product_id: pid,
            interface_number: Some(0),
            serial: String::new(),
            name: "Thermaltake Riing Quad".to_string(),
            manufacturer: "Thermaltake".to_string(),
            product: "Riing Quad".to_string(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: Vec::new(),
        }
    }

    fn red(count: usize) -> Vec<Rgb> {
        vec![Rgb::new(0xAA, 0xBB, 0xCC); count]
    }

    #[test]
    fn detector_tables_match_openrgb() {
        assert_eq!(RIING_PIDS.len() + QUAD_PIDS.len() + TRIO_PIDS.len(), 51);
        assert!(RIING_PIDS.windows(2).all(|pair| pair[1] == pair[0] + 1));
        assert_eq!(RIING_PIDS[0], 0x1FA5);
        assert_eq!(RIING_PIDS[16], 0x1FB5);
        assert!(QUAD_PIDS.contains(&0x232B) && !QUAD_PIDS.contains(&0x2271));
        assert!(TRIO_PIDS.contains(&0x213F) && !TRIO_PIDS.contains(&0x2140));
        assert!(Variant::Trio.matches(&node(0x2145)));
        assert!(!Variant::Quad.matches(&node(0x2145)));
        let mut other = node(0x2261);
        other.vendor_id = 0x264B;
        assert!(!Variant::Quad.matches(&other));
    }

    #[test]
    fn driver_names_are_distinct() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(
            names,
            [
                "thermaltake_riing",
                "thermaltake_riing_quad",
                "thermaltake_riing_trio"
            ]
        );
    }

    #[test]
    fn device_info() {
        let info = build_info(Variant::Quad, &node(0x2261));
        assert_eq!(info.name, "Thermaltake Riing Quad");
        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.zones.len(), 5);
        assert_eq!(info.zones[0].name, "Thermaltake Fan Header 1");
        assert_eq!(info.zones[4].resizable, Some((0, 60)));
        assert_eq!(info.led_count(), 0);
        assert!(info.id.starts_with("hid:264a:2261:"));

        assert_eq!(
            build_info(Variant::Riing, &node(0x1FA5)).zones[0].resizable,
            Some((0, 20))
        );
        let trio = build_info(Variant::Trio, &node(0x2135));
        assert_eq!(trio.name, "Thermaltake Trio");
        assert_eq!(trio.zones[2].resizable, Some((0, 54)));
    }

    #[test]
    fn riing_packets() {
        let (io, writes) = fake();
        let mut device = Riing::new(build_info(Variant::Riing, &node(0x1FA5)), io);
        device.resize_zone(0, 2).unwrap();
        device.resize_zone(2, 1).unwrap();
        assert!(device.resize_zone(1, 21).is_err());
        assert!(device.resize_zone(5, 1).is_err());

        let mut colors = vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        colors.push(Rgb::new(7, 8, 9));
        device.set_colors(&colors).unwrap();
        assert!(device.set_colors(&colors[..2]).is_err());

        let writes = writes.lock().unwrap();
        // init + five channels
        assert_eq!(writes.len(), 6);
        assert!(writes.iter().all(|packet| packet.len() == 65));
        assert_eq!(&writes[0][..4], &[0x00, 0xFE, 0x33, 0x00]);
        assert_eq!(
            &writes[1][..11],
            &[0x00, 0x32, 0x52, 0x01, 0x18, 2, 1, 3, 5, 4, 6]
        );
        assert!(writes[1][11..].iter().all(|&byte| byte == 0));
        // Channels without LEDs still get a (blank) packet, like OpenRGB
        assert_eq!(&writes[2][..7], &[0x00, 0x32, 0x52, 0x02, 0x18, 0, 0]);
        assert_eq!(&writes[3][..8], &[0x00, 0x32, 0x52, 0x03, 0x18, 8, 7, 9]);
    }

    #[test]
    fn mode_lists_are_consistent() {
        let riing = riing_modes();
        assert!(check_modes(&riing).is_empty());
        let names: Vec<&str> = riing.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            ["Direct", "Static", "Flow", "Spectrum", "Ripple", "Blink", "Pulse", "Wave"]
        );
        let values: Vec<u32> = riing.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0x18, 0x19, 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14]);

        // Speeds run from slow (3) to extreme (0), normal (2) at start
        let flow = &riing[2];
        assert_eq!(
            (flow.speed_min, flow.speed_max, flow.defaults.speed),
            (3, 0, 2)
        );
        assert_eq!(flow.defaults.color_mode, ColorMode::None);
        assert_eq!(riing[4].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(riing[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert!(!riing[0].has_speed() && !riing[1].has_speed());
        assert!(riing.iter().all(|mode| !mode.saves_automatically()));

        let direct = direct_modes();
        assert!(check_modes(&direct).is_empty());
        assert_eq!(direct.len(), 1);
        assert_eq!((direct[0].name.as_str(), direct[0].value), ("Direct", 0x24));
    }

    #[test]
    fn riing_modes_send_mode_and_speed_per_channel() {
        let (io, writes) = fake();
        let mut device = Riing::new(build_info(Variant::Riing, &node(0x1FA5)), io);
        device.resize_zone(0, 2).unwrap();
        device.resize_zone(2, 1).unwrap();
        let colors = vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let modes = device.modes();
        let wave = find_mode(&modes, "Wave").unwrap();

        // Wave at the slowest speed, per-LED colours (speed 3 -> 0x14 + 3)
        let settings = modes[wave].settings(&ModeChoice {
            name: "Wave".to_string(),
            speed: Some(3),
            ..ModeChoice::default()
        });
        device.set_mode(wave, &settings, &colors).unwrap();

        {
            let writes = writes.lock().unwrap();
            // init + five channels, like DeviceUpdateMode
            assert_eq!(writes.len(), 6);
            assert_eq!(&writes[0][..3], &[0x00, 0xFE, 0x33]);
            assert_eq!(
                &writes[1][..11],
                &[0x00, 0x32, 0x52, 0x01, 0x17, 2, 1, 3, 5, 4, 6]
            );
            assert_eq!(&writes[2][..7], &[0x00, 0x32, 0x52, 0x02, 0x17, 0, 0]);
            assert_eq!(&writes[3][..8], &[0x00, 0x32, 0x52, 0x03, 0x17, 8, 7, 9]);
            assert!(writes.iter().all(|packet| packet.len() == 65));
        }

        // Flow at the default speed (normal = 2) on mode byte 0x00
        let flow = find_mode(&modes, "Flow").unwrap();
        let settings = modes[flow].settings(&ModeChoice::new("Flow"));
        device.set_mode(flow, &settings, &colors).unwrap();
        {
            let writes = writes.lock().unwrap();
            assert_eq!(writes.len(), 6 + 5);
            assert_eq!(&writes[6][..6], &[0x00, 0x32, 0x52, 0x01, 0x02, 2]);
        }

        // set_colors goes back to the per-LED mode byte
        device.set_colors(&colors).unwrap();
        assert_eq!(writes.lock().unwrap()[11][4], 0x18);
    }

    #[test]
    fn riing_direct_mode_is_set_colors_and_static_uses_its_colour() {
        let (io, writes) = fake();
        let mut device = Riing::new(build_info(Variant::Riing, &node(0x1FA5)), io);
        device.resize_zone(1, 2).unwrap();
        let colors = vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let modes = device.modes();

        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        device.set_mode(0, &settings, &colors).unwrap();
        {
            let writes = writes.lock().unwrap();
            assert_eq!(writes.len(), 6);
            assert_eq!(&writes[2][..9], &[0x00, 0x32, 0x52, 0x02, 0x18, 2, 1, 3, 5]);
        }

        let choice = ModeChoice {
            name: "Static".to_string(),
            colors: Some(vec![Rgb::new(10, 20, 30)]),
            ..ModeChoice::default()
        };
        device
            .set_mode(1, &modes[1].settings(&choice), &colors)
            .unwrap();
        let writes = writes.lock().unwrap();
        assert_eq!(writes.len(), 11);
        // Channel 1 has no LEDs: a blank packet in the full mode
        assert_eq!(&writes[6][..8], &[0x00, 0x32, 0x52, 0x01, 0x19, 0, 0, 0]);
        // The mode's own colour (10, 20, 30 as GRB) on every LED
        assert_eq!(
            &writes[7][..12],
            &[0x00, 0x32, 0x52, 0x02, 0x19, 20, 10, 30, 20, 10, 30, 0]
        );
        assert!(device
            .set_mode(modes.len(), &settings_for(&modes[0]), &colors)
            .is_err());
    }

    #[test]
    fn riing_set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let sized_device = || {
            let (io, writes) = fake();
            let mut device = Riing::new(build_info(Variant::Riing, &node(0x1FA5)), io);

            device.resize_zone(0, 2).unwrap();
            device.resize_zone(2, 1).unwrap();
            (device, writes)
        };
        let (mut fresh, fresh_writes) = sized_device();

        fresh.set_colors(&colors).unwrap();
        let expected = fresh_writes.lock().unwrap().clone();

        // init, then every channel in the per-LED mode (also the empty ones)
        assert_eq!(expected.len(), 1 + CHANNELS);
        assert!(expected[1..]
            .iter()
            .all(|packet| packet[4] == RIING_MODE_PER_LED));

        let modes = riing_modes();

        for (index, mode) in modes.iter().enumerate() {
            let (mut device, writes) = sized_device();
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));

            // The device is initialised by the mode, so only the colour
            // packets of `set_colors` follow
            device.set_mode(index, &settings, &colors).unwrap();
            writes.lock().unwrap().clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(
                *writes.lock().unwrap(),
                expected[1..],
                "after {}",
                mode.name
            );
        }
    }

    fn settings_for(mode: &ModeInfo) -> ModeSettings {
        mode.settings(&ModeChoice::new(mode.name.clone()))
    }

    #[test]
    fn quad_and_trio_only_have_direct() {
        let (io, writes) = fake();
        let mut trio = Trio::new(build_info(Variant::Trio, &node(0x2135)), io);
        trio.resize_zone(0, 1).unwrap();
        let modes = trio.modes();
        assert_eq!(modes.len(), 1);
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        trio.set_mode(0, &settings, &[Rgb::new(1, 2, 3)]).unwrap();
        assert!(trio.set_mode(1, &settings, &[Rgb::new(1, 2, 3)]).is_err());
        {
            let writes = writes.lock().unwrap();
            // init and two chunks, as set_colors sends them
            assert_eq!(writes.len(), 3);
            assert_eq!(
                &writes[1][..11],
                &[0, 0x32, 0x52, 1, 0x24, 3, 1, 0, 2, 1, 3]
            );
        }

        let (io, writes) = fake();
        let mut quad = Quad::with_timing(
            build_info(Variant::Quad, &node(0x2261)),
            io,
            Duration::from_secs(60),
            Duration::from_secs(60),
        );
        quad.resize_zone(0, 1).unwrap();
        assert_eq!(quad.modes().len(), 1);
        quad.set_mode(0, &settings, &red(1)).unwrap();
        assert!(quad.set_mode(2, &settings, &red(1)).is_err());
        let writes = writes.lock().unwrap();
        assert_eq!(writes.len(), 6);
        assert_eq!(&writes[1][..8], &[0, 0x32, 0x52, 1, 0x24, 0xBB, 0xAA, 0xCC]);
    }

    #[test]
    fn quad_packets_and_keepalive() {
        let (io, writes) = fake();
        let mut device = Quad::with_timing(
            build_info(Variant::Quad, &node(0x2261)),
            io,
            Duration::from_millis(30),
            Duration::from_millis(10),
        );
        device.resize_zone(1, 60).unwrap();
        device.resize_zone(4, 3).unwrap();
        assert!(device.resize_zone(0, 61).is_err());
        device.set_colors(&red(63)).unwrap();

        {
            let writes = writes.lock().unwrap();
            assert_eq!(writes.len(), 6);
            assert!(writes.iter().all(|packet| packet.len() == 193));
            assert_eq!(&writes[0][..3], &[0x00, 0xFE, 0x33]);
            // Channel 1 has no LEDs: header only
            assert_eq!(&writes[1][..8], &[0, 0x32, 0x52, 1, 0x24, 0, 0, 0]);
            assert_eq!(&writes[2][..8], &[0, 0x32, 0x52, 2, 0x24, 0xBB, 0xAA, 0xCC]);
            // 60 LEDs end at byte 184, the rest stays blank
            assert_eq!(&writes[2][182..185], &[0xBB, 0xAA, 0xCC]);
            assert_eq!(writes[2][185..].iter().filter(|&&b| b != 0).count(), 0);
            assert_eq!(&writes[5][3..8], &[5, 0x24, 0xBB, 0xAA, 0xCC]);
        }

        // The keep-alive resends all five buffers
        let deadline = Instant::now() + Duration::from_secs(2);

        while writes.lock().unwrap().len() < 11 && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
        }

        {
            let writes = writes.lock().unwrap();
            assert!(writes.len() >= 11);
            assert_eq!(writes[6..11], writes[1..6]);
        }

        drop(device);
        let after = writes.lock().unwrap().len();
        thread::sleep(Duration::from_millis(80));
        assert_eq!(writes.lock().unwrap().len(), after, "thread must stop");
    }

    #[test]
    fn quad_clears_stale_colours() {
        let (io, writes) = fake();
        let mut device = Quad::with_timing(
            build_info(Variant::Quad, &node(0x2261)),
            io,
            Duration::from_secs(60),
            Duration::from_secs(60),
        );
        device.resize_zone(0, 4).unwrap();
        device.set_colors(&red(4)).unwrap();
        device.resize_zone(0, 1).unwrap();
        device.set_colors(&red(1)).unwrap();

        let writes = writes.lock().unwrap();
        let last = &writes[writes.len() - 5];
        assert_eq!(&last[3..8], &[1, 0x24, 0xBB, 0xAA, 0xCC]);
        assert!(last[8..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn trio_chunks() {
        let (io, writes) = fake();
        let mut device = Trio::new(build_info(Variant::Trio, &node(0x2135)), io);
        device.resize_zone(0, 1).unwrap();
        device.resize_zone(3, 40).unwrap();
        let mut colors = vec![Rgb::new(1, 2, 3)];
        colors.extend((0..40).map(|i| Rgb::new(i, 100, 200)));
        device.set_colors(&colors).unwrap();

        let writes = writes.lock().unwrap();
        // init, channel 1 (two chunks), channel 4 (three chunks)
        assert_eq!(writes.len(), 1 + 2 + 3);
        assert!(writes.iter().all(|packet| packet.len() == 65));

        assert_eq!(
            &writes[1][..11],
            &[0, 0x32, 0x52, 1, 0x24, 3, 1, 0, 2, 1, 3]
        );
        assert_eq!(&writes[2][..9], &[0, 0x32, 0x52, 1, 0x24, 3, 2, 0, 0]);

        assert_eq!(&writes[3][3..8], &[4, 0x24, 3, 1, 0]);
        assert_eq!(&writes[3][8..14], &[100, 0, 200, 100, 1, 200]);
        // chunk 1 holds 19 LEDs: bytes 8..65
        assert_eq!(&writes[3][62..65], &[100, 18, 200]);
        assert_eq!(writes[4][6], 2);
        assert_eq!(&writes[4][8..11], &[100, 19, 200]);
        // chunk 3 holds the remaining two LEDs
        assert_eq!(writes[5][6], 3);
        assert_eq!(&writes[5][8..14], &[100, 38, 200, 100, 39, 200]);
        assert!(writes[5][14..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn trio_chunk_counts() {
        let sizes = [(1, 2), (19, 2), (20, 2), (38, 2), (39, 3), (54, 3)];

        for (leds, chunks) in sizes {
            let packets = Trio::<Fake>::channel_packets(0, &red(leds));
            assert_eq!(packets.len(), chunks, "{leds} LEDs");
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "Thermaltake Riing", "vendor": "Thermaltake",
            "description": "Thermaltake Riing Device", "location": "HID: /dev/hidraw4",
            "active_mode": 0, "modes": [{"name": "Direct"}],
            "zones": [{"name": "Thermaltake Fan Header 1", "leds_count": 2},
                      {"name": "Thermaltake Fan Header 2", "leds_count": 0}],
            "colors": [255, 16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node(0x1FA5)];

        let config = import_with(Variant::Riing, &controllers[0], &nodes).unwrap();
        assert_eq!(config.zone_sizes, vec![2, 0]);
        assert_eq!(
            config.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)]
        );
        assert!(config.id.starts_with("hid:264a:1fa5:"));

        assert!(import_with(Variant::Quad, &controllers[0], &nodes).is_none());
        assert!(import_with(Variant::Riing, &controllers[0], &[]).is_none());
    }
}
