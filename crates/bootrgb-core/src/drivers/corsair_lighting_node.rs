// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair Lighting Node family: Lighting Node Core and Pro, Commander
//! Pro, LS100 Lighting Kit, LT100, 1000D Obsidian and SPEC OMEGA RGB
//! (USB HID, vendor id 0x1B1C), with two RGB headers (LED strips, HD/SP/ML
//! fans) per device.
//!
//! Ported from OpenRGB 1.1 `Controllers/CorsairLightingNodeController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `CorsairLightingNodeController` (packets, direct and effect paths,
//! keepalive) and `RGBController_CorsairLightingNode` (two resizable
//! zones, "Corsair RGB Header N").
//!
//! Matching, as the seven `REGISTER_HID_DETECTOR` entries: vendor 0x1B1C
//! with product id 0x0C1A (Lighting Node Core), 0x0C0B (Lighting Node
//! Pro), 0x0C10 (Commander Pro), 0x0C1E (LS100), 0x1D00 (1000D Obsidian),
//! 0x1D04 (SPEC OMEGA RGB) or 0x0C23 (LT100). No interface or usage
//! restriction, like OpenRGB.
//!
//! Detection writes exactly one packet, OpenRGB's constructor query "get
//! firmware version" (`0x02`), and reads the answer. It does not change any
//! state, so it is the same in a dry run.
//!
//! Zones. OpenRGB creates two zones for every model, each starting with 0
//! LEDs that the user sizes by hand (up to 204, the maximum its author
//! measured on a Commander Pro). Here they are resizable zones from 0 to
//! 204 LEDs as well; a zone with 0 LEDs is never touched. Set the sizes in
//! the configuration (`zone_sizes`).
//!
//! Writing colours (`set_colors`), per zone with at least one LED:
//! - all LEDs one colour: OpenRGB's hardware "Static" effect (reset,
//!   begin, port state hardware, effect config, commit), so the colour
//!   lives in the controller;
//! - otherwise OpenRGB's Direct mode: port state software, the colours in
//!   packets of up to 50 LEDs (one packet per colour channel), commit.
//!
//! then, once per instance (and again after `set_mode` dimmed the device),
//! brightness 100 on both channels (OpenRGB's `SetBrightness` after a mode
//! update). Nothing is ever saved: this protocol has no save
//! command, and the effect packets only configure the running controller.
//!
//! Lighting modes. `modes()` is OpenRGB's mode list (Direct plus the ten
//! firmware effects, brightness shared by the whole device) and
//! `zone_modes()` the per-header list (the same effects without Direct and
//! without brightness). `set_mode` is `DeviceUpdateMode`: Direct sends the
//! colours of every header (software port state, no hardware "Static"
//! shortcut), an effect configures every header (reset, begin, port state
//! hardware, effect config, commit), then the brightness (the mode's, or
//! 100 for modes without one). `set_zone_mode` is `DeviceUpdateZoneMode`:
//! the same effect packets for one header, without brightness. As in
//! `set_colors`, a header with 0 LEDs is never touched, and nothing is
//! written when every header is empty. OpenRGB marks the effects
//! `MODE_FLAG_AUTOMATIC_SAVE`; the protocol has no save command and none
//! is sent.
//!
//! Keepalive. The Lighting Node Pro reverts to its rainbow effect unless it
//! receives a packet within about 20 seconds, so OpenRGB commits every 5
//! seconds from a thread. A device does the same from the first write on,
//! until it is dropped. It follows that colours set by a short-lived
//! process (`bootrgb apply`) only last as long as the controller keeps
//! them without keepalive; a long-running process such as the GUI keeps
//! them.

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "corsair_lighting_node";

const CORSAIR_VID: u16 = 0x1B1C;

/// The `REGISTER_HID_DETECTOR` entries: product id and registered name.
const MODELS: [(u16, &str); 7] = [
    (0x0C1A, "Corsair Lighting Node Core"),
    (0x0C0B, "Corsair Lighting Node Pro"),
    (0x0C10, "Corsair Commander Pro"),
    (0x0C1E, "Corsair LS100 Lighting Kit"),
    (0x1D00, "Corsair 1000D Obsidian"),
    (0x1D04, "Corsair SPEC OMEGA RGB"),
    (0x0C23, "Corsair LT100"),
];

/// First byte is the report number.
const WRITE_PACKET_SIZE: usize = 65;
const READ_PACKET_SIZE: usize = 17;
const READ_TIMEOUT: Duration = Duration::from_millis(15);
/// A commit is repeated when the last one is older than this.
const KEEPALIVE_AFTER: Duration = Duration::from_secs(5);
const KEEPALIVE_POLL: Duration = Duration::from_secs(1);

const PACKET_FIRMWARE: u8 = 0x02;
const PACKET_DIRECT: u8 = 0x32;
const PACKET_COMMIT: u8 = 0x33;
const PACKET_BEGIN: u8 = 0x34;
const PACKET_EFFECT_CONFIG: u8 = 0x35;
const PACKET_RESET: u8 = 0x37;
const PACKET_PORT_STATE: u8 = 0x38;
const PACKET_BRIGHTNESS: u8 = 0x39;

const DIRECT_CHANNEL_RED: u8 = 0x00;
const DIRECT_CHANNEL_GREEN: u8 = 0x01;
const DIRECT_CHANNEL_BLUE: u8 = 0x02;

const PORT_STATE_HARDWARE: u8 = 0x01;
const PORT_STATE_SOFTWARE: u8 = 0x02;

const MODE_RAINBOW_WAVE: u32 = 0x00;
const MODE_COLOR_SHIFT: u32 = 0x01;
const MODE_COLOR_PULSE: u32 = 0x02;
const MODE_COLOR_WAVE: u32 = 0x03;
const MODE_STATIC: u8 = 0x04;
const MODE_TEMPERATURE: u32 = 0x05;
const MODE_VISOR: u32 = 0x06;
const MODE_MARQUEE: u32 = 0x07;
const MODE_BLINK: u32 = 0x08;
const MODE_SEQUENTIAL: u32 = 0x09;
const MODE_RAINBOW: u32 = 0x0A;
/// OpenRGB's dummy mode id of its Direct mode.
const MODE_DIRECT: u32 = 0xFFFF;

const SPEED_FAST: u32 = 0x00;
const SPEED_MEDIUM: u32 = 0x01;
const SPEED_SLOW: u32 = 0x02;
const BRIGHTNESS_MAX: u32 = 100;

const NUM_CHANNELS: usize = 2;
const MAX_LEDS: usize = 204;
/// LEDs per colour channel in one Direct packet.
const LEDS_PER_PACKET: usize = 50;
const BRIGHTNESS_FULL: u8 = 100;

type Packet = [u8; WRITE_PACKET_SIZE];

/// One firmware effect of OpenRGB's `SetupModes`.
struct Effect {
    name: &'static str,
    value: u32,
    speed: bool,
    direction: bool,
    /// Number of mode colours (0 = the effect has none).
    colors: usize,
    random: bool,
}

const fn effect(
    name: &'static str,
    value: u32,
    speed: bool,
    direction: bool,
    colors: usize,
    random: bool,
) -> Effect {
    Effect {
        name,
        value,
        speed,
        direction,
        colors,
        random,
    }
}

const EFFECTS: [Effect; 11] = [
    effect("Rainbow Wave", MODE_RAINBOW_WAVE, true, true, 0, false),
    effect("Color Shift", MODE_COLOR_SHIFT, true, false, 2, true),
    effect("Color Pulse", MODE_COLOR_PULSE, true, false, 2, true),
    effect("Color Wave", MODE_COLOR_WAVE, true, true, 2, true),
    effect("Static", MODE_STATIC as u32, false, false, 1, false),
    effect("Temperature", MODE_TEMPERATURE, false, false, 3, false),
    effect("Visor", MODE_VISOR, true, false, 2, true),
    effect("Marquee", MODE_MARQUEE, true, true, 1, true),
    effect("Blink", MODE_BLINK, true, false, 2, true),
    effect("Sequential", MODE_SEQUENTIAL, true, true, 1, true),
    effect("Rainbow", MODE_RAINBOW, true, false, 0, false),
];

/// What `SetChannelEffect` takes besides the header and its LED count.
struct EffectParams {
    mode: u32,
    speed: u32,
    right: bool,
    random: bool,
    colors: [Rgb; 3],
}

/// The mode OpenRGB builds for `effect`: with brightness for the device
/// list, without it for the zone lists (brightness is global).
fn effect_mode(effect: &Effect, brightness: bool) -> ModeInfo {
    let mut mode = ModeInfo::new(effect.name, effect.value).with_flags(ModeFlags::AUTOMATIC_SAVE);

    if effect.speed {
        mode = mode.with_speed(SPEED_SLOW, SPEED_FAST, SPEED_MEDIUM);
    }

    if effect.direction {
        mode = mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Right);
    }

    if effect.colors > 0 {
        mode = mode.with_mode_colors(
            effect.colors,
            effect.colors,
            &vec![Rgb::BLACK; effect.colors],
        );
    }

    if effect.random {
        mode = mode.with_random_colors();
    }

    if brightness {
        mode = mode.with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    }

    mode
}

fn blank_packet(id: u8) -> Packet {
    let mut packet = [0u8; WRITE_PACKET_SIZE];
    packet[1] = id;
    packet
}

fn firmware_request() -> Packet {
    blank_packet(PACKET_FIRMWARE)
}

/// One colour channel (`color_channel`) of `count` LEDs starting at `start`.
fn direct_packet(channel: u8, start: u8, color_channel: u8, data: &[u8]) -> Packet {
    let mut packet = blank_packet(PACKET_DIRECT);
    packet[2] = channel;
    packet[3] = start;
    packet[4] = data.len() as u8;
    packet[5] = color_channel;
    packet[6..6 + data.len()].copy_from_slice(data);
    packet
}

fn commit_packet() -> Packet {
    let mut packet = blank_packet(PACKET_COMMIT);
    packet[2] = 0xFF;
    packet
}

fn begin_packet(channel: u8) -> Packet {
    let mut packet = blank_packet(PACKET_BEGIN);
    packet[2] = channel;
    packet
}

fn reset_packet(channel: u8) -> Packet {
    let mut packet = blank_packet(PACKET_RESET);
    packet[2] = channel;
    packet
}

fn port_state_packet(channel: u8, state: u8) -> Packet {
    let mut packet = blank_packet(PACKET_PORT_STATE);
    packet[2] = channel;
    packet[3] = state;
    packet
}

fn brightness_packet(channel: u8, brightness: u8) -> Packet {
    let mut packet = blank_packet(PACKET_BRIGHTNESS);
    packet[2] = channel;
    packet[3] = brightness.min(100);
    packet
}

/// OpenRGB `SendEffectConfig` as `SetChannelEffect` calls it: the packet's
/// count byte is 0, the "LED type" byte carries the number of LEDs, and the
/// temperatures are 0. `colors` are the three mode colours.
fn effect_config_packet(
    channel: u8,
    num_leds: u8,
    mode: u8,
    speed: u8,
    direction: u8,
    random: bool,
    colors: [Rgb; 3],
) -> Packet {
    let mut packet = blank_packet(PACKET_EFFECT_CONFIG);
    packet[2] = channel;
    packet[3] = 0;
    packet[4] = num_leds;
    packet[5] = mode;
    packet[6] = speed;
    packet[7] = direction;
    packet[8] = u8::from(random);
    packet[9] = 0;

    for (index, color) in colors.iter().enumerate() {
        packet[0x0A + 3 * index] = color.r;
        packet[0x0B + 3 * index] = color.g;
        packet[0x0C + 3 * index] = color.b;
    }

    packet
}

/// OpenRGB `GetFirmwareString`: the answer's bytes 1 to 3.
fn firmware_string(reply: &[u8]) -> Option<String> {
    (reply.len() >= 4).then(|| format!("{}.{}.{}", reply[1], reply[2], reply[3]))
}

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

/// The node plus the time of its last commit, behind one lock so a
/// request and its answer are never interleaved with the keepalive.
struct Link<T: Transport> {
    io: T,
    last_commit: Instant,
}

impl<T: Transport> Link<T> {
    /// OpenRGB `WriteAndRead`: one packet out, one bounded read of the
    /// answer. The answer buffer is returned with the byte count.
    fn exchange(&mut self, packet: &Packet) -> io::Result<([u8; READ_PACKET_SIZE], usize)> {
        self.io.write_report(packet)?;

        let mut reply = [0u8; READ_PACKET_SIZE];
        let count = self.io.read_report(&mut reply, READ_TIMEOUT)?;
        Ok((reply, count))
    }

    fn commit(&mut self) -> io::Result<()> {
        self.last_commit = Instant::now();
        self.exchange(&commit_packet()).map(|_| ())
    }
}

struct Shared<T: Transport> {
    link: Mutex<Link<T>>,
    stop: AtomicBool,
}

impl<T: Transport> Shared<T> {
    fn lock(&self) -> MutexGuard<'_, Link<T>> {
        self.link.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// OpenRGB `KeepaliveThread`.
fn keepalive<T: Transport>(shared: &Shared<T>, after: Duration, poll: Duration) {
    while !shared.stop.load(Ordering::Acquire) {
        thread::park_timeout(poll);

        if shared.stop.load(Ordering::Acquire) {
            break;
        }

        let mut link = shared.lock();

        if link.last_commit.elapsed() > after {
            // A failing node is reported by the next write
            let _ = link.commit();
        }
    }
}

struct CorsairNode<T: Transport + 'static> {
    info: DeviceInfo,
    shared: Arc<Shared<T>>,
    keepalive: Option<JoinHandle<()>>,
    brightness_sent: bool,
    keepalive_after: Duration,
    keepalive_poll: Duration,
}

impl<T: Transport + 'static> CorsairNode<T> {
    fn new(info: DeviceInfo, io: T) -> CorsairNode<T> {
        CorsairNode {
            info,
            shared: Arc::new(Shared {
                link: Mutex::new(Link {
                    io,
                    last_commit: Instant::now(),
                }),
                stop: AtomicBool::new(false),
            }),
            keepalive: None,
            brightness_sent: false,
            keepalive_after: KEEPALIVE_AFTER,
            keepalive_poll: KEEPALIVE_POLL,
        }
    }

    fn send(&self, packet: &Packet, what: &str) -> Result<(), Error> {
        self.shared
            .lock()
            .exchange(packet)
            .map(|_| ())
            .map_err(|err| Error::io(format!("{what} on {}", self.info.name), err))
    }

    fn commit(&self) -> Result<(), Error> {
        self.shared
            .lock()
            .commit()
            .map_err(|err| Error::io(format!("commit on {}", self.info.name), err))
    }

    fn start_keepalive(&mut self) {
        if self.keepalive.is_some() {
            return;
        }

        let shared = Arc::clone(&self.shared);
        let (after, poll) = (self.keepalive_after, self.keepalive_poll);
        let spawned = thread::Builder::new()
            .name("corsair-node-keepalive".into())
            .spawn(move || keepalive(&shared, after, poll));

        // Without the thread the colours are set anyway
        self.keepalive = spawned.ok();
    }

    /// One header showing one colour: OpenRGB's hardware Static effect.
    fn write_static(&self, channel: u8, leds: usize, color: Rgb) -> Result<(), Error> {
        let effect = EffectParams {
            mode: u32::from(MODE_STATIC),
            speed: 0,
            right: false,
            random: false,
            colors: [color, Rgb::BLACK, Rgb::BLACK],
        };

        self.write_effect(channel, leds, &effect)
    }

    /// OpenRGB `SetChannelEffect`: reset, begin, port state hardware, effect
    /// config, commit.
    fn write_effect(&self, channel: u8, leds: usize, effect: &EffectParams) -> Result<(), Error> {
        self.send(&reset_packet(channel), "reset")?;
        self.send(&begin_packet(channel), "begin")?;
        self.send(
            &port_state_packet(channel, PORT_STATE_HARDWARE),
            "port state",
        )?;
        self.send(
            &effect_config_packet(
                channel,
                leds as u8,
                effect.mode as u8,
                effect.speed as u8,
                u8::from(effect.right),
                effect.random,
                effect.colors,
            ),
            "effect config",
        )?;
        self.commit()
    }

    /// `DeviceUpdateZoneMode` for header `zone`: the effect with the
    /// parameters of `settings`.
    fn write_mode_effect(
        &self,
        zone: usize,
        mode: &ModeInfo,
        settings: &ModeSettings,
    ) -> Result<(), Error> {
        let mut colors = [Rgb::BLACK; 3];

        if settings.color_mode == ColorMode::ModeSpecific {
            for (slot, color) in colors.iter_mut().zip(&settings.colors) {
                *slot = *color;
            }
        }

        let effect = EffectParams {
            mode: mode.value,
            speed: settings.speed,
            right: settings.direction == Direction::Right,
            random: settings.color_mode == ColorMode::Random,
            colors,
        };

        self.write_effect(zone as u8, self.info.zones[zone].led_count, &effect)
    }

    /// OpenRGB `SetChannelLEDs`: Direct mode, 50 LEDs per packet.
    fn write_direct(&self, channel: u8, colors: &[Rgb]) -> Result<(), Error> {
        self.send(
            &port_state_packet(channel, PORT_STATE_SOFTWARE),
            "port state",
        )?;

        for (chunk_index, chunk) in colors.chunks(LEDS_PER_PACKET).enumerate() {
            let start = (chunk_index * LEDS_PER_PACKET) as u8;
            let planes = [
                DIRECT_CHANNEL_RED,
                DIRECT_CHANNEL_GREEN,
                DIRECT_CHANNEL_BLUE,
            ];

            for color_channel in planes {
                let data: Vec<u8> = chunk
                    .iter()
                    .map(|color| [color.r, color.g, color.b][usize::from(color_channel)])
                    .collect();
                self.send(
                    &direct_packet(channel, start, color_channel, &data),
                    "colours",
                )?;
            }
        }

        self.commit()
    }
}

impl<T: Transport + 'static> Drop for CorsairNode<T> {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Release);

        if let Some(handle) = self.keepalive.take() {
            handle.thread().unpark();
            let _ = handle.join();
        }
    }
}

impl<T: Transport + 'static> Device for CorsairNode<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let mut touched = false;
        let mut offset = 0;

        for zone in 0..self.info.zones.len() {
            let leds = self.info.zones[zone].led_count;
            let zone_colors = &colors[offset..offset + leds];
            offset += leds;

            if leds == 0 {
                continue;
            }

            if !touched {
                touched = true;
                self.start_keepalive();
            }

            let channel = zone as u8;

            if zone_colors.iter().all(|&color| color == zone_colors[0]) {
                self.write_static(channel, leds, zone_colors[0])?;
            } else {
                self.write_direct(channel, zone_colors)?;
            }
        }

        if touched && !self.brightness_sent {
            for channel in 0..NUM_CHANNELS as u8 {
                self.send(&brightness_packet(channel, BRIGHTNESS_FULL), "brightness")?;
            }

            self.brightness_sent = true;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let mut modes = vec![ModeInfo::new("Direct", MODE_DIRECT)
            .with_per_led_colors()
            .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE)];
        modes.extend(EFFECTS.iter().map(|effect| effect_mode(effect, true)));
        modes
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.modes().get(index).cloned().ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let direct = mode.value == MODE_DIRECT;
        let mut touched = false;
        let mut offset = 0;

        for zone in 0..self.info.zones.len() {
            let leds = self.info.zones[zone].led_count;
            let zone_colors = &colors[offset..offset + leds];
            offset += leds;

            if leds == 0 {
                continue;
            }

            if !touched {
                touched = true;
                self.start_keepalive();
            }

            if direct {
                self.write_direct(zone as u8, zone_colors)?;
            } else {
                self.write_mode_effect(zone, &mode, settings)?;
            }
        }

        if touched {
            let brightness = if mode.has_brightness() {
                settings.brightness
            } else {
                BRIGHTNESS_MAX
            };

            // `set_colors` sends brightness 100 once; a dimmer effect must
            // not make it skip that, or the colours would stay dim. Cleared
            // first, so that a write failing after one channel was dimmed
            // does not leave the flag set.
            self.brightness_sent = false;
            for channel in 0..NUM_CHANNELS as u8 {
                self.send(
                    &brightness_packet(channel, brightness.min(BRIGHTNESS_MAX) as u8),
                    "brightness",
                )?;
            }
            self.brightness_sent = brightness >= BRIGHTNESS_MAX;
        }

        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone >= self.info.zones.len() {
            return Vec::new();
        }

        EFFECTS
            .iter()
            .map(|effect| effect_mode(effect, false))
            .collect()
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(info) = self.info.zones.get(zone) else {
            return Err(Error::NotFound(format!(
                "{} has no zone {zone}",
                self.info.name
            )));
        };
        let leds = info.led_count;
        let mode =
            self.zone_modes(zone).get(index).cloned().ok_or_else(|| {
                Error::unsupported(format!("{} has no zone mode {index}", info.name))
            })?;

        // An empty header is never touched
        if leds == 0 {
            return Ok(());
        }

        self.start_keepalive();
        self.write_mode_effect(zone, &mode, settings)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get_mut(zone) else {
            return Err(Error::NotFound(format!(
                "{} has no zone {zone}",
                self.info.name
            )));
        };

        let (min, max) = info.resizable.unwrap_or((0, MAX_LEDS));

        if !(min..=max).contains(&leds) {
            return Err(Error::config(format!(
                "{}: {leds} LEDs is outside {min}..={max}",
                info.name
            )));
        }

        // Like OpenRGB, a size only changes what is written later
        info.led_count = leds;
        Ok(())
    }
}

fn model_name(info: &HidDeviceInfo) -> Option<&'static str> {
    if info.vendor_id != CORSAIR_VID {
        return None;
    }

    MODELS
        .iter()
        .find(|(product_id, _)| *product_id == info.product_id)
        .map(|(_, name)| *name)
}

fn build_info(node: &HidDeviceInfo, name: &str) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: name.to_string(),
        vendor: "Corsair".to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: (1..=NUM_CHANNELS)
            .map(|channel| {
                ZoneInfo::resizable(format!("Corsair RGB Header {channel}"), 0, 0, MAX_LEDS)
            })
            .collect(),
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairLightingNode)]
}

struct CorsairLightingNode;

impl Driver for CorsairLightingNode {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static str)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| Some((info.clone(), model_name(info)?)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, name) in nodes {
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
            let device = CorsairNode::new(build_info(&node, name), io);

            // The same firmware query OpenRGB sends when it opens the node
            let answer = device.shared.lock().exchange(&firmware_request());
            let firmware = match answer {
                Ok((reply, count)) if count > 0 => firmware_string(&reply),
                Ok(_) => None,
                Err(err) => {
                    ctx.log(format!("{path}: firmware query failed: {err}"));
                    continue;
                }
            };

            ctx.log(format!(
                "{path}: {name}, firmware {}",
                firmware.as_deref().unwrap_or("unknown")
            ));
            devices.push(Box::new(device));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Lighting Node controller (name = detector name,
/// location `HID: /dev/hidrawN`) to the id of that node on this system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Corsair" || !MODELS.iter().any(|(_, name)| *name == controller.name) {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && model_name(node).is_some())?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let mut config = DeviceConfig::new(node.stable_id(), controller.name.clone(), colors);
    config.zone_sizes = controller
        .zone_sizes()
        .into_iter()
        .map(|leds| leds.min(MAX_LEDS))
        .collect();
    Some(config)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::check_modes;
    use crate::openrgb::OpenRgbZone;
    use std::path::PathBuf;

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    struct FakeNode {
        written: Written,
        reply: Vec<u8>,
    }

    impl Transport for FakeNode {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            let count = self.reply.len().min(buffer.len());
            buffer[..count].copy_from_slice(&self.reply[..count]);
            Ok(count)
        }
    }

    fn hid_info(vendor_id: u16, product_id: u16, path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: Some(0),
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: "Corsair".into(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF42,
                usage: 1,
            }],
        }
    }

    fn node_with(sizes: [usize; 2]) -> (CorsairNode<FakeNode>, Written) {
        let written = Written::default();
        let info = build_info(&hid_info(CORSAIR_VID, 0x0C0B, "/dev/hidraw3"), "Test");
        let mut node = CorsairNode::new(
            info,
            FakeNode {
                written: Arc::clone(&written),
                reply: vec![0; 16],
            },
        );

        for (zone, size) in sizes.into_iter().enumerate() {
            node.resize_zone(zone, size).unwrap();
        }

        (node, written)
    }

    fn ids(written: &Written) -> Vec<u8> {
        written.lock().unwrap().iter().map(|p| p[1]).collect()
    }

    #[test]
    fn packets_match_openrgb() {
        let packet = commit_packet();
        assert_eq!(packet.len(), 65);
        assert_eq!(&packet[..4], &[0x00, 0x33, 0xFF, 0x00]);

        let packet = direct_packet(1, 50, DIRECT_CHANNEL_BLUE, &[7, 8, 9]);
        assert_eq!(&packet[..9], &[0x00, 0x32, 1, 50, 3, 2, 7, 8, 9]);
        assert!(packet[9..].iter().all(|&byte| byte == 0));

        assert_eq!(&port_state_packet(1, 2)[..4], &[0x00, 0x38, 1, 2]);
        assert_eq!(&reset_packet(1)[..3], &[0x00, 0x37, 1]);
        assert_eq!(&begin_packet(0)[..3], &[0x00, 0x34, 0]);
        assert_eq!(&firmware_request()[..3], &[0x00, 0x02, 0]);
        // Brightness is capped at 100
        assert_eq!(&brightness_packet(0, 200)[..4], &[0x00, 0x39, 0, 100]);

        let packet = effect_config_packet(
            1,
            12,
            MODE_STATIC,
            0,
            0,
            false,
            [Rgb::new(1, 2, 3), Rgb::BLACK, Rgb::BLACK],
        );
        assert_eq!(
            &packet[..0x13],
            &[0x00, 0x35, 1, 0, 12, 4, 0, 0, 0, 0, 1, 2, 3, 0, 0, 0, 0, 0, 0]
        );
        assert!(packet[0x13..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn firmware_is_bytes_one_to_three() {
        let mut reply = [0u8; 16];
        reply[1..4].copy_from_slice(&[0, 5, 12]);
        assert_eq!(firmware_string(&reply).as_deref(), Some("0.5.12"));
        assert_eq!(firmware_string(&[0, 1]), None);
    }

    #[test]
    fn uniform_header_uses_static_effect_and_brightness() {
        let (mut node, written) = node_with([3, 0]);
        node.set_colors(&[Rgb::new(9, 8, 7); 3]).unwrap();

        // Reset, begin, port state, effect config, commit; brightness on
        // both channels; the empty second header is not touched.
        assert_eq!(ids(&written), [0x37, 0x34, 0x38, 0x35, 0x33, 0x39, 0x39]);

        let packets = written.lock().unwrap();
        assert_eq!(packets[2][3], PORT_STATE_HARDWARE);
        assert_eq!(packets[3][4], 3);
        assert_eq!(&packets[3][10..13], &[9, 8, 7]);
        assert_eq!(packets[5][3], 100);
        assert_eq!((packets[5][2], packets[6][2]), (0, 1));
    }

    #[test]
    fn mixed_header_uses_direct_in_chunks_of_fifty() {
        let (mut node, written) = node_with([0, 120]);
        let colors: Vec<Rgb> = (0..120).map(|led| Rgb::new(led as u8, 1, 255)).collect();
        node.set_colors(&colors).unwrap();

        let ids = ids(&written);
        // Port state, 3 chunks x 3 colour planes, commit, 2 brightness
        assert_eq!(ids.len(), 1 + 9 + 1 + 2);
        assert_eq!(ids[0], 0x38);
        assert!(ids[1..10].iter().all(|&id| id == 0x32));
        assert_eq!(ids[10], 0x33);

        let packets = written.lock().unwrap();
        assert_eq!(packets[0][2], 1);
        assert_eq!(packets[0][3], PORT_STATE_SOFTWARE);
        // Chunk 0: start 0, 50 LEDs, red plane
        assert_eq!(&packets[1][2..6], &[1, 0, 50, 0]);
        assert_eq!(&packets[1][6..9], &[0, 1, 2]);
        assert_eq!(&packets[2][2..6], &[1, 0, 50, 1]);
        assert_eq!(&packets[3][2..6], &[1, 0, 50, 2]);
        // Chunk 2: start 100, 20 LEDs
        assert_eq!(&packets[7][2..6], &[1, 100, 20, 0]);
        assert_eq!(packets[7][6 + 19], 119);
    }

    fn effect_settings(mode: &ModeInfo) -> ModeSettings {
        mode.settings(&crate::mode::ModeChoice::new(mode.name.clone()))
    }

    #[test]
    fn mode_lists_follow_openrgb() {
        let (node, _) = node_with([1, 0]);
        let modes = node.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 12);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert!(modes[0].has(ModeFlags::REQUIRES_ENTIRE_DEVICE));
        assert!(!modes[0].has_brightness());
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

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
                "Rainbow"
            ]
        );

        let shift = &modes[2];
        assert_eq!(shift.value, 1);
        assert_eq!((shift.speed_min, shift.speed_max), (2, 0));
        assert_eq!(shift.defaults.speed, 1);
        assert_eq!((shift.brightness_min, shift.brightness_max), (0, 100));
        assert_eq!(shift.defaults.brightness, 100);
        assert_eq!((shift.colors_min, shift.colors_max), (2, 2));
        assert_eq!(shift.defaults.colors, vec![Rgb::BLACK; 2]);
        assert_eq!(shift.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            shift.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert!(shift.saves_automatically());

        let wave = &modes[1];
        assert_eq!(wave.defaults.color_mode, ColorMode::None);
        assert_eq!(wave.directions(), [Direction::Left, Direction::Right]);
        assert_eq!(wave.defaults.direction, Direction::Right);
        assert_eq!(modes[5].name, "Static");
        assert!(!modes[5].has_speed());
        assert_eq!(modes[6].colors_max, 3);

        for zone in 0..2 {
            let zone_modes = node.zone_modes(zone);
            assert!(check_modes(&zone_modes).is_empty());
            assert_eq!(zone_modes.len(), 11);
            assert_eq!(zone_modes[0].name, "Rainbow Wave");
            assert!(zone_modes.iter().all(|mode| !mode.has_brightness()));
            assert!(zone_modes.iter().all(ModeInfo::saves_automatically));
            assert!(zone_modes
                .iter()
                .zip(&modes[1..])
                .all(|(zone_mode, mode)| zone_mode.name == mode.name
                    && zone_mode.value == mode.value));
        }

        assert!(node.zone_modes(2).is_empty());
    }

    #[test]
    fn effect_mode_sends_every_header_then_brightness() {
        let (mut node, written) = node_with([3, 5]);
        let modes = node.modes();
        let wave = modes[4].clone();
        assert_eq!(wave.name, "Color Wave");
        let mut settings = effect_settings(&wave);
        settings.speed = SPEED_FAST;
        settings.brightness = 40;
        settings.direction = Direction::Right;
        settings.colors = vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        node.set_mode(4, &settings, &[Rgb::WHITE; 8]).unwrap();

        // Two headers: reset, begin, port state, effect config, commit;
        // then brightness on both channels
        assert_eq!(
            ids(&written),
            [0x37, 0x34, 0x38, 0x35, 0x33, 0x37, 0x34, 0x38, 0x35, 0x33, 0x39, 0x39]
        );

        let packets = written.lock().unwrap();
        assert_eq!(packets[2][3], PORT_STATE_HARDWARE);
        // channel, count, LEDs, mode, speed, direction, random
        assert_eq!(&packets[3][2..9], &[0, 0, 3, 3, 0, 1, 0]);
        assert_eq!(&packets[3][10..19], &[1, 2, 3, 4, 5, 6, 0, 0, 0]);
        assert_eq!(&packets[8][2..9], &[1, 0, 5, 3, 0, 1, 0]);
        assert_eq!((packets[10][2], packets[10][3]), (0, 40));
        assert_eq!((packets[11][2], packets[11][3]), (1, 40));
    }

    #[test]
    fn random_colours_and_left_direction() {
        let (mut node, written) = node_with([2, 0]);
        let modes = node.modes();
        let marquee = modes[8].clone();
        assert_eq!(marquee.name, "Marquee");
        let mut settings = effect_settings(&marquee);
        settings.color_mode = ColorMode::Random;
        settings.direction = Direction::Left;
        settings.speed = SPEED_SLOW;
        settings.colors = vec![Rgb::new(9, 9, 9)];
        node.set_mode(8, &settings, &[Rgb::BLACK; 2]).unwrap();

        let packets = written.lock().unwrap();
        // Random: change style 1, mode colours not sent
        assert_eq!(&packets[3][2..9], &[0, 0, 2, 7, 2, 0, 1]);
        assert!(packets[3][10..19].iter().all(|&byte| byte == 0));
        // Brightness defaults to 100 for the mode's own value
        assert_eq!(packets[5][3], 100);
    }

    #[test]
    fn direct_mode_sends_colours_without_the_static_shortcut() {
        let (mut node, written) = node_with([2, 0]);
        let modes = node.modes();
        let settings = effect_settings(&modes[0]);
        node.set_mode(0, &settings, &[Rgb::new(5, 5, 5); 2])
            .unwrap();

        // Software port state, red, green and blue plane, commit, then
        // brightness 100 on both channels (Direct has no brightness)
        assert_eq!(ids(&written), [0x38, 0x32, 0x32, 0x32, 0x33, 0x39, 0x39]);

        let packets = written.lock().unwrap();
        assert_eq!(packets[0][3], PORT_STATE_SOFTWARE);
        assert_eq!(&packets[1][2..8], &[0, 0, 2, 0, 5, 5]);
        assert_eq!(packets[5][3], 100);
    }

    #[test]
    fn zone_mode_configures_one_header_without_brightness() {
        let (mut node, written) = node_with([2, 4]);
        let zone_modes = node.zone_modes(1);
        let static_mode = zone_modes[4].clone();
        assert_eq!(static_mode.name, "Static");
        let mut settings = effect_settings(&static_mode);
        settings.colors = vec![Rgb::new(10, 20, 30)];
        node.set_zone_mode(1, 4, &settings, &[Rgb::BLACK; 4])
            .unwrap();

        assert_eq!(ids(&written), [0x37, 0x34, 0x38, 0x35, 0x33]);

        let packets = written.lock().unwrap();
        assert!(packets
            .iter()
            .all(|packet| packet[2] == 1 || packet[1] == 0x33));
        assert_eq!(&packets[3][2..9], &[1, 0, 4, 4, 0, 0, 0]);
        assert_eq!(&packets[3][10..13], &[10, 20, 30]);
        drop(packets);

        // Empty headers are never touched, bad indices are refused
        let (mut node, written) = node_with([2, 0]);
        node.set_zone_mode(1, 4, &settings, &[]).unwrap();
        assert!(written.lock().unwrap().is_empty());
        assert!(node.set_zone_mode(1, 11, &settings, &[]).is_err());
        assert!(node.set_zone_mode(2, 0, &settings, &[]).is_err());
        assert!(node.set_mode(12, &settings, &[Rgb::BLACK; 2]).is_err());
        assert!(node.set_mode(1, &settings, &[Rgb::BLACK]).is_err());
    }

    #[test]
    fn mode_without_leds_writes_nothing() {
        let (mut node, written) = node_with([0, 0]);
        let modes = node.modes();
        node.set_mode(5, &effect_settings(&modes[5]), &[]).unwrap();
        assert!(written.lock().unwrap().is_empty());
    }

    fn traffic(written: &Written) -> Vec<Vec<u8>> {
        std::mem::take(&mut *written.lock().unwrap())
    }

    #[test]
    fn set_colors_after_mode_restores_brightness_and_ends_the_effect() {
        let colors = [Rgb::new(9, 8, 7), Rgb::new(9, 8, 7), Rgb::new(1, 2, 3)];

        let (mut fresh, fresh_written) = node_with([3, 0]);
        fresh.set_colors(&colors).unwrap();
        let expected = traffic(&fresh_written);

        // A dim effect: set_colors must send brightness 100 again
        let (mut node, written) = node_with([3, 0]);
        let modes = node.modes();
        let mut settings = effect_settings(&modes[2]);
        settings.brightness = 10;
        node.set_mode(2, &settings, &[Rgb::BLACK; 3]).unwrap();
        let after_mode = traffic(&written);
        assert_eq!(after_mode.last().unwrap()[3], 10);

        node.set_colors(&colors).unwrap();
        assert_eq!(traffic(&written), expected);

        // A full-brightness effect needs no second brightness write, but
        // the header goes back to software control all the same
        let mut settings = effect_settings(&modes[2]);
        settings.brightness = BRIGHTNESS_MAX;
        node.set_mode(2, &settings, &[Rgb::BLACK; 3]).unwrap();
        traffic(&written);
        node.set_colors(&colors).unwrap();
        let ids = ids(&written);
        assert_eq!(ids[0], 0x38);
        assert_eq!(ids.last(), Some(&0x33));
    }

    #[test]
    fn set_colors_after_zone_mode_ends_the_effect() {
        let colors = [Rgb::new(9, 8, 7); 3];

        let (mut fresh, fresh_written) = node_with([3, 2]);
        fresh
            .set_colors(&[colors.as_slice(), &[Rgb::WHITE; 2]].concat())
            .unwrap();
        let expected = traffic(&fresh_written);

        let (mut node, written) = node_with([3, 2]);
        let zone_modes = node.zone_modes(0);
        let settings = effect_settings(&zone_modes[1]);
        node.set_zone_mode(0, 1, &settings, &[Rgb::BLACK; 3])
            .unwrap();
        traffic(&written);

        node.set_colors(&[colors.as_slice(), &[Rgb::WHITE; 2]].concat())
            .unwrap();
        assert_eq!(traffic(&written), expected);
    }

    #[test]
    fn rejects_wrong_colour_count_and_bad_sizes() {
        let (mut node, written) = node_with([2, 0]);
        assert!(node.set_colors(&[Rgb::WHITE]).is_err());
        assert!(written.lock().unwrap().is_empty());

        assert!(node.resize_zone(0, 205).is_err());
        assert!(node.resize_zone(2, 1).is_err());
        node.resize_zone(1, 204).unwrap();
        assert_eq!(node.info().zones[1].led_count, 204);

        // Zero LEDs: nothing is written at all
        let (mut node, written) = node_with([0, 0]);
        node.set_colors(&[]).unwrap();
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn keepalive_commits_and_stops_on_drop() {
        let (mut node, written) = node_with([1, 0]);
        node.keepalive_after = Duration::ZERO;
        node.keepalive_poll = Duration::from_millis(5);
        node.set_colors(&[Rgb::WHITE]).unwrap();
        let before = written.lock().unwrap().len();

        thread::sleep(Duration::from_millis(100));
        assert!(written.lock().unwrap().len() > before);
        assert!(written
            .lock()
            .unwrap()
            .iter()
            .skip(before)
            .all(|p| p[1] == 0x33));

        drop(node);
        let after = written.lock().unwrap().len();
        thread::sleep(Duration::from_millis(50));
        assert_eq!(written.lock().unwrap().len(), after);
    }

    #[test]
    fn matches_the_seven_registrations() {
        for (product_id, name) in MODELS {
            assert_eq!(
                model_name(&hid_info(CORSAIR_VID, product_id, "/dev/hidraw0")),
                Some(name)
            );
        }

        assert_eq!(MODELS.len(), 7);
        assert_eq!(
            model_name(&hid_info(CORSAIR_VID, 0x0C32, "/dev/hidraw0")),
            None
        );
        assert_eq!(model_name(&hid_info(0x046D, 0x0C0B, "/dev/hidraw0")), None);

        let info = build_info(
            &hid_info(CORSAIR_VID, 0x0C0B, "/dev/hidraw0"),
            "Corsair LT100",
        );
        assert_eq!(info.id, "hid:1b1c:0c0b:ABC123");
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[1].name, "Corsair RGB Header 2");
        assert_eq!(info.zones[0].resizable, Some((0, 204)));
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let nodes = [hid_info(CORSAIR_VID, 0x0C0B, "/dev/hidraw3")];
        let controller = OpenRgbController {
            name: "Corsair Lighting Node Pro".into(),
            vendor: "Corsair".into(),
            location: "HID: /dev/hidraw3".into(),
            zones: vec![
                OpenRgbZone {
                    name: "Corsair RGB Header 1".into(),
                    leds_count: 2,
                    leds_min: 0,
                    leds_max: 204,
                },
                OpenRgbZone {
                    name: "Corsair RGB Header 2".into(),
                    leds_count: 0,
                    leds_min: 0,
                    leds_max: 204,
                },
            ],
            colors: vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:1b1c:0c0b:ABC123");
        assert_eq!(config.zone_sizes, [2, 0]);
        assert_eq!(config.colors.len(), 2);

        let other = OpenRgbController {
            location: "HID: /dev/hidraw9".into(),
            ..controller.clone()
        };
        assert!(import_with(&other, &nodes).is_none());

        let foreign = OpenRgbController {
            name: "Corsair K70".into(),
            ..controller
        };
        assert!(import_with(&foreign, &nodes).is_none());
    }
}
