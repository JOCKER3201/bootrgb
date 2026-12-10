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
//! then, once, brightness 100 on both channels (OpenRGB's `SetBrightness`
//! after a mode update). Nothing is ever saved: this protocol has no save
//! command, and the effect packets only configure the running controller.
//!
//! Keepalive. The Lighting Node Pro reverts to its rainbow effect unless it
//! receives a packet within about 20 seconds, so OpenRGB commits every 5
//! seconds from a thread. A device does the same from the first write on,
//! until it is dropped. It follows that colours set by a short-lived
//! process (`bootrgb apply`) only last as long as the controller keeps
//! them without keepalive; see the notes of the bundle.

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

const MODE_STATIC: u8 = 0x04;

const NUM_CHANNELS: usize = 2;
const MAX_LEDS: usize = 204;
/// LEDs per colour channel in one Direct packet.
const LEDS_PER_PACKET: usize = 50;
const BRIGHTNESS_FULL: u8 = 100;

type Packet = [u8; WRITE_PACKET_SIZE];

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
                MODE_STATIC,
                0,
                0,
                false,
                [color, Rgb::BLACK, Rgb::BLACK],
            ),
            "effect config",
        )?;
        self.commit()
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
