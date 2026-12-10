// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Nollie addressable RGB controllers (32/16/8/1 channel and 28 series,
//! also with the OS2 firmware and the OS2_1 composite devices), including
//! the Prism8.
//!
//! Ported from OpenRGB 1.1 `Controllers/NollieController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! device table (`nollie/devices.rs`, all 16 vendor/product pairs of the 16
//! `REGISTER_HID_DETECTOR*` registrations), the two packet formats and the
//! channel map.
//!
//! Matching: vendor and product id of a table entry, plus the USB interface
//! for the OS2_1 entries (`REGISTER_HID_DETECTOR_I`); one device per hidraw
//! node. Detection opens the node and sends nothing (OpenRGB sends nothing
//! either).
//!
//! # Zones
//!
//! One resizable zone per channel, named like OpenRGB (`Channel 1` ...
//! `Channel ATX n`, `Channel GPU n`, `Channel EXT n`), 0 to the channel's
//! maximum LEDs. Like in OpenRGB every zone starts with **0 LEDs**: set the
//! sizes in the configuration (`zone_sizes`) before colours reach any LED.
//!
//! # Writing colours (OpenRGB "Direct")
//!
//! - 32 and 16 channel controllers (product ids 0x4714, 0x4716, 0x2A32,
//!   0x2A16): per channel with LEDs one 1024-byte report `channel, flag,
//!   count (big endian), G R B ...`, channels in ascending hardware order.
//!   The two flag channels (15 and 31) are always sent, even without LEDs,
//!   with `flag` 1 or 2, followed by 8 ms.
//! - All other controllers: per channel with LEDs, packets of up to 21 LEDs
//!   `id, R G B ...` (green first on the 8 channel and 1 channel models),
//!   with `id = packet index + channel * interval`, then the update report
//!   `FF`.
//!
//! # Lighting modes
//!
//! OpenRGB's Nollie controller has exactly one mode, "Direct" (value
//! 0xFFFF, per-LED colours); `DeviceUpdateMode()` just sends the LED
//! colours. The firmware's own effects are not ported by OpenRGB, so there
//! are none here either, and no save commands. `set_mode` therefore does
//! what `set_colors` does.
//!
//! # Zone resizing
//!
//! Like `DeviceConfigureZone` in OpenRGB, a resize of zone 26 of a Nollie
//! 32CH (VID 0x3061, not the OS2 variants) switches the MOS: `80 <on>`, on
//! when the zone has at most 20 LEDs. A resize on the Nollie 1CH (VID 0x16D2
//! PID 0x1F11) sends the LED count (`FE 03 <count little endian>`). Nothing
//! is sent for other resizes. Neither report is documented as a flash
//! write; OpenRGB sends them whenever it applies a configured zone size.

mod devices;

use std::path::PathBuf;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use devices::{NollieDevice, NOLLIE1_PID, NOLLIE1_VID, NOLLIE32_PID, NOLLIE32_VID};

const DRIVER_NAME: &str = "nollie";
const VENDOR: &str = "Nollie";
const OPENRGB_DESCRIPTION: &str = "Nollie Controller Device";

/// Report length of the high-speed controllers (report id + 1024).
const HS_REPORT_LEN: usize = 1025;
/// Report length of everything else (report id + 64).
const FS_REPORT_LEN: usize = 65;
const FS_LEDS_PER_PACKET: usize = 21;

/// Channels that carry the "flag" of the high-speed protocol.
const FLAG1_CHANNEL: u8 = 15;
const FLAG2_CHANNEL: u8 = 31;
const FLAG_PAUSE: Duration = Duration::from_millis(8);

/// Zone index whose size switches the MOS of the Nollie 32CH, and the LED
/// count above which it is switched off.
const MOS_TRIGGER_ZONE: usize = 26;
const MOS_TRIGGER_LEDS: usize = 20;

/// OpenRGB's `value` of the only mode.
const MODE_DIRECT: u32 = 0xFFFF;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Nollie)]
}

/// The modes of every Nollie controller: "Direct" only, as in OpenRGB.
fn nollie_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

/// One report to write and how long to wait afterwards.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Frame {
    data: Vec<u8>,
    pause: Duration,
}

impl Frame {
    fn new(data: Vec<u8>) -> Frame {
        Frame {
            data,
            pause: Duration::ZERO,
        }
    }
}

/// OpenRGB `SendPacket`: a whole channel on a high-speed controller.
fn hs_frame(channel: u8, colors: &[Rgb]) -> Frame {
    let mut data = vec![0u8; HS_REPORT_LEN];
    let count = colors.len();
    data[1] = channel;
    data[2] = 0;
    data[3] = (count / 256) as u8;
    data[4] = (count % 256) as u8;

    for (index, color) in colors.iter().enumerate() {
        data[5 + index * 3] = color.g;
        data[6 + index * 3] = color.r;
        data[7 + index * 3] = color.b;
    }

    let mut pause = Duration::ZERO;

    if channel == FLAG1_CHANNEL {
        data[2] = 1;
        pause = FLAG_PAUSE;
    } else if channel == FLAG2_CHANNEL {
        data[2] = 2;
        pause = FLAG_PAUSE;
    }

    Frame { data, pause }
}

/// OpenRGB `SendPacketFS`: up to 21 LEDs of a channel.
fn fs_frame(device: &NollieDevice, channel: u8, packet: usize, colors: &[Rgb]) -> Frame {
    let mut data = vec![0u8; FS_REPORT_LEN];
    data[1] = (packet + usize::from(channel) * device.packet_interval()) as u8;
    let swap = device.swaps_red_green();

    for (index, color) in colors.iter().take(FS_LEDS_PER_PACKET).enumerate() {
        let (first, second) = if swap {
            (color.g, color.r)
        } else {
            (color.r, color.g)
        };

        data[2 + index * 3] = first;
        data[3 + index * 3] = second;
        data[4 + index * 3] = color.b;
    }

    Frame::new(data)
}

/// OpenRGB `SendUpdate`.
fn update_frame() -> Frame {
    let mut data = vec![0u8; FS_REPORT_LEN];
    data[1] = 0xFF;
    Frame::new(data)
}

/// OpenRGB `SetMos`.
fn mos_frame(on: bool) -> Frame {
    let mut data = vec![0u8; FS_REPORT_LEN];
    data[1] = 0x80;
    data[2] = u8::from(on);
    Frame::new(data)
}

/// OpenRGB `InitChLEDs` for one channel.
fn init_leds_frame(leds: usize) -> Frame {
    let mut data = vec![0u8; FS_REPORT_LEN];
    data[1] = 0xFE;
    data[2] = 0x03;
    data[3] = (leds & 0xFF) as u8;
    data[4] = ((leds >> 8) & 0xFF) as u8;
    Frame::new(data)
}

/// The reports that show `zone_colors` (one slice per zone), OpenRGB
/// `DeviceUpdateLEDs`.
fn colour_frames(device: &NollieDevice, zone_colors: &[&[Rgb]]) -> Vec<Frame> {
    let map = &device.channel_index[..device.channels];
    let mut frames = Vec::new();

    if device.is_high_speed() {
        let mut channels: Vec<u8> = map
            .iter()
            .enumerate()
            .filter(|&(zone, &channel)| {
                zone_colors
                    .get(zone)
                    .is_some_and(|colors| !colors.is_empty())
                    || channel == FLAG1_CHANNEL
                    || channel == FLAG2_CHANNEL
            })
            .map(|(_, &channel)| channel)
            .collect();
        channels.sort_unstable();

        for channel in channels {
            let Some(zone) = map.iter().position(|&candidate| candidate == channel) else {
                continue;
            };
            let colors = zone_colors.get(zone).copied().unwrap_or(&[]);
            frames.push(hs_frame(channel, colors));
        }
    } else {
        for (zone, colors) in zone_colors.iter().enumerate().take(device.channels) {
            for (packet, chunk) in colors.chunks(FS_LEDS_PER_PACKET).enumerate() {
                frames.push(fs_frame(device, zone as u8, packet, chunk));
            }
        }

        frames.push(update_frame());
    }

    frames
}

/// The reports OpenRGB sends when the size of zone `zone` changes to `leds`.
fn resize_frames(device: &NollieDevice, zone: usize, leds: usize) -> Vec<Frame> {
    let mut frames = Vec::new();

    if device.vid == NOLLIE32_VID && device.pid == NOLLIE32_PID && zone == MOS_TRIGGER_ZONE {
        frames.push(mos_frame(leds <= MOS_TRIGGER_LEDS));
    }

    if device.vid == NOLLIE1_VID && device.pid == NOLLIE1_PID {
        frames.push(init_leds_frame(leds));
    }

    frames
}

fn is_candidate(info: &HidDeviceInfo) -> Option<&'static NollieDevice> {
    let device = devices::find(info.vendor_id, info.product_id)?;

    match device.interface {
        Some(interface) if info.interface_number != Some(interface) => None,
        _ => Some(device),
    }
}

struct Nollie;

impl Driver for Nollie {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static NollieDevice)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| Some((info.clone(), is_candidate(info)?)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut taken: Vec<String> = Vec::new();

        for (node, device) in nodes {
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

            let base_id = node.stable_id();
            let count = taken.iter().filter(|id| **id == base_id).count();
            taken.push(base_id.clone());
            let id = if count == 0 {
                base_id
            } else {
                format!("{base_id}#{}", count + 1)
            };

            ctx.log(format!("{} on {path}", device.name));
            devices.push(Box::new(NollieController {
                info: build_info(&node, device, id),
                device,
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, device: &NollieDevice, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: device.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: (0..device.channels)
            .map(|zone| {
                ZoneInfo::resizable(NollieDevice::zone_name(zone), 0, 0, device.leds_per_channel)
            })
            .collect(),
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = PathBuf::from(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_candidate(node).is_some())?;
    let device = is_candidate(node)?;

    if controller.name != device.name {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(node.stable_id(), device.name, colors)
    })
}

struct NollieController {
    info: DeviceInfo,
    device: &'static NollieDevice,
    io: HidDevice,
}

impl NollieController {
    fn send(&mut self, frames: &[Frame]) -> Result<(), Error> {
        for frame in frames {
            self.io
                .write(&frame.data)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;

            if !frame.pause.is_zero() {
                thread::sleep(frame.pause);
            }
        }

        Ok(())
    }
}

impl Device for NollieController {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut zone_colors: Vec<Vec<Rgb>> = Vec::with_capacity(self.info.zones.len());
        let mut offset = 0;

        for zone in &self.info.zones {
            let slice = (offset..offset + zone.led_count)
                .map(|index| colors.get(index).copied().unwrap_or(Rgb::BLACK))
                .collect();
            zone_colors.push(slice);
            offset += zone.led_count;
        }

        let borrowed: Vec<&[Rgb]> = zone_colors.iter().map(Vec::as_slice).collect();
        let frames = colour_frames(self.device, &borrowed);
        self.send(&frames)
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get(zone) else {
            return Err(Error::unsupported(format!(
                "{}: no zone {zone}",
                self.info.name
            )));
        };

        if leds > self.device.leds_per_channel {
            return Err(Error::unsupported(format!(
                "{}: {} holds at most {} LEDs",
                self.info.name, info.name, self.device.leds_per_channel
            )));
        }

        self.info.zones[zone].led_count = leds;
        let frames = resize_frames(self.device, zone, leds);
        self.send(&frames)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        nollie_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index >= nollie_modes().len() {
            return Err(Error::unsupported("no such mode"));
        }

        // "Direct": OpenRGB's `DeviceUpdateMode()` is `DeviceUpdateLEDs()`.
        self.set_colors(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode};
    use crate::openrgb::OpenRgbZone;

    fn node(vid: u16, pid: u16, interface: Option<u8>, path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: "Nollie".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.3-2/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    fn device(vid: u16, pid: u16) -> &'static NollieDevice {
        devices::find(vid, pid).unwrap()
    }

    #[test]
    fn table_matches_the_registrations() {
        assert_eq!(devices::DEVICES.len(), 16);

        let mut pairs: Vec<(u16, u16)> = devices::DEVICES.iter().map(|d| (d.vid, d.pid)).collect();
        pairs.sort_unstable();
        pairs.dedup();
        assert_eq!(pairs.len(), 16, "vendor/product pairs are unique");

        for entry in &devices::DEVICES {
            assert!(
                entry.channel_index.len() >= entry.channels,
                "{}",
                entry.name
            );
            let mut seen: Vec<u8> = entry.channel_index[..entry.channels].to_vec();
            seen.sort_unstable();
            seen.dedup();
            assert_eq!(seen.len(), entry.channels, "{} map is unique", entry.name);
        }

        let l1 = device(0x16D2, 0x1617);
        assert_eq!((l1.channels, l1.leds_per_channel), (8, 525));
        let prism = device(0x16D5, 0x2C08);
        assert_eq!((prism.name, prism.interface), ("Prism8 8_OS2_1", Some(2)));
        let one = device(0x16D5, 0x2A01);
        assert_eq!((one.channels, one.leds_per_channel), (1, 630));
    }

    #[test]
    fn candidates_respect_the_interface() {
        // Plain registrations accept every interface
        assert!(is_candidate(&node(0x3061, 0x4714, Some(3), "/dev/hidraw1")).is_some());
        assert!(is_candidate(&node(0x3061, 0x4714, None, "/dev/hidraw1")).is_some());
        // OS2_1 entries need their interface
        assert!(is_candidate(&node(0x16D5, 0x2A08, Some(2), "/dev/hidraw1")).is_some());
        assert!(is_candidate(&node(0x16D5, 0x2A08, Some(0), "/dev/hidraw1")).is_none());
        assert!(is_candidate(&node(0x16D5, 0x2A32, Some(0), "/dev/hidraw1")).is_some());
        assert!(is_candidate(&node(0x16D5, 0x2A32, Some(2), "/dev/hidraw1")).is_none());
        // Unknown ids
        assert!(is_candidate(&node(0x3061, 0x1F01, Some(0), "/dev/hidraw1")).is_none());
    }

    #[test]
    fn zone_names() {
        assert_eq!(NollieDevice::zone_name(0), "Channel 1");
        assert_eq!(NollieDevice::zone_name(15), "Channel 16");
        assert_eq!(NollieDevice::zone_name(16), "Channel ATX 1");
        assert_eq!(NollieDevice::zone_name(21), "Channel ATX 6");
        assert_eq!(NollieDevice::zone_name(22), "Channel GPU 1");
        assert_eq!(NollieDevice::zone_name(27), "Channel GPU 6");
        assert_eq!(NollieDevice::zone_name(28), "Channel EXT 1");
        assert_eq!(NollieDevice::zone_name(31), "Channel EXT 4");
    }

    #[test]
    fn high_speed_packet_layout() {
        let frame = hs_frame(3, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        assert_eq!(frame.data.len(), 1025);
        assert_eq!(&frame.data[..11], &[0, 3, 0, 0, 2, 2, 1, 3, 5, 4, 6]);
        assert_eq!(frame.data[11], 0);
        assert_eq!(frame.pause, Duration::ZERO);

        let flag1 = hs_frame(15, &[]);
        assert_eq!(&flag1.data[..5], &[0, 15, 1, 0, 0]);
        assert_eq!(flag1.pause, Duration::from_millis(8));

        let flag2 = hs_frame(31, &[Rgb::WHITE; 256]);
        assert_eq!(&flag2.data[..5], &[0, 31, 2, 1, 0]);
        assert_eq!(flag2.data[5 + 255 * 3 + 2], 255);
        assert_eq!(flag2.pause, Duration::from_millis(8));
    }

    #[test]
    fn full_speed_packet_layout() {
        let colors: Vec<Rgb> = (0..25).map(|i| Rgb::new(i, 100 + i, 200)).collect();

        // Nollie 28 L1: RGB order, interval 25
        let l1 = device(0x16D2, 0x1617);
        let frame = fs_frame(l1, 2, 1, &colors[..21]);
        assert_eq!(frame.data.len(), 65);
        assert_eq!(&frame.data[..6], &[0, 1 + 2 * 25, 0, 100, 200, 1]);
        assert_eq!(&frame.data[62..65], &[20, 120, 200]);

        // Nollie 8CH: green first, interval 6
        let eight = device(0x16D2, 0x1F01);
        let frame = fs_frame(eight, 7, 5, &colors[..2]);
        assert_eq!(&frame.data[..8], &[0, 5 + 7 * 6, 100, 0, 200, 101, 1, 200]);
        assert_eq!(&frame.data[8..11], &[0, 0, 0]);

        // Nollie 1CH: interval 30; 28 12: interval 2
        assert_eq!(fs_frame(device(0x16D2, 0x1F11), 0, 29, &[]).data[1], 29);
        assert_eq!(fs_frame(device(0x16D2, 0x1616), 0, 1, &[]).data[1], 1);
        // Packet ids wrap like an unsigned char
        assert_eq!(fs_frame(device(0x16D2, 0x1F11), 0, 300, &[]).data[1], 44);

        assert_eq!(&update_frame().data[..3], &[0, 0xFF, 0]);
        assert_eq!(update_frame().data.len(), 65);
    }

    #[test]
    fn swap_and_interval_tables() {
        for (pid, swap, interval) in [
            (0x1F01, true, 6),
            (0x1F11, true, 30),
            (0x2A08, true, 6),
            (0x2A01, true, 30),
            (0x2C08, true, 6),
            (0x1616, false, 2),
            (0x1617, false, 25),
            (0x1618, false, 25),
        ] {
            let vid = if pid >= 0x2A00 { 0x16D5 } else { 0x16D2 };
            let entry = device(vid, pid);
            assert_eq!(entry.swaps_red_green(), swap, "{pid:04x}");
            assert_eq!(entry.packet_interval(), interval, "{pid:04x}");
        }
    }

    #[test]
    fn full_speed_frames_cover_all_leds_then_update() {
        let eight = device(0x16D2, 0x1F01);
        let first = vec![Rgb::new(1, 0, 0); 22];
        let second = vec![Rgb::new(2, 0, 0); 3];
        let mut zones: Vec<&[Rgb]> = vec![&[]; 8];
        zones[1] = &first;
        zones[4] = &second;

        let frames = colour_frames(eight, &zones);
        let ids: Vec<u8> = frames.iter().map(|frame| frame.data[1]).collect();

        // Channel 1: packets 0 and 1 (21 + 1 LEDs), channel 4: packet 0
        assert_eq!(ids, [6, 7, 24, 0xFF]);
        assert_eq!(frames[0].data[2], 0); // green first: green is 0
        assert_eq!(frames[0].data[3], 1); // then red
        assert_eq!(frames[1].data[3], 1);
        assert_eq!(frames[1].data[5], 0);
        assert_eq!(frames[2].data[3], 2);
    }

    #[test]
    fn full_speed_without_leds_only_updates() {
        let frames = colour_frames(device(0x16D2, 0x1617), &[&[][..]; 8]);
        assert_eq!(frames, vec![update_frame()]);
    }

    #[test]
    fn high_speed_frames_follow_the_channel_map() {
        // Nollie 32CH: zone 0 is channel 5, zone 6 is flag channel 15,
        // zone 13 is flag channel 31
        let entry = device(0x3061, 0x4714);
        let red = [Rgb::new(255, 0, 0)];
        let mut zones: Vec<&[Rgb]> = vec![&[]; 32];
        zones[0] = &red;
        zones[8] = &red; // channel 26

        let frames = colour_frames(entry, &zones);
        let channels: Vec<u8> = frames.iter().map(|frame| frame.data[1]).collect();

        // Ascending hardware channels: 5, 15 (flag), 26, 31 (flag)
        assert_eq!(channels, [5, 15, 26, 31]);
        assert_eq!(frames[0].data[4], 1);
        assert_eq!(frames[1].data[4], 0);
        assert_eq!(frames[1].data[2], 1);
        assert_eq!(frames[3].data[2], 2);
        // No update report on these controllers
        assert!(frames.iter().all(|frame| frame.data.len() == 1025));
    }

    #[test]
    fn high_speed_sixteen_channel_maps() {
        // Nollie 16CH uses the first 16 entries of the 32 entry map
        let sixteen = device(0x3061, 0x4716);
        let one = [Rgb::WHITE];
        let mut zones: Vec<&[Rgb]> = vec![&[]; 16];
        zones[0] = &one; // channel 19
        zones[12] = &[]; // channel 31, flag

        let channels: Vec<u8> = colour_frames(sixteen, &zones)
            .iter()
            .map(|frame| frame.data[1])
            .collect();
        assert_eq!(channels, [19, 31]);

        // The OS2 map of 16 channels includes flag channel 15 at zone 12
        let os2 = device(0x16D5, 0x4716);
        let channels: Vec<u8> = colour_frames(os2, &vec![&[][..]; 16])
            .iter()
            .map(|frame| frame.data[1])
            .collect();
        assert_eq!(channels, [15]);
    }

    #[test]
    fn resize_reports() {
        let thirty_two = device(0x3061, 0x4714);
        let frames = resize_frames(thirty_two, 26, 21);
        assert_eq!(frames.len(), 1);
        assert_eq!(&frames[0].data[..4], &[0, 0x80, 0, 0]);
        assert_eq!(
            &resize_frames(thirty_two, 26, 20)[0].data[..4],
            &[0, 0x80, 1, 0]
        );
        assert!(resize_frames(thirty_two, 25, 10).is_empty());
        // The OS2 variant has no MOS handling
        assert!(resize_frames(device(0x16D5, 0x4714), 26, 10).is_empty());

        let one = device(0x16D2, 0x1F11);
        let frames = resize_frames(one, 0, 630);
        assert_eq!(&frames[0].data[..6], &[0, 0xFE, 0x03, 0x76, 0x02, 0]);
        assert!(resize_frames(device(0x16D5, 0x1F11), 0, 630).is_empty());
        assert!(resize_frames(device(0x16D2, 0x1F01), 0, 126).is_empty());
    }

    #[test]
    fn device_info_zones_start_empty_and_resizable() {
        let entry = device(0x16D5, 0x2A08);
        let info = build_info(
            &node(0x16D5, 0x2A08, Some(2), "/dev/hidraw4"),
            entry,
            "hid:16d5:2a08:x".into(),
        );

        assert_eq!(info.name, "Nollie 8_OS2_1");
        assert_eq!(info.zones.len(), 8);
        assert_eq!(info.led_count(), 0);
        assert_eq!(info.zones[0].resizable, Some((0, 126)));
        assert_eq!(info.zones[7].name, "Channel 8");
        assert_eq!(info.kind, DeviceKind::LedStrip);
    }

    #[test]
    fn imports_sizes_and_colours() {
        let nodes = [node(0x16D2, 0x1F01, Some(0), "/dev/hidraw4")];
        let controller = OpenRgbController {
            name: "Nollie 8CH".into(),
            vendor: "Nollie".into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw4".into(),
            zones: vec![
                OpenRgbZone {
                    name: "Channel 1".into(),
                    leds_count: 2,
                    leds_min: 0,
                    leds_max: 126,
                },
                OpenRgbZone {
                    name: "Channel 2".into(),
                    leds_count: 1,
                    leds_min: 0,
                    leds_max: 126,
                },
            ],
            colors: vec![Rgb::new(1, 2, 3); 3],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert!(config.id.starts_with("hid:16d2:1f01:"));
        assert_eq!(config.zone_sizes, vec![2, 1]);
        assert_eq!(config.colors.len(), 3);

        // Wrong name for the vendor/product id, or an unknown node
        let mut renamed = controller.clone();
        renamed.name = "Nollie 32CH".into();
        assert!(import_with(&renamed, &nodes).is_none());
        assert!(import_with(&controller, &[]).is_none());
    }

    #[test]
    fn only_direct_mode() {
        let modes = nollie_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[0].flags.bits(), 1 << 5);
    }
}
