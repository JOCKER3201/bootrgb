// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG Strix Scope TKL keyboards (OpenRGB `AuraKeyboardController`,
//! `RGBController_AuraKeyboard`): Scope TKL, Scope TKL PNK LTD, Scope RX
//! TKL Wireless Deluxe.
//!
//! OpenRGB's `DetectAsusAuraUSBKeyboards` is only registered for these
//! three models, which all map to `SCOPE_TKL_LAYOUT`; its Flare, Scope,
//! Scope RX and Falchion layouts are unreachable in OpenRGB 1.1 (those
//! keyboards use the TUF keyboard controller) and are not ported.
//!
//! Detection sends nothing. Colours (OpenRGB Direct, the only mode): frames
//! of `(key id, R, G, B)`, 15 per 65-byte report `[0x00, 0xC0, 0x81,
//! remaining, 0x00, frames...]`, where `remaining` starts at the packet
//! count times 15 and drops by 15 per report and the unused frames of the
//! last report are 0xFF; then one answer is read (OpenRGB blocks on it,
//! bootrgb waits at most 100 ms).
//!
//! Zones: Keyboard (86 keys), Logo (2), Underglow (26).

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::scope_tkl::SCOPE_TKL_BASE;
use super::{
    detect_nodes, device_info, direct_only_modes, import_hid, ip, no_such_mode, open, write, Entry,
    Transport,
};

const NAME: &str = "asus_aura_usb_keyboard";

const PACKET_LEN: usize = 65;
const FRAMES_PER_PACKET: usize = 15;
const READ_TIMEOUT: Duration = Duration::from_millis(100);

pub(super) const ENTRIES: [Entry; 3] = [
    ip("ASUS ROG Strix Scope TKL", 0x190C, 1, 0xFF00),
    ip(
        "ASUS ROG Strix Scope RX TKL Wireless Deluxe",
        0x1A05,
        1,
        0xFF00,
    ),
    ip("ASUS ROG Strix Scope TKL PNK LTD", 0x1954, 1, 0xFF00),
];

/// `(zone name, LED count)` of `SCOPE_TKL_LAYOUT`.
const ZONES: [(&str, usize); 3] = [("Keyboard", 86), ("Logo", 2), ("Underglow", 26)];

/// The key ids in LED order: `default_tkl_led_names` with Left Windows
/// (0x15) inserted at 7 and Left Alt (0x1D) at 12.
fn key_ids() -> Vec<u8> {
    let mut leds: Vec<(&str, u8)> = SCOPE_TKL_BASE.to_vec();
    leds.insert(7, ("Key: Left Windows", 0x15));
    leds.insert(12, ("Key: Left Alt", 0x1D));

    let total: usize = ZONES.iter().map(|&(_, count)| count).sum();
    leds.truncate(total);
    leds.into_iter().map(|(_, id)| id).collect()
}

/// OpenRGB `AuraKeyboardController::SendDirect`.
fn direct_packets(ids: &[u8], colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let frames: Vec<[u8; 4]> = ids
        .iter()
        .zip(colors)
        .map(|(&id, color)| [id, color.r, color.g, color.b])
        .collect();
    let frame_count = frames.len() as u8 as usize;
    let packet_count = frame_count.div_ceil(FRAMES_PER_PACKET);
    let mut packet = [0u8; PACKET_LEN];
    let mut packets = Vec::new();

    packet[1] = 0xC0;
    packet[2] = 0x81;
    packet[3] = (packet_count * FRAMES_PER_PACKET) as u8;
    packet[4] = 0x00;

    for chunk in frames[..frame_count].chunks(FRAMES_PER_PACKET) {
        if chunk.len() < FRAMES_PER_PACKET {
            packet[5 + chunk.len() * 4..5 + FRAMES_PER_PACKET * 4].fill(0xFF);
        }

        for (index, frame) in chunk.iter().enumerate() {
            packet[5 + index * 4..9 + index * 4].copy_from_slice(frame);
        }

        packets.push(packet);
        packet[3] = packet[3].wrapping_sub(FRAMES_PER_PACKET as u8);
    }

    packets
}

struct AuraKeyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
    ids: Vec<u8>,
}

impl<T: Transport> Device for AuraKeyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < self.ids.len() {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        for packet in direct_packets(&self.ids, colors) {
            write(&mut self.io, &packet, "ASUS Aura keyboard: direct")?;
        }

        let mut answer = [0u8; PACKET_LEN];
        let _ = self.io.read_timeout(&mut answer, READ_TIMEOUT);
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        direct_only_modes(0)
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != 0 {
            return Err(no_such_mode(index));
        }

        self.set_colors(colors)
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> AuraKeyboard<T> {
    let zones = ZONES
        .iter()
        .map(|&(zone, count)| ZoneInfo::fixed(zone, count))
        .collect();

    AuraKeyboard {
        info: device_info(node, id, name, DeviceKind::Keyboard, NAME, zones),
        io,
        ids: key_ids(),
    }
}

struct AsusAuraKeyboard;

impl Driver for AsusAuraKeyboard {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry.name)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraKeyboard)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn layout_has_one_id_per_led() {
        let ids = key_ids();
        assert_eq!(SCOPE_TKL_BASE.len() + 2, 114);
        assert_eq!(ids.len(), 114);
        assert_eq!(ids[7], 0x15);
        assert_eq!(ids[12], 0x1D);
        // Logo 1/2 follow the keys, the underglow ends the list.
        assert_eq!(ids[86..88], [0x80, 0x90]);
        assert_eq!(ids[113], 0xCE);
    }

    #[test]
    fn frames_are_packed_like_openrgb() {
        let ids = key_ids();
        let colors = vec![Rgb::new(1, 2, 3); ids.len()];
        let packets = direct_packets(&ids, &colors);

        assert_eq!(packets.len(), 8);
        assert_eq!(
            packets[0][..9],
            [0x00, 0xC0, 0x81, 120, 0x00, 0x00, 1, 2, 3]
        );
        assert_eq!(packets[1][3], 105);
        assert_eq!(packets[7][3], 15);
        // 114 = 7 * 15 + 9: the last 6 frames are 0xFF.
        assert_eq!(packets[7][5 + 9 * 4..65], [0xFF; 24]);
        assert_eq!(packets[7][5..9], [ids[105], 1, 2, 3]);
    }

    #[test]
    fn set_colors_writes_and_reads() {
        let io = Recorder::default();
        let node = hid_info(0x190C, Some(1), &[(0xFF00, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Strix Scope TKL");

        assert_eq!(device.info().led_count(), 114);
        device.set_colors(&vec![Rgb::BLACK; 114]).unwrap();
        assert_eq!(io.writes().len(), 8);
    }
}
