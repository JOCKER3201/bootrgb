//! OpenRGB's G815 and G915 keyboard controllers (`LogitechG815Controller`,
//! `LogitechG915Controller` and their RGB controllers): per-key direct
//! frames on fixed HID++ feature indices, keys grouped by colour into
//! "big" frames (one colour, up to 13 keys, 0x6F) and "little" frames (up
//! to 4 key/colour pairs, 0x1F), then a commit (0x7F).

use std::collections::BTreeMap;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

use super::hidpp::{write_and_read, Link, LONG_LEN, REPORT_LONG, REPORT_SHORT};
use super::keys::{KeyEntry, G815_KEYS, G915_KEYS, G915_TKL_KEY_COUNT};
use super::LOGITECH_VID;

pub const DRIVER_G815: &str = "logitech_g815";
pub const DRIVER_G915: &str = "logitech_g915";

const READ_TIMEOUT: Duration = Duration::from_millis(300);

const FRAME_LITTLE: u8 = 0x1F;
const FRAME_BIG: u8 = 0x6F;
const COMMIT: u8 = 0x7F;
const DATA_FRAME_SIZE: usize = 16;
const BIG_FRAME_MAX_KEYS: usize = 13;
const LITTLE_FRAME_MAX_KEYS: usize = 4;

const ZONE_GKEYS: u8 = 0x03;
const ZONE_MODIFIERS: u8 = 0x04;
const ZONE_DIRECT_KEYBOARD: u8 = 0x01;
const ZONE_DIRECT_LOGO: u8 = 0x10;

/// The key code a direct frame carries for a table entry (OpenRGB
/// `DeviceUpdateLEDs`).
pub fn key_code(entry: &KeyEntry) -> u8 {
    match entry.zone {
        ZONE_GKEYS => entry.index.wrapping_add(0xB3),
        ZONE_MODIFIERS => entry.index.wrapping_sub(0x78),
        ZONE_DIRECT_KEYBOARD => entry.index.wrapping_sub(0x03),
        ZONE_DIRECT_LOGO => entry.index.wrapping_add(0xD1),
        _ => entry.index,
    }
}

/// One direct frame: type and 16 data bytes.
pub type Frame = (u8, [u8; DATA_FRAME_SIZE]);

/// OpenRGB's grouping. `g915` selects the G915 packing, where the
/// remainder of a colour with more than 4 keys goes into little frames;
/// the G815 sends every chunk of such a colour as a big frame.
pub fn build_frames(codes: &[u8], colors: &[Rgb], g915: bool) -> Vec<Frame> {
    let mut by_color: BTreeMap<u32, Vec<u8>> = BTreeMap::new();

    for (&code, color) in codes.iter().zip(colors) {
        by_color.entry(color.to_u32()).or_default().push(code);
    }

    let mut big = Vec::new();
    let mut little: Vec<(Rgb, u8)> = Vec::new();

    for (color, keys) in by_color {
        let color = Rgb::from_u32(color);

        if keys.len() <= LITTLE_FRAME_MAX_KEYS {
            little.extend(keys.iter().map(|&key| (color, key)));
            continue;
        }

        for chunk in keys.chunks(BIG_FRAME_MAX_KEYS) {
            if g915 && chunk.len() <= LITTLE_FRAME_MAX_KEYS {
                little.extend(chunk.iter().map(|&key| (color, key)));
                continue;
            }

            let mut data = [0u8; DATA_FRAME_SIZE];
            data[..3].copy_from_slice(&[color.r, color.g, color.b]);
            data[3..3 + chunk.len()].copy_from_slice(chunk);

            if chunk.len() < BIG_FRAME_MAX_KEYS {
                data[3 + chunk.len()] = 0xFF;
            }

            big.push((FRAME_BIG, data));
        }
    }

    let mut frames = big;

    for chunk in little.chunks(LITTLE_FRAME_MAX_KEYS) {
        let mut data = [0u8; DATA_FRAME_SIZE];

        for (slot, (color, key)) in chunk.iter().enumerate() {
            data[slot * 4..slot * 4 + 4].copy_from_slice(&[*key, color.r, color.g, color.b]);
        }

        if chunk.len() < LITTLE_FRAME_MAX_KEYS {
            data[chunk.len() * 4] = 0xFF;
        }

        frames.push((FRAME_LITTLE, data));
    }

    frames
}

/// Fixed feature indices of a model and link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Indices {
    pub device_index: u8,
    pub disable_keys: u8,
    pub rgb_effects: u8,
    pub per_key: u8,
}

/// G815: 0x4522 at 0x08, 0x8071 at 0x0F, 0x8081 at 0x10.
pub const G815_INDICES: Indices = Indices {
    device_index: 0xFF,
    disable_keys: 0x08,
    rgb_effects: 0x0F,
    per_key: 0x10,
};

/// G915 over the cable.
pub const G915_WIRED_INDICES: Indices = Indices {
    device_index: 0xFF,
    disable_keys: 0x0E,
    rgb_effects: 0x09,
    per_key: 0x0A,
};

/// G915 through its receiver (device 1).
pub const G915_WIRELESS_INDICES: Indices = Indices {
    device_index: 0x01,
    disable_keys: 0x0F,
    rgb_effects: 0x0A,
    per_key: 0x0B,
};

fn long(indices: &Indices, feature: u8, function: u8, data: &[u8]) -> [u8; LONG_LEN] {
    let mut report = [0u8; LONG_LEN];
    report[0] = REPORT_LONG;
    report[1] = indices.device_index;
    report[2] = feature;
    report[3] = function;
    report[4..4 + data.len()].copy_from_slice(data);
    report
}

/// OpenRGB `InitializeDirect` (the G HUB screen-capture sequence): 0x4522
/// functions 3 and 1, then 0x8071 SetEffect "off" on clusters 0 and 1.
/// OpenRGB sets the persistence byte of those two SetEffect requests to 1;
/// it is 0 (volatile) here.
pub fn initialize_direct(indices: &Indices) -> Vec<[u8; LONG_LEN]> {
    vec![
        long(indices, indices.disable_keys, 0x3E, &[]),
        long(indices, indices.disable_keys, 0x1E, &[]),
        long(indices, indices.rgb_effects, 0x1E, &[0x00]),
        long(indices, indices.rgb_effects, 0x1E, &[0x01]),
    ]
}

pub fn direct_frame(indices: &Indices, frame: &Frame) -> [u8; LONG_LEN] {
    long(indices, indices.per_key, frame.0, &frame.1)
}

pub fn commit(indices: &Indices) -> [u8; LONG_LEN] {
    long(indices, indices.per_key, COMMIT, &[])
}

pub struct KeyboardDevice<L: Link> {
    info: DeviceInfo,
    link: L,
    indices: Indices,
    codes: Vec<u8>,
    g915: bool,
}

impl<L: Link> KeyboardDevice<L> {
    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        write_and_read(&mut self.link, report, READ_TIMEOUT)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }
}

impl<L: Link> Device for KeyboardDevice<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.codes.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.codes.len(),
                colors.len()
            )));
        }

        for report in initialize_direct(&self.indices) {
            self.write(&report)?;
        }

        for frame in build_frames(&self.codes.clone(), colors, self.g915) {
            self.write(&direct_frame(&self.indices, &frame))?;
        }

        self.write(&commit(&self.indices))
    }
}

/// HID++ short name probe of OpenRGB `ProbeG915ReceiverName` (receiver
/// 0xC547): `10 01 03 0E` (name length) and `10 01 03 1E` (name), both
/// reads.
fn probe_receiver_name<L: Link>(link: &mut L) -> Option<String> {
    let _ = write_and_read(
        link,
        &[REPORT_SHORT, 0x01, 0x03, 0x0E, 0, 0, 0],
        Duration::from_millis(100),
    );
    link.write_report(&[REPORT_SHORT, 0x01, 0x03, 0x1E, 0, 0, 0])
        .ok()?;

    for _ in 0..3 {
        let mut buffer = [0u8; 64];
        let len = link
            .read_report(&mut buffer, Duration::from_millis(200))
            .ok()?;

        if len < 8 {
            continue;
        }

        if buffer[..4] == [REPORT_LONG, 0x01, 0x03, 0x1E] {
            return Some(
                buffer[4..len]
                    .iter()
                    .take_while(|&&b| b != 0)
                    .map(|&b| b as char)
                    .collect(),
            );
        }
    }

    None
}

/// Routing of 0xC547 by the probed name: G915 X belongs to the unified
/// HID++ 2.0 path, G915 TKL and G915 here, anything else is skipped.
pub fn route_receiver_name(name: &str) -> Option<bool> {
    if name.contains("G915 X") {
        None
    } else if name.contains("G915 TKL") {
        Some(true)
    } else if name.contains("G915") {
        Some(false)
    } else {
        None
    }
}

#[derive(Clone, Copy)]
enum Variant {
    G813,
    G815,
    G915Receiver,
    G915Receiver2,
    G915Wired,
    G915TklReceiver,
    G915TklWired,
}

/// OpenRGB's registrations: (pid, interface, page, usage, variant, name).
const REGISTRATIONS: [(u16, u8, u16, u16, Variant, &str); 7] = [
    (
        0xC232,
        1,
        0xFF43,
        0x0602,
        Variant::G813,
        "G813 RGB Mechanical Gaming Keyboard",
    ),
    (
        0xC33F,
        1,
        0xFF43,
        0x0602,
        Variant::G815,
        "G815 RGB Mechanical Gaming Keyboard",
    ),
    (
        0xC541,
        2,
        0xFF00,
        2,
        Variant::G915Receiver,
        "G915 Wireless RGB Mechanical Gaming Keyboard",
    ),
    (
        0xC547,
        2,
        0xFF00,
        2,
        Variant::G915Receiver2,
        "G915 Wireless RGB Mechanical Gaming Keyboard (Receiver 2)",
    ),
    (
        0xC33E,
        2,
        0xFF00,
        2,
        Variant::G915Wired,
        "G915 Wireless RGB Mechanical Gaming Keyboard (Wired)",
    ),
    (
        0xC545,
        2,
        0xFF00,
        2,
        Variant::G915TklReceiver,
        "G915TKL Wireless RGB Mechanical Gaming Keyboard",
    ),
    (
        0xC343,
        2,
        0xFF00,
        2,
        Variant::G915TklWired,
        "G915TKL Wireless RGB Mechanical Gaming Keyboard (Wired)",
    ),
];

fn matches(info: &HidDeviceInfo, entry: &(u16, u8, u16, u16, Variant, &str)) -> bool {
    let (pid, interface, page, usage, variant, _) = *entry;

    info.matches(LOGITECH_VID, pid)
        && info.interface_number == Some(interface)
        && match variant {
            // OpenRGB needs both the 20-byte (0x0602) and 64-byte (0x0604)
            // collections
            Variant::G813 | Variant::G815 => {
                info.has_usage(page, 0x0602) && info.has_usage(page, 0x0604)
            }
            _ => info.has_usage(page, usage),
        }
}

pub struct KeyboardDriver {
    pub g915: bool,
}

impl Driver for KeyboardDriver {
    fn name(&self) -> &'static str {
        if self.g915 {
            DRIVER_G915
        } else {
            DRIVER_G815
        }
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, usize)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| {
                REGISTRATIONS
                    .iter()
                    .position(|entry| {
                        matches!(entry.4, Variant::G813 | Variant::G815) != self.g915
                            && matches(info, entry)
                    })
                    .map(|index| (info.clone(), index))
            })
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, index) in nodes {
            let (_, _, _, _, variant, name) = REGISTRATIONS[index];
            let path = node.path.display().to_string();

            let Ok(mut link) = node.open() else {
                ctx.log(format!("cannot open {path}"));
                continue;
            };

            let (indices, tkl) = match variant {
                Variant::G813 | Variant::G815 => (G815_INDICES, false),
                Variant::G915Receiver => (G915_WIRELESS_INDICES, false),
                Variant::G915TklReceiver => (G915_WIRELESS_INDICES, true),
                Variant::G915Wired => (G915_WIRED_INDICES, false),
                Variant::G915TklWired => (G915_WIRED_INDICES, true),
                Variant::G915Receiver2 => {
                    let probed = probe_receiver_name(&mut link).unwrap_or_default();

                    match route_receiver_name(&probed) {
                        Some(tkl) => (G915_WIRELESS_INDICES, tkl),
                        None => {
                            ctx.log(format!(
                                "{path}: 0xC547 reports \"{probed}\", not a G915/G915 TKL"
                            ));
                            continue;
                        }
                    }
                }
            };

            if !ctx.claim(path.clone()) {
                continue;
            }

            let keys: &[KeyEntry] = match (self.g915, tkl) {
                (false, _) => &G815_KEYS,
                (true, true) => &G915_KEYS[..G915_TKL_KEY_COUNT],
                (true, false) => &G915_KEYS,
            };

            let info = DeviceInfo {
                id: node.stable_id(),
                name: name.to_string(),
                vendor: "Logitech".to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", keys.len())],
            };

            devices.push(Box::new(KeyboardDevice {
                info,
                link,
                indices,
                codes: keys.iter().map(key_code).collect(),
                g915: self.g915,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.g915, controller, &hid::enumerate())
    }
}

fn import_with(
    g915: bool,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    let descriptions: &[&str] = if g915 {
        &[
            "Logitech G915 Keyboard Device",
            "Logitech G915TKL Keyboard Device",
        ]
    } else {
        &["Logitech G815 Keyboard Device"]
    };

    if !descriptions.contains(&controller.description.as_str()) {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let entry = REGISTRATIONS.iter().find(|entry| matches(node, entry))?;
    let colors = controller.effective_colors();

    (!colors.is_empty()).then(|| DeviceConfig::new(node.stable_id(), entry.5, colors))
}

#[cfg(test)]
mod tests {
    use super::super::hidpp::fake::FakeLink;
    use super::*;

    #[test]
    fn maps_key_codes() {
        // A: keyboard zone 0x04 -> 0x01
        assert_eq!(key_code(&KeyEntry::new("A", 0x01, 0x04)), 0x01);
        // G1: 0x01 + 0xB3
        assert_eq!(key_code(&KeyEntry::new("G1", 0x03, 0x01)), 0xB4);
        // Left Control: 0xE0 - 0x78
        assert_eq!(key_code(&KeyEntry::new("LCtrl", 0x04, 0xE0)), 0x68);
        // Logo: 0x01 + 0xD1
        assert_eq!(key_code(&KeyEntry::new("Logo", 0x10, 0x01)), 0xD2);
        assert_eq!(G815_KEYS.len(), 117);
        assert_eq!(G915_KEYS.len(), 117);
    }

    #[test]
    fn groups_keys_into_frames() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);
        let codes: Vec<u8> = (1..=20).collect();
        let mut colors = vec![red; 18];
        colors.extend([blue, blue]);

        let frames = build_frames(&codes, &colors, true);
        // red: 13 keys in a big frame, 5 left over -> big frame too (> 4);
        // blue: 2 keys in a little frame
        assert_eq!(frames.len(), 3);
        assert_eq!(frames[0].0, FRAME_BIG);
        assert_eq!(frames[0].1[..4], [255, 0, 0, 1]);
        assert_eq!(frames[1].1[3..9], [14, 15, 16, 17, 18, 0xFF]);
        assert_eq!(frames[2].0, FRAME_LITTLE);
        assert_eq!(frames[2].1[..9], [19, 0, 0, 255, 20, 0, 0, 255, 0xFF]);

        // 16 red keys: G915 puts the 3 left over into a little frame
        let frames = build_frames(&codes[..16], &[red; 16], true);
        assert_eq!(
            frames.iter().map(|f| f.0).collect::<Vec<_>>(),
            vec![FRAME_BIG, FRAME_LITTLE]
        );
        let frames = build_frames(&codes[..16], &[red; 16], false);
        assert_eq!(
            frames.iter().map(|f| f.0).collect::<Vec<_>>(),
            vec![FRAME_BIG, FRAME_BIG]
        );
    }

    #[test]
    fn routes_receiver_names() {
        assert_eq!(route_receiver_name("G915 TKL LIGHTSP"), Some(true));
        assert_eq!(route_receiver_name("G915 LIGHTSPEED"), Some(false));
        assert_eq!(route_receiver_name("G915 X LS"), None);
        assert_eq!(route_receiver_name("G515 LS TKL"), None);
    }

    #[test]
    fn writes_a_volatile_direct_sequence() {
        let link = FakeLink::silent();
        let written = link.written.clone();
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "G915".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: DRIVER_G915.to_string(),
            zones: vec![ZoneInfo::fixed("Keyboard", 2)],
        };
        let mut device = KeyboardDevice {
            info,
            link,
            indices: G915_WIRELESS_INDICES,
            codes: vec![0x01, 0x02],
            g915: true,
        };

        device.set_colors(&[Rgb::WHITE, Rgb::WHITE]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 6);
        assert_eq!(written[0][..4], [0x11, 0x01, 0x0F, 0x3E]);
        // SetEffect off on cluster 1, persistence byte 0
        assert_eq!(written[3][..5], [0x11, 0x01, 0x0A, 0x1E, 0x01]);
        assert_eq!(written[3][16], 0x00);
        assert_eq!(written[4][..4], [0x11, 0x01, 0x0B, FRAME_LITTLE]);
        assert_eq!(written[5][..4], [0x11, 0x01, 0x0B, COMMIT]);
    }
}
