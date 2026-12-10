// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI laptop SteelSeries RGB devices: per-key keyboard (KLC), lightbar and
//! logo (ALC) of the Raider A18 HX, Raider 18 HX AI and Raider GE68HX.
//!
//! Ported from OpenRGB 1.1 `Controllers/MSILaptopController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `MSILaptopController::SetLEDs`, the detector with its model table and
//! `RGBController_MSILaptop`'s zone setup.
//!
//! Matching, as OpenRGB's registrations (SteelSeries vendor id 0x1038):
//!
//! | OpenRGB name | Product id | Interface | Kind |
//! |---|---|---|---|
//! | MSI Laptop Keyboard | 0x1122 | any | KLC keyboard |
//! | MSI Laptop Lightbar | 0x1161 | 0 | ALC lightbar and logo |
//! | MSI GE68HX Keyboard | 0x113a | 0 | KLC keyboard |
//! | MSI GE68HX Lightbar | 0x114b | 0 | KLC lightbar and logo |
//!
//! and only when the DMI board vendor is `Micro-Star International Co.,
//! Ltd.` and the DMI product name (`/sys/class/dmi/id/product_name`) is one
//! of the known models. OpenRGB's `getManufacturer()` is the board vendor.
//!
//! Colour byte order is RGB. Keyboard matrices are not ported: the
//! keyboard is one zone `Keyboard` with one named LED per key (the key
//! names and USB usage ids of OpenRGB's table).
//!
//! `set_colors` sends the Direct update of OpenRGB (nothing in these
//! protocols stores to flash):
//!
//! - KLC and ALC: one 525-byte feature report `00 0c 00 <66|06> 00` followed
//!   by 130 four-byte slots `<led id> r g b`; unused slots carry the id
//!   0xFF.
//! - KLC lightbar: feature reports of up to 30 LEDs, `00 0e 00 <count> 00`
//!   followed by 12-byte entries `r g b 00*6 01 00 <zone id>`, then the
//!   65-byte output report `00 0d 00 02 00` that OpenRGB sends after every
//!   update.
//!
//! Lighting modes: OpenRGB offers the single mode `Direct` (per-LED
//! colours, value 0) for every device here; `set_mode` is `set_colors`.
//!
//! Detection only opens the nodes and sends nothing. The nodes of product
//! id 0x1122 are matched on any interface, like OpenRGB; a second node of
//! the same device gets the id suffix `#2`.

use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::dmi::DmiInfo;
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::sysfs;

const STEELSERIES_VID: u16 = 0x1038;
const RAIDER_A18_KLC_PID: u16 = 0x1122;
const RAIDER_A18_ALC_PID: u16 = 0x1161;
const GE68HX_KEYBOARD_PID: u16 = 0x113A;
const GE68HX_LIGHTBAR_PID: u16 = 0x114B;

const DRIVER_NAME: &str = "msi_laptop";
const VENDOR: &str = "SteelSeries";
const DMI_VENDOR: &str = "Micro-Star International Co., Ltd.";
const DMI_PRODUCT_NAME: &str = "/sys/class/dmi/id/product_name";

const PACKET_SIZE: usize = 525;
const PAYLOAD_OFFSET: usize = 5;
const COMMAND: u8 = 0x0C;
const KLC_PACKET_ID: u8 = 0x66;
const ALC_PACKET_ID: u8 = 0x06;
const LIGHTBAR_LEDS_PER_PACKET: usize = 30;
const LIGHTBAR_COMMIT_LEN: usize = 65;

/// The only mode of `RGBController_MSILaptop`: `Direct`, value 0 (never set
/// by OpenRGB, so the `mode` default).
const MODE_DIRECT: u32 = 0;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiLaptop)]
}

/// `msi_laptop_device`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Klc,
    Alc,
    KlcLightbar,
}

/// One LED: its name and the id the controller addresses it by.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Led {
    name: String,
    id: u8,
}

/// The lightbar and logo layout of a model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Lightbar {
    /// Three lightbar LEDs (ids 0-2) and the logo (id 3).
    RaiderA18,
    /// The logo (id 0) and 52 lightbar LEDs (ids 1-52).
    Ge68hx,
}

impl Lightbar {
    fn leds(self) -> Vec<Led> {
        let led = |name: String, id: u8| Led { name, id };

        match self {
            Lightbar::RaiderA18 => (0..3u8)
                .map(|index| led(format!("Lightbar {}", index + 1), index))
                .chain([led("Logo".to_string(), 3)])
                .collect(),
            Lightbar::Ge68hx => [led("Logo".to_string(), 0)]
                .into_iter()
                .chain((1..=52u8).map(|index| led(format!("Lightbar {index}"), index)))
                .collect(),
        }
    }

    /// `alc_lightbar_leds`: the LEDs of the Lightbar zone.
    fn lightbar_leds(self) -> usize {
        match self {
            Lightbar::RaiderA18 => 3,
            Lightbar::Ge68hx => 52,
        }
    }
}

/// `msi_laptop_models`: every model shares the keyboard layout.
const MODELS: [(&str, Lightbar); 3] = [
    ("Raider A18 HX A9WJG", Lightbar::RaiderA18),
    ("Raider 18 HX AI A2XWIG", Lightbar::RaiderA18),
    ("Raider GE68HX 13VF", Lightbar::Ge68hx),
];

/// `msi_raider_a18_klc_leds`: key name and USB usage id.
const KLC_KEYS: [(&str, u8); 102] = [
    ("Key: A", 0x04),
    ("Key: B", 0x05),
    ("Key: C", 0x06),
    ("Key: D", 0x07),
    ("Key: E", 0x08),
    ("Key: F", 0x09),
    ("Key: G", 0x0A),
    ("Key: H", 0x0B),
    ("Key: I", 0x0C),
    ("Key: J", 0x0D),
    ("Key: K", 0x0E),
    ("Key: L", 0x0F),
    ("Key: M", 0x10),
    ("Key: N", 0x11),
    ("Key: O", 0x12),
    ("Key: P", 0x13),
    ("Key: Q", 0x14),
    ("Key: R", 0x15),
    ("Key: S", 0x16),
    ("Key: T", 0x17),
    ("Key: U", 0x18),
    ("Key: V", 0x19),
    ("Key: W", 0x1A),
    ("Key: X", 0x1B),
    ("Key: Y", 0x1C),
    ("Key: Z", 0x1D),
    ("Key: 1", 0x1E),
    ("Key: 2", 0x1F),
    ("Key: 3", 0x20),
    ("Key: 4", 0x21),
    ("Key: 5", 0x22),
    ("Key: 6", 0x23),
    ("Key: 7", 0x24),
    ("Key: 8", 0x25),
    ("Key: 9", 0x26),
    ("Key: 0", 0x27),
    ("Key: Escape", 0x29),
    ("Key: Tab", 0x2B),
    ("Key: Space", 0x2C),
    ("Key: -", 0x2D),
    ("Key: =", 0x2E),
    ("Key: [", 0x2F),
    ("Key: ]", 0x30),
    ("Key: ;", 0x33),
    ("Key: '", 0x34),
    ("Key: `", 0x35),
    ("Key: ,", 0x36),
    ("Key: .", 0x37),
    ("Key: /", 0x38),
    ("Key: Caps Lock", 0x39),
    ("Key: F1", 0x3A),
    ("Key: F2", 0x3B),
    ("Key: F3", 0x3C),
    ("Key: F4", 0x3D),
    ("Key: F5", 0x3E),
    ("Key: F6", 0x3F),
    ("Key: F7", 0x40),
    ("Key: F8", 0x41),
    ("Key: F9", 0x42),
    ("Key: F10", 0x43),
    ("Key: F11", 0x44),
    ("Key: F12", 0x45),
    ("Key: Print Screen", 0x46),
    ("Key: Scroll Lock", 0x47),
    ("Key: Insert", 0x49),
    ("Home/Page Up", 0x4B),
    ("Key: Delete", 0x4C),
    ("Key: Page Down", 0x4E),
    ("Key: Right Arrow", 0x4F),
    ("Key: Left Arrow", 0x50),
    ("Key: Down Arrow", 0x51),
    ("Key: Up Arrow", 0x52),
    ("Key: Num Lock", 0x53),
    ("Key: Number Pad /", 0x54),
    ("Key: Number Pad *", 0x55),
    ("Key: Number Pad -", 0x56),
    ("Key: Number Pad +", 0x57),
    ("Key: Number Pad Enter", 0x58),
    ("Key: Number Pad 1", 0x59),
    ("Key: Number Pad 2", 0x5A),
    ("Key: Number Pad 3", 0x5B),
    ("Key: Number Pad 4", 0x5C),
    ("Key: Number Pad 5", 0x5D),
    ("Key: Number Pad 6", 0x5E),
    ("Key: Number Pad 7", 0x5F),
    ("Key: Number Pad 8", 0x60),
    ("Key: Number Pad 9", 0x61),
    ("Key: Number Pad 0", 0x62),
    ("Key: Number Pad .", 0x63),
    ("Key: Power", 0x66),
    ("Key: Left Control", 0xE0),
    ("Key: Left Shift", 0xE1),
    ("Key: Left Alt", 0xE2),
    ("Key: Left Windows", 0xE3),
    ("Key: Right Windows", 0xE4),
    ("Key: Right Fn", 0xF0),
    ("Key: Enter", 0x28),
    ("Key: Backspace", 0x2A),
    ("Key: \\", 0x31),
    ("Key: \\ (ISO)", 0x64),
    ("Key: Right Shift", 0xE5),
    ("Key: Right Alt", 0xE6),
];

fn klc_leds() -> Vec<Led> {
    KLC_KEYS
        .iter()
        .map(|&(name, id)| Led {
            name: name.to_string(),
            id,
        })
        .collect()
}

fn find_model(board_vendor: &str, product_name: &str) -> Option<Lightbar> {
    if board_vendor != DMI_VENDOR {
        return None;
    }

    MODELS
        .iter()
        .find(|(name, _)| *name == product_name)
        .map(|&(_, lightbar)| lightbar)
}

/// The device kind and OpenRGB's registered name for a node, if it is one
/// of ours.
fn classify(info: &HidDeviceInfo) -> Option<(Kind, &'static str)> {
    if info.vendor_id != STEELSERIES_VID {
        return None;
    }

    let interface0 = info.interface_number == Some(0);

    match info.product_id {
        RAIDER_A18_KLC_PID => Some((Kind::Klc, "MSI Laptop Keyboard")),
        RAIDER_A18_ALC_PID if interface0 => Some((Kind::Alc, "MSI Laptop Lightbar")),
        GE68HX_KEYBOARD_PID if interface0 => Some((Kind::Klc, "MSI GE68HX Keyboard")),
        GE68HX_LIGHTBAR_PID if interface0 => Some((Kind::KlcLightbar, "MSI GE68HX Lightbar")),
        _ => None,
    }
}

/// Zones and LEDs of a device (`RGBController_MSILaptop::SetupZones`). The
/// colours arrive in LED order, which is zone order.
fn layout(kind: Kind, lightbar: Lightbar) -> (Vec<ZoneInfo>, Vec<Led>) {
    match kind {
        Kind::Klc => {
            let leds = klc_leds();
            (vec![ZoneInfo::fixed("Keyboard", leds.len())], leds)
        }
        Kind::KlcLightbar => (
            vec![
                ZoneInfo::fixed("Logo", 1),
                ZoneInfo::fixed("Lightbar", lightbar.lightbar_leds()),
            ],
            lightbar.leds(),
        ),
        Kind::Alc => (
            vec![
                ZoneInfo::fixed("Lightbar", lightbar.lightbar_leds()),
                ZoneInfo::fixed("Logo", 1),
            ],
            lightbar.leds(),
        ),
    }
}

/// The 525-byte feature report of the KLC and ALC Direct update.
fn slots_packet(kind: Kind, leds: &[Led], colors: &[Rgb]) -> [u8; PACKET_SIZE] {
    let mut buf = [0u8; PACKET_SIZE];

    buf[0x01] = COMMAND;
    buf[0x03] = if kind == Kind::Klc {
        KLC_PACKET_ID
    } else {
        ALC_PACKET_ID
    };

    // Unused LED ids are 0xFF so the controller ignores them
    for slot in 0..(PACKET_SIZE - PAYLOAD_OFFSET) / 4 {
        buf[PAYLOAD_OFFSET + slot * 4] = 0xFF;
    }

    for (index, (led, color)) in leds.iter().zip(colors).enumerate() {
        let offset = PAYLOAD_OFFSET + index * 4;

        if offset + 3 >= PACKET_SIZE {
            break;
        }

        buf[offset] = led.id;
        buf[offset + 1] = color.r;
        buf[offset + 2] = color.g;
        buf[offset + 3] = color.b;
    }

    buf
}

/// The feature reports (at most 30 LEDs each) of the lightbar update.
fn lightbar_packets(leds: &[Led], colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    let count = leds.len().min(colors.len());
    let mut packets = Vec::new();
    let mut sent = 0;

    while sent < count {
        let in_packet = (count - sent).min(LIGHTBAR_LEDS_PER_PACKET);
        let mut buf = [0u8; PACKET_SIZE];

        buf[0x01] = 0x0E;
        buf[0x03] = in_packet as u8;

        for slot in 0..in_packet {
            let led = &leds[sent + slot];
            let color = colors[sent + slot];
            let offset = PAYLOAD_OFFSET + slot * 12;

            buf[offset] = color.r;
            buf[offset + 1] = color.g;
            buf[offset + 2] = color.b;
            buf[offset + 9] = 0x01;
            buf[offset + 11] = led.id;
        }

        packets.push(buf);
        sent += in_packet;
    }

    packets
}

/// The output report that follows a lightbar update.
fn lightbar_commit() -> [u8; LIGHTBAR_COMMIT_LEN] {
    let mut buf = [0u8; LIGHTBAR_COMMIT_LEN];

    buf[0x01] = 0x0D;
    buf[0x03] = 0x02;
    buf
}

/// Where reports go; the hidraw node, or a recorder in tests.
trait Output: Send {
    fn feature(&mut self, report: &[u8]) -> std::io::Result<()>;
    fn output(&mut self, report: &[u8]) -> std::io::Result<()>;
}

impl Output for HidDevice {
    fn feature(&mut self, report: &[u8]) -> std::io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }

    fn output(&mut self, report: &[u8]) -> std::io::Result<()> {
        self.write(report).map(|_| ())
    }
}

struct MsiDevice<T: Output> {
    info: DeviceInfo,
    kind: Kind,
    leds: Vec<Led>,
    output: T,
}

impl<T: Output> Device for MsiDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let result = if self.kind == Kind::KlcLightbar {
            lightbar_packets(&self.leds, colors)
                .iter()
                .try_for_each(|packet| self.output.feature(packet))
                .and_then(|()| self.output.output(&lightbar_commit()))
        } else {
            self.output
                .feature(&slots_packet(self.kind, &self.leds, colors))
        };

        result.map_err(|err| Error::io("MSI laptop RGB write", err))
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
            _ => Err(Error::unsupported("no such mode")),
        }
    }
}

/// Nodes of ours with their ids; a second node of the same device gets
/// `#2`, ... The order is the enumeration order.
fn assign_ids(nodes: &[HidDeviceInfo]) -> Vec<(&HidDeviceInfo, Kind, &'static str, String)> {
    let mut result: Vec<(&HidDeviceInfo, Kind, &'static str, String)> = Vec::new();

    for node in nodes {
        let Some((kind, name)) = classify(node) else {
            continue;
        };
        let base = node.stable_id();
        let prefix = format!("{base}#");
        let taken = result
            .iter()
            .filter(|(.., id)| *id == base || id.starts_with(&prefix))
            .count();
        let id = if taken == 0 {
            base
        } else {
            format!("{base}#{}", taken + 1)
        };

        result.push((node, kind, name, id));
    }

    result
}

fn build_device<T: Output>(
    output: T,
    node: &HidDeviceInfo,
    kind: Kind,
    name: &str,
    id: String,
    lightbar: Lightbar,
) -> MsiDevice<T> {
    let (zones, leds) = layout(kind, lightbar);

    MsiDevice {
        info: DeviceInfo {
            id,
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            kind: if kind == Kind::Klc {
                DeviceKind::Keyboard
            } else {
                DeviceKind::LedStrip
            },
            location: node.location(),
            driver: DRIVER_NAME.to_string(),
            zones,
        },
        kind,
        leds,
        output,
    }
}

struct MsiLaptop;

impl Driver for MsiLaptop {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let product_name = sysfs::read_string(DMI_PRODUCT_NAME).unwrap_or_default();
        let Some(lightbar) = find_model(&ctx.dmi().board_vendor, &product_name) else {
            return Vec::new();
        };
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, kind, name, id) in assign_ids(&nodes) {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(output) => {
                    ctx.log(format!("{name} ({product_name}) at {path}"));
                    devices.push(Box::new(build_device(
                        output, node, kind, name, id, lightbar,
                    )));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let product_name = sysfs::read_string(DMI_PRODUCT_NAME).unwrap_or_default();
        let board_vendor = DmiInfo::read().board_vendor;

        find_model(&board_vendor, &product_name)?;
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR
        || !controller.description.starts_with(DMI_VENDOR)
        || !controller.description.ends_with(" RGB Device")
    {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let (_, _, _, id) = assign_ids(nodes)
        .into_iter()
        .find(|(node, ..)| node.path == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(id, controller.name.clone(), colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::BUS_USB;
    use crate::mode::{check_modes, ColorMode};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Reports = Arc<Mutex<Vec<(&'static str, Vec<u8>)>>>;

    #[derive(Clone, Default)]
    struct Recorder {
        log: Reports,
    }

    impl Output for Recorder {
        fn feature(&mut self, report: &[u8]) -> std::io::Result<()> {
            self.log.lock().unwrap().push(("feature", report.to_vec()));
            Ok(())
        }

        fn output(&mut self, report: &[u8]) -> std::io::Result<()> {
            self.log.lock().unwrap().push(("output", report.to_vec()));
            Ok(())
        }
    }

    fn node(path: &str, product_id: u16, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: STEELSERIES_VID,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input0".into(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn key_table_is_complete() {
        let leds = klc_leds();

        assert_eq!(leds.len(), KLC_KEYS.len());
        assert_eq!(leds.len(), 102);
        assert_eq!(
            leds[0],
            Led {
                name: "Key: A".into(),
                id: 0x04
            }
        );
        assert!(leds
            .iter()
            .any(|led| led.name == "Home/Page Up" && led.id == 0x4B));
        assert!(leds
            .iter()
            .any(|led| led.name == "Key: \\ (ISO)" && led.id == 0x64));

        // Every id is unique and fits in the slot area
        let mut ids: Vec<u8> = leds.iter().map(|led| led.id).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), leds.len());
        assert!(leds.len() <= (PACKET_SIZE - PAYLOAD_OFFSET) / 4);
    }

    #[test]
    fn matching_follows_openrgb() {
        let kind = |pid, interface| classify(&node("/dev/hidraw1", pid, interface));

        assert_eq!(kind(0x1122, None), Some((Kind::Klc, "MSI Laptop Keyboard")));
        assert_eq!(
            kind(0x1122, Some(2)),
            Some((Kind::Klc, "MSI Laptop Keyboard"))
        );
        assert_eq!(
            kind(0x1161, Some(0)),
            Some((Kind::Alc, "MSI Laptop Lightbar"))
        );
        assert_eq!(kind(0x1161, Some(1)), None);
        assert_eq!(
            kind(0x113A, Some(0)),
            Some((Kind::Klc, "MSI GE68HX Keyboard"))
        );
        assert_eq!(kind(0x113A, None), None);
        assert_eq!(
            kind(0x114B, Some(0)),
            Some((Kind::KlcLightbar, "MSI GE68HX Lightbar"))
        );
        assert_eq!(kind(0x1234, Some(0)), None);

        let mut other = node("/dev/hidraw1", 0x1122, None);
        other.vendor_id = 0x1039;
        assert_eq!(classify(&other), None);
    }

    #[test]
    fn model_match_needs_vendor_and_product() {
        assert_eq!(
            find_model("Micro-Star International Co., Ltd.", "Raider GE68HX 13VF"),
            Some(Lightbar::Ge68hx)
        );
        assert_eq!(
            find_model("Micro-Star International Co., Ltd.", "Raider A18 HX A9WJG"),
            Some(Lightbar::RaiderA18)
        );
        assert_eq!(
            find_model(
                "Micro-Star International Co., Ltd.",
                "Raider 18 HX AI A2XWIG"
            ),
            Some(Lightbar::RaiderA18)
        );
        assert_eq!(find_model("Gigabyte", "Raider GE68HX 13VF"), None);
        assert_eq!(find_model(DMI_VENDOR, "Katana"), None);
    }

    #[test]
    fn layouts() {
        let (zones, leds) = layout(Kind::Klc, Lightbar::RaiderA18);
        assert_eq!(zones, vec![ZoneInfo::fixed("Keyboard", 102)]);
        assert_eq!(leds.len(), 102);

        let (zones, leds) = layout(Kind::Alc, Lightbar::RaiderA18);
        assert_eq!(
            zones,
            vec![ZoneInfo::fixed("Lightbar", 3), ZoneInfo::fixed("Logo", 1)]
        );
        let ids: Vec<u8> = leds.iter().map(|led| led.id).collect();
        assert_eq!(ids, [0, 1, 2, 3]);
        assert_eq!(leds[3].name, "Logo");

        let (zones, leds) = layout(Kind::KlcLightbar, Lightbar::Ge68hx);
        assert_eq!(
            zones,
            vec![ZoneInfo::fixed("Logo", 1), ZoneInfo::fixed("Lightbar", 52)]
        );
        assert_eq!(leds.len(), 53);
        assert_eq!(
            leds[0],
            Led {
                name: "Logo".into(),
                id: 0
            }
        );
        assert_eq!(
            leds[52],
            Led {
                name: "Lightbar 52".into(),
                id: 52
            }
        );
        assert_eq!(
            zones.iter().map(|zone| zone.led_count).sum::<usize>(),
            leds.len()
        );
    }

    #[test]
    fn slots_packet_layout() {
        let leds = vec![
            Led {
                name: "a".into(),
                id: 0x04,
            },
            Led {
                name: "b".into(),
                id: 0xE0,
            },
        ];
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let klc = slots_packet(Kind::Klc, &leds, &colors);

        assert_eq!(&klc[..5], &[0x00, 0x0C, 0x00, 0x66, 0x00]);
        assert_eq!(&klc[5..13], &[0x04, 1, 2, 3, 0xE0, 4, 5, 6]);
        assert_eq!(klc[13], 0xFF);
        assert_eq!(klc[13 + 4], 0xFF);
        // The last of the 130 slots, and the byte after the slots
        assert_eq!(klc[5 + 129 * 4], 0xFF);
        assert_eq!(klc[524], 0x00);
        assert_eq!(klc.len(), 525);

        let alc = slots_packet(Kind::Alc, &leds, &colors);
        assert_eq!(alc[3], 0x06);
    }

    #[test]
    fn lightbar_packets_chunk_by_thirty() {
        let leds = Lightbar::Ge68hx.leds();
        let colors: Vec<Rgb> = (0..leds.len() as u8)
            .map(|i| Rgb::new(i, 0xA0, 0xB0))
            .collect();
        let packets = lightbar_packets(&leds, &colors);

        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][..5], &[0x00, 0x0E, 0x00, 30, 0x00]);
        assert_eq!(&packets[1][..5], &[0x00, 0x0E, 0x00, 23, 0x00]);

        // First LED: logo, id 0, colour (0, A0, B0)
        assert_eq!(&packets[0][5..8], &[0, 0xA0, 0xB0]);
        assert!(packets[0][8..14].iter().all(|&b| b == 0));
        assert_eq!(&packets[0][14..17], &[0x01, 0x00, 0x00]);
        // Second LED: "Lightbar 1", id 1
        assert_eq!(&packets[0][17..20], &[1, 0xA0, 0xB0]);
        assert_eq!(packets[0][17 + 11], 1);
        // LED 31 opens the second packet
        assert_eq!(&packets[1][5..8], &[30, 0xA0, 0xB0]);
        assert_eq!(packets[1][5 + 11], 30);

        let commit = lightbar_commit();
        assert_eq!(&commit[..5], &[0x00, 0x0D, 0x00, 0x02, 0x00]);
        assert_eq!(commit.len(), 65);
    }

    #[test]
    fn devices_send_their_reports() {
        let nodes = [node("/dev/hidraw1", 0x114B, Some(0))];
        let recorder = Recorder::default();
        let log = Arc::clone(&recorder.log);
        let mut device = build_device(
            recorder,
            &nodes[0],
            Kind::KlcLightbar,
            "MSI GE68HX Lightbar",
            "id".into(),
            Lightbar::Ge68hx,
        );

        assert_eq!(device.info().kind, DeviceKind::LedStrip);
        assert_eq!(device.info().led_count(), 53);
        device.set_colors(&[Rgb::WHITE; 53]).unwrap();

        let log = log.lock().unwrap();
        let kinds: Vec<&str> = log.iter().map(|(kind, _)| *kind).collect();
        assert_eq!(kinds, ["feature", "feature", "output"]);
        assert_eq!(log[2].1.len(), 65);

        let recorder = Recorder::default();
        let log = Arc::clone(&recorder.log);
        let mut keyboard = build_device(
            recorder,
            &nodes[0],
            Kind::Klc,
            "MSI Laptop Keyboard",
            "kb".into(),
            Lightbar::RaiderA18,
        );

        assert_eq!(keyboard.info().kind, DeviceKind::Keyboard);
        keyboard.set_colors(&[Rgb::new(9, 9, 9); 102]).unwrap();
        assert_eq!(log.lock().unwrap().len(), 1);
        assert_eq!(log.lock().unwrap()[0].1.len(), PACKET_SIZE);
    }

    #[test]
    fn direct_is_the_only_mode() {
        let node = node("/dev/hidraw1", 0x1122, None);
        let recorder = Recorder::default();
        let log = Arc::clone(&recorder.log);
        let mut keyboard = build_device(
            recorder,
            &node,
            Kind::Klc,
            "MSI Laptop Keyboard",
            "kb".into(),
            Lightbar::RaiderA18,
        );
        let modes = keyboard.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].saves_automatically());

        let colors = [Rgb::new(1, 2, 3); 102];
        keyboard.set_mode(0, &modes[0].defaults, &colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 1);
        assert_eq!(
            log.lock().unwrap()[0].1,
            slots_packet(Kind::Klc, &keyboard.leds, &colors).to_vec()
        );
        assert!(keyboard.set_mode(1, &modes[0].defaults, &colors).is_err());

        for (kind, lightbar) in [
            (Kind::Alc, Lightbar::RaiderA18),
            (Kind::KlcLightbar, Lightbar::Ge68hx),
        ] {
            let device = build_device(
                Recorder::default(),
                &node,
                kind,
                "lightbar",
                "lb".into(),
                lightbar,
            );
            assert!(check_modes(&device.modes()).is_empty());
            assert_eq!(device.modes().len(), 1);
        }
    }

    #[test]
    fn ids_and_import() {
        let mut second = node("/dev/hidraw2", 0x1122, Some(1));
        second.physical_path = "usb-0000:00:14.0-3/input1".into();
        let nodes = vec![node("/dev/hidraw1", 0x1122, Some(0)), second];
        let assigned = assign_ids(&nodes);

        assert_eq!(assigned[0].3, "hid:1038:1122:usb-0000:00:14.0-3");
        assert_eq!(assigned[1].3, "hid:1038:1122:usb-0000:00:14.0-3#2");

        let controller = OpenRgbController {
            name: "MSI Laptop Keyboard".into(),
            vendor: "SteelSeries".into(),
            description: "Micro-Star International Co., Ltd. Raider A18 HX A9WJG RGB Device".into(),
            location: "HID: /dev/hidraw2".into(),
            colors: vec![Rgb::new(1, 2, 3); 102],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:1038:1122:usb-0000:00:14.0-3#2");
        assert_eq!(config.colors.len(), 102);

        let foreign = OpenRgbController {
            vendor: "Other".into(),
            ..controller
        };
        assert!(import_with(&foreign, &nodes).is_none());
    }
}
