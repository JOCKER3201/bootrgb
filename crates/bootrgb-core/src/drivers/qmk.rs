//! QMK keyboards over the QMK raw HID interface (usage page 0xFF60, usage
//! 0x61): the QMK OpenRGB protocol, VialRGB and Keychron's RGB extension.
//!
//! Ported from OpenRGB 1.1 `Controllers/QMKController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB):
//!
//! - `QMKOpenRGBController` (protocol revisions 9, B, C, D, E):
//!   [`openrgb_protocol`];
//! - `QMKVialRGBController`: [`vialrgb`];
//! - `QMKKeychronController`: [`keychron`];
//! - `QMKKeycodes` (LED names from keycodes): [`keycodes`];
//! - OpenRGB's `rgb2hsv` (VialRGB, Keychron and QMK "set mode" take HSV):
//!   [`hsv`].
//!
//! # Matching, as OpenRGB's registrations
//!
//! - QMK OpenRGB: `REGISTER_DYNAMIC_HID_DETECTOR_IPU(name, vid, pid, 1,
//!   0xFF60, 0x61)` for every entry the user lists in the configuration
//!   (OpenRGB settings `QMKOpenRGBDevices`; bootrgb `qmk_openrgb_devices`,
//!   see [`settings`]);
//! - VialRGB: `REGISTER_DYNAMIC_HID_DETECTOR_PU(name, vid, pid, 0xFF60,
//!   0x61)` for every configured entry (`QMKVialRGBDevices`;
//!   `qmk_vialrgb_devices`), plus the static Raspberry Pi 500+ (2E8A:0011)
//!   and YMDK 84 (20A0:422D);
//! - Keychron: `REGISTER_HID_DETECTOR_PU(0x3434, any product, 0xFF60, 0x61)`.
//!
//! That is 3 static detector registrations plus one per configured entry.
//! OpenRGB runs the three detectors independently; bootrgb claims a node
//! once and tries the families in the order QMK OpenRGB (explicitly listed
//! by the user), VialRGB, Keychron, keeping the first that identifies the
//! keyboard. All three are one driver, `qmk`.
//!
//! # Detection
//!
//! Detection sends only requests that read (protocol versions, device and
//! LED info, enabled modes/effects, layer-0 keycodes, Keychron feature and
//! firmware queries); none changes keyboard state, so a dry run detects
//! the same way. Stale input reports are drained (read and dropped) before
//! every request, because the QMK raw HID interface is shared with other
//! programs and with VIA/Vial.
//!
//! # Writing colours
//!
//! - QMK OpenRGB: `SET_MODE` to Direct with save = 0, then
//!   `DIRECT_MODE_SET_LEDS` packets; without Direct, `SET_MODE` to Static
//!   (one colour for the keyboard), save = 0.
//! - VialRGB: `VIALRGB_SET_MODE` Direct then `DIRECT_FASTSET`; without
//!   Direct, Solid Color. VialRGB applies modes without EEPROM writes.
//! - Keychron: VIA "set RGB matrix effect" to the per-key effect, per-key
//!   type Solid, then `PER_KEY_SET_COLOR` packets.
//!
//! Never sent: QMK OpenRGB save = 1, VIA `CUSTOM_SAVE` (0x09), `EEPROM_RESET`,
//! keymap writes, Keychron `KEYCHRON_RGB_SAVE`, Vial unlock commands.
//!
//! # LED names
//!
//! Keyboard matrices become plain zones ("Keyboard", "Underglow"); the
//! per-LED names OpenRGB shows (`Key: A`, `Underglow: 87`, ...) are kept by
//! each device ([`QmkOpenRgbDevice::led_names`], ...) until `ZoneInfo` can
//! carry them.

mod hsv;
mod keychron;
mod keycodes;
mod openrgb_protocol;
pub mod settings;
mod vialrgb;

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

use self::settings::QmkSettings;

const DRIVER_NAME: &str = "qmk";

/// The QMK raw HID collection.
const QMK_USAGE_PAGE: u16 = 0xFF60;
const QMK_USAGE: u16 = 0x61;
/// QMK OpenRGB keyboards are matched on this interface only.
const QMK_OPENRGB_INTERFACE: u8 = 1;

/// How long OpenRGB waits before its second Keychron detection attempt.
const KEYCHRON_RETRY_DELAY: Duration = Duration::from_millis(100);

/// The OpenRGB controller descriptions this driver imports.
const OPENRGB_DESCRIPTION_PREFIX: &str = "QMK OpenRGB Device";
const VIALRGB_DESCRIPTION: &str = "QMK VialRGB Device";
const KEYCHRON_DESCRIPTION: &str = "QMK Keychron Device";

/// The raw HID I/O the protocols need; a trait so tests can fake it.
trait RawHid: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl RawHid for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        HidDevice::read_timeout(self, buffer, timeout)
    }
}

impl<T: RawHid + ?Sized> RawHid for Box<T> {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        (**self).write(data)
    }

    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        (**self).read_timeout(buffer, timeout)
    }
}

/// Reads and drops input reports that are already queued (replies meant
/// for another program, or unanswered earlier requests).
fn drain<T: RawHid + ?Sized>(io: &mut T) {
    let mut buffer = [0u8; 65];

    for _ in 0..32 {
        match io.read_timeout(&mut buffer, Duration::ZERO) {
            Ok(read) if read > 0 => {}
            _ => break,
        }
    }
}

/// The protocol families, in the order they are tried on one node.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Family {
    /// QMK OpenRGB, with the name the user gave the entry.
    OpenRgb(String),
    VialRgb,
    Keychron,
}

/// The families whose registrations match `node`.
fn families(node: &HidDeviceInfo, settings: &QmkSettings) -> Vec<Family> {
    let mut families = Vec::new();

    if !node.has_usage(QMK_USAGE_PAGE, QMK_USAGE) {
        return families;
    }

    if node.interface_number == Some(QMK_OPENRGB_INTERFACE) {
        if let Some(entry) = settings.openrgb_device(node.vendor_id, node.product_id) {
            families.push(Family::OpenRgb(entry.name.clone()));
        }
    }

    let known_vial = vialrgb::KNOWN_DEVICES
        .iter()
        .any(|&(vid, pid, _)| node.matches(vid, pid));

    if known_vial
        || settings
            .vialrgb_device(node.vendor_id, node.product_id)
            .is_some()
    {
        families.push(Family::VialRgb);
    }

    if node.vendor_id == keychron::KEYCHRON_VID {
        families.push(Family::Keychron);
    }

    families
}

/// The product name hidapi would report, else `fallback`.
fn product_name(node: &HidDeviceInfo, fallback: &str) -> String {
    if !node.product.trim().is_empty() {
        node.product.trim().to_string()
    } else {
        fallback.to_string()
    }
}

fn keyboard_info(
    node: &HidDeviceInfo,
    name: String,
    vendor: String,
    zones: Vec<ZoneInfo>,
) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name,
        vendor,
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

fn check_color_count(info: &DeviceInfo, colors: &[Rgb]) -> Result<(), Error> {
    if colors.len() != info.led_count() {
        return Err(Error::protocol(format!(
            "{}: {} colours for {} LEDs",
            info.name,
            colors.len(),
            info.led_count()
        )));
    }

    Ok(())
}

/// A keyboard running the QMK OpenRGB protocol.
pub struct QmkOpenRgbDevice {
    info: DeviceInfo,
    io: Box<dyn RawHid>,
    probed: openrgb_protocol::Probed,
    leds_per_update: usize,
    delay: Duration,
    led_names: Vec<String>,
}

impl QmkOpenRgbDevice {
    /// OpenRGB's LED names, in `set_colors` order.
    pub fn led_names(&self) -> &[String] {
        &self.led_names
    }

    /// The protocol revision the keyboard reported (0x09..=0x0E).
    pub fn protocol_version(&self) -> u8 {
        self.probed.revision.version()
    }
}

impl Device for QmkOpenRgbDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;
        openrgb_protocol::write_colors(
            &mut self.io,
            &self.probed,
            colors,
            self.leds_per_update,
            self.delay,
        )
        .map_err(|message| Error::protocol(format!("{}: {message}", self.info.name)))
    }
}

/// A Vial keyboard with VialRGB.
pub struct VialRgbDevice {
    info: DeviceInfo,
    io: Box<dyn RawHid>,
    probed: vialrgb::Probed,
}

impl VialRgbDevice {
    /// OpenRGB's LED names (from the layer-0 keycodes), in `set_colors`
    /// order; empty when only the Solid Color fallback is available.
    pub fn led_names(&self) -> &[String] {
        if self.probed.has_effect(vialrgb::EFFECT_DIRECT) {
            &self.probed.led_names
        } else {
            &[]
        }
    }

    /// `(VIA, Vial, VialRGB)` protocol versions and the maximum brightness.
    pub fn versions(&self) -> (u16, u32, u16, u8) {
        (
            self.probed.via_protocol,
            self.probed.vial_protocol,
            self.probed.vialrgb_protocol,
            self.probed.maximum_brightness,
        )
    }
}

impl Device for VialRgbDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;
        vialrgb::write_colors(&mut self.io, &self.probed, colors)
            .map_err(|message| Error::protocol(format!("{}: {message}", self.info.name)))
    }
}

/// A Keychron keyboard with Keychron's RGB protocol.
pub struct KeychronDevice {
    info: DeviceInfo,
    io: Box<dyn RawHid>,
    probed: keychron::Probed,
}

impl KeychronDevice {
    /// OpenRGB's LED names (from the layer-0 keycodes), in `set_colors`
    /// order.
    pub fn led_names(&self) -> &[String] {
        &self.probed.led_names
    }

    /// OpenRGB's version text: VIA, Keychron and Keychron RGB protocol
    /// versions and the firmware version(s).
    pub fn version(&self) -> String {
        let probed = &self.probed;
        let mut text = format!(
            "VIA: {}, Keychron: {}, Keychron RGB: {}",
            probed.via_protocol, probed.keychron_protocol, probed.rgb_protocol
        );

        match &probed.dongle_firmware {
            Some(dongle) => text.push_str(&format!(
                ", Dongle FW: {dongle}, Keyboard FW: {}",
                probed.firmware
            )),
            None => text.push_str(&format!(", Keychron FW: {}", probed.firmware)),
        }

        text
    }
}

impl Device for KeychronDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;
        keychron::write_colors(&mut self.io, colors)
            .map_err(|message| Error::protocol(format!("{}: {message}", self.info.name)))
    }
}

/// Builds the QMK OpenRGB device after a successful probe, or explains why
/// colours cannot be written.
fn openrgb_device(
    node: &HidDeviceInfo,
    configured_name: &str,
    io: Box<dyn RawHid>,
    probed: openrgb_protocol::Probed,
    settings: &QmkSettings,
) -> Result<QmkOpenRgbDevice, String> {
    let layout = &probed.layout;
    let (zones, led_names) = if probed.direct_mode.is_some() {
        let mut zones = vec![ZoneInfo::fixed("Keyboard", layout.key_leds)];

        if layout.underglow_leds > 0 {
            zones.push(ZoneInfo::fixed("Underglow", layout.underglow_leds));
        }

        let names = (0..layout.led_count())
            .map(|led| layout.led_name(led).to_string())
            .collect();
        (zones, names)
    } else if probed.static_mode.is_some() {
        (vec![ZoneInfo::fixed("Keyboard", 1)], Vec::new())
    } else {
        return Err(
            "neither the Direct nor the Static mode is enabled in the firmware".to_string(),
        );
    };

    let name = if probed.name.is_empty() {
        configured_name.to_string()
    } else {
        probed.name.clone()
    };
    let vendor = if probed.vendor.is_empty() {
        node.manufacturer.clone()
    } else {
        probed.vendor.clone()
    };
    let leds_per_update = settings.leds_per_update(probed.revision.max_leds_per_update());

    Ok(QmkOpenRgbDevice {
        info: keyboard_info(node, name, vendor, zones),
        io,
        leds_per_update,
        delay: Duration::from_millis(settings.delay_ms),
        probed,
        led_names,
    })
}

fn vialrgb_device(
    node: &HidDeviceInfo,
    io: Box<dyn RawHid>,
    probed: vialrgb::Probed,
) -> Result<VialRgbDevice, String> {
    let zones = if probed.has_effect(vialrgb::EFFECT_DIRECT) {
        vec![ZoneInfo::fixed("Keyboard", probed.led_names.len())]
    } else if probed.has_effect(vialrgb::EFFECT_SOLID_COLOR) {
        vec![ZoneInfo::fixed("Keyboard", 1)]
    } else {
        return Err("supports neither the Direct nor the Solid Color effect".to_string());
    };

    let fallback = vialrgb::KNOWN_DEVICES
        .iter()
        .find(|&&(vid, pid, _)| node.matches(vid, pid))
        .map_or("VialRGB keyboard", |&(_, _, name)| name);

    Ok(VialRgbDevice {
        info: keyboard_info(
            node,
            product_name(node, fallback),
            node.manufacturer.trim().to_string(),
            zones,
        ),
        io,
        probed,
    })
}

fn keychron_device(
    node: &HidDeviceInfo,
    io: Box<dyn RawHid>,
    probed: keychron::Probed,
) -> Result<KeychronDevice, String> {
    if probed.led_names.is_empty() {
        return Err("the keyboard reports no RGB LEDs".to_string());
    }

    let vendor = if node.manufacturer.trim().is_empty() {
        "Keychron".to_string()
    } else {
        node.manufacturer.trim().to_string()
    };

    Ok(KeychronDevice {
        info: keyboard_info(
            node,
            product_name(node, "Keychron keyboard"),
            vendor,
            vec![ZoneInfo::fixed("Keyboard", probed.led_names.len())],
        ),
        io,
        probed,
    })
}

/// Opens `node` and tries one family on it.
fn try_family(
    ctx: &mut DetectContext,
    node: &HidDeviceInfo,
    family: &Family,
    settings: &QmkSettings,
    open: &dyn Fn(&HidDeviceInfo) -> io::Result<Box<dyn RawHid>>,
) -> Option<Box<dyn Device>> {
    let path = node.path.display().to_string();
    let open_logged = |ctx: &mut DetectContext| match open(node) {
        Ok(io) => Some(io),
        Err(err) => {
            ctx.log(format!("cannot open {path}: {err}"));
            None
        }
    };

    match family {
        Family::OpenRgb(configured_name) => {
            let mut io = open_logged(ctx)?;

            match openrgb_protocol::probe(&mut io) {
                Ok(probed) => {
                    let revision = probed.revision.version();

                    match openrgb_device(node, configured_name, io, probed, settings) {
                        Ok(device) => {
                            ctx.log(format!(
                                "{path}: QMK OpenRGB protocol 0x{revision:02X}, {} with {} LEDs",
                                device.info.name,
                                device.info.led_count()
                            ));
                            Some(Box::new(device))
                        }
                        Err(message) => {
                            ctx.log(format!("{path}: {configured_name}: {message}"));
                            None
                        }
                    }
                }
                Err(message) => {
                    ctx.log(format!("{path}: {configured_name}: QMK OpenRGB: {message}"));
                    None
                }
            }
        }
        Family::VialRgb => {
            let mut io = open_logged(ctx)?;

            match vialrgb::probe(&mut io) {
                Ok(Some(probed)) => match vialrgb_device(node, io, probed) {
                    Ok(device) => {
                        ctx.log(format!(
                            "{path}: VialRGB, {} with {} LEDs",
                            device.info.name,
                            device.info.led_count()
                        ));
                        Some(Box::new(device))
                    }
                    Err(message) => {
                        ctx.log(format!("{path}: VialRGB: {message}"));
                        None
                    }
                },
                Ok(None) => {
                    ctx.log(format!("{path}: not a VialRGB keyboard"));
                    None
                }
                Err(message) => {
                    ctx.log(format!("{path}: VialRGB: {message}"));
                    None
                }
            }
        }
        Family::Keychron => {
            // OpenRGB tries twice, reopening the node after 100 ms
            for attempt in 0..2 {
                if attempt != 0 {
                    thread::sleep(KEYCHRON_RETRY_DELAY);
                }

                let Some(mut io) = open_logged(ctx) else {
                    continue;
                };

                match keychron::probe(&mut io) {
                    Ok(Some(probed)) => match keychron_device(node, io, probed) {
                        Ok(device) => {
                            ctx.log(format!(
                                "{path}: Keychron RGB, {} with {} LEDs ({})",
                                device.info.name,
                                device.info.led_count(),
                                device.version()
                            ));
                            return Some(Box::new(device));
                        }
                        Err(message) => ctx.log(format!("{path}: Keychron: {message}")),
                    },
                    Ok(None) => ctx.log(format!("{path}: no Keychron RGB support")),
                    Err(message) => ctx.log(format!("{path}: Keychron: {message}")),
                }
            }

            None
        }
    }
}

fn open_hidraw(node: &HidDeviceInfo) -> io::Result<Box<dyn RawHid>> {
    Ok(Box::new(node.open()?))
}

/// The detection loop, with the settings and the node opener passed in.
fn detect_with(
    ctx: &mut DetectContext,
    settings: &QmkSettings,
    open: &dyn Fn(&HidDeviceInfo) -> io::Result<Box<dyn RawHid>>,
) -> Vec<Box<dyn Device>> {
    let nodes: Vec<(HidDeviceInfo, Vec<Family>)> = ctx
        .hid_devices()
        .iter()
        .map(|node| (node.clone(), families(node, settings)))
        .filter(|(_, families)| !families.is_empty())
        .collect();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
    let mut found_ids = HashSet::new();

    for (node, families) in nodes {
        let id = node.stable_id();

        if found_ids.contains(&id) || !ctx.claim(node.path.display().to_string()) {
            continue;
        }

        for family in &families {
            if let Some(device) = try_family(ctx, &node, family, settings, open) {
                found_ids.insert(id);
                devices.push(device);
                break;
            }
        }
    }

    devices
}

struct Qmk;

impl Driver for Qmk {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let settings = settings::load();
        detect_with(ctx, &settings, &open_hidraw)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB QMK controller to the id of the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let description = controller.description.as_str();

    if !description.starts_with(OPENRGB_DESCRIPTION_PREFIX)
        && description != VIALRGB_DESCRIPTION
        && description != KEYCHRON_DESCRIPTION
    {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && node.has_usage(QMK_USAGE_PAGE, QMK_USAGE))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

/// The QMK driver (QMK OpenRGB, VialRGB and Keychron keyboards).
pub fn drivers() -> super::DriverList {
    vec![Box::new(Qmk)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::{HidUsage, BUS_USB};
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A fake keyboard: `handler` answers each written packet (or not).
    struct FakeNode {
        handler: fn(&[u8]) -> Option<Vec<u8>>,
        written: Written,
        queue: VecDeque<Vec<u8>>,
    }

    impl RawHid for FakeNode {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(data.to_vec());

            if let Some(reply) = (self.handler)(data) {
                self.queue.push_back(reply);
            }

            Ok(data.len())
        }

        fn read_timeout(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.queue.pop_front() {
                Some(reply) => {
                    let len = reply.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&reply[..len]);
                    Ok(len)
                }
                None => Ok(0),
            }
        }
    }

    fn node(vid: u16, pid: u16, interface: u8, path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: "Keychron".to_string(),
            product: "Keychron Q1 HE".to_string(),
            physical_path: format!("usb-0000:00:14.0-3/input{interface}"),
            usages: vec![HidUsage {
                page: QMK_USAGE_PAGE,
                usage: QMK_USAGE,
            }],
        }
    }

    fn settings_with_openrgb(vid: u16, pid: u16) -> QmkSettings {
        QmkSettings {
            openrgb_devices: vec![settings::ConfiguredDevice {
                name: "Planck".into(),
                vendor_id: vid,
                product_id: pid,
            }],
            ..QmkSettings::default()
        }
    }

    #[test]
    fn matches_like_openrgb_registrations() {
        let settings = settings_with_openrgb(0x03A8, 0xA4F9);

        // QMK OpenRGB needs interface 1
        assert_eq!(
            families(&node(0x03A8, 0xA4F9, 1, "/dev/hidraw1"), &settings),
            vec![Family::OpenRgb("Planck".into())]
        );
        assert!(families(&node(0x03A8, 0xA4F9, 2, "/dev/hidraw1"), &settings).is_empty());
        // static VialRGB registrations, any interface
        assert_eq!(
            families(&node(0x2E8A, 0x0011, 3, "/dev/hidraw1"), &settings),
            vec![Family::VialRgb]
        );
        // Keychron: vendor id only
        assert_eq!(
            families(&node(0x3434, 0x0B10, 1, "/dev/hidraw1"), &settings),
            vec![Family::Keychron]
        );
        // wrong usage
        let mut other = node(0x3434, 0x0B10, 1, "/dev/hidraw1");
        other.usages = vec![HidUsage { page: 1, usage: 6 }];
        assert!(families(&other, &settings).is_empty());
    }

    fn keychron_handler(packet: &[u8]) -> Option<Vec<u8>> {
        let mut reply = vec![0u8; 32];
        reply[..32].copy_from_slice(&packet[1..33]);

        match (packet[1], packet[2]) {
            (0xB2, _) => {}
            (0x01, _) => reply[2] = 0x0C,
            (0xA0, _) => reply[1] = 1,
            (0xA1, _) => reply[1..7].copy_from_slice(b"1.0.0\0"),
            (0xA2, _) => reply[1..4].copy_from_slice(&[0x00, 0x80, 0x00]),
            (0xA8, 0x01) => reply[2..4].copy_from_slice(&[0x00, 0x01]),
            (0xA8, 0x05) => reply[2..4].copy_from_slice(&[0x00, 0x03]),
            (0xA8, 0x06) => {
                reply[3..].fill(0xFF);

                if packet[3] == 0 {
                    reply[3..6].copy_from_slice(&[0, 1, 2]);
                }
            }
            // keycodes: Escape, A, B
            (0x04, _) => {
                let codes = [0x29u8, 0x04, 0x05];
                reply[4] = 0;
                reply[5] = codes[usize::from(packet[4])];
            }
            _ => {}
        }

        Some(reply)
    }

    #[test]
    fn detects_and_drives_a_keychron_keyboard() {
        let written: Written = Arc::new(Mutex::new(Vec::new()));
        let opener_written = Arc::clone(&written);
        let open = move |_: &HidDeviceInfo| -> io::Result<Box<dyn RawHid>> {
            Ok(Box::new(FakeNode {
                handler: keychron_handler,
                written: Arc::clone(&opener_written),
                queue: VecDeque::new(),
            }))
        };
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node(0x3434, 0x0B10, 1, "/dev/hidraw4")],
            DmiInfo::default(),
            true,
        );

        let mut devices = detect_with(&mut ctx, &QmkSettings::default(), &open);
        assert_eq!(devices.len(), 1, "{:?}", ctx.messages());
        let info = devices[0].info().clone();
        assert_eq!(info.name, "Keychron Q1 HE");
        assert_eq!(info.zones, vec![ZoneInfo::fixed("Keyboard", 3)]);
        assert_eq!(info.id, "hid:3434:0b10:usb-0000:00:14.0-3");

        // detection only read
        let detection: Vec<Vec<u8>> = written.lock().unwrap().drain(..).collect();
        assert!(detection
            .iter()
            .all(|packet| !matches!(packet[1], 0x03 | 0x05 | 0x06 | 0x07 | 0x09 | 0x0A)));
        assert!(detection
            .iter()
            .all(|packet| !(packet[1] == 0xA8 && matches!(packet[2], 0x02 | 0x04 | 0x08 | 0x0A))));

        devices[0]
            .set_colors(&[
                Rgb::new(255, 0, 0),
                Rgb::new(0, 255, 0),
                Rgb::new(0, 0, 255),
            ])
            .unwrap();
        let writes = written.lock().unwrap();
        assert_eq!(&writes[0][..5], &[0, 0x07, 3, 2, 23]);
        assert_eq!(&writes[1][..4], &[0, 0xA8, 0x08, 0]);
        assert_eq!(
            &writes[2][..14],
            &[0, 0xA8, 0x0A, 0, 3, 0, 255, 255, 85, 255, 255, 170, 255, 255]
        );
        assert_eq!(writes.len(), 3);
        assert!(writes.iter().all(|packet| packet.len() == 33));
    }

    fn qmk_openrgb_handler(packet: &[u8]) -> Option<Vec<u8>> {
        let mut reply = vec![0u8; 64];
        reply[0] = packet[1];

        match packet[1] {
            1 => reply[1] = 0x0D,
            3 => {
                reply[1] = 3;
                reply[2] = 3;
                reply[3..9].copy_from_slice(b"Planck");
                reply[10..14].copy_from_slice(b"OLKB");
            }
            6 => reply[1..4].copy_from_slice(&[2, 13, 1]),
            5 => {
                // underglow, A, B
                reply[1..8].copy_from_slice(&[0, 0, 2, 0, 0, 0, 0]);
                reply[8..15].copy_from_slice(&[10, 0, 4, 0, 0, 0, 0x04]);
                reply[15..22].copy_from_slice(&[20, 0, 4, 0, 0, 0, 0x05]);
            }
            9 => return None,
            _ => {}
        }

        Some(reply)
    }

    #[test]
    fn detects_and_drives_a_qmk_openrgb_keyboard() {
        let written: Written = Arc::new(Mutex::new(Vec::new()));
        let opener_written = Arc::clone(&written);
        let open = move |_: &HidDeviceInfo| -> io::Result<Box<dyn RawHid>> {
            Ok(Box::new(FakeNode {
                handler: qmk_openrgb_handler,
                written: Arc::clone(&opener_written),
                queue: VecDeque::new(),
            }))
        };
        let settings = settings_with_openrgb(0x03A8, 0xA4F9);
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node(0x03A8, 0xA4F9, 1, "/dev/hidraw2")],
            DmiInfo::default(),
            true,
        );

        let mut devices = detect_with(&mut ctx, &settings, &open);
        assert_eq!(devices.len(), 1, "{:?}", ctx.messages());
        let info = devices[0].info().clone();
        assert_eq!(info.name, "Planck");
        assert_eq!(info.vendor, "OLKB");
        assert_eq!(
            info.zones,
            vec![
                ZoneInfo::fixed("Keyboard", 2),
                ZoneInfo::fixed("Underglow", 1)
            ]
        );

        let detection: Vec<Vec<u8>> = written.lock().unwrap().drain(..).collect();
        assert!(detection
            .iter()
            .all(|packet| matches!(packet[1], 1 | 3 | 5 | 6)));

        devices[0]
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)])
            .unwrap();
        let writes = written.lock().unwrap();
        // Static=1, Cycle All=2, Direct=3; save byte 0
        assert_eq!(&writes[0][..8], &[0, 7, 0, 255, 255, 3, 0x7F, 0]);
        // keys at hardware 1 and 2, underglow at 0
        assert_eq!(
            &writes[1][..15],
            &[0, 9, 3, 1, 1, 2, 3, 2, 4, 5, 6, 0, 7, 8, 9]
        );
        assert_eq!(writes.len(), 2);
    }

    #[test]
    fn unconfigured_qmk_keyboards_are_left_alone() {
        let open =
            |_: &HidDeviceInfo| -> io::Result<Box<dyn RawHid>> { panic!("must not be opened") };
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node(0x03A8, 0xA4F9, 1, "/dev/hidraw2")],
            DmiInfo::default(),
            true,
        );

        assert!(detect_with(&mut ctx, &QmkSettings::default(), &open).is_empty());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![node(0x3434, 0x0B10, 1, "/dev/hidraw4")];
        let controller = OpenRgbController {
            name: "Keychron Q1 HE".into(),
            vendor: "Keychron".into(),
            description: KEYCHRON_DESCRIPTION.into(),
            version: String::new(),
            serial: String::new(),
            location: "HID: /dev/hidraw4".into(),
            device_type: 5,
            active_mode: Some(0),
            modes: Vec::new(),
            zones: Vec::new(),
            colors: vec![Rgb::WHITE; 3],
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:3434:0b10:usb-0000:00:14.0-3");
        assert_eq!(config.colors.len(), 3);

        let other = OpenRgbController {
            description: "Logitech Device".into(),
            ..controller
        };
        assert!(import_with(&other, &nodes).is_none());
    }
}
