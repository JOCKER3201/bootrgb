// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! Detection traffic of the QMK OpenRGB family depends on the protocol
//! revision. Revision 9 has no "list the enabled modes" request, so
//! detection sends one read-only `GET_ENABLED_MODES` request per mode of
//! OpenRGB's revision 9 list (42 of them, besides the version, the device
//! info and one LED info request per LED); `modes()` may not do I/O and
//! needs the complete list, and OpenRGB 1.1 sends the same requests.
//! Revisions B and later read the whole list with a single request.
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
//! # Lighting modes
//!
//! Each family lists OpenRGB's modes ([`modes`]) and runs them with the
//! `set_mode` packets of OpenRGB's `DeviceUpdateMode`, never with a save:
//!
//! - QMK OpenRGB: the firmware modes the keyboard has enabled (numbered
//!   like OpenRGB does), `SET_MODE` with save = 0;
//! - VialRGB: the effects the keyboard supports, `VIALRGB_SET_MODE`;
//! - Keychron: OpenRGB's fixed list of 23 effects, four VIA "set value"
//!   commands (effect, colour, brightness, speed), no `KEYCHRON_RGB_SAVE`.
//!
//! "Direct" shows the colours like `set_colors`. The firmware stores none
//! of these modes by itself (no mode has `AUTOMATIC_SAVE`).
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
mod modes;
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
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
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

/// Mode `index` of `modes` and whether it is the per-LED "Direct" mode,
/// which shows the colours like `set_colors` does.
fn mode_at<'a>(
    info: &DeviceInfo,
    modes: &'a [ModeInfo],
    index: usize,
) -> Result<(&'a ModeInfo, bool), Error> {
    let mode = modes.get(index).ok_or_else(|| {
        Error::unsupported(format!("{}: there is no lighting mode {index}", info.name))
    })?;

    Ok((mode, mode.flags.contains(ModeFlags::PER_LED_COLOR)))
}

/// A keyboard running the QMK OpenRGB protocol.
pub struct QmkOpenRgbDevice {
    info: DeviceInfo,
    io: Box<dyn RawHid>,
    probed: openrgb_protocol::Probed,
    leds_per_update: usize,
    delay: Duration,
    led_names: Vec<String>,
    modes: Vec<ModeInfo>,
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

    fn modes(&self) -> Vec<ModeInfo> {
        self.modes.clone()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let (mode, direct) = mode_at(&self.info, &self.modes, index)?;

        if direct {
            return self.set_colors(colors);
        }

        openrgb_protocol::write_mode(&mut self.io, mode.value as u8, mode.has_speed(), settings)
            .map_err(|message| Error::protocol(format!("{}: {message}", self.info.name)))
    }
}

/// A Vial keyboard with VialRGB.
pub struct VialRgbDevice {
    info: DeviceInfo,
    io: Box<dyn RawHid>,
    probed: vialrgb::Probed,
    modes: Vec<ModeInfo>,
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

    fn modes(&self) -> Vec<ModeInfo> {
        self.modes.clone()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let (mode, direct) = mode_at(&self.info, &self.modes, index)?;

        if direct {
            return self.set_colors(colors);
        }

        vialrgb::write_mode(&mut self.io, mode.value as u16, settings)
            .map_err(|message| Error::protocol(format!("{}: {message}", self.info.name)))
    }
}

/// A Keychron keyboard with Keychron's RGB protocol.
pub struct KeychronDevice {
    info: DeviceInfo,
    io: Box<dyn RawHid>,
    probed: keychron::Probed,
    modes: Vec<ModeInfo>,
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

    fn modes(&self) -> Vec<ModeInfo> {
        self.modes.clone()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let (mode, direct) = mode_at(&self.info, &self.modes, index)?;

        if direct {
            return self.set_colors(colors);
        }

        keychron::write_mode(
            &mut self.io,
            mode.value as u8,
            settings,
            mode.has_brightness(),
        )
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

    let modes = modes::openrgb_modes(probed.revision, &probed.enabled_modes);

    Ok(QmkOpenRgbDevice {
        info: keyboard_info(node, name, vendor, zones),
        io,
        leds_per_update,
        delay: Duration::from_millis(settings.delay_ms),
        probed,
        led_names,
        modes,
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

    let modes = modes::vialrgb_modes(&probed.effects);

    Ok(VialRgbDevice {
        info: keyboard_info(
            node,
            product_name(node, fallback),
            node.manufacturer.trim().to_string(),
            zones,
        ),
        io,
        probed,
        modes,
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
        modes: modes::keychron_modes(),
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
    use crate::mode::{check_modes, find_mode, ModeChoice};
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

    // ---- lighting modes ----

    fn fake_io(handler: fn(&[u8]) -> Option<Vec<u8>>) -> (Box<dyn RawHid>, Written) {
        let written: Written = Arc::new(Mutex::new(Vec::new()));
        let io = FakeNode {
            handler,
            written: Arc::clone(&written),
            queue: VecDeque::new(),
        };

        (Box::new(io), written)
    }

    /// Runs the mode called `name` with `choice` and `colors`.
    fn run_mode(device: &mut dyn Device, name: &str, choice: ModeChoice, colors: &[Rgb]) {
        let modes = device.modes();
        let index = find_mode(&modes, name).expect(name);
        let settings = modes[index].settings(&choice);
        device.set_mode(index, &settings, colors).unwrap();
    }

    fn choice(speed: Option<u32>, brightness: Option<u32>, color: Option<Rgb>) -> ModeChoice {
        ModeChoice {
            speed,
            brightness,
            colors: color.map(|color| vec![color]),
            ..ModeChoice::new("")
        }
    }

    const BLUE: Rgb = Rgb::new(0, 0, 255);

    fn detect_openrgb(written: &Written, io: Box<dyn RawHid>) -> Box<dyn Device> {
        let io = Mutex::new(Some(io));
        let open = move |_: &HidDeviceInfo| -> io::Result<Box<dyn RawHid>> {
            Ok(io.lock().unwrap().take().unwrap())
        };
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node(0x03A8, 0xA4F9, 1, "/dev/hidraw2")],
            DmiInfo::default(),
            true,
        );
        let mut devices = detect_with(&mut ctx, &settings_with_openrgb(0x03A8, 0xA4F9), &open);
        assert_eq!(devices.len(), 1, "{:?}", ctx.messages());
        written.lock().unwrap().clear();
        devices.remove(0)
    }

    #[test]
    fn qmk_openrgb_lists_the_enabled_modes() {
        let (io, written) = fake_io(qmk_openrgb_handler);
        let device = detect_openrgb(&written, io);
        let modes = device.modes();

        // revision D, enabled: Static (2), Cycle All (13), Direct (1);
        // numbered in firmware order, Direct shown first
        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(listed, [("Direct", 3), ("Static", 1), ("Cycle All", 2)]);
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(
            modes[1].flags,
            ModeFlags::MODE_SPECIFIC_COLOR,
            "no MANUAL_SAVE bit"
        );
        assert_eq!(modes[2].flags, ModeFlags::SPEED);
        assert_eq!(
            (
                modes[2].speed_min,
                modes[2].speed_max,
                modes[2].defaults.speed
            ),
            (0, 255, 127)
        );
        assert_eq!(modes[1].defaults.colors.len(), 1);
    }

    #[test]
    fn qmk_openrgb_sends_modes_without_saving() {
        let (io, written) = fake_io(qmk_openrgb_handler);
        let mut device = detect_openrgb(&written, io);
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

        // Static with a colour: hue 240 * 255 / 359 = 170, speed 127
        run_mode(
            &mut *device,
            "Static",
            choice(None, None, Some(BLUE)),
            &colors,
        );
        // Cycle All (no colours): {0, 255, 255} and the chosen speed
        run_mode(
            &mut *device,
            "Cycle All",
            choice(Some(200), None, None),
            &colors,
        );
        // Direct: SET_MODE to Direct (value 3, speed 127), then the colours
        run_mode(&mut *device, "Direct", choice(None, None, None), &colors);

        let writes = written.lock().unwrap();
        assert_eq!(&writes[0][..8], &[0, 7, 170, 255, 255, 1, 127, 0]);
        assert_eq!(&writes[1][..8], &[0, 7, 0, 255, 255, 2, 200, 0]);
        assert_eq!(&writes[2][..8], &[0, 7, 0, 255, 255, 3, 127, 0]);
        assert_eq!(
            &writes[3][..15],
            &[0, 9, 3, 1, 1, 2, 3, 2, 4, 5, 6, 0, 7, 8, 9]
        );
        assert_eq!(writes.len(), 4);
        assert!(
            writes.iter().all(|packet| packet[7] == 0 || packet[1] == 9),
            "the save byte stays 0"
        );
    }

    #[test]
    fn qmk_openrgb_mode_lists_are_consistent() {
        use openrgb_protocol::Revision::{Rev9, RevB, RevC, RevD, RevE};

        for (revision, count) in [(Rev9, 42), (RevB, 42), (RevC, 42), (RevD, 42), (RevE, 45)] {
            let enabled: Vec<u8> = modes::openrgb_mode_ids(revision).collect();
            let list = modes::openrgb_modes(revision, &enabled);
            assert_eq!(list.len(), count, "{revision:?}");
            assert!(check_modes(&list).is_empty(), "{revision:?}");
            assert_eq!(list[0].name, "Direct");
            assert_eq!(list.iter().map(|mode| mode.value).max(), Some(count as u32));
            assert!(list.iter().all(|mode| !mode.saves_automatically()));
        }

        let all = |revision| {
            let enabled: Vec<u8> = modes::openrgb_mode_ids(revision).collect();
            modes::openrgb_modes(revision, &enabled)
        };
        let by_name = |list: &[ModeInfo], name: &str| {
            list.iter().find(|mode| mode.name == name).cloned().unwrap()
        };

        // revision 9: Direct is the first firmware mode; later ones: the last
        assert_eq!(by_name(&all(Rev9), "Direct").value, 1);
        assert_eq!(by_name(&all(RevB), "Direct").value, 42);
        assert_eq!(by_name(&all(RevE), "Direct").value, 45);
        // revision differences in the tables
        assert!(by_name(&all(RevB), "Alpha Mod").has_speed());
        assert!(!by_name(&all(RevE), "Alpha Mod").has_speed());
        assert!(!by_name(&all(RevB), "Dual Beacon").has_mode_colors());
        assert!(by_name(&all(RevE), "Dual Beacon").has_mode_colors());
        assert_eq!(by_name(&all(RevE), "Pixel Fractal").value, 44);
        assert_eq!(
            by_name(&all(RevE), "Rainbow Moving Chevron").value,
            15,
            "revision E numbers the chevron before Cycle Out In"
        );
        assert_eq!(by_name(&all(RevB), "Cycle Out In").value, 15);
    }

    fn vialrgb_device(effects: Vec<u16>) -> (VialRgbDevice, Written) {
        let (io, written) = fake_io(|_| None);
        let node = node(0x2E8A, 0x0011, 3, "/dev/hidraw5");
        let probed = vialrgb::Probed {
            via_protocol: 9,
            vial_protocol: 6,
            vialrgb_protocol: 1,
            maximum_brightness: 255,
            effects,
            led_names: vec!["Key: A".to_string(), "Key: B".to_string()],
        };
        let device = super::vialrgb_device(&node, io, probed).unwrap();

        (device, written)
    }

    #[test]
    fn vialrgb_lists_the_supported_effects() {
        // 45 is outside OpenRGB's name table; 6 is listed twice
        let (device, _) = vialrgb_device(vec![0, 1, 2, 6, 13, 6, 45]);
        let modes = device.modes();
        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            listed,
            [
                ("Off", 0),
                ("Direct", 1),
                ("Static", 2),
                ("Breathing", 6),
                ("Cycle All", 13)
            ]
        );
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes[0].flags, ModeFlags::NONE);
        assert_eq!(modes[1].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[2].flags, ModeFlags::MODE_SPECIFIC_COLOR);
        assert_eq!(
            modes[3].flags,
            ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::SPEED
        );
        assert_eq!(
            (
                modes[3].speed_min,
                modes[3].speed_max,
                modes[3].defaults.speed
            ),
            (0, 255, 128)
        );

        let every: Vec<u16> = (0..45).collect();
        let (device, _) = vialrgb_device(every);
        let modes = device.modes();
        assert_eq!(modes.len(), 45);
        assert!(check_modes(&modes).is_empty());
    }

    #[test]
    fn vialrgb_sends_modes_without_saving() {
        let (mut device, written) = vialrgb_device(vec![0, 1, 2, 6, 13]);
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        run_mode(&mut device, "Off", choice(None, None, None), &colors);
        run_mode(
            &mut device,
            "Static",
            choice(None, None, Some(BLUE)),
            &colors,
        );
        run_mode(
            &mut device,
            "Breathing",
            choice(Some(200), None, Some(BLUE)),
            &colors,
        );
        run_mode(
            &mut device,
            "Cycle All",
            choice(Some(50), None, Some(Rgb::new(255, 0, 0))),
            &colors,
        );
        run_mode(&mut device, "Direct", choice(None, None, None), &colors);

        let writes = written.lock().unwrap();
        assert_eq!(&writes[0][..9], &[0, 7, 0x41, 0, 0, 0, 0, 0, 0]);
        // Static has no speed: 0
        assert_eq!(&writes[1][..9], &[0, 7, 0x41, 2, 0, 0, 170, 255, 255]);
        assert_eq!(&writes[2][..9], &[0, 7, 0x41, 6, 0, 200, 170, 255, 255]);
        assert_eq!(&writes[3][..9], &[0, 7, 0x41, 13, 0, 50, 0, 255, 255]);
        // Direct: the mode with everything zero, then DIRECT_FASTSET
        assert_eq!(&writes[4][..9], &[0, 7, 0x41, 1, 0, 0, 0, 0, 0]);
        assert_eq!(
            &writes[5][..12],
            &[0, 7, 0x42, 0, 0, 2, 149, 168, 3, 149, 84, 6]
        );
        assert_eq!(writes.len(), 6);
        assert!(writes.iter().all(|packet| packet.len() == 33));
        assert!(writes.iter().all(|packet| packet[1] == 7));
    }

    #[test]
    fn keychron_lists_the_fixed_effects() {
        let list = modes::keychron_modes();
        assert_eq!(list.len(), 23);
        assert!(check_modes(&list).is_empty());

        assert_eq!((list[0].name.as_str(), list[0].value), ("Direct", 0xFFFF));
        assert_eq!(list[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(list[1].name, "Solid Color");
        assert_eq!(list[1].flags, ModeFlags::MODE_SPECIFIC_COLOR);
        assert_eq!(list[1].defaults.colors, vec![Rgb::BLACK]);
        assert_eq!(
            list[4].flags,
            ModeFlags::RANDOM_COLOR | ModeFlags::SPEED | ModeFlags::BRIGHTNESS
        );
        assert_eq!(list[4].defaults.color_mode, crate::mode::ColorMode::Random);
        assert_eq!(
            (list[4].speed_min, list[4].speed_max, list[4].defaults.speed),
            (0, 255, 127)
        );
        assert_eq!(
            (
                list[4].brightness_min,
                list[4].brightness_max,
                list[4].defaults.brightness
            ),
            (0, 255, 255)
        );
        assert_eq!(list[14].name, "Jellybean Raindrops");
        assert_eq!(
            list[14].flags,
            ModeFlags::RANDOM_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(list[17].name, "Digital Rain");
        assert_eq!(list[17].flags, ModeFlags::RANDOM_COLOR | ModeFlags::SPEED);
        assert_eq!(list[22].name, "Solid Splash");
    }

    #[test]
    fn keychron_sends_modes_without_saving() {
        let (io, written) = fake_io(keychron_handler);
        let node = node(0x3434, 0x0B10, 1, "/dev/hidraw4");
        let probed = keychron::Probed {
            via_protocol: 9,
            keychron_protocol: 1,
            rgb_protocol: 1,
            firmware: "1.0.0".to_string(),
            dongle_firmware: None,
            features: 0x80,
            led_names: vec![String::new(); 3],
        };
        let mut device = keychron_device(&node, io, probed).unwrap();
        let colors = [Rgb::new(255, 0, 0), Rgb::new(0, 255, 0), BLUE];

        run_mode(
            &mut device,
            "Breathing",
            choice(Some(200), None, Some(BLUE)),
            &colors,
        );
        run_mode(
            &mut device,
            "Cycle All",
            choice(Some(50), Some(100), None),
            &colors,
        );
        // OpenRGB sends brightness 0 for effects that have no brightness;
        // bootrgb sends 255 so that the colours afterwards stay visible
        run_mode(
            &mut device,
            "Digital Rain",
            choice(Some(9), None, None),
            &colors,
        );
        run_mode(&mut device, "Direct", choice(None, None, None), &colors);

        let writes = written.lock().unwrap();
        let sent: Vec<&[u8]> = writes.iter().map(|packet| &packet[..6]).collect();
        let expected: [&[u8]; 13] = [
            // Breathing: effect, hue/saturation from the colour, brightness
            // from its value, speed
            &[0, 7, 3, 2, 2, 0],
            &[0, 7, 3, 4, 170, 255],
            &[0, 7, 3, 1, 255, 0],
            &[0, 7, 3, 3, 200, 0],
            // Cycle All: random colours, mode brightness
            &[0, 7, 3, 2, 4, 0],
            &[0, 7, 3, 4, 0, 255],
            &[0, 7, 3, 1, 100, 0],
            &[0, 7, 3, 3, 50, 0],
            // Digital Rain
            &[0, 7, 3, 2, 17, 0],
            &[0, 7, 3, 4, 0, 255],
            &[0, 7, 3, 1, 255, 0],
            &[0, 7, 3, 3, 9, 0],
            // Direct: the per-key effect, then the type
            &[0, 7, 3, 2, 23, 0],
        ];
        assert_eq!(sent[..13], expected);
        assert_eq!(&writes[13][..4], &[0, 0xA8, 0x08, 0]);
        assert_eq!(writes.len(), 13 + 1 + 1);
        assert!(writes.iter().all(|packet| packet.len() == 33));
        assert!(
            writes
                .iter()
                .all(|packet| packet[1] != 0x09 && packet[2] != 0x07),
            "no save command"
        );
    }

    /// The packets `set_colors` sends right after `name` ran on a device,
    /// next to those it sends on a fresh one (the closure builds a device
    /// and returns it with its traffic log).
    fn colors_after_mode<F>(build: F, name: &str, choice: ModeChoice, colors: &[Rgb])
    where
        F: Fn() -> (Box<dyn Device>, Written),
    {
        let (mut fresh, fresh_log) = build();
        fresh_log.lock().unwrap().clear();
        fresh.set_colors(colors).unwrap();
        let expected = fresh_log.lock().unwrap().clone();
        assert!(!expected.is_empty());

        let (mut device, log) = build();
        run_mode(&mut *device, name, choice, colors);
        log.lock().unwrap().clear();
        device.set_colors(colors).unwrap();

        assert_eq!(*log.lock().unwrap(), expected, "{name}");
    }

    #[test]
    fn qmk_openrgb_set_colors_after_mode_ends_the_effect() {
        let build = || {
            let (io, written) = fake_io(qmk_openrgb_handler);
            (detect_openrgb(&written, io), written)
        };
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

        for name in ["Static", "Cycle All"] {
            colors_after_mode(build, name, choice(Some(200), None, Some(BLUE)), &colors);
        }

        // The first packet is the SET_MODE to Direct, which ends the effect
        let (mut device, written) = build();
        run_mode(&mut *device, "Cycle All", choice(None, None, None), &colors);
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(
            &written.lock().unwrap()[0][..8],
            &[0, 7, 0, 255, 255, 3, 0x7F, 0]
        );
    }

    #[test]
    fn vialrgb_set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let build = || {
            let (device, written) = vialrgb_device(vec![0, 1, 2, 6, 13]);
            (Box::new(device) as Box<dyn Device>, written)
        };

        for name in ["Off", "Static", "Breathing", "Cycle All"] {
            colors_after_mode(build, name, choice(Some(50), None, Some(BLUE)), &colors);
        }

        // Without the Direct effect the colour path is Solid Color
        let solid_only = || {
            let (device, written) = vialrgb_device(vec![0, 2, 6]);
            (Box::new(device) as Box<dyn Device>, written)
        };
        colors_after_mode(
            solid_only,
            "Breathing",
            choice(Some(50), None, Some(BLUE)),
            &[Rgb::WHITE],
        );
    }

    #[test]
    fn keychron_set_colors_after_mode_ends_the_effect() {
        let node = node(0x3434, 0x0B10, 1, "/dev/hidraw4");
        let build = || {
            let (io, written) = fake_io(keychron_handler);
            let probed = keychron::Probed {
                via_protocol: 9,
                keychron_protocol: 1,
                rgb_protocol: 1,
                firmware: "1.0.0".to_string(),
                dongle_firmware: None,
                features: 0x80,
                led_names: vec![String::new(); 3],
            };
            let device = keychron_device(&node, io, probed).unwrap();
            (Box::new(device) as Box<dyn Device>, written)
        };
        let colors = [Rgb::new(255, 0, 0), Rgb::new(0, 255, 0), BLUE];

        for name in ["Breathing", "Cycle All", "Digital Rain"] {
            colors_after_mode(build, name, choice(Some(9), None, Some(BLUE)), &colors);

            // `set_colors` writes no brightness, so the one the effect left
            // must not dim the colours: the last RGB matrix brightness
            // written is the maximum
            let (mut device, written) = build();
            run_mode(
                &mut *device,
                name,
                choice(Some(9), None, Some(BLUE)),
                &colors,
            );
            device.set_colors(&colors).unwrap();
            let writes = written.lock().unwrap();
            let brightness = writes
                .iter()
                .rev()
                .find(|packet| packet[1..4] == [7, 3, 1])
                .map(|packet| packet[4]);
            assert_eq!(brightness, Some(255), "{name}");
        }
    }
}
