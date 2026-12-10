// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The parts of OpenRGB's unified HID++ 2.0 controller
//! (`LogitechHIDPP20Controller`, `RGBController_LogitechHIDPP20`,
//! `DetectLogitechHIDPP20`) that `logitech_hidpp20` does not cover, plus
//! OpenRGB's legacy Lightspeed path on hid-logitech-dj nodes
//! (`DetectLogitechWireless`, `logitech_device`):
//!
//! - devices paired to Unifying/Lightspeed receivers (HID++ 1.0 pairing
//!   read on the receiver node, then HID++ 2.0 with the slot as device
//!   index);
//! - Bluetooth HID++ 2.0 devices;
//! - Centurion devices on usage page 0xFFA0 (G522 LIGHTSPEED, PRO X 2 and
//!   other headsets), directly or through the dongle's CentPPBridge, with
//!   Headset RGB Hostmode (0x0620);
//! - per-key keyboards (0x8081 PerKeyLighting v2) on any link;
//! - zone lighting (0x8070/0x8071) on the links above.
//!
//! Wired USB devices with zone lighting only are left to
//! `logitech_hidpp20`.
//!
//! Lighting modes follow `RGBController_LogitechHIDPP20` (unified path)
//! and `RGBController_LogitechLightspeed` (legacy path) as far as detection
//! knows the device: it records the Static effect of each cluster but not
//! the other effects, so the effect modes (Spectrum Cycle, Breathing, Color
//! Wave, Ripple, Audio Visualizer, ...) are not offered. Unified: per-key
//! keyboards "Direct", "Off"; zone devices "Direct", "Off", "Static";
//! 0x0620 headsets "Off", "Direct". Lightspeed: "Off", "Direct", "Static".
//! Differences to OpenRGB, all to keep writes volatile: SetEffect carries
//! persistence 0 (OpenRGB persists 0x8071 effects and the legacy 0x8071
//! SetEffect); the software-control claim is the one `set_colors` sends
//! (OpenRGB's unified claim also writes power and idle settings, and the
//! legacy path releases software control for every mode but Direct).
//!
//! Deliberate difference from OpenRGB on 0x0620 headsets (G522): "Off"
//! sends the frame `set_colors` sends with every LED black (host mode on,
//! 0x0620 SetRGBZonesSingleValue, FrameEnd `[0x01]`), all volatile.
//! OpenRGB's "Off" only claims host mode, because a 0x0620 headset has no
//! effect cluster to blank, so the earcups keep their last colours.
//!
//! No device here keeps state between calls: every `set_colors` sends the
//! colour path's own mode switch (the software-control claim and Static on
//! each cluster; the per-key claim and host-mode switch before the frame;
//! the 0x0620 host-mode claim before the frame). Colours sent after
//! `set_mode`, in the same process or in a new one, therefore end the
//! effect exactly like colours sent to a freshly detected device.

use std::collections::{BTreeMap, HashSet};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::DetectContext;
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDeviceInfo, BUS_BLUETOOTH, BUS_USB};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::hidpp::{
    Centurion, Framing, Hidpp, Link, Policy, RequestError, DIRECT_INDEX, POLICY_BLUETOOTH,
    POLICY_FIRST_CONTACT, POLICY_PROBE, POLICY_RELIABLE, SW_ID,
};
use super::keys::per_key_name;
use super::receiver;
use super::{LEGACY_WIRELESS_PIDS, LOGITECH_VID};

const FEATURE_SET: u16 = 0x0001;
const FEATURE_CENT_PP_BRIDGE: u16 = 0x0003;
const FEATURE_DEVICE_NAME_TYPE: u16 = 0x0005;
const FEATURE_CENTURION_DEVICE_NAME: u16 = 0x0101;
const FEATURE_HEADSET_RGB_HOSTMODE: u16 = 0x0620;
const FEATURE_COLOR_LED_EFFECTS: u16 = 0x8070;
const FEATURE_RGB_EFFECTS: u16 = 0x8071;
const FEATURE_PER_KEY_V2: u16 = 0x8081;
const FEATURE_ONBOARD_PROFILES: u16 = 0x8100;
const FEATURE_PROFILE_MANAGEMENT: u16 = 0x8101;

const FN_8070_GET_INFO: u8 = 0x00;
const FN_8070_ZONE_INFO: u8 = 0x10;
const FN_8070_EFFECT_INFO: u8 = 0x20;
const FN_8070_SET_EFFECT: u8 = 0x30;
const FN_8070_SET_SW_CONTROL: u8 = 0x80;
const FN_8071_GET_INFO: u8 = 0x00;
const FN_8071_SET_EFFECT: u8 = 0x10;
const FN_8071_SW_CONTROL: u8 = 0x50;
const FN_8081_GET_INFO: u8 = 0x00;
const FN_8081_SET_INDIVIDUAL: u8 = 0x10;
const FN_8081_SET_RANGE: u8 = 0x50;
const FN_8081_FRAME_END: u8 = 0x70;
const FN_0620_GET_RGB_ZONE_INFO: u8 = 0x10;
const FN_0620_SET_SINGLE_VALUE: u8 = 0x50;
const FN_0620_FRAME_END: u8 = 0x60;
const FN_0620_GET_HOST_MODE: u8 = 0x70;
const FN_0620_SET_HOST_MODE: u8 = 0x80;
const FN_8100_SET_ONBOARD_MODE: u8 = 0x10;
const FN_8101_GET_SET_MODE: u8 = 0x60;

const EFFECT_STATIC: u16 = 0x0001;

const MAX_CLUSTERS: usize = 32;
const MAX_EFFECTS: usize = 64;

/// Logitech device types (feature 0x0005 GetType).
const TYPE_KEYBOARD: u8 = 0;
const TYPE_MOUSE: u8 = 3;
const TYPE_MOUSEPAD: u8 = 4;
const TYPE_HEADSET: u8 = 8;
const TYPE_SPEAKER: u8 = 14;

/// OpenRGB `CENTURION_PROBE_PER_ADDR_TIMEOUT_MS`.
const CENTURION_ADDRESS_TIMEOUT: Duration = Duration::from_millis(5);

/// USB product ids of the G522 LIGHTSPEED (dongle and cable), the only
/// headset with an OpenRGB earcup layout.
const G522_PIDS: [u16; 2] = [0x0B18, 0x0B19];
/// G522 earcups: firmware zone id per LED (OpenRGB `g522_*_zone_ids`).
const G522_LEFT_ZONE_IDS: [u8; 4] = [8, 7, 4, 3];
const G522_RIGHT_ZONE_IDS: [u8; 4] = [6, 5, 2, 1];

pub const DRIVER_UNIFIED: &str = "logitech_hidpp20_wireless";
pub const DRIVER_LIGHTSPEED: &str = "logitech_lightspeed";

// ---------------------------------------------------------------------------
// Node matching
// ---------------------------------------------------------------------------

/// The links of OpenRGB's `DetectLogitechHIDPP20` registrations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    /// USB, usage page 0xFF00 usage 2, any usage on 0xFF43, or interface 1
    /// with page 0xFF00.
    UsbStandard,
    /// Bluetooth, any usage on 0xFF43 or 0xFF00 usage 2.
    Bluetooth,
    /// USB, usage page 0xFFA0 usage 1.
    Centurion,
}

pub fn node_kind(info: &HidDeviceInfo) -> Option<NodeKind> {
    if info.vendor_id != LOGITECH_VID {
        return None;
    }

    // hid-logitech-dj virtual nodes: the receiver's node reaches them
    if info.product_id & 0xFF00 == 0x4000 {
        return None;
    }

    match info.bus_type {
        BUS_USB if info.has_usage(0xFFA0, 0x0001) => Some(NodeKind::Centurion),
        BUS_USB
            if info.has_usage(0xFF00, 0x0002)
                || info.has_usage_page(0xFF43)
                || (info.interface_number == Some(1) && info.has_usage_page(0xFF00)) =>
        {
            Some(NodeKind::UsbStandard)
        }
        BUS_BLUETOOTH if info.has_usage_page(0xFF43) || info.has_usage(0xFF00, 0x0002) => {
            Some(NodeKind::Bluetooth)
        }
        _ => None,
    }
}

/// OpenRGB `REGISTER_HID_DETECTOR_IPU(..., 2, 0xFF00, 2)` entries of
/// `DetectLogitechWireless` (Linux only): the hid-logitech-dj nodes of the
/// legacy Lightspeed mice and the POWERPLAY mat.
pub fn is_legacy_wireless_node(info: &HidDeviceInfo) -> bool {
    info.vendor_id == LOGITECH_VID
        && LEGACY_WIRELESS_PIDS
            .iter()
            .any(|(pid, _)| *pid == info.product_id)
        && info.interface_number == Some(2)
        && info.has_usage(0xFF00, 0x0002)
}

// ---------------------------------------------------------------------------
// Discovery
// ---------------------------------------------------------------------------

/// Zone lighting feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RgbFeature {
    ColorLedEffects,
    RgbEffects,
}

impl RgbFeature {
    fn set_effect_function(self) -> u8 {
        match self {
            RgbFeature::ColorLedEffects => FN_8070_SET_EFFECT,
            RgbFeature::RgbEffects => FN_8071_SET_EFFECT,
        }
    }

    /// Software-control claim: 0x8070 `SetSWControl(1, 1)`, 0x8071
    /// `[set, mode 3, flags 5]` (OpenRGB `set8071Effects(5)` and the state
    /// the unified controller ends in after the first frame).
    fn claim(self) -> (u8, &'static [u8]) {
        match self {
            RgbFeature::ColorLedEffects => (FN_8070_SET_SW_CONTROL, &[0x01, 0x01]),
            RgbFeature::RgbEffects => (FN_8071_SW_CONTROL, &[0x01, 0x03, 0x05]),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Cluster {
    pub index: u8,
    pub location: u16,
    pub static_effect: Option<u8>,
}

/// What a device lights and how.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Lighting {
    Zones {
        feature: RgbFeature,
        index: u8,
        clusters: Vec<Cluster>,
    },
    PerKey {
        index: u8,
        keys: Vec<u8>,
        rgb_effects: Option<u8>,
        profile_management: Option<u8>,
        onboard_profiles: Option<u8>,
    },
    Headset {
        index: u8,
        zone_ids: Vec<u8>,
    },
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Capabilities {
    pub name: Option<String>,
    pub device_type: Option<u8>,
    pub lighting: Lighting,
}

/// OpenRGB `NameLooksReal`, simplified.
fn name_looks_real(name: &str) -> bool {
    name.len() >= 3 && name.bytes().all(|b| (0x20..0x7F).contains(&b))
}

fn collect_name(bytes: &[u8]) -> String {
    bytes
        .iter()
        .take_while(|&&b| b != 0)
        .map(|&b| b as char)
        .collect()
}

/// 0x0005 DeviceNameType: name and type.
fn read_name_type<L: Link>(hidpp: &mut Hidpp<L>) -> (Option<String>, Option<u8>) {
    let Some(index) = hidpp.find(FEATURE_DEVICE_NAME_TYPE) else {
        return (None, None);
    };

    let mut name = String::new();

    if let Ok(count) = hidpp.request(index, 0x00, &[], &POLICY_RELIABLE) {
        let length = usize::from(count[0]).min(64);

        while name.len() < length {
            let Ok(chunk) = hidpp.request(index, 0x10, &[name.len() as u8], &POLICY_RELIABLE)
            else {
                break;
            };
            let part = collect_name(&chunk[..chunk.len().min(16)]);

            if part.is_empty() {
                break;
            }

            name.push_str(&part);
        }

        name.truncate(length);
    }

    let device_type = hidpp
        .request(index, 0x20, &[], &POLICY_RELIABLE)
        .ok()
        .map(|data| data[0]);

    (Some(name).filter(|name| name_looks_real(name)), device_type)
}

/// 0x0101 Centurion device name (OpenRGB `ReadCenturionDeviceName0101`).
fn read_centurion_name<L: Link>(hidpp: &mut Hidpp<L>) -> Option<String> {
    let index = hidpp.find(FEATURE_CENTURION_DEVICE_NAME)?;
    let answer = hidpp.request(index, 0x00, &[], &POLICY_RELIABLE).ok()?;
    let length = usize::from(answer[0]);

    if length == 0 || length > 64 {
        return None;
    }

    let name = if answer.len() > length && (0x20..=0x7E).contains(&answer[1]) {
        collect_name(&answer[1..=length])
    } else {
        let mut name = String::new();
        let mut offset = 0;

        while offset < length {
            let Ok(chunk) = hidpp.request(index, 0x10, &[offset as u8], &POLICY_RELIABLE) else {
                break;
            };
            let take = (length - offset).min(16).min(chunk.len());
            name.push_str(&collect_name(&chunk[..take]));
            offset += 16;
        }

        name
    };

    Some(name).filter(|name| name_looks_real(name))
}

/// GetInfo for the cluster count, every cluster and every effect (OpenRGB
/// `DiscoverRGBEffects` / legacy `getRGBconfig`); reads only.
fn read_clusters<L: Link>(hidpp: &mut Hidpp<L>, feature: RgbFeature, index: u8) -> Vec<Cluster> {
    let (count_function, count_params): (u8, &[u8]) = match feature {
        RgbFeature::ColorLedEffects => (FN_8070_GET_INFO, &[]),
        RgbFeature::RgbEffects => (FN_8071_GET_INFO, &[0xFF, 0xFF, 0x00]),
    };

    let Ok(info) = hidpp.request(index, count_function, count_params, &POLICY_RELIABLE) else {
        return Vec::new();
    };

    let count = match feature {
        RgbFeature::ColorLedEffects => usize::from(info[0]),
        RgbFeature::RgbEffects => usize::from(info[2]),
    };

    if count > MAX_CLUSTERS {
        return Vec::new();
    }

    let mut clusters = Vec::new();

    for cluster in 0..count as u8 {
        let request = match feature {
            RgbFeature::ColorLedEffects => (FN_8070_ZONE_INFO, [cluster, 0x00]),
            RgbFeature::RgbEffects => (FN_8071_GET_INFO, [cluster, 0xFF]),
        };

        let Ok(data) = hidpp.request(index, request.0, &request.1, &POLICY_RELIABLE) else {
            continue;
        };

        let (location, effects) = match feature {
            RgbFeature::ColorLedEffects => {
                (u16::from_be_bytes([data[1], data[2]]), usize::from(data[3]))
            }
            RgbFeature::RgbEffects => {
                (u16::from_be_bytes([data[2], data[3]]), usize::from(data[4]))
            }
        };

        let effect_function = match feature {
            RgbFeature::ColorLedEffects => FN_8070_EFFECT_INFO,
            RgbFeature::RgbEffects => FN_8071_GET_INFO,
        };

        let mut static_effect = None;

        for effect in 0..effects.min(MAX_EFFECTS) as u8 {
            let id = hidpp
                .request(
                    index,
                    effect_function,
                    &[cluster, effect, 0x00, 0x00],
                    &POLICY_RELIABLE,
                )
                .map(|data| u16::from_be_bytes([data[2], data[3]]))
                .unwrap_or(0);

            if id == EFFECT_STATIC {
                static_effect = Some(effect);
                break;
            }
        }

        clusters.push(Cluster {
            index: cluster,
            location,
            static_effect,
        });
    }

    clusters
}

/// Zone ids of a 0x8081 device from its three GetInfo bitmap pages
/// (OpenRGB `DiscoverPerKeyZones`).
pub fn parse_per_key_page(page: u8, data: &[u8], keys: &mut Vec<u8>) {
    let bitmap = &data[2.min(data.len())..];
    let first = if page == 0 { 1 } else { 0 };

    for bit in first..112usize {
        let Some(&byte) = bitmap.get(bit / 8) else {
            break;
        };

        if byte & (1 << (bit % 8)) != 0 {
            let zone = usize::from(page) * 112 + bit;

            if let Ok(zone) = u8::try_from(zone) {
                keys.push(zone);
            }
        }
    }
}

fn read_per_key<L: Link>(hidpp: &mut Hidpp<L>, index: u8) -> Vec<u8> {
    let mut keys = Vec::new();

    for page in 0..3u8 {
        if let Ok(data) = hidpp.request(
            index,
            FN_8081_GET_INFO,
            &[0x00, page, 0x00],
            &POLICY_RELIABLE,
        ) {
            parse_per_key_page(page, &data, &mut keys);
        }
    }

    keys
}

/// OpenRGB `DiscoverHeadsetRGBHostmode`. Reading the zone ids needs host
/// mode on some firmware, so OpenRGB switches it on (0x0620 function 8)
/// and restores the previous state afterwards; that pair is skipped in a
/// dry run.
fn read_headset_zones<L: Link>(hidpp: &mut Hidpp<L>, index: u8, dry_run: bool) -> Vec<u8> {
    let prior = hidpp
        .request(index, FN_0620_GET_HOST_MODE, &[], &POLICY_RELIABLE)
        .ok()
        .map(|data| data[0]);
    let mut claimed = false;

    if prior != Some(0x01) && !dry_run {
        claimed = hidpp
            .request(index, FN_0620_SET_HOST_MODE, &[0x01], &POLICY_RELIABLE)
            .is_ok();
    }

    let mut zone_ids = Vec::new();

    if let Ok(data) = hidpp.request(index, FN_0620_GET_RGB_ZONE_INFO, &[], &POLICY_RELIABLE) {
        let count = usize::from(data[0]);

        if (1..=15).contains(&count) {
            zone_ids.extend_from_slice(&data[1..=count]);
        }
    }

    if let (true, Some(prior)) = (claimed, prior) {
        let _ = hidpp.request(index, FN_0620_SET_HOST_MODE, &[prior], &POLICY_RELIABLE);
    }

    if zone_ids.is_empty() {
        // OpenRGB's two-earcup fallback
        zone_ids = vec![0x00, 0x01];
    }

    zone_ids
}

/// Everything after the transport is up: name, type and lighting
/// (OpenRGB `Probe()` order: RGB effects, headset hostmode when there is
/// no 0x8071, per-key).
pub fn discover<L: Link>(
    hidpp: &mut Hidpp<L>,
    centurion: bool,
    dry_run: bool,
) -> Option<Capabilities> {
    let (mut name, device_type) = read_name_type(hidpp);

    if centurion {
        name = read_centurion_name(hidpp).or(name);
    }

    let rgb_effects = hidpp.find(FEATURE_RGB_EFFECTS);

    if let Some(index) = hidpp.find(FEATURE_PER_KEY_V2) {
        let keys = read_per_key(hidpp, index);

        if !keys.is_empty() {
            let profile_management = hidpp.find(FEATURE_PROFILE_MANAGEMENT);
            let onboard_profiles = hidpp.find(FEATURE_ONBOARD_PROFILES);

            return Some(Capabilities {
                name,
                device_type,
                lighting: Lighting::PerKey {
                    index,
                    keys,
                    rgb_effects,
                    profile_management,
                    onboard_profiles,
                },
            });
        }
    }

    let zone_feature = match rgb_effects {
        Some(index) => Some((RgbFeature::RgbEffects, index)),
        None => hidpp
            .find(FEATURE_COLOR_LED_EFFECTS)
            .map(|index| (RgbFeature::ColorLedEffects, index)),
    };

    if let Some((feature, index)) = zone_feature {
        let clusters = read_clusters(hidpp, feature, index);

        if !clusters.is_empty() {
            return Some(Capabilities {
                name,
                device_type,
                lighting: Lighting::Zones {
                    feature,
                    index,
                    clusters,
                },
            });
        }
    }

    if rgb_effects.is_none() {
        if let Some(index) = hidpp.find(FEATURE_HEADSET_RGB_HOSTMODE) {
            let zone_ids = read_headset_zones(hidpp, index, dry_run);

            return Some(Capabilities {
                name,
                device_type: Some(TYPE_HEADSET),
                lighting: Lighting::Headset { index, zone_ids },
            });
        }
    }

    None
}

/// Is a HID++ 2.0 device answering at this framing? (IRoot lookup of
/// 0x0001, OpenRGB `ProbeIdentity`).
fn answers<L: Link>(hidpp: &mut Hidpp<L>, policy: &Policy) -> bool {
    matches!(hidpp.feature_index(FEATURE_SET, policy), Ok(index) if index != 0)
}

/// OpenRGB `DiscoverTransport` for page 0xFFA0: a 0x51 ping first, then the
/// addressed 0x50 framing with a sweep over the 256 device addresses (an
/// IRoot ping each, 5 ms per address). Both are reads.
pub fn discover_centurion_transport<L: Link>(link: &mut L) -> Option<Centurion> {
    let mut ping = [0u8; 64];
    ping[0] = 0x51;
    ping[1] = 3;
    ping[4] = SW_ID;

    super::hidpp::flush(link);

    if link.write_report(&ping).is_ok() {
        let mut answer = [0u8; 64];

        if matches!(link.read_report(&mut answer, Duration::from_millis(500)), Ok(n) if n > 0)
            && answer[0] == 0x51
        {
            return Some(Centurion {
                report_id: 0x51,
                address: None,
                bridge: None,
                sub_device: 0,
            });
        }
    }

    let mut write_errors = 0;

    for address in 0..=255u8 {
        let mut sweep = [0u8; 64];
        sweep[0] = 0x50;
        sweep[1] = address;
        sweep[2] = 0x06;
        sweep[5] = 0x10;

        if link.write_report(&sweep).is_err() {
            write_errors += 1;

            if write_errors > 3 {
                break;
            }

            continue;
        }

        let mut answer = [0u8; 64];

        if matches!(link.read_report(&mut answer, CENTURION_ADDRESS_TIMEOUT), Ok(n) if n >= 2)
            && answer[0] == 0x50
        {
            return Some(Centurion {
                report_id: 0x50,
                address: Some(answer[1]),
                bridge: None,
                sub_device: 0,
            });
        }
    }

    None
}

/// OpenRGB `Probe()` for Centurion: route through the CentPPBridge when
/// the dongle has one and a sub-device is connected (a getConnectionInfo
/// MTU above 0), then read the CenturionFeatureSet table (index 1 on the
/// sub-device).
fn open_centurion<L: Link>(link: L) -> Result<Hidpp<L>, String> {
    let mut link = link;
    let transport =
        discover_centurion_transport(&mut link).ok_or("no Centurion answer on 0x50/0x51")?;
    let mut hidpp = Hidpp::new(link, Framing::Centurion(transport));

    let bridge = hidpp
        .feature_index(FEATURE_CENT_PP_BRIDGE, &POLICY_PROBE)
        .ok()
        .filter(|&index| index != 0);

    match bridge {
        Some(bridge) => {
            // getConnectionInfo on the dongle: MTU in the low 12 bits
            if let Ok(info) = hidpp.request(bridge, 0x00, &[], &POLICY_RELIABLE) {
                let mtu = (u16::from(info[0] & 0x0F) << 8) | u16::from(info[1]);

                if mtu == 0 {
                    return Err("dongle without a connected sub-device".to_string());
                }
            }

            hidpp = Hidpp::new(
                hidpp.link,
                Framing::Centurion(Centurion {
                    bridge: Some(bridge),
                    ..transport
                }),
            );

            // A dongle can report an MTU while no sub-device answers (seen
            // on a G522 dongle), so this is the first contact with the
            // sub-device: give up after ~2 s instead of the reliable
            // policy's ~6 s, which would delay every boot.
            if !hidpp.enumerate_centurion_features(1, &POLICY_FIRST_CONTACT) {
                return Err("sub-device not reachable through the bridge".to_string());
            }
        }
        None => {
            let feature_set = hidpp
                .feature_index(FEATURE_SET, &POLICY_FIRST_CONTACT)
                .map_err(|err| format!("IRoot: {}", err.describe()))?;

            if feature_set == 0
                || !hidpp.enumerate_centurion_features(feature_set, &POLICY_RELIABLE)
            {
                return Err("no CenturionFeatureSet".to_string());
            }
        }
    }

    Ok(hidpp)
}

// ---------------------------------------------------------------------------
// Device info
// ---------------------------------------------------------------------------

/// Zone names of OpenRGB `zone_location_name`.
fn zone_location_name(location: u16) -> String {
    match location {
        0x0001 => "Primary".to_string(),
        0x0002 => "Logo".to_string(),
        0x0003 => "Left Side".to_string(),
        0x0004 => "Right Side".to_string(),
        0x0005 => "Combined".to_string(),
        0x0006..=0x000B => format!("Primary {}", location - 0x0005),
        _ => format!("Zone 0x{location:04X}"),
    }
}

fn speaker_zone_location_name(location: u16) -> String {
    match location {
        0x0001 => "Left Front".to_string(),
        0x0002 => "Right Front".to_string(),
        0x0003 => "Left Rear".to_string(),
        0x0004 => "Right Rear".to_string(),
        _ => zone_location_name(location),
    }
}

fn device_kind(device_type: Option<u8>) -> DeviceKind {
    match device_type {
        Some(TYPE_KEYBOARD) => DeviceKind::Keyboard,
        Some(TYPE_MOUSE) => DeviceKind::Mouse,
        Some(TYPE_HEADSET) => DeviceKind::Headset,
        Some(TYPE_MOUSEPAD) | Some(_) | None => DeviceKind::Other,
    }
}

/// The LEDs of one device in `set_colors` order, with their zones.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layout {
    pub zones: Vec<ZoneInfo>,
    /// Firmware id per LED (cluster, per-key zone or headset zone).
    pub targets: Vec<u8>,
}

/// OpenRGB's zone layout for the capabilities.
pub fn layout(caps: &Capabilities, product_id: u16) -> Layout {
    match &caps.lighting {
        Lighting::Zones { clusters, .. } => Layout {
            zones: clusters
                .iter()
                .map(|cluster| {
                    let name = if caps.device_type == Some(TYPE_SPEAKER) {
                        speaker_zone_location_name(cluster.location)
                    } else {
                        zone_location_name(cluster.location)
                    };
                    ZoneInfo::fixed(name, 1)
                })
                .collect(),
            targets: clusters.iter().map(|cluster| cluster.index).collect(),
        },
        Lighting::PerKey { keys, .. } => Layout {
            zones: vec![ZoneInfo::fixed("Keyboard", keys.len())],
            targets: keys.clone(),
        },
        Lighting::Headset { zone_ids, .. } => {
            let mut g522: Vec<u8> = G522_LEFT_ZONE_IDS
                .iter()
                .chain(G522_RIGHT_ZONE_IDS.iter())
                .copied()
                .collect();
            let mut reported = zone_ids.clone();
            g522.sort_unstable();
            reported.sort_unstable();

            if G522_PIDS.contains(&product_id) && g522 == reported {
                Layout {
                    zones: vec![
                        ZoneInfo::fixed("Left Earcup", 4),
                        ZoneInfo::fixed("Right Earcup", 4),
                    ],
                    targets: G522_LEFT_ZONE_IDS
                        .iter()
                        .chain(G522_RIGHT_ZONE_IDS.iter())
                        .copied()
                        .collect(),
                }
            } else {
                Layout {
                    zones: vec![ZoneInfo::fixed("Headset", zone_ids.len())],
                    targets: zone_ids.clone(),
                }
            }
        }
    }
}

/// LED names for front ends that want them (per-key keyboards).
pub fn led_names(caps: &Capabilities) -> Vec<String> {
    match &caps.lighting {
        Lighting::PerKey { keys, .. } => keys.iter().map(|&key| per_key_name(key)).collect(),
        Lighting::Headset { zone_ids, .. } => {
            zone_ids.iter().map(|id| format!("LED {id}")).collect()
        }
        Lighting::Zones { .. } => Vec::new(),
    }
}

fn display_name(caps: &Capabilities, fallback: &str, product_id: u16) -> String {
    let name = caps
        .name
        .clone()
        .or_else(|| Some(fallback.to_string()).filter(|name| name_looks_real(name)))
        .unwrap_or_else(|| format!("Logitech device {product_id:04x}"));

    name.strip_prefix("Logitech ")
        .map(str::to_string)
        .unwrap_or(name)
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

pub struct UnifiedDevice<L: Link> {
    info: DeviceInfo,
    hidpp: Hidpp<L>,
    lighting: Lighting,
    targets: Vec<u8>,
    policy: &'static Policy,
}

impl<L: Link> UnifiedDevice<L> {
    pub fn new(
        info: DeviceInfo,
        hidpp: Hidpp<L>,
        caps: &Capabilities,
        targets: Vec<u8>,
        policy: &'static Policy,
    ) -> UnifiedDevice<L> {
        UnifiedDevice {
            info,
            hidpp,
            lighting: caps.lighting.clone(),
            targets,
            policy,
        }
    }

    /// Whether this is OpenRGB's legacy Lightspeed controller.
    fn legacy(&self) -> bool {
        self.info.driver == DRIVER_LIGHTSPEED
    }

    /// The software-control claim of a per-key keyboard, then the volatile
    /// switch to host mode (OpenRGB `SetHostMode`).
    fn claim_per_key(
        &mut self,
        rgb_effects: Option<u8>,
        profile_management: Option<u8>,
        onboard_profiles: Option<u8>,
    ) -> Result<(), Error> {
        if let Some(rgb) = rgb_effects {
            self.send(
                rgb,
                FN_8071_SW_CONTROL,
                &[0x01, 0x03, 0x05],
                "claiming software control",
            )?;
        }

        // OpenRGB SetHostMode: volatile switch away from the onboard
        // profile so the host frames show
        if let Some(profiles) = profile_management {
            self.send(
                profiles,
                FN_8101_GET_SET_MODE,
                &[0x05],
                "selecting host mode",
            )?;
        } else if let Some(onboard) = onboard_profiles {
            self.send(
                onboard,
                FN_8100_SET_ONBOARD_MODE,
                &[0x02],
                "selecting host mode",
            )?;
        }

        Ok(())
    }

    /// SetEffect on every cluster: `params` gives the parameters of a
    /// cluster and its LED position, `None` skips the cluster. Every
    /// cluster is tried; the first error is returned.
    fn set_clusters(
        &mut self,
        feature: RgbFeature,
        index: u8,
        clusters: &[Cluster],
        params: impl Fn(usize, &Cluster) -> Option<[u8; 16]>,
    ) -> Result<(), Error> {
        let (function, claim) = feature.claim();
        self.send(index, function, claim, "claiming software control")?;

        let mut first_error = None;

        for (position, cluster) in clusters.iter().enumerate() {
            let Some(params) = params(position, cluster) else {
                continue;
            };

            if let Err(err) = self.send(
                index,
                feature.set_effect_function(),
                &params,
                "setting a cluster",
            ) {
                first_error.get_or_insert(err);
            }
        }

        first_error.map_or(Ok(()), Err)
    }

    fn send(&mut self, feature: u8, function: u8, params: &[u8], what: &str) -> Result<(), Error> {
        self.hidpp
            .request(feature, function, params, self.policy)
            .map(|_| ())
            .map_err(|err| match err {
                RequestError::Io(err) => Error::io(format!("{what} on {}", self.info.name), err),
                other => Error::protocol(format!(
                    "{what} on {}: {}",
                    self.info.name,
                    other.describe()
                )),
            })
    }
}

/// `SetEffectByIndex` parameters of the Static effect, volatile
/// (persistence byte 0).
pub fn static_effect_params(cluster: u8, effect: u8, color: Rgb) -> [u8; 16] {
    let mut params = [0u8; 16];
    params[0] = cluster;
    params[1] = effect;
    params[2] = color.r;
    params[3] = color.g;
    params[4] = color.b;

    if color != Rgb::BLACK {
        params[5] = 0x02;
    }

    params
}

/// 0x8081 SetIndividualRGBZones packets: up to four `[zone, R, G, B]`
/// entries each (OpenRGB `SetPerKeyColors`).
pub fn per_key_packets(keys: &[u8], colors: &[Rgb]) -> Vec<Vec<u8>> {
    keys.chunks(4)
        .zip(colors.chunks(4))
        .map(|(keys, colors)| {
            keys.iter()
                .zip(colors)
                .flat_map(|(&key, color)| [key, color.r, color.g, color.b])
                .collect()
        })
        .collect()
}

/// 0x0620 SetRGBZonesSingleValue packets: one per distinct colour,
/// `[R, G, B, count, zone ids...]` with at most 12 ids (OpenRGB
/// `SetHeadsetRGBHostmodeColors`).
pub fn headset_packets(zone_ids: &[u8], colors: &[Rgb]) -> Vec<Vec<u8>> {
    let mut groups: BTreeMap<u32, Vec<u8>> = BTreeMap::new();

    for (index, &zone) in zone_ids.iter().enumerate() {
        let color = colors
            .get(index)
            .or(colors.last())
            .copied()
            .unwrap_or(Rgb::BLACK);
        groups.entry(color.to_u32()).or_default().push(zone);
    }

    groups
        .into_iter()
        .map(|(color, ids)| {
            let color = Rgb::from_u32(color);
            let ids = &ids[..ids.len().min(12)];
            let mut packet = vec![color.r, color.g, color.b, ids.len() as u8];
            packet.extend_from_slice(ids);
            packet
        })
        .collect()
}

/// OpenRGB's "Off" mode value of the unified controller.
const MODE_OFF: u32 = 0xFF;
/// OpenRGB `LOGITECH_DEVICE_LED_OFF`: the legacy "Off" mode value.
const LEGACY_MODE_OFF: u32 = 0x00;
/// OpenRGB `LOGITECH_G_PRO_WIRELESS_BRIGHTNESS_MIN` / `_MAX`.
const LEGACY_BRIGHTNESS_MIN: u32 = 0x01;
const LEGACY_BRIGHTNESS_MAX: u32 = 0x64;

/// The modes of a device as far as detection knows its effects: the
/// `RGBController_LogitechHIDPP20` list (`legacy` false) or the
/// `RGBController_LogitechLightspeed` list (`legacy` true), with the
/// effects detection did not read left out.
pub fn device_modes(lighting: &Lighting, legacy: bool) -> Vec<ModeInfo> {
    let direct = |value: u32| ModeInfo::new("Direct", value).with_per_led_colors();

    if legacy {
        let mut modes = vec![ModeInfo::new("Off", LEGACY_MODE_OFF)];

        // LOGITECH_DEVICE_LED_ON adds "Direct" and "Static"
        if let Lighting::Zones { clusters, .. } = lighting {
            if let Some(effect) = clusters.first().and_then(|cluster| cluster.static_effect) {
                let effect = u32::from(effect);
                modes.push(direct(effect));
                modes.push(
                    ModeInfo::new("Static", effect)
                        .with_per_led_colors()
                        .with_brightness(
                            LEGACY_BRIGHTNESS_MIN,
                            LEGACY_BRIGHTNESS_MAX,
                            LEGACY_BRIGHTNESS_MAX,
                        ),
                );
            }
        }

        return modes;
    }

    match lighting {
        Lighting::PerKey { .. } => vec![direct(0), ModeInfo::new("Off", MODE_OFF)],
        Lighting::Headset { .. } => vec![ModeInfo::new("Off", MODE_OFF), direct(0)],
        Lighting::Zones { clusters, .. } => {
            let mut modes = vec![direct(0), ModeInfo::new("Off", MODE_OFF)];

            if let Some(effect) = clusters.first().and_then(|cluster| cluster.static_effect) {
                let fixed = ModeInfo::new("Static", u32::from(effect));

                // One colour per cluster on multi-cluster devices
                modes.push(if clusters.len() > 1 {
                    fixed.with_per_led_colors()
                } else {
                    fixed.with_mode_colors(1, 1, &[Rgb::BLACK])
                });
            }

            modes
        }
    }
}

/// Legacy `logitech_device::setMode` for an `LED_ON` (Static) or `LED_OFF`
/// effect: zone, effect index and colour only, persistence 0 (OpenRGB
/// writes 1 on 0x8071).
pub fn legacy_effect_params(cluster: u8, effect: u8, color: Rgb) -> [u8; 16] {
    let mut params = [0u8; 16];
    params[..5].copy_from_slice(&[cluster, effect, color.r, color.g, color.b]);
    params
}

/// 0x8081 SetRangeRGBZones over every key (OpenRGB `SetAllPerKeyColor`):
/// `[first, last, R, G, B]`.
pub fn per_key_range(keys: &[u8], color: Rgb) -> Option<[u8; 5]> {
    let first = keys.iter().copied().filter(|&key| key > 0).min()?;
    let last = keys.iter().copied().max()?;
    Some([first, last, color.r, color.g, color.b])
}

impl<L: Link> Device for UnifiedDevice<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.targets.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.targets.len(),
                colors.len()
            )));
        }

        match self.lighting.clone() {
            Lighting::Zones {
                feature,
                index,
                clusters,
            } => self.set_clusters(feature, index, &clusters, |position, cluster| {
                let effect = cluster.static_effect?;
                Some(static_effect_params(
                    cluster.index,
                    effect,
                    colors[position],
                ))
            }),
            Lighting::PerKey {
                index,
                keys,
                rgb_effects,
                profile_management,
                onboard_profiles,
            } => {
                self.claim_per_key(rgb_effects, profile_management, onboard_profiles)?;

                for packet in per_key_packets(&keys, colors) {
                    self.send(index, FN_8081_SET_INDIVIDUAL, &packet, "setting keys")?;
                }

                self.send(index, FN_8081_FRAME_END, &[0u8; 16], "ending the frame")
            }
            Lighting::Headset { index, .. } => {
                self.send(index, FN_0620_SET_HOST_MODE, &[0x01], "claiming host mode")?;

                for packet in headset_packets(&self.targets.clone(), colors) {
                    self.send(index, FN_0620_SET_SINGLE_VALUE, &packet, "setting zones")?;
                }

                // FrameEnd 0x01: transient, nothing is stored
                self.send(
                    index,
                    FN_0620_FRAME_END,
                    &[0x01, 0x00, 0x00, 0x00],
                    "ending the frame",
                )
            }
        }
    }

    fn modes(&self) -> Vec<ModeInfo> {
        device_modes(&self.lighting, self.legacy())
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

        if mode.name == "Direct" {
            return self.set_colors(colors);
        }

        let per_led = settings.color_mode == ColorMode::PerLed;

        if per_led && colors.len() != self.targets.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.targets.len(),
                colors.len()
            )));
        }

        let off = mode.name == "Off";
        let mode_color = if settings.color_mode == ColorMode::ModeSpecific {
            settings.colors.first().copied().unwrap_or(Rgb::BLACK)
        } else {
            Rgb::BLACK
        };
        let color_at = |position: usize| {
            if per_led {
                colors[position]
            } else {
                mode_color
            }
        };

        match self.lighting.clone() {
            Lighting::Zones {
                feature,
                index,
                clusters,
            } if self.legacy() => {
                // Off is effect index 0, Static the LED_ON effect; brightness
                // is not sent for either (OpenRGB setMode)
                let effect = mode.value as u8;
                self.set_clusters(feature, index, &clusters, |position, cluster| {
                    Some(legacy_effect_params(
                        cluster.index,
                        effect,
                        if off { Rgb::BLACK } else { color_at(position) },
                    ))
                })
            }
            Lighting::Zones {
                feature,
                index,
                clusters,
            } => {
                // Off: static black; Static: each cluster's own Static effect
                self.set_clusters(feature, index, &clusters, |position, cluster| {
                    let effect = cluster.static_effect?;
                    let color = if off { Rgb::BLACK } else { color_at(position) };
                    Some(static_effect_params(cluster.index, effect, color))
                })
            }
            Lighting::PerKey {
                index,
                keys,
                rgb_effects,
                profile_management,
                onboard_profiles,
            } => {
                // Only "Off" besides "Direct": every key black
                self.claim_per_key(rgb_effects, profile_management, onboard_profiles)?;

                if let Some(range) = per_key_range(&keys, Rgb::BLACK) {
                    self.send(index, FN_8081_SET_RANGE, &range, "setting keys")?;
                }

                self.send(index, FN_8081_FRAME_END, &[0u8; 16], "ending the frame")
            }
            Lighting::Headset { .. } => {
                // Only "Off" besides "Direct": the host-mode frame of
                // set_colors with every LED black (OpenRGB only claims host
                // mode and leaves the earcups lit)
                let black = vec![Rgb::BLACK; self.targets.len()];
                self.set_colors(&black)
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn build_device<L: Link + 'static>(
    hidpp: Hidpp<L>,
    caps: &Capabilities,
    id: String,
    fallback_name: &str,
    product_id: u16,
    location: String,
    driver: &str,
    policy: &'static Policy,
) -> Box<dyn Device> {
    let layout = layout(caps, product_id);
    let info = DeviceInfo {
        id,
        name: display_name(caps, fallback_name, product_id),
        vendor: "Logitech".to_string(),
        kind: device_kind(caps.device_type),
        location,
        driver: driver.to_string(),
        zones: layout.zones,
    };

    Box::new(UnifiedDevice::new(
        info,
        hidpp,
        caps,
        layout.targets,
        policy,
    ))
}

/// Detection of [`DRIVER_UNIFIED`].
pub fn detect_unified(ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
    let nodes: Vec<(HidDeviceInfo, NodeKind)> = ctx
        .hid_devices()
        .iter()
        .filter_map(|info| node_kind(info).map(|kind| (info.clone(), kind)))
        .collect();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
    let mut found = HashSet::new();

    for (node, kind) in nodes {
        let path = node.path.display().to_string();

        if found.contains(&node.stable_id()) {
            continue;
        }

        let link = match node.open() {
            Ok(link) => link,
            Err(err) => {
                ctx.log(format!("cannot open {path}: {err}"));
                continue;
            }
        };

        match kind {
            NodeKind::Centurion => {
                let mut hidpp = match open_centurion(link) {
                    Ok(hidpp) => hidpp,
                    Err(message) => {
                        ctx.log(format!("{path}: {message}"));
                        continue;
                    }
                };

                let Some(caps) = discover(&mut hidpp, true, ctx.dry_run) else {
                    ctx.log(format!("{path}: Centurion device without RGB features"));
                    continue;
                };

                if !ctx.claim(path.clone()) {
                    continue;
                }

                found.insert(node.stable_id());
                devices.push(build_device(
                    hidpp,
                    &caps,
                    node.stable_id(),
                    &node.product,
                    node.product_id,
                    format!("{}, Centurion", node.location()),
                    DRIVER_UNIFIED,
                    &POLICY_RELIABLE,
                ));
            }
            NodeKind::Bluetooth => {
                let mut hidpp = Hidpp::new(
                    link,
                    Framing::Standard {
                        device_index: DIRECT_INDEX,
                    },
                );

                if !answers(&mut hidpp, &POLICY_BLUETOOTH) {
                    continue;
                }

                let Some(caps) = discover(&mut hidpp, false, ctx.dry_run) else {
                    ctx.log(format!(
                        "{path}: Bluetooth HID++ device without RGB features"
                    ));
                    continue;
                };

                if !ctx.claim(path.clone()) {
                    continue;
                }

                found.insert(node.stable_id());
                devices.push(build_device(
                    hidpp,
                    &caps,
                    node.stable_id(),
                    &node.product,
                    node.product_id,
                    format!("{}, Bluetooth", node.location()),
                    DRIVER_UNIFIED,
                    &POLICY_BLUETOOTH,
                ));
            }
            NodeKind::UsbStandard => {
                let mut hidpp = Hidpp::new(
                    link,
                    Framing::Standard {
                        device_index: DIRECT_INDEX,
                    },
                );

                if answers(&mut hidpp, &POLICY_PROBE) {
                    // A wired device: only per-key keyboards are ours, zone
                    // lighting belongs to logitech_hidpp20
                    if hidpp.find(FEATURE_PER_KEY_V2).is_none() {
                        continue;
                    }

                    let Some(caps) = discover(&mut hidpp, false, ctx.dry_run) else {
                        continue;
                    };

                    if !matches!(caps.lighting, Lighting::PerKey { .. }) || !ctx.claim(path.clone())
                    {
                        continue;
                    }

                    found.insert(node.stable_id());
                    devices.push(build_device(
                        hidpp,
                        &caps,
                        node.stable_id(),
                        &node.product,
                        node.product_id,
                        format!("{}, HID++ 2.0 per-key", node.location()),
                        DRIVER_UNIFIED,
                        &POLICY_RELIABLE,
                    ));
                } else if node.has_usage_page(0xFF00) {
                    let mut link = hidpp.link;
                    devices.extend(detect_receiver(ctx, &node, &mut link, &mut found));
                }
            }
        }
    }

    devices
}

/// A receiver node: HID++ 1.0 pairing read, then one HID++ 2.0 device per
/// paired slot that is not owned by a legacy driver.
fn detect_receiver(
    ctx: &mut DetectContext,
    node: &HidDeviceInfo,
    link: &mut crate::hid::HidDevice,
    found: &mut HashSet<String>,
) -> Vec<Box<dyn Device>> {
    let path = node.path.display().to_string();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();

    let Some(count) = receiver::paired_count(link) else {
        return devices;
    };

    if count == 0 {
        return devices;
    }

    if ctx.dry_run {
        ctx.log(format!(
            "{path}: receiver with {count} paired device(s); the pairing read writes to the receiver, skipped in a dry run"
        ));
        return devices;
    }

    // The receiver node carries every slot; a legacy keyboard driver
    // (G915 receivers) may own it already
    if !ctx.claim(path.clone()) {
        return devices;
    }

    for paired in receiver::enumerate_paired(link, count) {
        if let Some((_, legacy)) = LEGACY_WIRELESS_PIDS
            .iter()
            .find(|(pid, _)| *pid == paired.wireless_pid)
        {
            ctx.log(format!(
                "{path}: slot {} ({legacy}) is left to {DRIVER_LIGHTSPEED}",
                paired.index
            ));
            continue;
        }

        if !paired.online {
            ctx.log(format!("{path}: slot {} is not connected", paired.index));
            continue;
        }

        let serial = receiver::device_serial(link, paired.index);
        let pairing_name = receiver::device_name(link, paired.index).unwrap_or_default();
        let id = match &serial {
            Some(serial) => format!(
                "hid:{LOGITECH_VID:04x}:{:04x}:{serial}",
                paired.wireless_pid
            ),
            None => format!("{}#slot{}", node.stable_id(), paired.index),
        };

        if found.contains(&id) {
            continue;
        }

        // Each slot gets its own handle on the receiver node
        let Ok(slot_link) = node.open() else {
            continue;
        };

        let mut hidpp = Hidpp::new(
            slot_link,
            Framing::Standard {
                device_index: paired.index,
            },
        );

        if !answers(&mut hidpp, &POLICY_FIRST_CONTACT) {
            ctx.log(format!("{path}: slot {} does not answer", paired.index));
            continue;
        }

        let Some(caps) = discover(&mut hidpp, false, ctx.dry_run) else {
            ctx.log(format!("{path}: slot {} has no RGB features", paired.index));
            continue;
        };

        found.insert(id.clone());
        devices.push(build_device(
            hidpp,
            &caps,
            id,
            &pairing_name,
            paired.wireless_pid,
            format!("{}, receiver slot {}", node.location(), paired.index),
            DRIVER_UNIFIED,
            &POLICY_RELIABLE,
        ));
    }

    devices
}

/// Detection of [`DRIVER_LIGHTSPEED`]: OpenRGB `DetectLogitechWireless` on
/// the hid-logitech-dj nodes (device index 0xFF), retried like
/// `CreateLogitechLightspeedDevice` (10 attempts, 50 ms apart).
pub fn detect_lightspeed(ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
    let nodes: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| is_legacy_wireless_node(info))
        .cloned()
        .collect();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();

    for node in nodes {
        let path = node.path.display().to_string();

        let Ok(mut link) = node.open() else {
            ctx.log(format!("cannot open {path}"));
            continue;
        };

        let mut result = None;

        for _ in 0..10 {
            thread::sleep(Duration::from_millis(50));

            if !receiver::slot_connected(&mut link, DIRECT_INDEX) {
                continue;
            }

            let mut hidpp = Hidpp::new(
                link,
                Framing::Standard {
                    device_index: DIRECT_INDEX,
                },
            );
            let caps = discover(&mut hidpp, false, ctx.dry_run);
            link = hidpp.link;

            // OpenRGB `is_valid`: a name, a known type, at least one LED
            if let Some(caps) = caps.filter(|caps| {
                caps.name.as_ref().is_some_and(|name| name.len() > 3)
                    && caps.device_type.is_some_and(|kind| kind <= 8)
                    && matches!(caps.lighting, Lighting::Zones { .. })
            }) {
                result = Some(caps);
                break;
            }
        }

        let Some(caps) = result else {
            ctx.log(format!(
                "{path}: no valid Lightspeed device after 10 attempts"
            ));
            continue;
        };

        if !ctx.claim(path.clone()) {
            continue;
        }

        let hidpp = Hidpp::new(
            link,
            Framing::Standard {
                device_index: DIRECT_INDEX,
            },
        );
        let legacy_name = LEGACY_WIRELESS_PIDS
            .iter()
            .find(|(pid, _)| *pid == node.product_id)
            .map(|(_, name)| *name)
            .unwrap_or("");

        devices.push(build_device(
            hidpp,
            &caps,
            node.stable_id(),
            legacy_name,
            node.product_id,
            format!("{}, Lightspeed", node.location()),
            DRIVER_LIGHTSPEED,
            &POLICY_RELIABLE,
        ));
    }

    devices
}

/// `bootrgb import-openrgb` for "Logitech HID++ 2.0 Device" controllers on
/// nodes `logitech_hidpp20` does not take (Centurion, Bluetooth). Receiver
/// slots share the receiver's location in OpenRGB and are not mapped.
pub fn import_unified(
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.vendor != "Logitech" || controller.description != "Logitech HID++ 2.0 Device" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path
            && matches!(
                node_kind(node),
                Some(NodeKind::Centurion | NodeKind::Bluetooth)
            )
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let name = controller
        .name
        .strip_prefix("Logitech ")
        .unwrap_or(&controller.name);

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

#[cfg(test)]
mod tests {
    use super::super::hidpp::fake::{answer, FakeLink};
    use super::*;
    use crate::hid::HidUsage;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    pub fn node(pid: u16, bus: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: bus,
            vendor_id: LOGITECH_VID,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: "Logitech".to_string(),
            product: "G522 LIGHTSPEED".to_string(),
            physical_path: "usb-0000:0d:00.0-6/input3".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn matches_openrgb_registrations() {
        let centurion = node(0x0B18, BUS_USB, Some(3), &[(0xFFA0, 1)]);
        assert_eq!(node_kind(&centurion), Some(NodeKind::Centurion));

        let receiver = node(0xC539, BUS_USB, Some(2), &[(0xFF00, 1), (0xFF00, 2)]);
        assert_eq!(node_kind(&receiver), Some(NodeKind::UsbStandard));

        let bluetooth = node(0xB023, BUS_BLUETOOTH, None, &[(0xFF43, 0x0202)]);
        assert_eq!(node_kind(&bluetooth), Some(NodeKind::Bluetooth));

        let dj = node(0x407F, BUS_USB, Some(2), &[(0xFF00, 2)]);
        assert_eq!(node_kind(&dj), None);
        assert!(is_legacy_wireless_node(&dj));

        let unknown_dj = node(0x40B4, BUS_USB, Some(2), &[(0xFF00, 2)]);
        assert!(!is_legacy_wireless_node(&unknown_dj));

        let keyboard_usage = node(0xC08B, BUS_USB, Some(0), &[(0x0001, 6)]);
        assert_eq!(node_kind(&keyboard_usage), None);
    }

    #[test]
    fn parses_per_key_bitmaps() {
        let mut keys = Vec::new();
        let mut page0 = vec![0u8; 16];
        page0[2] = 0b0000_0111; // bits 0 (skipped on page 0), 1, 2
        page0[3] = 0b1000_0000; // bit 15
        parse_per_key_page(0, &page0, &mut keys);
        assert_eq!(keys, vec![1, 2, 15]);

        let mut page2 = vec![0u8; 16];
        page2[2] = 0b0000_0011; // 224, 225
        page2[6] = 0b0000_0001; // 256: beyond u8, dropped
        parse_per_key_page(2, &page2, &mut keys);
        assert_eq!(keys, vec![1, 2, 15, 224, 225]);
    }

    #[test]
    fn builds_per_key_and_headset_packets() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);

        let packets = per_key_packets(&[1, 2, 3, 4, 5], &[red, red, blue, red, blue]);
        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][..8], [1, 255, 0, 0, 2, 255, 0, 0]);
        assert_eq!(packets[1], vec![5, 0, 0, 255]);

        let packets = headset_packets(&[8, 7, 4, 3], &[red, blue, red]);
        assert_eq!(packets.len(), 2);
        // Sorted by colour value: blue (0x0000ff) first
        assert_eq!(packets[0], vec![0, 0, 255, 1, 7]);
        assert_eq!(packets[1], vec![255, 0, 0, 3, 8, 4, 3]);
    }

    #[test]
    fn lays_out_the_g522() {
        let caps = Capabilities {
            name: Some("G522 LIGHTSPEED".to_string()),
            device_type: Some(TYPE_HEADSET),
            lighting: Lighting::Headset {
                index: 7,
                zone_ids: vec![1, 2, 3, 4, 5, 6, 7, 8],
            },
        };

        let g522 = layout(&caps, 0x0B18);
        assert_eq!(g522.zones.len(), 2);
        assert_eq!(g522.zones[0].name, "Left Earcup");
        assert_eq!(g522.targets, vec![8, 7, 4, 3, 6, 5, 2, 1]);

        let other = layout(&caps, 0x0B1A);
        assert_eq!(other.zones, vec![ZoneInfo::fixed("Headset", 8)]);
        assert_eq!(led_names(&caps)[0], "LED 1");
    }

    /// A Centurion headset behind a CentPPBridge at dongle index 3; the
    /// sub-device has the feature set at 1, 0x0101 at 2 and 0x0620 at 4.
    fn g522(request: &[u8]) -> Vec<Vec<u8>> {
        let reply = |data: &[u8]| {
            let mut report = vec![0u8; 64];
            report[0] = 0x51;
            report[1] = (data.len() + 3) as u8;
            report[3] = request[3];
            report[4] = request[4];
            report[5..5 + data.len()].copy_from_slice(data);
            report
        };
        let event = |feature: u8, function: u8, data: &[u8]| {
            let mut report = vec![0u8; 64];
            report[0] = 0x51;
            report[1] = (data.len() + 8) as u8;
            report[3] = 0x03;
            report[4] = 0x00;
            report[5] = 0x00;
            report[6] = (data.len() + 3) as u8;
            report[8] = feature;
            report[9] = function;
            report[10..10 + data.len()].copy_from_slice(data);
            report
        };

        if request[0] != 0x51 {
            return Vec::new();
        }

        // Ping
        if request[3] == 0x00 && request[4] == SW_ID && request[1] == 3 {
            return vec![reply(&[])];
        }

        // Direct requests to the dongle
        if request[3] == 0x00 && request[5..7] == [0x00, 0x03] {
            return vec![reply(&[0x03, 0x00, 0x01])];
        }

        if request[3] == 0x00 {
            return vec![reply(&[0x00])];
        }

        if request[3] == 0x03 && request[4] == SW_ID {
            return vec![reply(&[0x00, 0x40])];
        }

        // Bridged: ack, then the MessageEvent
        if request[3] == 0x03 && request[4] == 0x10 | SW_ID {
            let feature = request[8];
            let function = request[9];
            let ack = reply(&[]);
            let data: Vec<u8> = match (feature, function & 0xF0) {
                (0x01, 0x00) => vec![5],
                (0x01, 0x10) => vec![
                    5, 0x00, 0x00, 0, 0, 0x00, 0x01, 0, 0, 0x01, 0x01, 0, 0, 0x00, 0x03, 0, 0,
                    0x06, 0x20, 0, 0,
                ],
                (0x02, 0x00) => {
                    let mut name = vec![15];
                    name.extend_from_slice(b"G522 LIGHTSPEED");
                    name
                }
                (0x04, 0x70) => vec![0x00],
                (0x04, 0x10) => vec![8, 1, 2, 3, 4, 5, 6, 7, 8],
                (0x04, _) => vec![],
                _ => return vec![ack],
            };
            return vec![ack, event(feature, function, &data)];
        }

        Vec::new()
    }

    #[test]
    fn discovers_a_bridged_g522() {
        let link = FakeLink::new(Box::new(g522));
        let written = link.written.clone();
        let mut hidpp = open_centurion(link).expect("transport");

        assert_eq!(
            hidpp.framing,
            Framing::Centurion(Centurion {
                report_id: 0x51,
                address: None,
                bridge: Some(0x03),
                sub_device: 0
            })
        );

        let caps = discover(&mut hidpp, true, true).expect("capabilities");
        assert_eq!(caps.name.as_deref(), Some("G522 LIGHTSPEED"));
        assert_eq!(
            caps.lighting,
            Lighting::Headset {
                index: 4,
                zone_ids: vec![1, 2, 3, 4, 5, 6, 7, 8]
            }
        );

        // Dry run: no host mode switch during detection
        assert!(!written
            .lock()
            .unwrap()
            .iter()
            .any(|report| report[3] == 0x03 && report[8] == 0x04 && report[9] & 0xF0 == 0x80));

        let layout = layout(&caps, 0x0B18);
        let info = DeviceInfo {
            id: "hid:046d:0b18:x".to_string(),
            name: "G522 LIGHTSPEED".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Headset,
            location: String::new(),
            driver: DRIVER_UNIFIED.to_string(),
            zones: layout.zones,
        };
        let mut device = UnifiedDevice::new(info, hidpp, &caps, layout.targets, &POLICY_RELIABLE);
        written.lock().unwrap().clear();

        device
            .set_colors(&[Rgb::new(0, 255, 0); 8])
            .expect("colours");

        let written = written.lock().unwrap();
        let functions: Vec<(u8, u8)> = written.iter().map(|r| (r[8], r[9] & 0xF0)).collect();
        assert_eq!(functions, vec![(0x04, 0x80), (0x04, 0x50), (0x04, 0x60)]);
        assert_eq!(written[1][10..18], [0, 255, 0, 8, 8, 7, 4, 3]);
        assert_eq!(written[2][10..14], [0x01, 0, 0, 0]);
    }

    #[test]
    fn writes_zone_effects_with_a_slot_index() {
        let link = FakeLink::new(Box::new(|request: &[u8]| vec![answer(request, &[])]));
        let written = link.written.clone();
        let hidpp = Hidpp::new(link, Framing::Standard { device_index: 2 });
        let caps = Capabilities {
            name: Some("G502 X PLUS".to_string()),
            device_type: Some(TYPE_MOUSE),
            lighting: Lighting::Zones {
                feature: RgbFeature::RgbEffects,
                index: 0x0A,
                clusters: vec![Cluster {
                    index: 0,
                    location: 1,
                    static_effect: Some(1),
                }],
            },
        };
        let layout = layout(&caps, 0x4099);
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "G502 X PLUS".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Mouse,
            location: String::new(),
            driver: DRIVER_UNIFIED.to_string(),
            zones: layout.zones,
        };
        let mut device = UnifiedDevice::new(info, hidpp, &caps, layout.targets, &POLICY_RELIABLE);

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written[0][..7], [0x11, 0x02, 0x0A, 0x5B, 0x01, 0x03, 0x05]);
        assert_eq!(
            written[1][..10],
            [0x11, 0x02, 0x0A, 0x1B, 0, 1, 1, 2, 3, 0x02]
        );
        // Volatile: persistence byte 0
        assert_eq!(written[1][16], 0);
    }

    fn zones(count: u8, static_effect: Option<u8>) -> Lighting {
        Lighting::Zones {
            feature: RgbFeature::RgbEffects,
            index: 0x0A,
            clusters: (0..count)
                .map(|index| Cluster {
                    index,
                    location: u16::from(index) + 1,
                    static_effect,
                })
                .collect(),
        }
    }

    fn per_key() -> Lighting {
        Lighting::PerKey {
            index: 0x0B,
            keys: vec![4, 5, 30, 7],
            rgb_effects: Some(0x0A),
            profile_management: Some(0x0C),
            onboard_profiles: None,
        }
    }

    /// The reports a [`FakeLink`] recorded.
    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    fn mode_device(lighting: Lighting, driver: &str) -> (UnifiedDevice<FakeLink>, Written) {
        let link = FakeLink::new(Box::new(|request: &[u8]| vec![answer(request, &[])]));
        let written = link.written.clone();
        let hidpp = Hidpp::new(link, Framing::Standard { device_index: 2 });
        let caps = Capabilities {
            name: Some("Test".to_string()),
            device_type: Some(TYPE_MOUSE),
            lighting,
        };
        let layout = layout(&caps, 0x4099);
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "Test".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Mouse,
            location: String::new(),
            driver: driver.to_string(),
            zones: layout.zones,
        };
        let device = UnifiedDevice::new(info, hidpp, &caps, layout.targets, &POLICY_RELIABLE);
        (device, written)
    }

    fn run(
        device: &mut UnifiedDevice<FakeLink>,
        name: &str,
        adjust: impl FnOnce(&mut ModeSettings),
        colors: &[Rgb],
    ) {
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).expect("mode");
        let mut settings = modes[index].defaults.clone();
        adjust(&mut settings);
        device.set_mode(index, &settings, colors).unwrap();
    }

    #[test]
    fn mode_lists_are_consistent() {
        let headset = Lighting::Headset {
            index: 4,
            zone_ids: vec![1, 2],
        };
        let lists = [
            device_modes(&per_key(), false),
            device_modes(&headset, false),
            device_modes(&zones(1, Some(1)), false),
            device_modes(&zones(3, Some(1)), false),
            device_modes(&zones(2, None), false),
            device_modes(&zones(2, Some(0)), true),
            device_modes(&zones(1, None), true),
        ];

        for modes in &lists {
            assert!(crate::mode::check_modes(modes).is_empty(), "{modes:?}");
        }

        let names = |modes: &[ModeInfo]| modes.iter().map(|m| m.name.clone()).collect::<Vec<_>>();
        assert_eq!(names(&lists[0]), ["Direct", "Off"]);
        assert_eq!(names(&lists[1]), ["Off", "Direct"]);
        assert_eq!(names(&lists[2]), ["Direct", "Off", "Static"]);
        assert!(lists[2][2].has_mode_colors());
        assert_eq!(lists[3][2].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(names(&lists[5]), ["Off", "Direct", "Static"]);
        assert_eq!(lists[5][2].brightness_max, 0x64);
        assert_eq!(names(&lists[6]), ["Off"]);
    }

    #[test]
    fn zone_static_and_off_are_volatile() {
        let (mut device, written) = mode_device(zones(1, Some(1)), DRIVER_UNIFIED);
        let color = Rgb::new(9, 8, 7);
        run(
            &mut device,
            "Static",
            |settings| settings.colors = vec![color],
            &[Rgb::WHITE],
        );

        let reports = written.lock().unwrap().clone();
        assert_eq!(reports[0][..7], [0x11, 0x02, 0x0A, 0x5B, 0x01, 0x03, 0x05]);
        assert_eq!(
            reports[1][..10],
            [0x11, 0x02, 0x0A, 0x1B, 0, 1, 9, 8, 7, 0x02]
        );
        assert_eq!(reports[1][16], 0);

        written.lock().unwrap().clear();
        run(&mut device, "Off", |_| {}, &[Rgb::WHITE]);
        let reports = written.lock().unwrap().clone();
        assert_eq!(reports[1][4..10], [0, 1, 0, 0, 0, 0]);

        // Several clusters: per-LED colours
        let (mut device, written) = mode_device(zones(2, Some(1)), DRIVER_UNIFIED);
        run(&mut device, "Static", |_| {}, &[Rgb::WHITE, color]);
        let reports = written.lock().unwrap().clone();
        assert_eq!(reports.len(), 3);
        assert_eq!(reports[2][4..10], [1, 1, 9, 8, 7, 0x02]);
    }

    #[test]
    fn legacy_static_sends_no_ramp_byte() {
        let (mut device, written) = mode_device(zones(2, Some(3)), DRIVER_LIGHTSPEED);
        run(
            &mut device,
            "Static",
            |settings| settings.brightness = 50,
            &[Rgb::new(1, 2, 3), Rgb::WHITE],
        );

        let reports = written.lock().unwrap().clone();
        assert_eq!(reports.len(), 3);
        assert_eq!(reports[1][4..17], [0, 3, 1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(reports[2][4..9], [1, 3, 255, 255, 255]);

        written.lock().unwrap().clear();
        run(&mut device, "Off", |_| {}, &[Rgb::WHITE; 2]);
        let reports = written.lock().unwrap().clone();
        assert_eq!(reports[1][4..9], [0, 0, 0, 0, 0]);
    }

    #[test]
    fn per_key_off_blanks_the_key_range() {
        let (mut device, written) = mode_device(per_key(), DRIVER_UNIFIED);
        run(&mut device, "Off", |_| {}, &[]);

        let reports = written.lock().unwrap().clone();
        let calls: Vec<(u8, u8)> = reports.iter().map(|r| (r[2], r[3] & 0xF0)).collect();
        assert_eq!(
            calls,
            vec![(0x0A, 0x50), (0x0C, 0x60), (0x0B, 0x50), (0x0B, 0x70)]
        );
        assert_eq!(reports[2][4..9], [4, 30, 0, 0, 0]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let cases = [
            (zones(1, Some(1)), DRIVER_UNIFIED),
            (zones(2, Some(1)), DRIVER_UNIFIED),
            (zones(2, Some(3)), DRIVER_LIGHTSPEED),
            (per_key(), DRIVER_UNIFIED),
        ];

        for (lighting, driver) in cases {
            let (mut fresh, written) = mode_device(lighting.clone(), driver);
            let colors: Vec<Rgb> = (0..fresh.targets.len())
                .map(|led| Rgb::new(led as u8 + 1, 0x20, 0x30))
                .collect();
            fresh.set_colors(&colors).unwrap();
            let expected = written.lock().unwrap().clone();

            for mode in device_modes(&lighting, driver == DRIVER_LIGHTSPEED) {
                if mode.name == "Direct" {
                    continue;
                }

                let (mut device, written) = mode_device(lighting.clone(), driver);
                run(&mut device, &mode.name, |_| {}, &colors);
                written.lock().unwrap().clear();
                device.set_colors(&colors).unwrap();
                assert_eq!(*written.lock().unwrap(), expected, "{driver} {}", mode.name);
            }
        }

        // The colour path's switch: the claim, then Static with the colour
        let (mut device, written) = mode_device(zones(2, Some(3)), DRIVER_LIGHTSPEED);
        run(&mut device, "Off", |_| {}, &[Rgb::WHITE; 2]);
        written.lock().unwrap().clear();
        device.set_colors(&[Rgb::new(1, 2, 3), Rgb::WHITE]).unwrap();
        let reports = written.lock().unwrap().clone();
        assert_eq!(reports[0][..7], [0x11, 0x02, 0x0A, 0x5B, 0x01, 0x03, 0x05]);
        assert_eq!(reports[1][4..10], [0, 3, 1, 2, 3, 0x02]);
    }

    /// The bridged G522 of `g522`, detected, with the detection traffic
    /// cleared.
    fn g522_device() -> (UnifiedDevice<FakeLink>, Written) {
        let link = FakeLink::new(Box::new(g522));
        let written = link.written.clone();
        let mut hidpp = open_centurion(link).expect("transport");
        let caps = discover(&mut hidpp, true, true).expect("capabilities");
        let layout = layout(&caps, 0x0B18);
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "G522 LIGHTSPEED".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Headset,
            location: String::new(),
            driver: DRIVER_UNIFIED.to_string(),
            zones: layout.zones,
        };
        let device = UnifiedDevice::new(info, hidpp, &caps, layout.targets, &POLICY_RELIABLE);
        written.lock().unwrap().clear();
        (device, written)
    }

    #[test]
    fn headset_off_sends_a_black_frame() {
        let (mut device, written) = g522_device();
        assert_eq!(device.modes()[0].name, "Off");
        device
            .set_mode(0, &device.modes()[0].defaults.clone(), &[])
            .unwrap();
        let off = written.lock().unwrap().clone();

        // Host mode on, every earcup LED black in one SetRGBZonesSingleValue,
        // transient FrameEnd
        let functions: Vec<(u8, u8)> = off.iter().map(|r| (r[8], r[9] & 0xF0)).collect();
        assert_eq!(functions, vec![(0x04, 0x80), (0x04, 0x50), (0x04, 0x60)]);
        assert_eq!(off[0][10], 0x01);
        assert_eq!(off[1][10..22], [0, 0, 0, 8, 8, 7, 4, 3, 6, 5, 2, 1]);
        assert_eq!(off[2][10..14], [0x01, 0, 0, 0]);

        // Exactly what set_colors sends for black
        let (mut fresh, written) = g522_device();
        fresh.set_colors(&[Rgb::BLACK; 8]).unwrap();
        assert_eq!(off, *written.lock().unwrap());
    }

    #[test]
    fn headset_colors_after_mode_end_the_effect() {
        let colors = [Rgb::new(0, 255, 0); 8];
        let (mut fresh, written) = g522_device();
        fresh.set_colors(&colors).unwrap();
        let expected = written.lock().unwrap().clone();
        assert_eq!(expected[0][8..11], [0x04, 0x8B, 0x01]);

        let (mut device, written) = g522_device();
        run(&mut device, "Off", |_| {}, &[]);
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(*written.lock().unwrap(), expected);
    }

    #[test]
    fn imports_centurion_controllers() {
        let nodes = vec![node(0x0B18, BUS_USB, Some(3), &[(0xFFA0, 1)])];
        let controller = OpenRgbController {
            name: "Logitech G522 LIGHTSPEED".to_string(),
            vendor: "Logitech".to_string(),
            description: "Logitech HID++ 2.0 Device".to_string(),
            version: String::new(),
            serial: String::new(),
            location: "HID: /dev/hidraw3".to_string(),
            device_type: 0,
            active_mode: None,
            modes: Vec::new(),
            zones: Vec::new(),
            colors: vec![Rgb::new(9, 9, 9); 8],
        };

        let config = import_unified(&controller, &nodes).expect("mapped");
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.name, "G522 LIGHTSPEED");
        assert_eq!(config.colors.len(), 8);
    }
}
