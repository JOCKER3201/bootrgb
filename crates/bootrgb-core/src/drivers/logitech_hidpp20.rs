//! Logitech HID++ 2.0 devices with the zone lighting features 0x8070
//! (ColorLedEffects) and 0x8071 (RGBEffects), wired over USB: G502 HERO and
//! the other wired Lightspeed/HERO mice, zone-lit keyboards, speakers.
//!
//! Ported from OpenRGB 1.1 `Controllers/LogitechController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! unified `LogitechHIDPP20Controller` (framing, IRoot feature lookup,
//! `DiscoverRGBEffects`, `ClaimSWControlIfNeeded`, `SetZoneEffect`) and its
//! RGB controller's zone path (one single-LED zone per lighting cluster,
//! "Direct" rides the cluster's Static effect), cross-checked against the
//! older `LogitechProtocolCommon` (`logitech_device`).
//!
//! Matching, as OpenRGB's `DetectLogitechHIDPP20` registrations for USB:
//! Logitech vendor id 0x046D, USB bus, and either usage page 0xFF00 usage 2,
//! any usage on page 0xFF43, or any usage on page 0xFF00 on interface 1
//! (this covers `REGISTER_HID_DETECTOR_IPU(..., 0xC08B, 1, 0xFF00, 2)` for
//! the G502 HERO). hid-logitech-dj virtual nodes (product id 0x40xx) are
//! skipped like in OpenRGB.
//!
//! Detection only sends HID++ requests that read: IRoot.GetFeature
//! (feature 0x0000 function 0) for 0x0001, 0x0005, 0x8071, 0x8070, 0x8080
//! and 0x8081, DeviceNameType (0x0005) GetCount/GetDeviceName/GetType, and
//! the GetInfo functions of the lighting feature. A node that does not
//! answer the IRoot lookup of 0x0001 (receivers, non-HID++ collections) is
//! not a device. Detection is identical in a dry run because none of these
//! requests changes device state.
//!
//! Writing colours (`set_colors`) sends, every time:
//! 1. the software-control claim: 0x8070 `SetSWControl` (function 8)
//!    `[0x01, 0x01]`, exactly what OpenRGB and the official software send;
//!    0x8071 `SetSWControl` (function 5) `[0x01, 0x03, 0x05]`, OpenRGB's
//!    legacy `set8071Effects(5)`;
//! 2. per cluster that has a Static effect (id 0x0001): `SetEffectByIndex`
//!    (0x8070 function 3, 0x8071 function 1) with
//!    `[cluster, effect index, R, G, B, 0x02 (0x00 for black), 0 x6,
//!    persistence 0x00, 0 x3]`.
//!
//! Differences from OpenRGB, all on the safe side:
//! - The persistence byte of `SetEffectByIndex` is always 0 (volatile).
//!   OpenRGB writes 1 on 0x8071 effect modes and on 0x8070 "Save to device".
//! - No onboard-profile host-mode switch (features 0x8100/0x8101), no power
//!   management writes (0x8071 functions 7/8) and no 0x4522 handshake,
//!   which OpenRGB's two-phase 0x8071 claim sends.
//! - Devices with per-key lighting (0x8080 or 0x8081) are skipped; their
//!   per-key layer masks the zone effects.
//! - Software id 0x0B instead of OpenRGB's 0x07, so replies to an OpenRGB
//!   instance running at the same time are never taken for ours.
//! - Long reports (0x11) for every request, like `logitech_device`;
//!   OpenRGB 1.1 tries short reports first for requests of up to 3 bytes.
//! - A HID++ 1.0 error answer (0x8F, sent by receivers) ends a request at
//!   once instead of waiting for the read window.

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo, BUS_USB};
use crate::openrgb::OpenRgbController;

const LOGITECH_VID: u16 = 0x046D;

const REPORT_SHORT: u8 = 0x10;
const REPORT_LONG: u8 = 0x11;
const REPORT_VERY_LONG: u8 = 0x12;
const LONG_REPORT_LEN: usize = 20;
/// Parameter bytes of a long report.
pub const PAYLOAD_LEN: usize = 16;
/// Largest report read back (very long reports are 64 bytes).
const READ_BUFFER_LEN: usize = 64;

/// Device index of a device that is addressed directly (wired, not behind
/// a receiver).
const DEVICE_INDEX: u8 = 0xFF;
/// Our software id, the low nibble of the function byte.
const SW_ID: u8 = 0x0B;

/// Feature index of a HID++ 2.0 error report.
const ERROR_HIDPP20: u8 = 0xFF;
/// Sub id of a HID++ 1.0 error report.
const ERROR_HIDPP10: u8 = 0x8F;
const ERROR_BUSY: u8 = 0x08;

const FEATURE_ROOT_INDEX: u8 = 0x00;
const FEATURE_SET: u16 = 0x0001;
const FEATURE_DEVICE_NAME_TYPE: u16 = 0x0005;
const FEATURE_COLOR_LED_EFFECTS: u16 = 0x8070;
const FEATURE_RGB_EFFECTS: u16 = 0x8071;
const FEATURE_PER_KEY_V1: u16 = 0x8080;
const FEATURE_PER_KEY_V2: u16 = 0x8081;

const FN_ROOT_GET_FEATURE: u8 = 0x00;
const FN_NAME_GET_COUNT: u8 = 0x00;
const FN_NAME_GET_NAME: u8 = 0x10;
const FN_NAME_GET_TYPE: u8 = 0x20;

const FN_8070_GET_INFO: u8 = 0x00;
const FN_8070_ZONE_INFO: u8 = 0x10;
const FN_8070_EFFECT_INFO: u8 = 0x20;
const FN_8070_SET_EFFECT: u8 = 0x30;
const FN_8070_SET_SW_CONTROL: u8 = 0x80;

const FN_8071_GET_INFO: u8 = 0x00;
const FN_8071_SET_EFFECT: u8 = 0x10;
const FN_8071_SW_CONTROL: u8 = 0x50;

/// Effect type id of the Static (fixed colour) effect.
const EFFECT_STATIC: u16 = 0x0001;

/// Sanity limits for the GetInfo answers.
const MAX_CLUSTERS: usize = 32;
const MAX_EFFECTS: usize = 64;
const MAX_NAME_LEN: usize = 64;

/// Non-HID++ or foreign reports skipped while waiting for one answer
/// (OpenRGB `HIDPP20_READ_DRAIN_BUDGET`).
const DRAIN_BUDGET: usize = 64;

/// Logitech device types (feature 0x0005 GetType).
const TYPE_KEYBOARD: u8 = 0;
const TYPE_MOUSE: u8 = 3;
const TYPE_HEADSET: u8 = 8;
const TYPE_SPEAKER: u8 = 14;

/// OpenRGB descriptions of the controllers this driver replaces.
const OPENRGB_DESCRIPTIONS: [&str; 2] = [
    "Logitech HID++ 2.0 Device",
    "Logitech Wireless Lightspeed Device",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LogitechHidpp20)]
}

/// Retry policy of one request (OpenRGB `HIDPP20RetryPolicy`).
struct Policy {
    /// Delay before each attempt; its length is the number of attempts.
    backoff_ms: &'static [u64],
    /// How long one attempt waits for the answer.
    window: Duration,
}

/// OpenRGB `HIDPP20_POLICY_PROBE`: the first "is this HID++ 2.0" lookup.
const POLICY_PROBE: Policy = Policy {
    backoff_ms: &[0, 100],
    window: Duration::from_millis(200),
};

/// OpenRGB `HIDPP20_POLICY_RELIABLE`: everything after the probe.
const POLICY_RELIABLE: Policy = Policy {
    backoff_ms: &[0, 63, 125, 250, 500, 1000, 2000],
    window: Duration::from_millis(300),
};

/// The IRoot probe is repeated this often, with a flush in between
/// (OpenRGB `Probe()`).
const PROBE_ROUNDS: usize = 3;

// ---------------------------------------------------------------------------
// Framing
// ---------------------------------------------------------------------------

/// Builds a long HID++ 2.0 request for a wired device.
pub fn build_request(feature_index: u8, function: u8, params: &[u8]) -> [u8; LONG_REPORT_LEN] {
    let mut report = [0u8; LONG_REPORT_LEN];
    report[0] = REPORT_LONG;
    report[1] = DEVICE_INDEX;
    report[2] = feature_index;
    report[3] = (function & 0xF0) | SW_ID;

    let len = params.len().min(PAYLOAD_LEN);
    report[4..4 + len].copy_from_slice(&params[..len]);
    report
}

/// What a report read from the node means for a pending request.
#[derive(Debug, PartialEq, Eq)]
enum Reply {
    /// The answer, parameter bytes zero-padded to 16.
    Answer([u8; PAYLOAD_LEN]),
    /// A HID++ error for the request (error code).
    Error(u8),
    /// Not a HID++ report, or one for someone else.
    Foreign,
}

fn classify_reply(report: &[u8], feature_index: u8, function: u8) -> Reply {
    if report.len() < 4
        || !matches!(report[0], REPORT_SHORT | REPORT_LONG | REPORT_VERY_LONG)
        || report[1] != DEVICE_INDEX
    {
        return Reply::Foreign;
    }

    let ours = |feature: u8, function_byte: u8| {
        feature == feature_index && function_byte == (function & 0xF0) | SW_ID
    };

    match report[2] {
        // HID++ 2.0 error: [id, index, 0xFF, feature, function|swid, code]
        ERROR_HIDPP20 if report.len() >= 6 => {
            if ours(report[3], report[4]) {
                Reply::Error(report[5])
            } else {
                Reply::Foreign
            }
        }
        // HID++ 1.0 error: [id, index, 0x8F, sub id, address, code]
        ERROR_HIDPP10 if report[0] == REPORT_SHORT && report.len() >= 6 => {
            if ours(report[3], report[4]) {
                Reply::Error(report[5])
            } else {
                Reply::Foreign
            }
        }
        feature if ours(feature, report[3]) => {
            let mut data = [0u8; PAYLOAD_LEN];
            let available = &report[4..];
            let len = available.len().min(PAYLOAD_LEN);
            data[..len].copy_from_slice(&available[..len]);
            Reply::Answer(data)
        }
        _ => Reply::Foreign,
    }
}

/// Why a request failed.
#[derive(Debug)]
enum RequestError {
    /// The device answered with this HID++ error code.
    Hidpp(u8),
    /// No answer within the retry policy.
    Timeout,
    Io(io::Error),
}

impl RequestError {
    fn describe(&self) -> String {
        match self {
            RequestError::Hidpp(code) => format!("HID++ error 0x{code:02x}"),
            RequestError::Timeout => "no answer".to_string(),
            RequestError::Io(err) => err.to_string(),
        }
    }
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

/// HID++ 2.0 request/answer exchange over one node.
struct Hidpp<T: Transport> {
    io: T,
}

impl<T: Transport> Hidpp<T> {
    /// Drops reports queued from earlier traffic.
    fn flush(&mut self) {
        let mut buffer = [0u8; READ_BUFFER_LEN];

        for _ in 0..DRAIN_BUDGET {
            match self.io.read_report(&mut buffer, Duration::ZERO) {
                Ok(n) if n > 0 => continue,
                _ => break,
            }
        }
    }

    /// Sends a request and waits for its answer, retrying per `policy`.
    fn request(
        &mut self,
        feature_index: u8,
        function: u8,
        params: &[u8],
        policy: &Policy,
    ) -> Result<[u8; PAYLOAD_LEN], RequestError> {
        let report = build_request(feature_index, function, params);
        let mut last_error = RequestError::Timeout;

        self.flush();

        for &delay in policy.backoff_ms {
            if delay > 0 {
                thread::sleep(Duration::from_millis(delay));
            }

            if let Err(err) = self.io.write_report(&report) {
                last_error = RequestError::Io(err);
                continue;
            }

            match self.await_reply(feature_index, function, policy.window) {
                Ok(Some(Reply::Answer(data))) => return Ok(data),
                Ok(Some(Reply::Error(ERROR_BUSY))) => last_error = RequestError::Hidpp(ERROR_BUSY),
                Ok(Some(Reply::Error(code))) => return Err(RequestError::Hidpp(code)),
                Ok(_) => last_error = RequestError::Timeout,
                Err(err) => return Err(RequestError::Io(err)),
            }
        }

        Err(last_error)
    }

    /// Reads until the answer or an error for the request arrives, the
    /// window ends or too many foreign reports went by.
    fn await_reply(
        &mut self,
        feature_index: u8,
        function: u8,
        window: Duration,
    ) -> io::Result<Option<Reply>> {
        let deadline = Instant::now() + window;
        let mut buffer = [0u8; READ_BUFFER_LEN];
        let mut drained = 0;

        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());

            if remaining.is_zero() || drained > DRAIN_BUDGET {
                return Ok(None);
            }

            let len = self.io.read_report(&mut buffer, remaining)?;

            if len == 0 {
                return Ok(None);
            }

            match classify_reply(&buffer[..len], feature_index, function) {
                Reply::Foreign => drained += 1,
                reply => return Ok(Some(reply)),
            }
        }
    }

    /// IRoot.GetFeature: the index of `feature`, 0 when absent.
    fn feature_index(&mut self, feature: u16, policy: &Policy) -> Result<u8, RequestError> {
        let data = self.request(
            FEATURE_ROOT_INDEX,
            FN_ROOT_GET_FEATURE,
            &feature.to_be_bytes(),
            policy,
        )?;
        Ok(data[0])
    }
}

// ---------------------------------------------------------------------------
// Discovery
// ---------------------------------------------------------------------------

/// The zone lighting feature a device has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RgbFeature {
    /// 0x8070 ColorLedEffects.
    ColorLedEffects,
    /// 0x8071 RGBEffects.
    RgbEffects,
}

impl RgbFeature {
    fn page(self) -> u16 {
        match self {
            RgbFeature::ColorLedEffects => FEATURE_COLOR_LED_EFFECTS,
            RgbFeature::RgbEffects => FEATURE_RGB_EFFECTS,
        }
    }

    fn set_effect_function(self) -> u8 {
        match self {
            RgbFeature::ColorLedEffects => FN_8070_SET_EFFECT,
            RgbFeature::RgbEffects => FN_8071_SET_EFFECT,
        }
    }

    fn sw_control_function(self) -> u8 {
        match self {
            RgbFeature::ColorLedEffects => FN_8070_SET_SW_CONTROL,
            RgbFeature::RgbEffects => FN_8071_SW_CONTROL,
        }
    }

    /// Parameters of the software-control claim.
    fn sw_control_params(self) -> &'static [u8] {
        match self {
            // [enabled, enabled]: OpenRGB SetSWControl(1, 1) and legacy
            // setDirectMode(true)
            RgbFeature::ColorLedEffects => &[0x01, 0x01],
            // [set, mode 3 = host controls RGB and power, flags 5]: OpenRGB
            // legacy set8071Effects(5)
            RgbFeature::RgbEffects => &[0x01, 0x03, 0x05],
        }
    }

    /// GetInfo request for the cluster count.
    fn count_request(self) -> (u8, &'static [u8]) {
        match self {
            RgbFeature::ColorLedEffects => (FN_8070_GET_INFO, &[]),
            RgbFeature::RgbEffects => (FN_8071_GET_INFO, &[0xFF, 0xFF, 0x00]),
        }
    }

    fn parse_cluster_count(self, data: &[u8; PAYLOAD_LEN]) -> usize {
        match self {
            RgbFeature::ColorLedEffects => usize::from(data[0]),
            RgbFeature::RgbEffects => usize::from(data[2]),
        }
    }

    /// GetInfo request for one cluster.
    fn cluster_request(self, cluster: u8) -> (u8, [u8; 2]) {
        match self {
            RgbFeature::ColorLedEffects => (FN_8070_ZONE_INFO, [cluster, 0x00]),
            RgbFeature::RgbEffects => (FN_8071_GET_INFO, [cluster, 0xFF]),
        }
    }

    /// `(location, effect count)` from a cluster GetInfo answer.
    fn parse_cluster_info(self, data: &[u8; PAYLOAD_LEN]) -> (u16, usize) {
        match self {
            RgbFeature::ColorLedEffects => {
                (u16::from_be_bytes([data[1], data[2]]), usize::from(data[3]))
            }
            RgbFeature::RgbEffects => {
                (u16::from_be_bytes([data[2], data[3]]), usize::from(data[4]))
            }
        }
    }

    fn effect_info_function(self) -> u8 {
        match self {
            RgbFeature::ColorLedEffects => FN_8070_EFFECT_INFO,
            RgbFeature::RgbEffects => FN_8071_GET_INFO,
        }
    }
}

/// Effect type id from an effect GetInfo answer (same layout on both
/// features: echo, id, capabilities, default period).
fn parse_effect_id(data: &[u8; PAYLOAD_LEN]) -> u16 {
    u16::from_be_bytes([data[2], data[3]])
}

/// Parameters of `SetEffectByIndex` for the Static effect, volatile.
pub fn static_effect_params(cluster: u8, effect_index: u8, color: Rgb) -> [u8; PAYLOAD_LEN] {
    let mut params = [0u8; PAYLOAD_LEN];
    params[0] = cluster;
    params[1] = effect_index;
    params[2] = color.r;
    params[3] = color.g;
    params[4] = color.b;

    // "Fixed colour" marker; all black stays 0x00 like in OpenRGB
    if color != Rgb::BLACK {
        params[5] = 0x02;
    }

    // params[12]: persistence bits 1-0, power bits 3-2; 0 = volatile
    params
}

/// One lighting cluster (a zone with one colour).
#[derive(Clone, Debug, PartialEq, Eq)]
struct Cluster {
    index: u8,
    location: u16,
    /// Effect type ids by effect index.
    effects: Vec<u16>,
}

impl Cluster {
    fn static_effect(&self) -> Option<u8> {
        self.effects
            .iter()
            .position(|&id| id == EFFECT_STATIC)
            .and_then(|index| u8::try_from(index).ok())
    }
}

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

/// Zone names of OpenRGB `speaker_zone_location_name`.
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
        Some(TYPE_MOUSE) | None => DeviceKind::Mouse,
        Some(TYPE_HEADSET) => DeviceKind::Headset,
        Some(_) => DeviceKind::Other,
    }
}

/// OpenRGB `NameLooksReal`, simplified: printable ASCII, at least 3
/// characters.
fn name_looks_real(name: &str) -> bool {
    name.len() >= 3 && name.bytes().all(|b| (0x20..0x7F).contains(&b))
}

/// What a node turned out to be.
#[derive(Debug)]
enum Probe {
    /// No HID++ 2.0 answer: a receiver or not a HID++ collection.
    NotHidpp20,
    NoZoneLighting,
    PerKey(String),
    Lighting(Capabilities),
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Capabilities {
    name: Option<String>,
    device_type: Option<u8>,
    feature: RgbFeature,
    feature_index: u8,
    clusters: Vec<Cluster>,
}

impl<T: Transport> Hidpp<T> {
    /// OpenRGB `Probe()` reduced to what zone lighting needs; reads only.
    fn probe(&mut self) -> Result<Probe, String> {
        let mut feature_set = 0;

        for round in 0..PROBE_ROUNDS {
            if round > 0 {
                self.flush();
            }

            match self.feature_index(FEATURE_SET, &POLICY_PROBE) {
                Ok(index) if index != 0 => {
                    feature_set = index;
                    break;
                }
                Ok(_) => break,
                Err(RequestError::Hidpp(_)) => break,
                Err(RequestError::Io(err)) => return Err(err.to_string()),
                Err(RequestError::Timeout) => {}
            }
        }

        if feature_set == 0 {
            return Ok(Probe::NotHidpp20);
        }

        let lookup = |hidpp: &mut Self, feature: u16| {
            hidpp
                .feature_index(feature, &POLICY_RELIABLE)
                .map_err(|err| format!("looking up feature 0x{feature:04x}: {}", err.describe()))
        };

        let (feature, feature_index) = match lookup(self, FEATURE_RGB_EFFECTS)? {
            0 => match lookup(self, FEATURE_COLOR_LED_EFFECTS)? {
                0 => return Ok(Probe::NoZoneLighting),
                index => (RgbFeature::ColorLedEffects, index),
            },
            index => (RgbFeature::RgbEffects, index),
        };

        let name_index = lookup(self, FEATURE_DEVICE_NAME_TYPE)?;
        let (name, device_type) = if name_index != 0 {
            (self.read_name(name_index), self.read_type(name_index))
        } else {
            (None, None)
        };

        for per_key in [FEATURE_PER_KEY_V1, FEATURE_PER_KEY_V2] {
            if lookup(self, per_key)? != 0 {
                return Ok(Probe::PerKey(format!(
                    "{} has per-key lighting (feature 0x{per_key:04x}), which is not supported",
                    name.as_deref().unwrap_or("device")
                )));
            }
        }

        let clusters = self.read_clusters(feature, feature_index)?;

        Ok(Probe::Lighting(Capabilities {
            name,
            device_type,
            feature,
            feature_index,
            clusters,
        }))
    }

    /// DeviceNameType GetCount + GetDeviceName in 16-byte chunks.
    fn read_name(&mut self, index: u8) -> Option<String> {
        let count = self
            .request(index, FN_NAME_GET_COUNT, &[], &POLICY_RELIABLE)
            .ok()?;
        let length = usize::from(count[0]);

        if length == 0 || length > MAX_NAME_LEN {
            return None;
        }

        let mut bytes = Vec::with_capacity(length);

        while bytes.len() < length {
            let offset = u8::try_from(bytes.len()).ok()?;
            let chunk = self
                .request(index, FN_NAME_GET_NAME, &[offset], &POLICY_RELIABLE)
                .ok()?;
            let take = (length - bytes.len()).min(PAYLOAD_LEN);
            bytes.extend_from_slice(&chunk[..take]);
        }

        while bytes.last() == Some(&0) {
            bytes.pop();
        }

        String::from_utf8(bytes)
            .ok()
            .filter(|name| name_looks_real(name))
    }

    fn read_type(&mut self, index: u8) -> Option<u8> {
        self.request(index, FN_NAME_GET_TYPE, &[], &POLICY_RELIABLE)
            .ok()
            .map(|data| data[0])
    }

    /// GetInfo for the cluster count, every cluster and every effect.
    fn read_clusters(&mut self, feature: RgbFeature, index: u8) -> Result<Vec<Cluster>, String> {
        let (function, params) = feature.count_request();
        let info = self
            .request(index, function, params, &POLICY_RELIABLE)
            .map_err(|err| format!("reading the lighting info: {}", err.describe()))?;
        let count = feature.parse_cluster_count(&info);

        if count > MAX_CLUSTERS {
            return Err(format!("implausible cluster count {count}"));
        }

        let mut clusters = Vec::with_capacity(count);

        for cluster_index in 0..count {
            let cluster_index = cluster_index as u8;
            let (function, params) = feature.cluster_request(cluster_index);

            // OpenRGB skips clusters that do not answer
            let Ok(data) = self.request(index, function, &params, &POLICY_RELIABLE) else {
                continue;
            };

            let (location, effect_count) = feature.parse_cluster_info(&data);

            if effect_count > MAX_EFFECTS {
                return Err(format!(
                    "implausible effect count {effect_count} in cluster {cluster_index}"
                ));
            }

            let mut effects = Vec::with_capacity(effect_count);

            for effect_index in 0..effect_count {
                let params = [cluster_index, effect_index as u8, 0x00, 0x00];

                // An unanswered effect keeps its slot with id 0 so the
                // indices stay right
                let id = self
                    .request(
                        index,
                        feature.effect_info_function(),
                        &params,
                        &POLICY_RELIABLE,
                    )
                    .map(|data| parse_effect_id(&data))
                    .unwrap_or(0);
                effects.push(id);
            }

            clusters.push(Cluster {
                index: cluster_index,
                location,
                effects,
            });
        }

        Ok(clusters)
    }
}

// ---------------------------------------------------------------------------
// Driver and device
// ---------------------------------------------------------------------------

/// OpenRGB's USB registrations of `DetectLogitechHIDPP20` (and of
/// `DetectLogitechWired` for the wired mice, which they include).
fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.vendor_id == LOGITECH_VID
        && info.bus_type == BUS_USB
        && info.product_id & 0xFF00 != 0x4000
        && (info.has_usage(0xFF00, 0x0002)
            || info.has_usage_page(0xFF43)
            || (info.interface_number == Some(1) && info.has_usage_page(0xFF00)))
}

fn build_info(node: &HidDeviceInfo, caps: &Capabilities) -> DeviceInfo {
    let name = caps
        .name
        .clone()
        .or_else(|| Some(node.product.clone()).filter(|name| name_looks_real(name)))
        .unwrap_or_else(|| format!("Logitech device {:04x}", node.product_id));
    let name = name
        .strip_prefix("Logitech ")
        .map(str::to_string)
        .unwrap_or(name);

    let speaker = caps.device_type == Some(TYPE_SPEAKER);
    let zones = caps
        .clusters
        .iter()
        .map(|cluster| {
            let zone_name = if speaker {
                speaker_zone_location_name(cluster.location)
            } else {
                zone_location_name(cluster.location)
            };
            ZoneInfo::fixed(zone_name, 1)
        })
        .collect();

    DeviceInfo {
        id: node.stable_id(),
        name,
        vendor: "Logitech".to_string(),
        kind: device_kind(caps.device_type),
        location: format!(
            "{}, HID++ 2.0 feature 0x{:04x}",
            node.location(),
            caps.feature.page()
        ),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

const DRIVER_NAME: &str = "logitech_hidpp20";

struct LogitechHidpp20;

impl Driver for LogitechHidpp20 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in nodes {
            let id = node.stable_id();

            // One device can show its HID++ collection on several nodes
            if found_ids.contains(&id) {
                continue;
            }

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
            let mut hidpp = Hidpp { io };

            match hidpp.probe() {
                Ok(Probe::Lighting(caps)) => {
                    if caps.clusters.is_empty() {
                        ctx.log(format!("{path}: no lighting clusters answered"));
                        continue;
                    }

                    let info = build_info(&node, &caps);
                    ctx.log(format!(
                        "{path}: {} with {} cluster(s) on feature 0x{:04x}",
                        info.name,
                        caps.clusters.len(),
                        caps.feature.page()
                    ));
                    found_ids.insert(id);
                    devices.push(Box::new(LogitechDevice::new(info, hidpp, &caps)));
                }
                Ok(Probe::PerKey(message)) => ctx.log(format!("{path}: {message}")),
                Ok(Probe::NoZoneLighting) => {
                    ctx.log(format!("{path}: HID++ 2.0 device without zone lighting"))
                }
                Ok(Probe::NotHidpp20) => {}
                Err(message) => ctx.log(format!("{path}: {message}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB HID++ 2.0 (or legacy Lightspeed) controller to the id
/// of the node its location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Logitech"
        || !OPENRGB_DESCRIPTIONS.contains(&controller.description.as_str())
    {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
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

/// What to write for one zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ZoneTarget {
    cluster: u8,
    /// Index of the Static effect; `None` when the cluster has none (the
    /// zone is shown but cannot be set, like in OpenRGB).
    static_effect: Option<u8>,
}

struct LogitechDevice<T: Transport> {
    info: DeviceInfo,
    hidpp: Hidpp<T>,
    feature: RgbFeature,
    feature_index: u8,
    zones: Vec<ZoneTarget>,
}

impl<T: Transport> LogitechDevice<T> {
    fn new(info: DeviceInfo, hidpp: Hidpp<T>, caps: &Capabilities) -> LogitechDevice<T> {
        LogitechDevice {
            info,
            hidpp,
            feature: caps.feature,
            feature_index: caps.feature_index,
            zones: caps
                .clusters
                .iter()
                .map(|cluster| ZoneTarget {
                    cluster: cluster.index,
                    static_effect: cluster.static_effect(),
                })
                .collect(),
        }
    }

    fn send(&mut self, function: u8, params: &[u8], what: &str) -> Result<(), Error> {
        self.hidpp
            .request(self.feature_index, function, params, &POLICY_RELIABLE)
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

impl<T: Transport> Device for LogitechDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.zones.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.zones.len(),
                colors.len()
            )));
        }

        // Claimed every time: another program may have released control
        self.send(
            self.feature.sw_control_function(),
            self.feature.sw_control_params(),
            "claiming software control",
        )?;

        let mut first_error = None;

        for (zone, &color) in self.zones.clone().iter().zip(colors) {
            let Some(effect) = zone.static_effect else {
                continue;
            };

            let params = static_effect_params(zone.cluster, effect, color);
            let what = format!("setting cluster {}", zone.cluster);

            if let Err(err) = self.send(self.feature.set_effect_function(), &params, &what) {
                first_error.get_or_insert(err);
            }
        }

        first_error.map_or(Ok(()), Err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    /// A scripted HID++ 2.0 device: answers requests from a handler and
    /// records every report written.
    struct FakeNode {
        handler: fn(&[u8]) -> Option<Vec<u8>>,
        written: Written,
        queue: VecDeque<Vec<u8>>,
    }

    impl Transport for FakeNode {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());

            // An unrelated input report first, as a mouse would send
            self.queue.push_back(vec![0x01, 0x00, 0x00]);

            if let Some(reply) = (self.handler)(report) {
                self.queue.push_back(reply);
            }

            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.queue.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }
    }

    fn answer(request: &[u8], data: &[u8]) -> Vec<u8> {
        let mut reply = request[..4].to_vec();
        reply.extend_from_slice(data);
        reply.resize(LONG_REPORT_LEN, 0);
        reply
    }

    fn error(request: &[u8], code: u8) -> Vec<u8> {
        let mut reply = vec![
            REPORT_LONG,
            DEVICE_INDEX,
            0xFF,
            request[2],
            request[3],
            code,
        ];
        reply.resize(LONG_REPORT_LEN, 0);
        reply
    }

    /// A G502 HERO as OpenRGB's logs describe it: 0x8070 at index 0x0B,
    /// clusters Primary and Logo, Static as effect 1.
    fn g502(request: &[u8]) -> Option<Vec<u8>> {
        let (feature, function, params) = (request[2], request[3] & 0xF0, &request[4..]);

        Some(match (feature, function) {
            (0x00, 0x00) => {
                let index = match u16::from_be_bytes([params[0], params[1]]) {
                    FEATURE_SET => 0x01,
                    FEATURE_DEVICE_NAME_TYPE => 0x03,
                    FEATURE_COLOR_LED_EFFECTS => 0x0B,
                    _ => 0x00,
                };
                answer(request, &[index, 0x00, 0x01])
            }
            (0x03, 0x00) => answer(request, &[22]),
            (0x03, 0x10) => {
                let name = b"G502 HERO Gaming Mouse";
                let offset = usize::from(params[0]);
                answer(request, &name[offset..(offset + 16).min(name.len())])
            }
            (0x03, 0x20) => answer(request, &[TYPE_MOUSE]),
            (0x0B, 0x00) => answer(request, &[2]),
            (0x0B, 0x10) => answer(request, &[params[0], 0x00, params[0] + 1, 3]),
            (0x0B, 0x20) => {
                let id = [0x0000, EFFECT_STATIC, 0x0003][usize::from(params[1])];
                let [hi, lo] = u16::to_be_bytes(id);
                answer(request, &[params[0], params[1], hi, lo, 0x00, 0x00])
            }
            (0x0B, 0x30) | (0x0B, 0x80) => answer(request, &[]),
            _ => error(request, 0x02),
        })
    }

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    fn fake(handler: fn(&[u8]) -> Option<Vec<u8>>) -> (Hidpp<FakeNode>, Written) {
        let written = Arc::new(Mutex::new(Vec::new()));
        let node = FakeNode {
            handler,
            written: Arc::clone(&written),
            queue: VecDeque::new(),
        };
        (Hidpp { io: node }, written)
    }

    fn g502_node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x046D,
            product_id: 0xC08B,
            interface_number: Some(1),
            serial: "A1B2C3D4E5F6".to_string(),
            name: "Logitech G502 HERO Gaming Mouse".to_string(),
            manufacturer: "Logitech".to_string(),
            product: "G502 HERO Gaming Mouse".to_string(),
            physical_path: "usb-0000:73:00.4-2.1.2/input1".to_string(),
            usages: vec![
                hid::HidUsage {
                    page: 0xFF00,
                    usage: 1,
                },
                hid::HidUsage {
                    page: 0xFF00,
                    usage: 2,
                },
            ],
        }
    }

    #[test]
    fn frames_requests_and_classifies_replies() {
        let request = build_request(0x0B, 0x30, &[1, 2, 3]);
        assert_eq!(&request[..8], &[0x11, 0xFF, 0x0B, 0x3B, 1, 2, 3, 0]);
        assert_eq!(request.len(), 20);

        let mut reply = request.to_vec();
        reply[4] = 9;
        assert!(matches!(
            classify_reply(&reply, 0x0B, 0x30),
            Reply::Answer(data) if data[0] == 9
        ));
        // Another program's software id
        reply[3] = 0x37;
        assert_eq!(classify_reply(&reply, 0x0B, 0x30), Reply::Foreign);
        assert_eq!(
            classify_reply(&[0x11, 0x01, 0x0B, 0x3B], 0x0B, 0x30),
            Reply::Foreign
        );
        assert_eq!(
            classify_reply(&error(&request, 0x05), 0x0B, 0x30),
            Reply::Error(0x05)
        );
        assert_eq!(
            classify_reply(&[0x10, 0xFF, 0x8F, 0x00, 0x0B, 0x01, 0x00], 0x00, 0x00),
            Reply::Error(0x01)
        );
        assert_eq!(classify_reply(&[0x02, 0, 0, 0], 0x0B, 0x30), Reply::Foreign);
    }

    #[test]
    fn builds_static_effect_parameters() {
        let params = static_effect_params(1, 2, Rgb::new(0x12, 0x34, 0x56));
        assert_eq!(
            params,
            [1, 2, 0x12, 0x34, 0x56, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(static_effect_params(0, 1, Rgb::BLACK)[5], 0x00);
        assert_eq!(
            RgbFeature::ColorLedEffects.sw_control_params(),
            &[0x01, 0x01]
        );
        assert_eq!(
            RgbFeature::RgbEffects.sw_control_params(),
            &[0x01, 0x03, 0x05]
        );
    }

    #[test]
    fn parses_info_answers() {
        let mut data = [0u8; PAYLOAD_LEN];
        data[..5].copy_from_slice(&[2, 0x00, 0x05, 4, 9]);
        assert_eq!(RgbFeature::ColorLedEffects.parse_cluster_count(&data), 2);
        assert_eq!(RgbFeature::RgbEffects.parse_cluster_count(&data), 5);
        assert_eq!(
            RgbFeature::ColorLedEffects.parse_cluster_info(&data),
            (0x0005, 4)
        );
        assert_eq!(
            RgbFeature::RgbEffects.parse_cluster_info(&data),
            (0x0504, 9)
        );
        assert_eq!(parse_effect_id(&data), 0x0504);

        assert_eq!(zone_location_name(1), "Primary");
        assert_eq!(zone_location_name(2), "Logo");
        assert_eq!(zone_location_name(7), "Primary 2");
        assert_eq!(zone_location_name(0x20), "Zone 0x0020");
        assert_eq!(speaker_zone_location_name(4), "Right Rear");
        assert_eq!(speaker_zone_location_name(5), "Combined");
    }

    #[test]
    fn matches_like_openrgb() {
        let mut node = g502_node();
        assert!(is_candidate(&node));

        node.interface_number = Some(0);
        assert!(is_candidate(&node));

        node.usages.retain(|usage| usage.usage == 1);
        assert!(!is_candidate(&node));

        node.interface_number = Some(1);
        assert!(is_candidate(&node));

        node.product_id = 0x407F;
        assert!(!is_candidate(&node));

        let mut g522 = g502_node();
        g522.product_id = 0x0B18;
        g522.interface_number = Some(3);
        g522.usages = vec![hid::HidUsage {
            page: 0xFFA0,
            usage: 1,
        }];
        assert!(!is_candidate(&g522));
    }

    #[test]
    fn probes_a_g502_with_reads_only() {
        let (mut hidpp, written) = fake(g502);
        let Probe::Lighting(caps) = hidpp.probe().unwrap() else {
            panic!("not detected");
        };

        assert_eq!(caps.name.as_deref(), Some("G502 HERO Gaming Mouse"));
        assert_eq!(caps.device_type, Some(TYPE_MOUSE));
        assert_eq!(caps.feature, RgbFeature::ColorLedEffects);
        assert_eq!(caps.feature_index, 0x0B);
        assert_eq!(caps.clusters.len(), 2);
        assert_eq!(caps.clusters[1].location, 2);
        assert_eq!(caps.clusters[1].static_effect(), Some(1));

        // Only IRoot, DeviceNameType and 0x8070 GetInfo functions 0-2
        for report in written.lock().unwrap().iter() {
            let function = report[3] & 0xF0;
            match report[2] {
                0x00 | 0x03 => assert!(function <= 0x20),
                0x0B => assert!(function <= FN_8070_EFFECT_INFO),
                other => panic!("unexpected feature index {other:#x}"),
            }
        }

        let info = build_info(&g502_node(), &caps);
        assert_eq!(info.id, "hid:046d:c08b:A1B2C3D4E5F6");
        assert_eq!(info.name, "G502 HERO Gaming Mouse");
        assert_eq!(info.kind, DeviceKind::Mouse);
        assert_eq!(info.led_count(), 2);
        assert_eq!(info.zones[0].name, "Primary");
        assert_eq!(info.zones[1].name, "Logo");
    }

    #[test]
    fn writes_claim_then_static_effects() {
        let (mut hidpp, written) = fake(g502);
        let Probe::Lighting(caps) = hidpp.probe().unwrap() else {
            panic!("not detected");
        };
        let info = build_info(&g502_node(), &caps);
        let mut device = LogitechDevice::new(info, hidpp, &caps);

        written.lock().unwrap().clear();
        device
            .set_colors(&[Rgb::new(0xFF, 0x00, 0x00), Rgb::new(0x00, 0x00, 0xFF)])
            .unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 3);
        assert_eq!(&written[0][..6], &[0x11, 0xFF, 0x0B, 0x8B, 0x01, 0x01]);
        assert_eq!(
            &written[1][..10],
            &[0x11, 0xFF, 0x0B, 0x3B, 0, 1, 0xFF, 0x00, 0x00, 0x02]
        );
        assert_eq!(
            &written[2][..10],
            &[0x11, 0xFF, 0x0B, 0x3B, 1, 1, 0x00, 0x00, 0xFF, 0x02]
        );
        // Persistence byte stays volatile
        assert!(written.iter().all(|report| report[16] == 0));

        assert!(device.set_colors(&[Rgb::BLACK]).is_err());
    }

    #[test]
    fn rejects_receivers_and_per_key_devices() {
        // A receiver answers HID++ 2.0 requests with a HID++ 1.0 error
        fn receiver(request: &[u8]) -> Option<Vec<u8>> {
            Some(vec![0x10, 0xFF, 0x8F, request[2], request[3], 0x01, 0x00])
        }
        let (mut hidpp, written) = fake(receiver);
        assert!(matches!(hidpp.probe(), Ok(Probe::NotHidpp20)));
        assert_eq!(written.lock().unwrap().len(), 1);

        // Silence
        fn silent(_: &[u8]) -> Option<Vec<u8>> {
            None
        }
        let (mut hidpp, _) = fake(silent);
        assert!(matches!(hidpp.probe(), Ok(Probe::NotHidpp20)));

        fn keyboard(request: &[u8]) -> Option<Vec<u8>> {
            if request[2] == 0x00 && request[4..6] == FEATURE_PER_KEY_V2.to_be_bytes() {
                return Some(answer(request, &[0x0D]));
            }
            g502(request)
        }
        let (mut hidpp, _) = fake(keyboard);
        assert!(matches!(hidpp.probe(), Ok(Probe::PerKey(_))));
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "G502 HERO Gaming Mouse", "vendor": "Logitech",
            "description": "Logitech HID++ 2.0 Device", "location": "HID: /dev/hidraw7",
            "active_mode": 0, "modes": [{"name": "Direct"}, {"name": "Off"}],
            "zones": [{"name": "Primary", "leds_count": 1}, {"name": "Logo", "leds_count": 1}],
            "colors": [255, 16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [g502_node()];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:046d:c08b:A1B2C3D4E5F6");
        assert_eq!(config.name, "G502 HERO Gaming Mouse");
        assert_eq!(
            config.colors,
            vec![Rgb::new(0xFF, 0, 0), Rgb::new(0, 0, 0xFF)]
        );

        assert!(import_with(&controllers[0], &[]).is_none());

        let mut other = controllers[0].clone();
        other.description = "ENE SMBus Device".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }
}
