// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The Uni Hubs with a HID protocol (report id 0xE0): SL (0cf2:a100,
//! `LianLiUniHubSLController`), AL with firmware v1.7 (0cf2:a101,
//! `LianLiUniHubALController`), SL V2 / AL V2 / SL V2 v0.5 (0cf2:a103,
//! a104, a105, `LianLiUniHubSLV2Controller`) and SL Infinity (0cf2:a102,
//! `LianLiUniHubSLInfinityController`). All colours are in R, B, G order.

use super::uni_hub_usb::{detect_al10, limit_white, UNI_HUB_AL_NAME, UNI_HUB_AL_PID};
use super::{
    channel_zones, import_hid, is_hub_interface, open_hid, resize, scale, write_reports,
    zone_colors, ENE_VID, PACKET_PAUSE, VENDOR,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const REPORT_ID: u8 = 0xE0;

const SL_PID: u16 = 0xA100;
const SL_INFINITY_PID: u16 = 0xA102;
const SL_NAME: &str = "Lian Li Uni Hub - SL";
const SL_INFINITY_NAME: &str = "Lian Li Uni Hub - SL Infinity";
/// The SL V2 registrations: product id and OpenRGB detector name.
const SL_V2_MODELS: [(u16, &str); 3] = [
    (0xA103, "Lian Li Uni Hub - SL V2"),
    (0xA104, "Lian Li Uni Hub - AL V2"),
    (0xA105, "Lian Li Uni Hub - SL V2 v0.5"),
];

/// Static colour effect, slowest speed, left-to-right, full brightness:
/// what every `SetChannelLEDs()` commits.
const EFFECT_STATIC: u8 = 0x01;
const SPEED_000: u8 = 0x02;
const DIRECTION_LTR: u8 = 0x00;
const BRIGHTNESS_100: u8 = 0x00;

/// The text after the last `-` of the product string (the whole string
/// without one), like OpenRGB's `substr(find_last_of('-') + 1)`.
fn product_suffix(product: &str) -> &str {
    product.rsplit('-').next().unwrap_or(product)
}

/// OpenRGB `LianLiUniHubSLController::ReadVersion()`: `LianLi-UNI FAN-SL-v1.8`
/// -> `v1.8`, trailing spaces removed.
fn sl_version(product: &str) -> &str {
    product_suffix(product).trim_end_matches(' ')
}

/// OpenRGB `GetFirmwareVersionString()` of the AL and SL V2 controllers:
/// four characters after the last `-`.
fn firmware_version(product: &str) -> String {
    product_suffix(product).chars().take(4).collect()
}

// ----------------------------------------------------------------------
// Uni Hub SL (firmware v1.8)
// ----------------------------------------------------------------------

const SL_CHANNELS: usize = 4;
const SL_MAX_FANS: usize = 4;
const SL_LEDS_PER_FAN: usize = 16;
/// `UNIHUB_SL_LED_SPEED_000`: OpenRGB's "Static" mode keeps speed 0.
const SL_SPEED_000: u8 = 0x02;
/// `ConvertBrightness(4)`, the default brightness.
const SL_BRIGHTNESS_100: u8 = 0x00;

fn short_report(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; 11];
    report[0] = REPORT_ID;
    report[1] = command;
    report[2..2 + payload.len()].copy_from_slice(payload);
    report
}

/// OpenRGB `LianLiUniHubSLController::UpdateMode()` with the "Static" mode:
/// each zone LED is one fan whose colour fills its 16 LEDs.
pub(super) fn sl_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    // Activate every channel with its fan count.
    for channel in 0..SL_CHANNELS {
        let fans = channels.get(channel).map_or(0, Vec::len).min(SL_MAX_FANS);
        reports.push(short_report(
            0x10,
            &[0x32, 0x10 * channel as u8 + fans as u8],
        ));
    }

    // Merge mode off.
    reports.push(short_report(0x10, &[0x34]));

    for channel in 0..SL_CHANNELS {
        let mut colors = vec![0u8; SL_MAX_FANS * SL_LEDS_PER_FAN * 3];

        if let Some(fans) = channels.get(channel) {
            for (fan, color) in fans.iter().take(SL_MAX_FANS).enumerate() {
                let start = fan * SL_LEDS_PER_FAN * 3;
                for led in colors[start..start + SL_LEDS_PER_FAN * 3]
                    .as_chunks_mut::<3>()
                    .0
                {
                    *led = [color.r, color.b, color.g];
                }
            }
        }

        let mut report = vec![REPORT_ID, 0x30 + channel as u8];
        report.extend_from_slice(&colors);
        reports.push(report);
        reports.push(short_report(
            0x10 + channel as u8,
            &[
                EFFECT_STATIC,
                SL_SPEED_000,
                DIRECTION_LTR,
                SL_BRIGHTNESS_100,
            ],
        ));
    }

    reports
}

// ----------------------------------------------------------------------
// Uni Hub AL (firmware v1.7)
// ----------------------------------------------------------------------

const AL_CHANNELS: usize = 4;
const AL_MAX_LEDS: usize = 80;
const AL_LEDS_PER_FAN: usize = 20;
const AL_FAN_LEDS: usize = 8;
const AL_EDGE_LEDS: usize = 12;
/// OpenRGB "Custom" mode: brightness 37 of 50.
const AL_CUSTOM_BRIGHTNESS: f32 = 37.0 / 50.0;

/// OpenRGB `LianLiUniHubALController::SetChannelLEDs()` for one channel in
/// use: fan ring (8 LEDs per fan) and edge (12 LEDs per fan) separately.
fn al_channel_reports(channel: usize, leds: &[Rgb]) -> Vec<Vec<u8>> {
    let leds = &leds[..leds.len().min(AL_MAX_LEDS)];
    if leds.is_empty() {
        return Vec::new();
    }

    let fans = (leds.len() - 1) / AL_LEDS_PER_FAN + 1;
    let mut fan_data = [0u8; 4 * AL_FAN_LEDS * 3];
    let mut edge_data = [0u8; 4 * AL_EDGE_LEDS * 3];

    for (index, &color) in leds.iter().enumerate() {
        let fan = index / AL_LEDS_PER_FAN;
        let position = index % AL_LEDS_PER_FAN;
        let color = limit_white(color);
        let bytes = [
            scale(color.r, AL_CUSTOM_BRIGHTNESS),
            scale(color.b, AL_CUSTOM_BRIGHTNESS),
            scale(color.g, AL_CUSTOM_BRIGHTNESS),
        ];

        if position < AL_FAN_LEDS {
            let offset = (position + fan * AL_FAN_LEDS) * 3;
            fan_data[offset..offset + 3].copy_from_slice(&bytes);
        } else {
            let offset = (position - AL_FAN_LEDS + fan * AL_EDGE_LEDS) * 3;
            edge_data[offset..offset + 3].copy_from_slice(&bytes);
        }
    }

    let start = |reports: &mut Vec<Vec<u8>>| {
        let mut report = vec![0u8; 65];
        report[..5].copy_from_slice(&[REPORT_ID, 0x10, 0x40, channel as u8 + 1, fans as u8]);
        reports.push(report);
    };
    let colors = |reports: &mut Vec<Vec<u8>>, part: u8, data: &[u8]| {
        let mut report = vec![0u8; 146];
        report[0] = REPORT_ID;
        report[1] = 0x30 + part + channel as u8 * 2;
        report[2..2 + data.len()].copy_from_slice(data);
        reports.push(report);
    };
    let commit = |reports: &mut Vec<Vec<u8>>, part: u8| {
        let mut report = vec![0u8; 65];
        report[..6].copy_from_slice(&[
            REPORT_ID,
            0x10 + part + channel as u8 * 2,
            EFFECT_STATIC,
            SPEED_000,
            DIRECTION_LTR,
            BRIGHTNESS_100,
        ]);
        reports.push(report);
    };

    let mut reports = Vec::new();
    start(&mut reports);
    colors(&mut reports, 0, &fan_data[..fans * AL_FAN_LEDS * 3]);
    commit(&mut reports, 0);
    start(&mut reports);
    colors(&mut reports, 1, &edge_data[..fans * AL_EDGE_LEDS * 3]);
    commit(&mut reports, 1);
    reports
}

pub(super) fn al_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    channels
        .iter()
        .take(AL_CHANNELS)
        .enumerate()
        .flat_map(|(channel, leds)| al_channel_reports(channel, leds))
        .collect()
}

// ----------------------------------------------------------------------
// Uni Hub SL V2 and SL Infinity
// ----------------------------------------------------------------------

const V2_LEDS_PER_FAN: usize = 16;
const V2_MAX_LEDS: usize = 16 * 6;
const SL_V2_CHANNELS: usize = 4;
const SL_INFINITY_CHANNELS: usize = 8;
/// OpenRGB "Custom" mode brightness: SL V2 50 of 50 (1.0), SL Infinity 37
/// of 50.
const SL_V2_CUSTOM_BRIGHTNESS: f32 = 1.0;
const SL_INFINITY_CUSTOM_BRIGHTNESS: f32 = 37.0 / 50.0;

/// OpenRGB `brightnessLimit()`: colours whose components add up to more
/// than 460 are scaled down to 460.
fn sum_limit(color: Rgb) -> f32 {
    let sum = u32::from(color.r) + u32::from(color.g) + u32::from(color.b);

    if sum > 460 {
        460.0 / sum as f32
    } else {
        1.0
    }
}

/// Colour data and fan count of `SetChannelLEDs()` (SL V2 / SL Infinity).
fn v2_color_data(leds: &[Rgb], brightness: f32) -> (usize, Vec<u8>) {
    let leds = &leds[..leds.len().min(V2_MAX_LEDS)];
    let fans = leds.len().saturating_sub(1) / V2_LEDS_PER_FAN + 1;
    let mut data = vec![0u8; fans * V2_LEDS_PER_FAN * 3];

    for (slot, &color) in data.as_chunks_mut::<3>().0.iter_mut().zip(leds) {
        let factor = brightness * sum_limit(color);
        *slot = [
            scale(color.r, factor),
            scale(color.b, factor),
            scale(color.g, factor),
        ];
    }

    (fans, data)
}

fn padded(size: usize, head: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; size];
    report[..head.len()].copy_from_slice(head);
    report
}

fn commit_report(size: usize, channel: usize) -> Vec<u8> {
    padded(
        size,
        &[
            REPORT_ID,
            0x10 + channel as u8,
            EFFECT_STATIC,
            SPEED_000,
            DIRECTION_LTR,
            BRIGHTNESS_100,
        ],
    )
}

fn color_report(channel: usize, data: &[u8]) -> Vec<u8> {
    let mut report = vec![0u8; 353];
    report[0] = REPORT_ID;
    report[1] = 0x30 + channel as u8;
    report[2..2 + data.len()].copy_from_slice(data);
    report
}

/// OpenRGB `LianLiUniHubSLV2Controller::SetChannelLEDs()` for every channel
/// in use (353-byte reports).
pub(super) fn sl_v2_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    for (channel, leds) in channels.iter().take(SL_V2_CHANNELS).enumerate() {
        if leds.is_empty() {
            continue;
        }

        let (fans, data) = v2_color_data(leds, SL_V2_CUSTOM_BRIGHTNESS);
        reports.push(padded(
            353,
            &[REPORT_ID, 0x10, 0x60, ((channel as u8) << 4) + fans as u8],
        ));
        reports.push(color_report(channel, &data));
        reports.push(commit_report(353, channel));
    }

    reports
}

/// OpenRGB `LianLiUniHubSLInfinityController::SetChannelLEDs()` for every
/// channel in use: two channels per fan group (ring and side band), the
/// start action always announces four fans.
pub(super) fn sl_infinity_reports(channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    for (channel, leds) in channels.iter().take(SL_INFINITY_CHANNELS).enumerate() {
        if leds.is_empty() {
            continue;
        }

        let (_, data) = v2_color_data(leds, SL_INFINITY_CUSTOM_BRIGHTNESS);
        reports.push(padded(
            65,
            &[REPORT_ID, 0x10, 0x60, 1 + channel as u8 / 2, 0x04],
        ));
        reports.push(color_report(channel, &data));
        reports.push(commit_report(65, channel));
    }

    reports
}

// ----------------------------------------------------------------------
// Devices and drivers
// ----------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    Sl,
    Al,
    SlV2,
    SlInfinity,
}

impl Protocol {
    fn reports(self, channels: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
        match self {
            Protocol::Sl => sl_reports(channels),
            Protocol::Al => al_reports(channels),
            Protocol::SlV2 => sl_v2_reports(channels),
            Protocol::SlInfinity => sl_infinity_reports(channels),
        }
    }

    /// Channel count and LEDs per channel (fans for the SL).
    fn layout(self) -> (usize, usize) {
        match self {
            Protocol::Sl => (SL_CHANNELS, SL_MAX_FANS),
            Protocol::Al => (AL_CHANNELS, AL_MAX_LEDS),
            Protocol::SlV2 => (SL_V2_CHANNELS, V2_MAX_LEDS),
            Protocol::SlInfinity => (SL_INFINITY_CHANNELS, V2_MAX_LEDS),
        }
    }
}

struct HidHub {
    info: DeviceInfo,
    device: HidDevice,
    protocol: Protocol,
}

impl Device for HidHub {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let reports = self.protocol.reports(&zone_colors(&self.info, colors));
        write_reports(
            &mut self.device,
            &self.info.name,
            &reports,
            Some(PACKET_PAUSE),
        )
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }
}

fn hub_device(
    ctx: &mut DetectContext,
    info: &HidDeviceInfo,
    name: &str,
    driver: &'static str,
    protocol: Protocol,
) -> Option<Box<dyn Device>> {
    let device = open_hid(ctx, info, name)?;
    let (channels, max) = protocol.layout();

    Some(Box::new(HidHub {
        info: DeviceInfo {
            id: info.stable_id(),
            name: name.into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Cooler,
            location: info.location(),
            driver: driver.into(),
            zones: channel_zones(channels, max),
        },
        device,
        protocol,
    }))
}

/// The matched, unclaimed hub nodes for `product_id`.
fn hub_nodes(ctx: &mut DetectContext, product_id: u16) -> Vec<HidDeviceInfo> {
    let nodes: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| is_hub_interface(info, product_id))
        .cloned()
        .collect();

    nodes
        .into_iter()
        .filter(|info| ctx.claim(info.path.display().to_string()))
        .collect()
}

/// OpenRGB `DetectLianLiUniHubSL`: only firmware v1.8.
pub(super) struct UniHubSlDriver;

impl Driver for UniHubSlDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_sl"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for info in hub_nodes(ctx, SL_PID) {
            let version = sl_version(&info.product);
            if version != "v1.8" {
                ctx.log(format!(
                    "{}: {SL_NAME} firmware `{version}` is not supported (v1.8 only)",
                    info.path.display()
                ));
                continue;
            }

            devices.extend(hub_device(ctx, &info, SL_NAME, self.name(), Protocol::Sl));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &[SL_NAME], &[(ENE_VID, SL_PID)], true)
    }
}

/// OpenRGB `DetectLianLiUniHubAL`: firmware v1.7 uses the HID protocol,
/// v1.0 the control-transfer protocol of `uni_hub_usb`.
pub(super) struct UniHubAlDriver;

impl Driver for UniHubAlDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_al"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for info in hub_nodes(ctx, UNI_HUB_AL_PID) {
            match firmware_version(&info.product).as_str() {
                "v1.7" => devices.extend(hub_device(
                    ctx,
                    &info,
                    UNI_HUB_AL_NAME,
                    self.name(),
                    Protocol::Al,
                )),
                "v1.0" => devices.extend(detect_al10(ctx, &info, self.name())),
                version => ctx.log(format!(
                    "{}: {UNI_HUB_AL_NAME} firmware `{version}` is not supported (v1.0, v1.7)",
                    info.path.display()
                )),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.location.starts_with("USB: ") {
            return import_al10(controller);
        }

        import_hid(
            controller,
            &[UNI_HUB_AL_NAME],
            &[(ENE_VID, UNI_HUB_AL_PID)],
            true,
        )
    }
}

/// An AL v1.0 controller (location `USB: <ports>`): the id is that of the
/// hub's vendor hidraw node.
fn import_al10(controller: &OpenRgbController) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != UNI_HUB_AL_NAME {
        return None;
    }

    let ports = super::parse_usb_location(&controller.location);
    let info = crate::hid::enumerate().into_iter().find(|info| {
        is_hub_interface(info, UNI_HUB_AL_PID)
            && super::usb_device_of(info)
                .is_some_and(|usb| ports.as_ref().is_none_or(|ports| &usb.ports == ports))
    })?;

    let mut config = DeviceConfig::new(
        info.stable_id(),
        controller.name.clone(),
        super::import_colors(controller),
    );
    config.zone_sizes = controller.zone_sizes();
    Some(config)
}

/// OpenRGB `DetectLianLiUniHubSLV2` (SL V2, AL V2, SL V2 v0.5).
pub(super) struct UniHubSlV2Driver;

impl Driver for UniHubSlV2Driver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_sl_v2"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for (product_id, name) in SL_V2_MODELS {
            for info in hub_nodes(ctx, product_id) {
                devices.extend(hub_device(ctx, &info, name, self.name(), Protocol::SlV2));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let names = SL_V2_MODELS.map(|(_, name)| name);
        let ids = SL_V2_MODELS.map(|(product_id, _)| (ENE_VID, product_id));
        import_hid(controller, &names, &ids, true)
    }
}

/// OpenRGB `DetectLianLiUniHubSLInfinity`.
pub(super) struct UniHubSlInfinityDriver;

impl Driver for UniHubSlInfinityDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub_sl_infinity"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices = Vec::new();

        for info in hub_nodes(ctx, SL_INFINITY_PID) {
            devices.extend(hub_device(
                ctx,
                &info,
                SL_INFINITY_NAME,
                self.name(),
                Protocol::SlInfinity,
            ));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(
            controller,
            &[SL_INFINITY_NAME],
            &[(ENE_VID, SL_INFINITY_PID)],
            true,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect::DetectContext;
    use crate::dmi::DmiInfo;

    #[test]
    fn version_strings() {
        assert_eq!(sl_version("LianLi-UNI FAN-SL-v1.8  "), "v1.8");
        assert_eq!(sl_version("LianLi-UNI FAN-SL-v1.7"), "v1.7");
        assert_eq!(sl_version("v1.8"), "v1.8");
        assert_eq!(firmware_version("LianLi-UNI FAN-AL-v1.7"), "v1.7");
        assert_eq!(firmware_version("LianLi-UNI FAN-AL-v1.0x"), "v1.0");
        assert_eq!(firmware_version("LianLi-UNI FAN-AL-"), "");
    }

    #[test]
    fn sl_static_mode_reports() {
        let red = Rgb::new(0xAA, 0xBB, 0xCC);
        let channels = vec![vec![red, Rgb::BLACK], vec![], vec![], vec![Rgb::WHITE; 4]];
        let reports = sl_reports(&channels);

        assert_eq!(reports.len(), 4 + 1 + 8);
        assert_eq!(reports[0], short_report(0x10, &[0x32, 0x02]));
        assert_eq!(reports[1], short_report(0x10, &[0x32, 0x10]));
        assert_eq!(reports[3], short_report(0x10, &[0x32, 0x34]));
        assert_eq!(reports[4], short_report(0x10, &[0x34]));
        assert_eq!(reports[4].len(), 11);

        let colors = &reports[5];
        assert_eq!(colors.len(), 194);
        assert_eq!(&colors[..5], &[0xE0, 0x30, 0xAA, 0xCC, 0xBB]);
        assert_eq!(&colors[2 + 45..2 + 48], &[0xAA, 0xCC, 0xBB]);
        assert_eq!(&colors[2 + 48..2 + 51], &[0, 0, 0]);
        assert_eq!(reports[6], short_report(0x10, &[0x01, 0x02, 0x00, 0x00]));
        assert_eq!(reports[12], short_report(0x13, &[0x01, 0x02, 0x00, 0x00]));
        assert_eq!(reports[11][1], 0x33);
        assert!(reports[11][2..].iter().all(|&byte| byte == 0xFF));
    }

    #[test]
    fn al_reports_split_fan_and_edge() {
        let mut leds = vec![Rgb::new(100, 50, 10); 21];
        leds[8] = Rgb::WHITE;
        let reports = al_reports(&[vec![], leds, vec![], vec![]]);

        assert_eq!(reports.len(), 6);
        assert_eq!(reports[0].len(), 65);
        assert_eq!(&reports[0][..5], &[0xE0, 0x10, 0x40, 0x02, 0x02]);

        let fan = &reports[1];
        assert_eq!(fan.len(), 146);
        assert_eq!(fan[1], 0x32);
        // 100 * 0.74 = 74, 10 * 0.74 = 7.4, 50 * 0.74 = 37
        assert_eq!(&fan[2..5], &[74, 7, 37]);
        // second fan: LED 20 lands at fan position 8
        assert_eq!(&fan[2 + 24..2 + 27], &[74, 7, 37]);
        assert_eq!(&fan[2 + 27..2 + 30], &[0, 0, 0]);
        assert!(fan[2 + 48..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[2][..6], &[0xE0, 0x12, 0x01, 0x02, 0x00, 0x00]);

        let edge = &reports[4];
        assert_eq!(edge[1], 0x33);
        // white limited to 153, then scaled: 153 * 0.74 = 113.2
        assert_eq!(&edge[2..5], &[113, 113, 113]);
        assert_eq!(&reports[5][..6], &[0xE0, 0x13, 0x01, 0x02, 0x00, 0x00]);
    }

    #[test]
    fn sl_v2_and_infinity_reports() {
        let leds = vec![Rgb::new(255, 255, 255); 17];
        let reports = sl_v2_reports(&[vec![], vec![], leds.clone(), vec![]]);

        assert_eq!(reports.len(), 3);
        assert!(reports.iter().all(|report| report.len() == 353));
        assert_eq!(&reports[0][..4], &[0xE0, 0x10, 0x60, 0x22]);
        assert_eq!(reports[1][1], 0x32);
        // 255 * 3 = 765 > 460: factor 460 / 765, 255 * 0.6013 = 153.3
        assert_eq!(&reports[1][2..5], &[153, 153, 153]);
        assert_eq!(&reports[1][2 + 16 * 3..2 + 17 * 3], &[153, 153, 153]);
        assert!(reports[1][2 + 17 * 3..].iter().all(|&byte| byte == 0));
        assert_eq!(&reports[2][..6], &[0xE0, 0x12, 0x01, 0x02, 0x00, 0x00]);

        let red = vec![Rgb::new(200, 0, 0); 3];
        let reports =
            sl_infinity_reports(&[vec![], vec![], vec![], vec![], vec![], red, vec![], vec![]]);
        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0].len(), 65);
        assert_eq!(&reports[0][..5], &[0xE0, 0x10, 0x60, 0x03, 0x04]);
        assert_eq!(reports[1].len(), 353);
        assert_eq!(reports[1][1], 0x35);
        // 200 * 0.74 = 148
        assert_eq!(&reports[1][2..5], &[148, 0, 0]);
        assert_eq!(reports[2].len(), 65);
        assert_eq!(&reports[2][..6], &[0xE0, 0x15, 0x01, 0x02, 0x00, 0x00]);
    }

    #[test]
    fn layouts() {
        assert_eq!(Protocol::Sl.layout(), (4, 4));
        assert_eq!(Protocol::Al.layout(), (4, 80));
        assert_eq!(Protocol::SlV2.layout(), (4, 96));
        assert_eq!(Protocol::SlInfinity.layout(), (8, 96));
    }

    #[test]
    fn unsupported_firmware_is_skipped_without_opening() {
        let usage = [(0xFF72, 0xA1)];
        let nodes = vec![
            super::super::tests::hid_info(
                0x0CF2,
                SL_PID,
                Some(1),
                &usage,
                "LianLi-UNI FAN-SL-v1.7",
            ),
            super::super::tests::hid_info(
                0x0CF2,
                UNI_HUB_AL_PID,
                Some(1),
                &usage,
                "LianLi-UNI FAN-AL-v2.0",
            ),
        ];
        let mut nodes = nodes;
        nodes[1].path = "/dev/hidraw4".into();
        let mut ctx = DetectContext::with_parts(Vec::new(), nodes, DmiInfo::default(), true);

        assert!(UniHubSlDriver.detect(&mut ctx).is_empty());
        assert!(UniHubAlDriver.detect(&mut ctx).is_empty());
        assert_eq!(ctx.messages().len(), 2);
    }
}
