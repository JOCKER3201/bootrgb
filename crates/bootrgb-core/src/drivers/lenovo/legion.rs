// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Legion Y740, Legion 7 / 7S Gen 5 (Y750, Y750S) and Legion 7 / 7S Gen 6
//! (Y760, Y760S) keyboards: OpenRGB `LenovoUSBController` and
//! `RGBController_LenovoUSB`.
//!
//! Matching: ITE 0x048D, usage page 0xFF89 usage 0x07 (OpenRGB
//! `REGISTER_HID_DETECTOR_PU`) with product ids 0xC935 (Y740), 0xC956
//! (Y750), 0xC957 (Y750S), 0xC968 (Y760) and 0xC967 (Y760S).
//!
//! Detection traffic, identical to OpenRGB's constructor: the keyboard
//! layout (and for the Y740 the chassis size) is read with "get
//! information" requests, i.e. a 192-byte feature report `[0x07, id]`
//! followed by a feature report read:
//! - Y740: id 0x01 (byte 4 <= 100: 15", else 17") and id 0x04 (byte 4 in
//!   16..=48: ISO);
//! - Y750: id 0x04 (41: JIS, 16..=40: ISO);
//! - Y750S: id 0x01 (0x97: JIS, 0x91: ISO);
//! - Y760: id 0x07 (41: JIS, 16..=40: ISO);
//! - Y760S: id 0x01 (0x97: JIS, 0x8F: ISO).
//!
//! These requests only read and are sent in a dry run too. Unlike OpenRGB,
//! the software-mode switch (0xB2) is not sent during detection but before
//! the first colour update.
//!
//! `set_colors` sends 0xB2 once per device and then, like OpenRGB's
//! `DeviceUpdateLEDs`, one run of 192-byte feature reports per protocol
//! zone: `[0x07, 0xA0 + zone id, count, 0, (led number, R, G, B) x count]`
//! with up to 47 LEDs per report. OpenRGB's 0xB1 (hand control back to the
//! firmware) on exit is never sent, so the colours stay.
//!
//! OpenRGB implements no hardware modes for these keyboards: the only mode
//! is "Direct" (per-LED colours), and `set_mode` for it is `set_colors`.

use super::tables::*;
use super::{
    check_color_count, device_info, import_hid, mode_at, open_matching, send_feature, HidIo,
    Registration, ITE_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_legion";

pub const LEGION_Y740: u16 = 0xC935;
pub const LEGION_Y750: u16 = 0xC956;
pub const LEGION_Y750S: u16 = 0xC957;
pub const LEGION_Y760: u16 = 0xC968;
pub const LEGION_Y760S: u16 = 0xC967;

const LENOVO_PAGE: u16 = 0xFF89;
const LENOVO_USAGE: u16 = 0x07;

const fn registration(name: &'static str, product_id: u16) -> Registration {
    Registration {
        name,
        vendor_id: ITE_VID,
        product_id,
        interface: None,
        usage: Some((LENOVO_PAGE, LENOVO_USAGE)),
    }
}

/// OpenRGB `LenovoUSBControllerDetect.cpp`, the `DetectLenovoLegionUSBControllers` entries.
pub(super) const REGISTRATIONS: &[Registration] = &[
    registration("Lenovo Legion Y740", LEGION_Y740),
    registration("Lenovo Legion 7 Gen 5", LEGION_Y750),
    registration("Lenovo Legion 7S Gen 5", LEGION_Y750S),
    registration("Lenovo Legion 7 Gen 6", LEGION_Y760),
    registration("Lenovo Legion 7S Gen 6", LEGION_Y760S),
];

pub const PACKET_SIZE: usize = 192;
const INSTRUCTION_START: u8 = 0x07;
const ZONE_ID_0: u8 = 0xA0;
const MAX_LEDS_PER_PACKET: usize = 0x2F;
const SOFTWARE_MODE: u8 = 0xB2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    Ansi,
    Iso,
    Japan,
}

impl Layout {
    fn label(self) -> &'static str {
        match self {
            Layout::Ansi => "ANSI",
            Layout::Iso => "ISO",
            Layout::Japan => "JAPAN",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chassis {
    Fifteen,
    Seventeen,
}

/// OpenRGB `lenovo_zone`: a slice of an LED table under one protocol zone id.
#[derive(Clone, Copy, Debug)]
pub struct ZoneDef {
    pub name: &'static str,
    pub id: u8,
    pub leds: &'static [(u8, &'static str)],
    pub start: usize,
    pub end: usize,
}

impl ZoneDef {
    const fn new(
        name: &'static str,
        id: u8,
        leds: &'static [(u8, &'static str)],
        start: usize,
        end: usize,
    ) -> ZoneDef {
        ZoneDef {
            name,
            id,
            leds,
            start,
            end,
        }
    }

    pub fn led_count(&self) -> usize {
        self.end - self.start + 1
    }

    /// `(zone id << 8) | led number` for every LED, OpenRGB's `led.value`.
    pub fn led_values(&self) -> impl Iterator<Item = u16> + '_ {
        self.leds[self.start..=self.end]
            .iter()
            .map(|&(number, _)| (u16::from(self.id) << 8) | u16::from(number))
    }
}

// OpenRGB `LenovoDevices.h` zone definitions
const Y760_KBD_ANSI: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y760_ANSI_LEDS, 0, 144);
const Y760_KBD_ISO: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y760_ISO_LEDS, 0, 142);
const Y760_KBD_JP: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y760_JP_LEDS, 0, 148);
const Y760_LOGO: ZoneDef = ZoneDef::new("Logo", 2, LEGION_Y760_LOGO, 0, 12);
const Y760_VENT_LEFT: ZoneDef = ZoneDef::new("Left vent", 3, LEGION_Y760_VENTS, 0, 26);
const Y760_VENT_RIGHT: ZoneDef = ZoneDef::new("Right vent", 3, LEGION_Y760_VENTS, 27, 53);
const Y760_VENT_BACK_RIGHT: ZoneDef = ZoneDef::new("Back Right vent", 3, LEGION_Y760_VENTS, 54, 79);
const Y760_VENT_BACK_LEFT: ZoneDef = ZoneDef::new("Back Left vent", 3, LEGION_Y760_VENTS, 80, 105);
const Y760_NEON: ZoneDef = ZoneDef::new("Neon", 4, LEGION_Y760_NEON, 0, 98);
const Y750_LOGO: ZoneDef = ZoneDef::new("Logo", 1, LEGION_LEGION_Y750_ADDITIONAL_LEDS, 0, 0);
const Y750_VENTS: ZoneDef = ZoneDef::new("Vents", 1, LEGION_LEGION_Y750_ADDITIONAL_LEDS, 1, 1);
const Y750_NEON: ZoneDef = ZoneDef::new("Neon", 1, LEGION_LEGION_Y750_ADDITIONAL_LEDS, 2, 2);
const Y740_17_KBD_ANSI: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y740_17_ANSI_LEDS, 0, 103);
const Y740_17_KBD_ISO: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y740_17_ISO_LEDS, 0, 102);
const Y740_15_KBD_ANSI: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y740_15_ANSI_LEDS, 0, 89);
const Y740_15_KBD_ISO: ZoneDef = ZoneDef::new("Keyboard", 1, LEGION_Y740_15_ISO_LEDS, 0, 88);
const Y740_LOGO: ZoneDef = ZoneDef::new("Logo", 1, LEGION_LEGION_Y740_ADDITIONAL_LEDS, 3, 3);
const Y740_PWRBTN: ZoneDef =
    ZoneDef::new("Power Button", 1, LEGION_LEGION_Y740_ADDITIONAL_LEDS, 0, 0);
const Y740_VENTS: ZoneDef = ZoneDef::new("Vents", 1, LEGION_LEGION_Y740_ADDITIONAL_LEDS, 1, 1);
const Y740_PORTS: ZoneDef = ZoneDef::new("USB Ports", 1, LEGION_LEGION_Y740_ADDITIONAL_LEDS, 2, 2);

fn y760_keyboard(layout: Layout) -> ZoneDef {
    match layout {
        Layout::Japan => Y760_KBD_JP,
        Layout::Iso => Y760_KBD_ISO,
        Layout::Ansi => Y760_KBD_ANSI,
    }
}

/// OpenRGB `RGBController_LenovoUSB::SetupZones` for the product ids its
/// detector registers.
pub fn zones_for(product_id: u16, chassis: Chassis, layout: Layout) -> Vec<ZoneDef> {
    match product_id {
        LEGION_Y740 => {
            let keyboard = match (chassis, layout) {
                (Chassis::Fifteen, Layout::Iso) => Y740_15_KBD_ISO,
                (Chassis::Fifteen, _) => Y740_15_KBD_ANSI,
                (Chassis::Seventeen, Layout::Iso) => Y740_17_KBD_ISO,
                (Chassis::Seventeen, _) => Y740_17_KBD_ANSI,
            };
            vec![keyboard, Y740_LOGO, Y740_PWRBTN, Y740_VENTS, Y740_PORTS]
        }
        LEGION_Y750 => vec![y760_keyboard(layout), Y750_LOGO, Y750_VENTS, Y750_NEON],
        LEGION_Y750S | LEGION_Y760S => vec![y760_keyboard(layout)],
        LEGION_Y760 => vec![
            y760_keyboard(layout),
            Y760_LOGO,
            Y760_VENT_LEFT,
            Y760_VENT_RIGHT,
            Y760_VENT_BACK_RIGHT,
            Y760_VENT_BACK_LEFT,
            Y760_NEON,
        ],
        _ => Vec::new(),
    }
}

/// `getInformation(id)`'s request report.
pub fn information_request(id: u8) -> [u8; PACKET_SIZE] {
    let mut report = [0u8; PACKET_SIZE];
    report[0] = INSTRUCTION_START;
    report[1] = id;
    report
}

/// OpenRGB `getInformation`: request, then read the feature report back.
/// An empty vector when anything fails, like OpenRGB.
fn information(io: &mut dyn HidIo, id: u8) -> Vec<u8> {
    if io.send_feature(&information_request(id)).is_err() {
        return Vec::new();
    }

    let mut buffer = [0u8; PACKET_SIZE];
    buffer[0] = INSTRUCTION_START;

    match io.get_feature(&mut buffer) {
        Ok(len) if len > 0 => buffer[..len.min(PACKET_SIZE)].to_vec(),
        _ => Vec::new(),
    }
}

fn byte4(response: &[u8]) -> Option<u8> {
    response.get(4).copied()
}

/// The chassis and layout probes of OpenRGB's constructor.
fn probe_layout(io: &mut dyn HidIo, product_id: u16) -> (Chassis, Layout) {
    let mut chassis = Chassis::Seventeen;
    let mut layout = Layout::Ansi;

    match product_id {
        LEGION_Y740 => {
            if byte4(&information(io, 0x01)).is_some_and(|value| value <= 100) {
                chassis = Chassis::Fifteen;
            }
            if byte4(&information(io, 0x04)).is_some_and(|value| (16..=48).contains(&value)) {
                layout = Layout::Iso;
            }
        }
        LEGION_Y750 | LEGION_Y760 => {
            let id = if product_id == LEGION_Y750 {
                0x04
            } else {
                0x07
            };
            match byte4(&information(io, id)) {
                Some(41) => layout = Layout::Japan,
                Some(16..=40) => layout = Layout::Iso,
                _ => {}
            }
        }
        LEGION_Y750S | LEGION_Y760S => {
            let iso = if product_id == LEGION_Y750S {
                0x91
            } else {
                0x8F
            };
            match byte4(&information(io, 0x01)) {
                Some(0x97) => layout = Layout::Japan,
                Some(value) if value == iso => layout = Layout::Iso,
                _ => {}
            }
        }
        _ => {}
    }

    (chassis, layout)
}

/// OpenRGB `sendBasicInstruction(0xB2)`.
pub fn software_mode_request() -> [u8; PACKET_SIZE] {
    information_request(SOFTWARE_MODE)
}

/// OpenRGB `setZoneLeds`: the reports for one protocol zone.
pub fn zone_reports(zone_id: u8, leds: &[(u8, Rgb)]) -> Vec<[u8; PACKET_SIZE]> {
    leds.chunks(MAX_LEDS_PER_PACKET)
        .map(|chunk| {
            let mut report = [0u8; PACKET_SIZE];
            report[0] = INSTRUCTION_START;
            report[1] = ZONE_ID_0.wrapping_add(zone_id);
            report[2] = chunk.len() as u8;

            for (index, &(number, color)) in chunk.iter().enumerate() {
                let offset = index * 4 + 4;
                report[offset] = number;
                report[offset + 1] = color.r;
                report[offset + 2] = color.g;
                report[offset + 3] = color.b;
            }

            report
        })
        .collect()
}

/// OpenRGB `DeviceUpdateLEDs`: consecutive LEDs of one zone id go out
/// together.
pub fn frame_reports(led_values: &[u16], colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    let mut reports = Vec::new();
    let mut run: Vec<(u8, Rgb)> = Vec::new();
    let mut run_zone = None;

    for (&value, &color) in led_values.iter().zip(colors) {
        let zone_id = (value >> 8) as u8;

        if run_zone.is_some_and(|current| current != zone_id) {
            reports.extend(zone_reports(run_zone.unwrap_or_default(), &run));
            run.clear();
        }

        run_zone = Some(zone_id);
        run.push((value as u8, color));
    }

    if let Some(zone_id) = run_zone {
        reports.extend(zone_reports(zone_id, &run));
    }

    reports
}

pub(super) struct LenovoLegion;

impl Driver for LenovoLegion {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let mut io: Box<dyn HidIo> = Box::new(hid);
            let (chassis, layout) = probe_layout(io.as_mut(), node.product_id);
            let zones = zones_for(node.product_id, chassis, layout);
            let size = match (node.product_id, chassis) {
                (LEGION_Y740, Chassis::Fifteen) => " 15\"",
                (LEGION_Y740, Chassis::Seventeen) => " 17\"",
                _ => "",
            };

            ctx.log(format!(
                "{}: {}{size} {} keyboard",
                node.path.display(),
                entry.name,
                layout.label()
            ));
            devices.push(Box::new(LegionDevice::new(
                device_info(
                    &node,
                    entry.name,
                    DeviceKind::Keyboard,
                    DRIVER_NAME,
                    Vec::new(),
                ),
                &zones,
                io,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, REGISTRATIONS)
    }
}

struct LegionDevice {
    info: DeviceInfo,
    led_values: Vec<u16>,
    io: Box<dyn HidIo>,
    software_mode: bool,
}

impl LegionDevice {
    fn new(mut info: DeviceInfo, zones: &[ZoneDef], io: Box<dyn HidIo>) -> LegionDevice {
        info.zones = zones
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.led_count()))
            .collect();

        LegionDevice {
            info,
            led_values: zones.iter().flat_map(ZoneDef::led_values).collect(),
            io,
            software_mode: false,
        }
    }
}

impl Device for LegionDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;

        if !self.software_mode {
            send_feature(self.io.as_mut(), &software_mode_request(), "software mode")?;
            self.software_mode = true;
        }

        for report in frame_reports(&self.led_values, colors) {
            send_feature(self.io.as_mut(), &report, "LED colours")?;
        }

        Ok(())
    }

    /// OpenRGB `RGBController_LenovoUSB`: Direct only (value 0).
    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
    }

    /// Direct: `set_colors` (OpenRGB's `DeviceUpdateMode` sends nothing,
    /// `DeviceUpdateLEDs` the colours).
    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        mode_at(&self.info, self.modes(), index)?;
        self.set_colors(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    fn total(zones: &[ZoneDef]) -> usize {
        zones.iter().map(ZoneDef::led_count).sum()
    }

    #[test]
    fn zone_tables_cover_their_slices() {
        for pid in [
            LEGION_Y740,
            LEGION_Y750,
            LEGION_Y750S,
            LEGION_Y760,
            LEGION_Y760S,
        ] {
            for chassis in [Chassis::Fifteen, Chassis::Seventeen] {
                for layout in [Layout::Ansi, Layout::Iso, Layout::Japan] {
                    for zone in zones_for(pid, chassis, layout) {
                        assert!(zone.end < zone.leds.len(), "{} out of range", zone.name);
                        assert!(zone.start <= zone.end);
                    }
                }
            }
        }
    }

    #[test]
    fn led_counts_match_openrgb() {
        assert_eq!(
            total(&zones_for(LEGION_Y760, Chassis::Seventeen, Layout::Ansi)),
            145 + 13 + 27 + 27 + 26 + 26 + 99
        );
        assert_eq!(
            total(&zones_for(LEGION_Y760S, Chassis::Seventeen, Layout::Iso)),
            143
        );
        assert_eq!(
            total(&zones_for(LEGION_Y750S, Chassis::Seventeen, Layout::Japan)),
            149
        );
        assert_eq!(
            total(&zones_for(LEGION_Y750, Chassis::Seventeen, Layout::Ansi)),
            148
        );
        assert_eq!(
            total(&zones_for(LEGION_Y740, Chassis::Fifteen, Layout::Iso)),
            89 + 4
        );
        assert_eq!(
            total(&zones_for(LEGION_Y740, Chassis::Seventeen, Layout::Ansi)),
            104 + 4
        );
    }

    #[test]
    fn y740_extra_zones_use_their_led_numbers() {
        let zones = zones_for(LEGION_Y740, Chassis::Seventeen, Layout::Ansi);
        let extras: Vec<u16> = zones[1..].iter().flat_map(ZoneDef::led_values).collect();

        // Logo, power button, vents, USB ports
        assert_eq!(extras, vec![0x0196, 0x0197, 0x0199, 0x0198]);
    }

    #[test]
    fn y760_led_values_carry_the_zone_id() {
        let zones = zones_for(LEGION_Y760, Chassis::Seventeen, Layout::Ansi);
        let values: Vec<u16> = zones.iter().flat_map(ZoneDef::led_values).collect();

        assert_eq!(values[0], 0x0101); // Escape
        assert_eq!(values[145], 0x0201); // first logo LED
        assert_eq!(*values.last().unwrap(), 0x0463); // last neon LED
    }

    #[test]
    fn zone_reports_split_after_47_leds() {
        let leds: Vec<(u8, Rgb)> = (0..50)
            .map(|n| (n as u8, Rgb::new(n as u8, 2, 3)))
            .collect();
        let reports = zone_reports(3, &leds);

        assert_eq!(reports.len(), 2);
        assert_eq!(&reports[0][..8], &[0x07, 0xA3, 47, 0, 0, 0, 2, 3]);
        assert_eq!(
            &reports[1][..16],
            &[0x07, 0xA3, 3, 0, 47, 47, 2, 3, 48, 48, 2, 3, 49, 49, 2, 3]
        );
        assert!(reports[1][16..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn frames_group_by_zone_id() {
        let values = [0x0101, 0x0102, 0x0201, 0x0101];
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let reports = frame_reports(&values, &colors);

        assert_eq!(reports.len(), 3);
        assert_eq!(
            &reports[0][..12],
            &[0x07, 0xA1, 2, 0, 1, 1, 2, 3, 2, 4, 5, 6]
        );
        assert_eq!(&reports[1][..8], &[0x07, 0xA2, 1, 0, 1, 7, 8, 9]);
        assert_eq!(&reports[2][..8], &[0x07, 0xA1, 1, 0, 1, 10, 11, 12]);
    }

    #[test]
    fn layout_probes_follow_openrgb() {
        let mut reply = vec![0u8; 8];
        reply[0] = 0x07;
        reply[4] = 41;
        let mut io = MockIo::with_replies(vec![reply]);
        assert_eq!(
            probe_layout(&mut io, LEGION_Y760),
            (Chassis::Seventeen, Layout::Japan)
        );
        assert_eq!(
            io.sent(),
            vec![
                Sent::Feature(information_request(0x07).to_vec()),
                Sent::GetFeature(0x07)
            ]
        );

        let replies = vec![vec![0x07, 1, 0, 0, 80], vec![0x07, 4, 0, 0, 20]];
        let mut io = MockIo::with_replies(replies);
        assert_eq!(
            probe_layout(&mut io, LEGION_Y740),
            (Chassis::Fifteen, Layout::Iso)
        );

        // No answer: 17", ANSI
        let mut io = MockIo::default();
        assert_eq!(
            probe_layout(&mut io, LEGION_Y740),
            (Chassis::Seventeen, Layout::Ansi)
        );

        let mut io = MockIo::with_replies(vec![vec![0x07, 1, 0, 0, 0x8F]]);
        assert_eq!(probe_layout(&mut io, LEGION_Y760S).1, Layout::Iso);
        let mut io = MockIo::with_replies(vec![vec![0x07, 1, 0, 0, 0x8F]]);
        assert_eq!(probe_layout(&mut io, LEGION_Y750S).1, Layout::Ansi);
    }

    #[test]
    fn set_colors_switches_to_software_mode_once() {
        let mock = MockIo::default();
        let zones = zones_for(LEGION_Y760S, Chassis::Seventeen, Layout::Ansi);
        let node = super::super::tests::node(ITE_VID, LEGION_Y760S, Some(0), &[(0xFF89, 0x07)]);
        let info = device_info(
            &node,
            "Lenovo Legion 7S Gen 6",
            DeviceKind::Keyboard,
            DRIVER_NAME,
            Vec::new(),
        );
        let mut device = LegionDevice::new(info, &zones, Box::new(mock.clone()));
        let colors = vec![Rgb::new(9, 8, 7); device.info().led_count()];

        assert_eq!(device.info().led_count(), 145);
        assert!(device.set_colors(&colors[1..]).is_err());

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        let sent = mock.sent();

        // 0xB2, then 4 reports (145 LEDs) per update
        assert_eq!(sent.len(), 1 + 4 + 4);
        assert_eq!(sent[0], Sent::Feature(software_mode_request().to_vec()));
        assert!(sent[1..].iter().all(|report| matches!(
            report,
            Sent::Feature(data) if data.len() == PACKET_SIZE && data[0] == 0x07 && data[1] == 0xA1
        )));
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let zones = zones_for(LEGION_Y760, Chassis::Seventeen, Layout::Iso);
        let node = super::super::tests::node(ITE_VID, LEGION_Y760, Some(0), &[(0xFF89, 0x07)]);
        let info = device_info(
            &node,
            "Lenovo Legion 7 Gen 6",
            DeviceKind::Keyboard,
            DRIVER_NAME,
            Vec::new(),
        );
        let mode_mock = MockIo::default();
        let mut device = LegionDevice::new(info.clone(), &zones, Box::new(mode_mock.clone()));
        let modes = device.modes();
        let colors: Vec<Rgb> = (0..device.info().led_count())
            .map(|n| Rgb::new(n as u8, 1, 2))
            .collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");

        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        device.set_mode(0, &settings, &colors).unwrap();
        assert!(device.set_mode(1, &settings, &colors).is_err());

        let colors_mock = MockIo::default();
        let mut reference = LegionDevice::new(info, &zones, Box::new(colors_mock.clone()));
        reference.set_colors(&colors).unwrap();
        assert_eq!(mode_mock.sent(), colors_mock.sent());
    }
}
