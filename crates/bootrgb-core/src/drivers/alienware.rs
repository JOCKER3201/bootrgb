//! Dell G Series / Alienware laptop LED controllers (USB 187c:0550 and
//! 187c:0551).
//!
//! Ported from OpenRGB's `AlienwareController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the report protocol, the
//! platform tables (zone counts, zone names and hardware zone ids) and the
//! Static mode.
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR`, any interface and usage of
//! the two product ids): the hidraw node is opened and two status queries
//! are sent as feature reports (command 0x20, "get report"): 0x02, the
//! firmware configuration (platform id and zone count), and 0x00, the
//! firmware version. They only read; nothing is changed. A node that
//! reports no zones is skipped.
//!
//! Every packet is a 34-byte feature report (report id 0, then the 33-byte
//! payload `03 <command> ...`), answered by reading a feature report back.
//! The controller has no direct colour command in OpenRGB (its
//! `SetColorDirect` is never used), so [`Device::set_colors`] plays a
//! one-off animation in the non-saved slot 0xFFFF: start a new animation,
//! then per zone "select zone" and a Static ("colour") action, then "finish
//! and play", and finally the dim level 0 (full brightness) is sent for all
//! zones. That is OpenRGB's Static mode with brightness at 100 %. The
//! commands that save an animation to the controller (finish and save,
//! default and startup animation, remove, erase flash) are never sent.
//!
//! OpenRGB pauses 60 ms after every report. It also intends to wait one
//! second after "finish and play", but compares the wrong byte of the
//! packet, so in practice it waits 60 ms there as well; this port does the
//! same. OpenRGB sends the dim level once while it builds the device; bootrgb
//! sends it with the colours instead, so detection writes nothing.

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x187C;
/// `ALIENWARE_G_SERIES_PID1` and `PID2`, registered in this order.
const PRODUCT_IDS: [u16; 2] = [0x0550, 0x0551];

/// OpenRGB detector and controller name of both product ids.
const NAME: &str = "Dell G Series LED Controller";
const VENDOR: &str = "Alienware";

/// Payload size, and with the leading report id byte as hidapi sends it.
const REPORT_SIZE: usize = 33;
const FULL_REPORT_SIZE: usize = REPORT_SIZE + 1;

/// Zone ids that fit in one report after the command header.
const MAX_ZONES_PER_PACKET: usize = 25;

const COMMAND_REPORT: u8 = 0x20;
const COMMAND_USER_ANIM: u8 = 0x21;
const COMMAND_SELECT_ZONES: u8 = 0x23;
const COMMAND_ADD_ACTION: u8 = 0x24;
const COMMAND_DIM: u8 = 0x26;

const REPORT_FIRMWARE: u8 = 0x00;
const REPORT_CONFIG: u8 = 0x02;

const ANIM_NEW: u16 = 0x0001;
const ANIM_FINISH_PLAY: u16 = 0x0003;
/// The non-saved animation slot.
const ANIM_SLOT_KEYBOARD: u16 = 0xFFFF;

/// The "colour" action: a fixed colour.
const MODE_COLOR: u8 = 0x00;
/// Duration and tempo of the colour action (OpenRGB: 2000 ms from AWCC
/// traces, `ALIENWARE_TEMPO_MAX`).
const COLOR_DURATION: u16 = 0x07D0;
const TEMPO_MAX: u16 = 0x00FA;

/// Dim percentage: 0 is full brightness.
const DIM_NONE: u8 = 0;

const REPORT_DELAY: Duration = Duration::from_millis(60);

/// One 34-byte report as hidapi handles it: byte 0 is the report id, the
/// payload starts at byte 1.
type Report = [u8; FULL_REPORT_SIZE];

type PlatformId = u16;

/// Platforms that report the wrong number of zones (OpenRGB
/// `zone_quirks_table`).
const ZONE_QUIRKS: [(PlatformId, usize); 5] = [
    (0x0C01, 4),  // Dell G5 SE 5505
    (0x0A01, 16), // Dell G7 15 7500
    (0x0E03, 4),  // Dell G15 5511
    (0x0E07, 4),  // Dell G15 5520
    (0x0E0A, 4),  // Dell G15 5530
];

const FOUR_ZONES: [&str; 4] = ["Left", "Middle", "Right", "Numpad"];

const G7_7500_ZONES: [&str; 16] = [
    "Left",
    "Center Left",
    "Center Right",
    "Right",
    "Light Bar 1",
    "Light Bar 2",
    "Light Bar 3",
    "Light Bar 4",
    "Light Bar 5",
    "Light Bar 6",
    "Light Bar 7",
    "Light Bar 8",
    "Light Bar 9",
    "Light Bar 10",
    "Light Bar 11",
    "Light Bar 12",
];

/// Zone names of the known platforms (OpenRGB `zone_names_table`).
fn zone_names(platform: PlatformId) -> Option<&'static [&'static str]> {
    match platform {
        0x0C01 | 0x0E03 | 0x0E07 | 0x0E0A => Some(&FOUR_ZONES),
        0x0A01 => Some(&G7_7500_ZONES),
        _ => None,
    }
}

/// Hardware zone ids of the platforms that do not number them from 0
/// (OpenRGB `zone_ids_table`).
fn zone_ids(platform: PlatformId) -> Option<[u8; 4]> {
    match platform {
        0x0C01 | 0x0E03 => Some([0x00, 0x01, 0x02, 0x03]),
        0x0E07 | 0x0E0A => Some([0x10, 0x11, 0x12, 0x13]),
        _ => None,
    }
}

/// What the firmware configuration says about a controller.
#[derive(Debug, PartialEq, Eq)]
struct Layout {
    platform: PlatformId,
    known: bool,
    firmware: String,
    names: Vec<String>,
    ids: Vec<u8>,
}

impl Layout {
    /// OpenRGB `AlienwareController::AlienwareController`: the platform id
    /// is bytes 4 and 5 of the configuration report, the zone count byte 6
    /// (unless the platform is in the quirks table); the firmware version is
    /// bytes 4 to 6 of the firmware report.
    fn from_reports(config: &Report, firmware: &Report) -> Layout {
        let platform = PlatformId::from(config[4]) << 8 | PlatformId::from(config[5]);
        let count = ZONE_QUIRKS
            .iter()
            .find(|&&(id, _)| id == platform)
            .map_or(usize::from(config[6]), |&(_, count)| count);

        let known_names = zone_names(platform);
        let names = (0..count)
            .map(
                |index| match known_names.and_then(|names| names.get(index)) {
                    Some(name) => (*name).to_string(),
                    None => format!("Unknown {}", index + 1),
                },
            )
            .collect();

        let ids = match zone_ids(platform) {
            Some(table) if count <= table.len() => table[..count].to_vec(),
            _ => (0..count).map(|index| index as u8).collect(),
        };

        Layout {
            platform,
            known: known_names.is_some(),
            firmware: format!("{}.{}.{}", firmware[4], firmware[5], firmware[6]),
            names,
            ids,
        }
    }

    fn zone_count(&self) -> usize {
        self.names.len()
    }
}

/// The feature-report transfers the driver needs, so the protocol can be
/// tested without hardware.
trait Link {
    /// Sends a feature report (`report[0]` is the report id).
    fn send(&mut self, report: &Report) -> io::Result<()>;
    /// Reads the feature report back.
    fn receive(&mut self) -> io::Result<Report>;
    fn pause(&mut self, duration: Duration);
}

impl Link for HidDevice {
    fn send(&mut self, report: &Report) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }

    fn receive(&mut self) -> io::Result<Report> {
        let mut buffer = [0u8; FULL_REPORT_SIZE];
        self.get_feature_report(&mut buffer)?;
        Ok(buffer)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

fn empty_report(command: u8) -> Report {
    let mut report = [0u8; FULL_REPORT_SIZE];
    report[1] = 0x03;
    report[2] = command;
    report
}

/// Sends a report, waits, and returns the controller's answer
/// (OpenRGB `SendHIDReport` plus `GetResponse`).
fn transact(link: &mut dyn Link, request: &Report) -> io::Result<Report> {
    link.send(request)?;
    link.pause(REPORT_DELAY);
    link.receive()
}

/// For most commands the controller signals an error by echoing the request;
/// a good answer has the 0x03 marker and differs from it.
fn accepted(request: &Report, response: &Report) -> bool {
    response[1] == 0x03 && request != response
}

/// OpenRGB `AlienwareController::Report`.
fn query(link: &mut dyn Link, subcommand: u8) -> io::Result<Report> {
    let mut request = empty_report(COMMAND_REPORT);
    request[3] = subcommand;
    transact(link, &request)
}

/// OpenRGB `AlienwareController::UserAnimation` for the two subcommands this
/// driver uses. Every subcommand reports its result in a different byte.
fn user_animation(
    link: &mut dyn Link,
    subcommand: u16,
    animation: u16,
    duration: u16,
) -> io::Result<bool> {
    let mut request = empty_report(COMMAND_USER_ANIM);
    request[3..5].copy_from_slice(&subcommand.to_be_bytes());
    request[5..7].copy_from_slice(&animation.to_be_bytes());
    request[7..9].copy_from_slice(&duration.to_be_bytes());

    let response = transact(link, &request)?;

    // A zero marker byte means the controller has crashed
    if response[1] == 0 {
        return Ok(false);
    }

    Ok(match subcommand {
        ANIM_FINISH_PLAY => response[5] == 0,
        _ => true,
    })
}

/// A command that carries a list of zone ids: OpenRGB `SelectZones` and
/// `Dim`, split so a list never overflows the report.
fn zone_list_requests(command: u8, byte3: u8, zones: &[u8]) -> Vec<Report> {
    zones
        .chunks(MAX_ZONES_PER_PACKET)
        .map(|chunk| {
            let mut request = empty_report(command);
            request[3] = byte3;
            request[4..6].copy_from_slice(&(chunk.len() as u16).to_be_bytes());
            request[6..6 + chunk.len()].copy_from_slice(chunk);
            request
        })
        .collect()
}

fn select_zone_requests(zones: &[u8]) -> Vec<Report> {
    // The byte after the command is 1 ("loop?" in OpenRGB)
    zone_list_requests(COMMAND_SELECT_ZONES, 1, zones)
}

fn dim_requests(percent: u8, zones: &[u8]) -> Vec<Report> {
    zone_list_requests(COMMAND_DIM, percent, zones)
}

/// OpenRGB `ModeAction` with one colour action.
fn color_action_request(color: Rgb) -> Report {
    let mut request = empty_report(COMMAND_ADD_ACTION);
    request[3] = MODE_COLOR;
    request[4..6].copy_from_slice(&COLOR_DURATION.to_be_bytes());
    request[6..8].copy_from_slice(&TEMPO_MAX.to_be_bytes());
    request[8] = color.r;
    request[9] = color.g;
    request[10] = color.b;
    request
}

/// Sends requests that the controller must accept.
fn send_accepted(link: &mut dyn Link, requests: &[Report], what: &str) -> Result<(), Error> {
    for request in requests {
        let response = transact(link, request)
            .map_err(|err| Error::io(format!("sending the {what} command"), err))?;

        if !accepted(request, &response) {
            return Err(Error::protocol(format!(
                "the controller rejected the {what} command"
            )));
        }
    }

    Ok(())
}

/// The Static mode of OpenRGB's `UpdateMode` followed by `UpdateDim`: one
/// colour per zone, in zone order, then full brightness for every zone.
fn write_zones(link: &mut dyn Link, hardware_ids: &[u8], colors: &[Rgb]) -> Result<(), Error> {
    let io_error = |err| Error::io("sending the animation command", err);

    if !user_animation(link, ANIM_NEW, ANIM_SLOT_KEYBOARD, 0).map_err(io_error)? {
        return Err(Error::protocol("the controller refused a new animation"));
    }

    for (&hardware_id, &color) in hardware_ids.iter().zip(colors) {
        send_accepted(link, &select_zone_requests(&[hardware_id]), "select zone")?;
        send_accepted(link, &[color_action_request(color)], "colour action")?;
    }

    if !user_animation(link, ANIM_FINISH_PLAY, ANIM_SLOT_KEYBOARD, 0).map_err(io_error)? {
        return Err(Error::protocol(
            "the controller refused to play the animation",
        ));
    }

    send_accepted(link, &dim_requests(DIM_NONE, hardware_ids), "dim")
}

/// Reads the configuration and firmware reports. A node that answers with
/// no zone count cannot be driven.
fn identify(link: &mut dyn Link) -> io::Result<Layout> {
    let config = query(link, REPORT_CONFIG)?;
    let firmware = query(link, REPORT_FIRMWARE)?;

    Ok(Layout::from_reports(&config, &firmware))
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    PRODUCT_IDS
        .iter()
        .any(|&product_id| info.matches(VENDOR_ID, product_id))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Alienware)]
}

struct Alienware;

impl Alienware {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let mut device = match info.open() {
            Ok(device) => device,
            Err(err) => {
                ctx.log(format!("cannot open {}: {err}", info.path.display()));
                return None;
            }
        };

        let layout = match identify(&mut device) {
            Ok(layout) => layout,
            Err(err) => {
                ctx.log(format!("cannot query {}: {err}", info.path.display()));
                return None;
            }
        };

        if layout.zone_count() == 0 {
            ctx.log(format!(
                "{} reports no zones (platform {:04X}), skipping it",
                info.path.display(),
                layout.platform
            ));
            return None;
        }

        if layout.known {
            ctx.log(format!(
                "known platform {:04X}, {} zones",
                layout.platform,
                layout.zone_count()
            ));
        } else {
            ctx.log(format!(
                "unknown platform {:04X}, {} zones",
                layout.platform,
                layout.zone_count()
            ));
        }

        let device_info = DeviceInfo {
            id,
            name: NAME.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: format!("{}, firmware {}", info.location(), layout.firmware),
            driver: self.name().to_string(),
            zones: layout
                .names
                .iter()
                .map(|name| ZoneInfo::fixed(name.as_str(), 1))
                .collect(),
        };

        Some(Box::new(AlienwareLeds {
            info: device_info,
            hardware_ids: layout.ids,
            link: device,
        }))
    }
}

impl Driver for Alienware {
    fn name(&self) -> &'static str {
        "alienware"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut candidates: Vec<HidDeviceInfo> = Vec::new();

        // OpenRGB walks the detectors (one per product id), then the nodes
        for &product_id in &PRODUCT_IDS {
            candidates.extend(
                ctx.hid_devices()
                    .iter()
                    .filter(|info| info.matches(VENDOR_ID, product_id))
                    .cloned(),
            );
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let base_id = info.stable_id();
            let taken = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            if let Some(device) = self.probe(ctx, info, id) {
                devices.push(device);
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME || controller.vendor != VENDOR {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our controllers.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !is_supported(&info) {
            return None;
        }

        let colors = controller.effective_colors();

        (!colors.is_empty()).then(|| DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

/// A detected controller: one LED per zone.
struct AlienwareLeds<L: Link + Send> {
    info: DeviceInfo,
    /// The controller's own zone id of each zone, in zone order.
    hardware_ids: Vec<u8>,
    link: L,
}

impl<L: Link + Send> Device for AlienwareLeds<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        write_zones(&mut self.link, &self.hardware_ids, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::VecDeque;

    /// A scripted controller: records every report it is sent and answers
    /// with a configurable response.
    struct Fake {
        sent: Vec<Report>,
        pauses: Vec<Duration>,
        queued: VecDeque<Report>,
        /// Echo the request instead of answering properly.
        echo: bool,
        /// Marker byte of the answers (0 = crashed controller).
        marker: Option<u8>,
        /// Byte 5 of the answers (the finish-play result).
        result_byte: u8,
        fail_send_at: Option<usize>,
        current: Report,
    }

    impl Default for Fake {
        fn default() -> Fake {
            Fake {
                sent: Vec::new(),
                pauses: Vec::new(),
                queued: VecDeque::new(),
                echo: false,
                marker: None,
                result_byte: 0,
                fail_send_at: None,
                current: [0; FULL_REPORT_SIZE],
            }
        }
    }

    impl Link for Fake {
        fn send(&mut self, report: &Report) -> io::Result<()> {
            if self.fail_send_at == Some(self.sent.len()) {
                return Err(io::Error::other("send failed"));
            }

            self.sent.push(*report);

            self.current = if let Some(queued) = self.queued.pop_front() {
                queued
            } else if self.echo {
                *report
            } else {
                let mut response = [0u8; FULL_REPORT_SIZE];
                response[1] = self.marker.unwrap_or(0x03);
                response[2] = report[2];
                response[3] = report[3] ^ 0x80;
                response[5] = self.result_byte;
                response
            };

            Ok(())
        }

        fn receive(&mut self) -> io::Result<Report> {
            Ok(self.current)
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn config_report(platform: u16, zones: u8) -> Report {
        let mut report = [0u8; FULL_REPORT_SIZE];
        report[1] = 0x03;
        report[4] = (platform >> 8) as u8;
        report[5] = platform as u8;
        report[6] = zones;
        report
    }

    fn firmware_report(major: u8, minor: u8, patch: u8) -> Report {
        let mut report = [0u8; FULL_REPORT_SIZE];
        report[4] = major;
        report[5] = minor;
        report[6] = patch;
        report
    }

    fn fake_with_platform(platform: u16, zones: u8) -> Fake {
        let mut fake = Fake::default();
        fake.queued.push_back(config_report(platform, zones));
        fake.queued.push_back(firmware_report(1, 2, 3));
        fake
    }

    #[test]
    fn detection_queries_config_then_firmware() {
        let mut fake = fake_with_platform(0x0E07, 9);
        let layout = identify(&mut fake).unwrap();

        assert_eq!(fake.sent.len(), 2);
        assert_eq!(&fake.sent[0][..4], [0x00, 0x03, 0x20, 0x02]);
        assert_eq!(&fake.sent[1][..4], [0x00, 0x03, 0x20, 0x00]);
        assert_eq!(fake.sent[0].len(), 34);
        assert!(fake.sent[0][4..].iter().all(|&byte| byte == 0));
        assert_eq!(fake.pauses, [REPORT_DELAY; 2]);

        // The quirk table overrides the reported zone count of 9
        assert_eq!(layout.platform, 0x0E07);
        assert!(layout.known);
        assert_eq!(layout.firmware, "1.2.3");
        assert_eq!(layout.names, ["Left", "Middle", "Right", "Numpad"]);
        assert_eq!(layout.ids, [0x10, 0x11, 0x12, 0x13]);
    }

    #[test]
    fn known_platforms_match_openrgb() {
        for (platform, count, ids) in [
            (0x0C01, 4, vec![0, 1, 2, 3]),
            (0x0E03, 4, vec![0, 1, 2, 3]),
            (0x0E07, 4, vec![0x10, 0x11, 0x12, 0x13]),
            (0x0E0A, 4, vec![0x10, 0x11, 0x12, 0x13]),
        ] {
            let layout =
                Layout::from_reports(&config_report(platform, 77), &firmware_report(0, 0, 0));
            assert_eq!(layout.zone_count(), count, "platform {platform:04X}");
            assert_eq!(layout.ids, ids, "platform {platform:04X}");
            assert_eq!(layout.names[3], "Numpad");
        }

        let g7 = Layout::from_reports(&config_report(0x0A01, 3), &firmware_report(0, 0, 0));
        assert_eq!(g7.zone_count(), 16);
        assert_eq!(g7.names[4], "Light Bar 1");
        assert_eq!(g7.names[15], "Light Bar 12");
        assert_eq!(g7.ids, (0..16).collect::<Vec<u8>>());
    }

    #[test]
    fn unknown_platforms_use_the_reported_count() {
        let layout = Layout::from_reports(&config_report(0x1234, 3), &firmware_report(9, 8, 7));

        assert!(!layout.known);
        assert_eq!(layout.firmware, "9.8.7");
        assert_eq!(layout.names, ["Unknown 1", "Unknown 2", "Unknown 3"]);
        assert_eq!(layout.ids, [0, 1, 2]);

        let none = Layout::from_reports(&config_report(0, 0), &firmware_report(0, 0, 0));
        assert_eq!(none.zone_count(), 0);
    }

    #[test]
    fn zone_lists_are_split_into_packets() {
        let zones: Vec<u8> = (0..60).collect();
        let requests = select_zone_requests(&zones);

        assert_eq!(requests.len(), 3);
        assert_eq!(&requests[0][..6], [0x00, 0x03, 0x23, 0x01, 0x00, 25]);
        assert_eq!(requests[0][6], 0);
        assert_eq!(requests[0][30], 24);
        assert_eq!(requests[0][31], 0);
        assert_eq!(&requests[2][4..6], [0x00, 10]);
        assert_eq!(requests[2][6], 50);
        assert_eq!(requests[2][15], 59);

        let dims = dim_requests(0, &[0x10, 0x11]);
        assert_eq!(dims.len(), 1);
        assert_eq!(
            &dims[0][..9],
            [0x00, 0x03, 0x26, 0x00, 0x00, 0x02, 0x10, 0x11, 0x00]
        );

        assert!(select_zone_requests(&[]).is_empty());
    }

    #[test]
    fn full_packets_fit_the_report() {
        let zones = [0xFFu8; MAX_ZONES_PER_PACKET];
        let request = &select_zone_requests(&zones)[0];

        assert_eq!(request[6 + MAX_ZONES_PER_PACKET - 1], 0xFF);
        assert_eq!(request.len(), FULL_REPORT_SIZE);
    }

    #[test]
    fn colour_action_layout() {
        let request = color_action_request(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(
            &request[..12],
            [0x00, 0x03, 0x24, 0x00, 0x07, 0xD0, 0x00, 0xFA, 0x11, 0x22, 0x33, 0x00]
        );
    }

    #[test]
    fn static_mode_sequence() {
        let mut fake = Fake::default();
        write_zones(
            &mut fake,
            &[0x10, 0x11],
            &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)],
        )
        .unwrap();

        let sent: Vec<&[u8]> = fake.sent.iter().map(|report| &report[..11]).collect();

        assert_eq!(fake.sent.len(), 7);
        // New animation in the non-saved slot
        assert_eq!(sent[0], [0, 3, 0x21, 0x00, 0x01, 0xFF, 0xFF, 0, 0, 0, 0]);
        // Zone 0x10, colour action
        assert_eq!(sent[1], [0, 3, 0x23, 1, 0, 1, 0x10, 0, 0, 0, 0]);
        assert_eq!(sent[2], [0, 3, 0x24, 0, 0x07, 0xD0, 0x00, 0xFA, 1, 2, 3]);
        // Zone 0x11, colour action
        assert_eq!(sent[3], [0, 3, 0x23, 1, 0, 1, 0x11, 0, 0, 0, 0]);
        assert_eq!(sent[4], [0, 3, 0x24, 0, 0x07, 0xD0, 0x00, 0xFA, 4, 5, 6]);
        // Finish and play
        assert_eq!(sent[5], [0, 3, 0x21, 0x00, 0x03, 0xFF, 0xFF, 0, 0, 0, 0]);
        // Full brightness for both zones
        assert_eq!(sent[6], [0, 3, 0x26, 0, 0, 2, 0x10, 0x11, 0, 0, 0]);
        assert_eq!(fake.pauses, [REPORT_DELAY; 7]);
    }

    #[test]
    fn never_sends_save_or_flash_commands() {
        let mut fake = Fake::default();
        write_zones(&mut fake, &[0, 1, 2, 3], &[Rgb::WHITE; 4]).unwrap();

        for report in &fake.sent {
            assert!(
                [
                    COMMAND_USER_ANIM,
                    COMMAND_SELECT_ZONES,
                    COMMAND_ADD_ACTION,
                    COMMAND_DIM
                ]
                .contains(&report[2]),
                "unexpected command {:#04x}",
                report[2]
            );

            if report[2] == COMMAND_USER_ANIM {
                // Only "new" and "finish and play", always in the non-saved slot
                assert_eq!(report[3], 0);
                assert!([0x01, 0x03].contains(&report[4]));
                assert_eq!(&report[5..7], [0xFF, 0xFF]);
            }
        }
    }

    #[test]
    fn a_rejected_command_aborts_the_sequence() {
        let mut fake = Fake {
            echo: true,
            ..Fake::default()
        };
        // The new-animation command only needs a live marker; an echoed
        // select-zone request is an error
        let err = write_zones(&mut fake, &[0], &[Rgb::WHITE]).unwrap_err();

        assert!(matches!(err, Error::Protocol(_)), "{err}");
        assert_eq!(fake.sent.len(), 2);
    }

    #[test]
    fn a_crashed_controller_is_an_error() {
        let mut fake = Fake {
            marker: Some(0),
            ..Fake::default()
        };
        let err = write_zones(&mut fake, &[0], &[Rgb::WHITE]).unwrap_err();

        assert!(matches!(err, Error::Protocol(_)));
        assert_eq!(fake.sent.len(), 1);
    }

    #[test]
    fn a_failed_finish_play_skips_the_dim() {
        let mut fake = Fake {
            result_byte: 1,
            ..Fake::default()
        };
        let err = write_zones(&mut fake, &[0], &[Rgb::WHITE]).unwrap_err();

        assert!(matches!(err, Error::Protocol(_)));
        // new, select, action, finish
        assert_eq!(fake.sent.len(), 4);
        assert!(fake.sent.iter().all(|report| report[2] != COMMAND_DIM));
    }

    #[test]
    fn a_send_failure_is_an_io_error() {
        let mut fake = Fake {
            fail_send_at: Some(2),
            ..Fake::default()
        };
        let err = write_zones(&mut fake, &[0], &[Rgb::WHITE]).unwrap_err();

        assert!(matches!(err, Error::Io { .. }));
        assert_eq!(fake.sent.len(), 2);
    }

    #[test]
    fn device_checks_the_colour_count() {
        let layout = Layout::from_reports(&config_report(0x0C01, 4), &firmware_report(1, 0, 0));
        let mut device = AlienwareLeds {
            info: DeviceInfo {
                id: "hid:187c:0550:test".to_string(),
                name: NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "alienware".to_string(),
                zones: layout
                    .names
                    .iter()
                    .map(|name| ZoneInfo::fixed(name.as_str(), 1))
                    .collect(),
            },
            hardware_ids: layout.ids,
            link: Fake::default(),
        };

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(device.link.sent.is_empty());
        device.set_colors(&[Rgb::WHITE; 4]).unwrap();
        assert!(!device.link.sent.is_empty());
    }

    #[test]
    fn matches_both_product_ids() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: 0x0550,
            interface_number: None,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        };
        assert!(is_supported(&info));

        info.product_id = 0x0551;
        assert!(is_supported(&info));

        info.product_id = 0x0552;
        assert!(!is_supported(&info));

        info.product_id = 0x0550;
        info.vendor_id = 0x187D;
        assert!(!is_supported(&info));
    }

    #[test]
    fn ignores_other_openrgb_controllers() {
        let profile = r#"{"controllers": [
            {"name": "Dell G Series LED Controller", "vendor": "Alienware",
             "location": "HID: /dev/hidraw999", "colors": [255, 255, 255, 255]},
            {"name": "Something Else", "vendor": "Alienware",
             "location": "HID: /dev/hidraw999", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let driver = Alienware;

        // The node does not exist on a test machine, so nothing resolves
        assert!(driver.import_openrgb(&controllers[0]).is_none());
        assert!(driver.import_openrgb(&controllers[1]).is_none());
    }
}
