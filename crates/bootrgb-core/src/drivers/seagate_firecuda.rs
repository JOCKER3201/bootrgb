// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Seagate FireCuda HDD lighting (the LED strip of the drive) over SCSI
//! generic.
//!
//! Ported from OpenRGB release 1.1, `Controllers/SeagateController`
//! (Adam Honse; GPL-2.0-or-later) and the Linux part of its `scsiapi`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_DETECTOR`: every `/dev/sgN` whose sysfs `device/vendor`
//! starts with `Seagate` and whose `device/model` starts with `FireCuda
//! HDD` and that can be opened read/write. Nothing is sent. (OpenRGB stops
//! at the first missing `sgN`; here all `sgN` nodes of
//! `/sys/class/scsi_generic` are checked.)
//!
//! The device id is `scsi:seagate:firecuda:<wwid>` from the sysfs `wwid`
//! attribute (whitespace replaced by `_`), or `scsi:seagate:firecuda:sgN`
//! when the drive has none.
//!
//! # Protocol
//!
//! One SCSI command per LED, a vendor CDB `D2 'S' 'e' 't' 'L' 'e' 'd' 00 00
//! 30 <length> 00` with a data-out packet; for the static colour:
//!
//! ```text
//! 0E 00 01 09 01 06 <led> 01 <save> <r> <g> <b> FF FF
//! ```
//!
//! `<save>` is 0x00 here. OpenRGB's "Save" sends 0x03 to store the setting
//! in the drive; that is never done. The drive has six LEDs. Colours are
//! plain R, G, B.
//!
//! # Modes
//!
//! The four modes of OpenRGB's constructor, each sent per LED with the same
//! CDB (`<save>` always 0x00; OpenRGB marks all of them
//! `MODE_FLAG_MANUAL_SAVE`, which is not ported):
//!
//! | Mode | Value | Colours | Packet (length) |
//! |---|---|---|---|
//! | Direct | 0x01 | per LED | static, as above (14) |
//! | Flashing | 0x02 | per LED | `10 00 01 09 01 06 <led> 02 00 10 10 <r> <g> <b> FF FF` (16) |
//! | Breathing | 0x03 | per LED | `14 00 01 09 01 06 <led> 03 00 0F 0F 0F 0F <r> <g> <b> FF FF FF 00` (20) |
//! | Spectrum Cycle | 0x05 | random | `0A 00 01 09 01 06 <led> 05 02 B4` (10) |
//!
//! None has a speed, brightness or direction. [`Device::set_mode`] sends
//! one packet per LED like `DeviceUpdateMode`. The Spectrum packet is the
//! same whether OpenRGB saves or not (its `save` argument is ignored), so
//! it is what OpenRGB's live mode path sends; what the 0x02 in the save
//! byte means to the firmware is not documented.
//!
//! Differences from OpenRGB: a command the drive rejects (SCSI status or
//! host status not good) is reported as an error after all six LEDs have
//! been tried; OpenRGB ignores the result.

mod sg_io;

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::sysfs;

use sg_io::{Completion, ScsiDevice};

const VENDOR_PREFIX: &str = "Seagate";
const MODEL_PREFIX: &str = "FireCuda HDD";

const NAME: &str = "Seagate FireCuda HDD";
const LED_COUNT: usize = 6;
const MODE_STATIC: u8 = 0x01;
const MODE_BLINK: u8 = 0x02;
const MODE_BREATHING: u8 = 0x03;
const MODE_SPECTRUM: u8 = 0x05;

const SCSI_GENERIC_CLASS: &str = "/sys/class/scsi_generic";

/// OpenRGB's `scsi_enumerate` filter.
fn is_firecuda(vendor: &str, model: &str) -> bool {
    vendor.starts_with(VENDOR_PREFIX) && model.starts_with(MODEL_PREFIX)
}

/// One `/dev/sgN` node with its sysfs identity.
#[derive(Clone, Debug, PartialEq, Eq)]
struct SgNode {
    index: u32,
    path: PathBuf,
    vendor: String,
    model: String,
    wwid: String,
}

impl SgNode {
    fn stable_id(&self) -> String {
        let suffix = self.wwid.split_whitespace().collect::<Vec<_>>().join("_");

        if suffix.is_empty() {
            format!("scsi:seagate:firecuda:sg{}", self.index)
        } else {
            format!("scsi:seagate:firecuda:{suffix}")
        }
    }

    fn location(&self) -> String {
        format!("SCSI: {}", self.path.display())
    }
}

/// Lists the SCSI generic nodes, sorted by number.
fn enumerate_sg(class_dir: &Path) -> Vec<SgNode> {
    let Ok(entries) = fs::read_dir(class_dir) else {
        return Vec::new();
    };

    let mut nodes: Vec<SgNode> = entries
        .flatten()
        .filter_map(|entry| {
            let file_name = entry.file_name();
            let name = file_name.to_str()?;
            let index = name.strip_prefix("sg")?.parse::<u32>().ok()?;
            let device = entry.path().join("device");

            Some(SgNode {
                index,
                path: PathBuf::from(format!("/dev/{name}")),
                vendor: sysfs::read_string(device.join("vendor"))?,
                model: sysfs::read_string(device.join("model"))?,
                wwid: sysfs::read_string(device.join("wwid")).unwrap_or_default(),
            })
        })
        .collect();

    nodes.sort_by_key(|node| node.index);
    nodes
}

/// CDB of OpenRGB `SendPacket`.
fn command_block(packet_length: u8) -> [u8; 12] {
    [
        0xD2,
        b'S',
        b'e',
        b't',
        b'L',
        b'e',
        b'd',
        0x00,
        0x00,
        0x30,
        packet_length,
        0x00,
    ]
}

/// OpenRGB `SetLEDStatic`.
fn static_packet(led: u8, color: Rgb, save: bool) -> [u8; 14] {
    [
        0x0E,
        0x00,
        0x01,
        0x09,
        0x01,
        0x06,
        led,
        MODE_STATIC,
        if save { 0x03 } else { 0x00 },
        color.r,
        color.g,
        color.b,
        0xFF,
        0xFF,
    ]
}

/// OpenRGB `SetLEDBlink` without saving.
fn blink_packet(led: u8, color: Rgb) -> [u8; 16] {
    [
        0x10, 0x00, 0x01, 0x09, 0x01, 0x06, led, MODE_BLINK, 0x00, 0x10, 0x10, color.r, color.g,
        color.b, 0xFF, 0xFF,
    ]
}

/// OpenRGB `SetLEDBreathing` without saving.
fn breathing_packet(led: u8, color: Rgb) -> [u8; 20] {
    [
        0x14,
        0x00,
        0x01,
        0x09,
        0x01,
        0x06,
        led,
        MODE_BREATHING,
        0x00,
        0x0F,
        0x0F,
        0x0F,
        0x0F,
        color.r,
        color.g,
        color.b,
        0xFF,
        0xFF,
        0xFF,
        0x00,
    ]
}

/// OpenRGB `SetLEDsSpectrum`.
fn spectrum_packet(led: u8) -> [u8; 10] {
    [
        0x0A,
        0x00,
        0x01,
        0x09,
        0x01,
        0x06,
        led,
        MODE_SPECTRUM,
        0x02,
        0xB4,
    ]
}

/// OpenRGB's constructor list.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", u32::from(MODE_STATIC)).with_per_led_colors(),
        ModeInfo::new("Flashing", u32::from(MODE_BLINK)).with_per_led_colors(),
        ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors(),
        ModeInfo::new("Spectrum Cycle", u32::from(MODE_SPECTRUM)).with_random_colors(),
    ]
}

/// The packet of OpenRGB `DeviceUpdateSingleLED` for mode `value`.
fn mode_packet(value: u8, led: u8, color: Rgb) -> Option<Vec<u8>> {
    match value {
        MODE_STATIC => Some(static_packet(led, color, false).to_vec()),
        MODE_BLINK => Some(blink_packet(led, color).to_vec()),
        MODE_BREATHING => Some(breathing_packet(led, color).to_vec()),
        MODE_SPECTRUM => Some(spectrum_packet(led).to_vec()),
        _ => None,
    }
}

/// What the driver needs of a SCSI device.
trait Scsi {
    fn write(&mut self, cdb: &[u8], data: &[u8]) -> io::Result<Completion>;
}

impl Scsi for ScsiDevice {
    fn write(&mut self, cdb: &[u8], data: &[u8]) -> io::Result<Completion> {
        ScsiDevice::write(self, cdb, data)
    }
}

/// Static colours for all LEDs; every LED is tried, the first failure is
/// returned afterwards.
fn write_static(scsi: &mut dyn Scsi, colors: &[Rgb]) -> Result<(), Error> {
    write_mode(scsi, MODE_STATIC, colors)
}

/// OpenRGB `DeviceUpdateLEDs` for mode `value`: one packet per LED; every
/// LED is tried, the first failure is returned afterwards.
fn write_mode(scsi: &mut dyn Scsi, value: u8, colors: &[Rgb]) -> Result<(), Error> {
    let mut first_error: Option<Error> = None;

    for (led, &color) in colors.iter().enumerate() {
        let Some(packet) = mode_packet(value, led as u8, color) else {
            return Err(Error::unsupported(format!(
                "unknown mode value {value:#04x}"
            )));
        };
        let cdb = command_block(packet.len() as u8);

        let result = match scsi.write(&cdb, &packet) {
            Ok(done) if done.is_good() => Ok(()),
            Ok(done) => Err(Error::protocol(format!(
                "LED {led}: the drive rejected the command (SCSI status {:#04x}, host status {:#06x}, driver status {:#06x})",
                done.status, done.host_status, done.driver_status
            ))),
            Err(err) => Err(Error::io(format!("sending the colour of LED {led}"), err)),
        };

        if let Err(err) = result {
            first_error.get_or_insert(err);
        }
    }

    first_error.map_or(Ok(()), Err)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SeagateFirecuda)]
}

struct SeagateFirecuda;

impl Driver for SeagateFirecuda {
    fn name(&self) -> &'static str {
        "seagate_firecuda"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in enumerate_sg(Path::new(SCSI_GENERIC_CLASS)) {
            if !is_firecuda(&node.vendor, &node.model) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let scsi = match ScsiDevice::open(&node.path) {
                Ok(scsi) => scsi,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            devices.push(Box::new(FireCuda {
                info: build_info(&node, self.name()),
                scsi,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &enumerate_sg(Path::new(SCSI_GENERIC_CLASS)))
    }
}

fn build_info(node: &SgNode, driver: &str) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: "Seagate".to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: driver.to_string(),
        zones: vec![ZoneInfo::fixed("LED Strip", LED_COUNT)],
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[SgNode]) -> Option<DeviceConfig> {
    if controller.vendor != "Seagate" {
        return None;
    }

    let location = controller.location.trim();
    let node = nodes
        .iter()
        .find(|node| node.location() == location && is_firecuda(&node.vendor, &node.model))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct FireCuda<S: Scsi> {
    info: DeviceInfo,
    scsi: S,
}

impl<S: Scsi + Send> Device for FireCuda<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::protocol(format!(
                "{NAME} takes {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        write_static(&mut self.scsi, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{NAME} has no mode {index}")))?;

        if colors.len() != LED_COUNT {
            return Err(Error::protocol(format!(
                "{NAME} takes {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        write_mode(&mut self.scsi, mode.value as u8, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};

    #[derive(Default)]
    struct Fake {
        sent: Vec<(Vec<u8>, Vec<u8>)>,
        bad_led: Option<usize>,
    }

    impl Scsi for Fake {
        fn write(&mut self, cdb: &[u8], data: &[u8]) -> io::Result<Completion> {
            let index = self.sent.len();
            self.sent.push((cdb.to_vec(), data.to_vec()));

            Ok(Completion {
                status: if self.bad_led == Some(index) { 2 } else { 0 },
                host_status: 0,
                driver_status: 0,
            })
        }
    }

    fn node(wwid: &str) -> SgNode {
        SgNode {
            index: 3,
            path: PathBuf::from("/dev/sg3"),
            vendor: "Seagate ".into(),
            model: "FireCuda HDD    ".into(),
            wwid: wwid.into(),
        }
    }

    #[test]
    fn detector_filter() {
        assert!(is_firecuda("Seagate ", "FireCuda HDD    "));
        assert!(is_firecuda("Seagate", "FireCuda HDD"));
        assert!(!is_firecuda("Seagate ", "FireCuda 530"));
        assert!(!is_firecuda("ATA     ", "FireCuda HDD"));
        assert!(!is_firecuda("", ""));
    }

    #[test]
    fn packets() {
        assert_eq!(
            command_block(14),
            [0xD2, 0x53, 0x65, 0x74, 0x4C, 0x65, 0x64, 0, 0, 0x30, 14, 0]
        );
        assert_eq!(
            static_packet(2, Rgb::new(1, 2, 3), false),
            [0x0E, 0, 1, 9, 1, 6, 2, 1, 0, 1, 2, 3, 0xFF, 0xFF]
        );
        // The save flag of OpenRGB's "Save" is the only difference
        assert_eq!(static_packet(2, Rgb::new(1, 2, 3), true)[8], 0x03);
    }

    #[test]
    fn writes_one_command_per_led_without_saving() {
        let mut fake = Fake::default();
        let colors: Vec<Rgb> = (0..6).map(|i| Rgb::new(i, 10 + i, 20 + i)).collect();
        write_static(&mut fake, &colors).unwrap();

        assert_eq!(fake.sent.len(), 6);

        for (led, (cdb, data)) in fake.sent.iter().enumerate() {
            assert_eq!(cdb[0], 0xD2);
            assert_eq!(cdb[10], 14);
            assert_eq!(data[6], led as u8);
            assert_eq!(data[8], 0x00);
            assert_eq!(&data[9..12], &[led as u8, 10 + led as u8, 20 + led as u8]);
        }
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            listed,
            [
                ("Direct", 0x01),
                ("Flashing", 0x02),
                ("Breathing", 0x03),
                ("Spectrum Cycle", 0x05)
            ]
        );
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[3].defaults.color_mode, ColorMode::Random);
        assert!(modes.iter().all(|mode| !mode.has_speed()));
    }

    #[test]
    fn effect_packets_match_openrgb() {
        assert_eq!(
            blink_packet(1, Rgb::new(7, 8, 9)),
            [0x10, 0, 1, 9, 1, 6, 1, 0x02, 0, 0x10, 0x10, 7, 8, 9, 0xFF, 0xFF]
        );
        assert_eq!(
            breathing_packet(4, Rgb::new(7, 8, 9)),
            [
                0x14, 0, 1, 9, 1, 6, 4, 0x03, 0, 0x0F, 0x0F, 0x0F, 0x0F, 7, 8, 9, 0xFF, 0xFF, 0xFF,
                0
            ]
        );
        assert_eq!(
            spectrum_packet(5),
            [0x0A, 0, 1, 9, 1, 6, 5, 0x05, 0x02, 0xB4]
        );
    }

    #[test]
    fn set_mode_sends_one_packet_per_led() {
        let mut device = FireCuda {
            info: build_info(&node("x"), "seagate_firecuda"),
            scsi: Fake::default(),
        };
        let modes = mode_list();
        let colors: Vec<Rgb> = (0..6).map(|i| Rgb::new(i, 1, 2)).collect();

        // Breathing, with per-LED colours
        let settings = modes[2].settings(&ModeChoice::new("Breathing"));
        device.set_mode(2, &settings, &colors).unwrap();
        assert_eq!(device.scsi.sent.len(), 6);
        for (led, (cdb, data)) in device.scsi.sent.iter().enumerate() {
            assert_eq!(cdb[10], 20);
            assert_eq!(data.len(), 20);
            assert_eq!(data[6], led as u8);
            assert_eq!(data[7], 0x03);
            assert_eq!(data[8], 0x00);
            assert_eq!(&data[13..16], &[led as u8, 1, 2]);
        }

        // Spectrum Cycle: random colours, the LED colours are not sent
        device.scsi.sent.clear();
        let settings = modes[3].settings(&ModeChoice::new("Spectrum Cycle"));
        device.set_mode(3, &settings, &colors).unwrap();
        assert_eq!(device.scsi.sent.len(), 6);
        assert_eq!(device.scsi.sent[2].1, spectrum_packet(2));

        // Direct is the static colour path
        device.scsi.sent.clear();
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        device.set_mode(0, &settings, &colors).unwrap();
        assert_eq!(device.scsi.sent[1].1, static_packet(1, colors[1], false));

        assert!(device.set_mode(4, &settings, &colors).is_err());
        assert!(device.set_mode(0, &settings, &colors[..2]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..6).map(|i| Rgb::new(i, 1, 2)).collect();
        let new_device = || FireCuda {
            info: build_info(&node("x"), "seagate_firecuda"),
            scsi: Fake::default(),
        };

        let mut fresh = new_device();
        fresh.set_colors(&colors).unwrap();

        // Every `set_colors` sends the static packet to every LED; the
        // drive has no state in the driver, so an effect is always replaced
        for (index, mode) in mode_list().iter().enumerate().skip(1) {
            let mut device = new_device();
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            device.set_mode(index, &settings, &colors).unwrap();
            assert_ne!(device.scsi.sent, fresh.scsi.sent, "{}", mode.name);

            device.scsi.sent.clear();
            device.set_colors(&colors).unwrap();
            assert_eq!(device.scsi.sent, fresh.scsi.sent, "{}", mode.name);
        }
    }

    #[test]
    fn rejected_commands_are_reported_after_all_leds() {
        let mut fake = Fake {
            bad_led: Some(1),
            ..Fake::default()
        };
        let result = write_static(&mut fake, &[Rgb::WHITE; 6]);

        assert!(matches!(result, Err(Error::Protocol(_))));
        assert_eq!(fake.sent.len(), 6);
    }

    #[test]
    fn ids_come_from_the_wwid() {
        assert_eq!(
            node("naa.5000c500abcd1234").stable_id(),
            "scsi:seagate:firecuda:naa.5000c500abcd1234"
        );
        assert_eq!(
            node("t10.ATA     ST2000DX002").stable_id(),
            "scsi:seagate:firecuda:t10.ATA_ST2000DX002"
        );
        assert_eq!(node("").stable_id(), "scsi:seagate:firecuda:sg3");
        assert_eq!(node("").location(), "SCSI: /dev/sg3");
    }

    #[test]
    fn device_takes_six_colours() {
        let mut device = FireCuda {
            info: build_info(&node("x"), "seagate_firecuda"),
            scsi: Fake::default(),
        };

        assert_eq!(device.info().led_count(), 6);
        assert!(device.set_colors(&[Rgb::WHITE; 5]).is_err());
        assert!(device.set_colors(&[Rgb::WHITE; 6]).is_ok());
    }
}
