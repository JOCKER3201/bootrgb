// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ENE RGB controllers in storage devices: the ASUS ROG Strix Arion
//! enclosure (SCSI pass-through) and the XPG Spectrix S40G NVMe drive
//! (NVMe admin pass-through). Ported from OpenRGB's `ROGArionDetect.cpp`,
//! `XPGSpectrixS40GDetect_Linux.cpp` and the matching `ENESMBusInterface_*`
//! classes (release 1.1, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB). The register layer, the
//! colour writes and the lighting modes are those of `ene_smbus` (OpenRGB
//! uses the same `RGBController_ENESMBus` for both): ten modes, no mode 14,
//! effect colours at 0x8160 sent in blocks of up to 24 bytes.
//!
//! Needs the core modules `scsi` and `nvme` (they hold the unsafe ioctl
//! code), which are not part of the stage 1 core.
//!
//! ## ROG Arion
//!
//! Detection (OpenRGB `scsi_enumerate`, no I/O): a `/sys/class/scsi_generic`
//! node whose vendor starts with `ROG` and model with `ESD-S1C`. The
//! enclosure cannot be read, so detection sends nothing; its layout is the
//! one OpenRGB hard-codes (four LEDs, one "SSD" zone). Every register
//! write is one `SG_IO` command: a 16-byte CDB `EC 41 53 <reg hi> <reg lo>
//! 00 ... <len> 00 00` with the data going to the device, at most 24 bytes
//! at a time.
//!
//! ## XPG Spectrix S40G
//!
//! Detection (OpenRGB `DetectSpectrixS40GControllers`): an NVMe controller
//! whose `model` starts with `XPG SPECTRIX S40G`. The version string and the
//! configuration table are then read through vendor admin command 0xFA
//! (register reads, no state change) from the ENE controller at 0x67
//! behind the drive. Writes are admin command 0xFB, at most 24 bytes at a
//! time. OpenRGB does not check the ENE signature there; neither does this
//! driver, but a controller with an unknown version is skipped.
//!
//! The Windows interface (`ENESMBusInterface_SpectrixS40G_Windows`) is not
//! ported. The "save" register value is never written.

use std::io;
use std::path::Path;

use super::ene_smbus::{read_config_table, read_version, EneDevice, Layout, Link, Port};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind};
use crate::nvme::{self, AdminCommand, NvmeDevice, NvmeInfo};
use crate::openrgb::OpenRgbController;
use crate::scsi::{self, ScsiDevice, ScsiInfo};

/// ENE address behind the Spectrix S40G (and the one OpenRGB passes for
/// the Arion).
const ENE_ADDRESS: u8 = 0x67;

const ARION_VENDOR_PREFIX: &str = "ROG";
const ARION_MODEL_PREFIX: &str = "ESD-S1C";
const ARION_NAME: &str = "Asus ROG Strix Arion";
const ARION_MAX_BLOCK: usize = 24;

const SPECTRIX_MODEL_PREFIX: &str = "XPG SPECTRIX S40G";
const SPECTRIX_NAME: &str = "XPG Spectrix S40G";
const SPECTRIX_MAX_BLOCK: usize = 24;

const NVME_OPCODE_READ: u8 = 0xFA;
const NVME_OPCODE_WRITE: u8 = 0xFB;
const NVME_CDW13_READ: u32 = 0x8110_0001;
const NVME_CDW13_WRITE: u32 = 0x0110_0001;
const NVME_CDW13_BLOCK: u32 = 0x0310_0000;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RogArion), Box::new(SpectrixS40g)]
}

// ---------------------------------------------------------------- ROG Arion

/// The 16-byte CDB of one register write.
fn arion_cdb(register: u16, length: u8) -> [u8; 16] {
    let mut cdb = [0u8; 16];
    cdb[0] = 0xEC;
    cdb[1] = 0x41;
    cdb[2] = 0x53;
    cdb[3] = (register >> 8) as u8;
    cdb[4] = register as u8;
    cdb[13] = length;
    cdb
}

struct ArionPort<'a> {
    device: &'a mut ScsiDevice,
}

impl ArionPort<'_> {
    fn send(&mut self, register: u16, bytes: &[u8]) -> io::Result<()> {
        let length = u8::try_from(bytes.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "packet too long"))?;
        self.device.write(bytes, &arion_cdb(register, length))
    }
}

impl Port for ArionPort<'_> {
    fn read_register(&mut self, _register: u16) -> io::Result<u8> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "the ROG Arion cannot be read",
        ))
    }

    fn write_register(&mut self, register: u16, value: u8) -> io::Result<()> {
        self.send(register, &[value])
    }

    fn write_block(&mut self, register: u16, bytes: &[u8]) -> io::Result<()> {
        self.send(register, bytes)
    }

    fn max_block(&self) -> usize {
        ARION_MAX_BLOCK
    }
}

struct ArionLink {
    device: ScsiDevice,
}

impl Link for ArionLink {
    fn run(&mut self, f: &mut dyn FnMut(&mut dyn Port) -> io::Result<()>) -> io::Result<()> {
        f(&mut ArionPort {
            device: &mut self.device,
        })
    }
}

/// `scsi:<wwid>` when the kernel exposes one, else vendor, model and node.
fn scsi_id(info: &ScsiInfo) -> String {
    match &info.wwid {
        Some(wwid) => format!("scsi:{}", wwid.trim()),
        None => format!(
            "scsi:{}:{}:{}",
            info.vendor.trim(),
            info.model.trim(),
            info.path
                .file_name()
                .and_then(|name| name.to_str())
                .unwrap_or("sg")
        ),
    }
}

fn is_arion(info: &ScsiInfo) -> bool {
    info.vendor.starts_with(ARION_VENDOR_PREFIX) && info.model.starts_with(ARION_MODEL_PREFIX)
}

struct RogArion;

impl Driver for RogArion {
    fn name(&self) -> &'static str {
        "ene_rog_arion"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in scsi::enumerate().into_iter().filter(is_arion) {
            if !ctx.claim(info.path.to_string_lossy().into_owned()) {
                continue;
            }

            let device = match ScsiDevice::open(&info.path) {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let layout = Layout::rog_arion();
            let device_info = DeviceInfo {
                id: scsi_id(&info),
                name: ARION_NAME.to_string(),
                vendor: "ASUS".to_string(),
                kind: DeviceKind::Other,
                location: format!("SCSI: {}", info.path.display()),
                driver: self.name().to_string(),
                zones: layout.zone_infos(),
            };

            devices.push(Box::new(EneDevice::new(
                device_info,
                layout,
                Box::new(ArionLink { device }),
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_scsi(controller, &scsi::enumerate())
    }
}

fn import_scsi(controller: &OpenRgbController, nodes: &[ScsiInfo]) -> Option<DeviceConfig> {
    if controller.name != ARION_NAME {
        return None;
    }

    let path = controller.location.strip_prefix("SCSI: ")?.trim();
    let node = nodes
        .iter()
        .find(|node| is_arion(node) && node.path == Path::new(path))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(scsi_id(node), ARION_NAME, colors))
}

// -------------------------------------------------------- XPG Spectrix S40G

fn register_cdw12(register: u16, address: u8) -> u32 {
    (u32::from(register.swap_bytes()) << 16) | (u32::from(address) << 1)
}

fn spectrix_read_command(address: u8, register: u16) -> AdminCommand {
    AdminCommand {
        opcode: NVME_OPCODE_READ,
        cdw12: register_cdw12(register, address),
        cdw13: NVME_CDW13_READ,
        ..AdminCommand::default()
    }
}

fn spectrix_write_command(address: u8, register: u16) -> AdminCommand {
    AdminCommand {
        opcode: NVME_OPCODE_WRITE,
        cdw12: register_cdw12(register, address),
        cdw13: NVME_CDW13_WRITE,
        ..AdminCommand::default()
    }
}

fn spectrix_block_command(address: u8, register: u16, length: usize) -> AdminCommand {
    AdminCommand {
        opcode: NVME_OPCODE_WRITE,
        cdw12: register_cdw12(register, address),
        cdw13: NVME_CDW13_BLOCK | length as u32,
        ..AdminCommand::default()
    }
}

struct SpectrixPort<'a> {
    device: &'a mut NvmeDevice,
}

impl Port for SpectrixPort<'_> {
    fn read_register(&mut self, register: u16) -> io::Result<u8> {
        let mut data = [0u8; 1];
        self.device
            .admin_passthru(&spectrix_read_command(ENE_ADDRESS, register), &mut data)?;
        Ok(data[0])
    }

    fn write_register(&mut self, register: u16, value: u8) -> io::Result<()> {
        let mut data = [value];
        self.device
            .admin_passthru(&spectrix_write_command(ENE_ADDRESS, register), &mut data)
            .map(|_| ())
    }

    fn write_block(&mut self, register: u16, bytes: &[u8]) -> io::Result<()> {
        let mut data = bytes.to_vec();
        self.device
            .admin_passthru(
                &spectrix_block_command(ENE_ADDRESS, register, bytes.len()),
                &mut data,
            )
            .map(|_| ())
    }

    fn max_block(&self) -> usize {
        SPECTRIX_MAX_BLOCK
    }
}

struct SpectrixLink {
    device: NvmeDevice,
}

impl Link for SpectrixLink {
    fn run(&mut self, f: &mut dyn FnMut(&mut dyn Port) -> io::Result<()>) -> io::Result<()> {
        f(&mut SpectrixPort {
            device: &mut self.device,
        })
    }
}

/// `nvme:<serial>`, or the node name when the drive has no serial.
fn nvme_id(info: &NvmeInfo) -> String {
    if info.serial.is_empty() {
        format!(
            "nvme:{}",
            info.path
                .file_name()
                .and_then(|name| name.to_str())
                .unwrap_or("nvme")
        )
    } else {
        format!("nvme:{}", info.serial)
    }
}

fn is_spectrix(info: &NvmeInfo) -> bool {
    info.model.starts_with(SPECTRIX_MODEL_PREFIX)
}

struct SpectrixS40g;

impl Driver for SpectrixS40g {
    fn name(&self) -> &'static str {
        "ene_xpg_spectrix_s40g"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in nvme::enumerate().into_iter().filter(is_spectrix) {
            if !ctx.claim(info.path.to_string_lossy().into_owned()) {
                continue;
            }

            let mut device = match NvmeDevice::open(&info.path) {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let layout = {
                let mut port = SpectrixPort {
                    device: &mut device,
                };
                let read = read_version(&mut port)
                    .and_then(|version| read_config_table(&mut port).map(|table| (version, table)));

                match read {
                    Ok((version, table)) => Layout::from_table(&version, &table, None),
                    Err(err) => {
                        ctx.log(format!(
                            "reading the ENE controller of {} failed: {err}",
                            info.path.display()
                        ));
                        continue;
                    }
                }
            };

            let layout = match layout {
                Ok(layout) => layout,
                Err(skip) => {
                    ctx.log(format!("{} skipped: {skip:?}", info.path.display()));
                    continue;
                }
            };

            let device_info = DeviceInfo {
                id: nvme_id(&info),
                name: SPECTRIX_NAME.to_string(),
                vendor: "XPG".to_string(),
                kind: DeviceKind::Other,
                location: format!(
                    "NVMe: {}, controller {}",
                    info.path.display(),
                    layout.version
                ),
                driver: self.name().to_string(),
                zones: layout.zone_infos(),
            };

            devices.push(Box::new(EneDevice::new(
                device_info,
                layout,
                Box::new(SpectrixLink { device }),
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_nvme(controller, &nvme::enumerate())
    }
}

fn import_nvme(controller: &OpenRgbController, nodes: &[NvmeInfo]) -> Option<DeviceConfig> {
    if controller.name != SPECTRIX_NAME {
        return None;
    }

    let location = controller.location.strip_prefix("NVMe: ")?.trim();
    let node = nodes
        .iter()
        .find(|node| is_spectrix(node) && node.path == Path::new(location))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(nvme_id(node), SPECTRIX_NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::Rgb;
    use crate::openrgb;
    use std::path::PathBuf;

    fn scsi_node(path: &str, vendor: &str, model: &str, wwid: Option<&str>) -> ScsiInfo {
        ScsiInfo {
            path: PathBuf::from(path),
            vendor: vendor.to_string(),
            model: model.to_string(),
            wwid: wwid.map(str::to_string),
        }
    }

    #[test]
    fn arion_cdb_layout() {
        let cdb = arion_cdb(0x8100, 12);
        assert_eq!(
            cdb,
            [0xEC, 0x41, 0x53, 0x81, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 12, 0, 0]
        );
        assert_eq!(arion_cdb(0x80A0, 1)[3..5], [0x80, 0xA0]);
    }

    #[test]
    fn arion_matching_follows_openrgb_prefixes() {
        assert!(is_arion(&scsi_node(
            "/dev/sg3",
            "ROG     ",
            "ESD-S1C        ",
            None
        )));
        assert!(!is_arion(&scsi_node(
            "/dev/sg3", "ASUS    ", "ESD-S1C", None
        )));
        assert!(!is_arion(&scsi_node("/dev/sg3", "ROG", "ESD-S1D", None)));
    }

    #[test]
    fn spectrix_commands_match_openrgb() {
        // register 0x8020 is sent byte-swapped (0x2080) above the address
        let read = spectrix_read_command(0x67, 0x8020);
        assert_eq!(read.opcode, 0xFA);
        assert_eq!(read.cdw12, 0x2080_00CE);
        assert_eq!(read.cdw13, 0x8110_0001);

        let write = spectrix_write_command(0x67, 0x80A0);
        assert_eq!(write.opcode, 0xFB);
        assert_eq!(write.cdw12, 0xA080_00CE);
        assert_eq!(write.cdw13, 0x0110_0001);

        let block = spectrix_block_command(0x67, 0x8100, 12);
        assert_eq!(block.opcode, 0xFB);
        assert_eq!(block.cdw12, 0x0081_00CE);
        assert_eq!(block.cdw13, 0x0310_000C);
    }

    #[test]
    fn spectrix_matching_uses_the_model_prefix() {
        let node = |model: &str| NvmeInfo {
            path: PathBuf::from("/dev/nvme1"),
            model: model.to_string(),
            serial: "S1".to_string(),
        };

        assert!(is_spectrix(&node(
            "XPG SPECTRIX S40G                        "
        )));
        assert!(!is_spectrix(&node("XPG GAMMIX S70")));
    }

    #[test]
    fn ids_are_stable() {
        let with_wwid = scsi_node("/dev/sg3", "ROG", "ESD-S1C", Some("t10.ROG ESD-S1C 42 "));
        let without = scsi_node("/dev/sg3", "ROG     ", "ESD-S1C   ", None);
        assert_eq!(scsi_id(&with_wwid), "scsi:t10.ROG ESD-S1C 42");
        assert_eq!(scsi_id(&without), "scsi:ROG:ESD-S1C:sg3");

        let mut drive = NvmeInfo {
            path: PathBuf::from("/dev/nvme1"),
            model: String::new(),
            serial: "ABC".to_string(),
        };
        assert_eq!(nvme_id(&drive), "nvme:ABC");
        drive.serial.clear();
        assert_eq!(nvme_id(&drive), "nvme:nvme1");
    }

    #[test]
    fn imports_storage_controllers_by_node() {
        let profile = r#"{"controllers": [
            {"name": "Asus ROG Strix Arion", "location": "SCSI: /dev/sg3", "active_mode": 0,
             "modes": [{"name": "Direct"}], "colors": [255, 255, 255, 255]},
            {"name": "XPG Spectrix S40G", "location": "NVMe: /dev/nvme1", "active_mode": 0,
             "modes": [{"name": "Direct"}], "colors": [65280]}
        ]}"#;
        let profile = openrgb::parse_profile(profile).unwrap();

        let scsi_nodes = [scsi_node("/dev/sg3", "ROG", "ESD-S1C", Some("w"))];
        let config = import_scsi(&profile[0], &scsi_nodes).unwrap();
        assert_eq!(config.id, "scsi:w");
        assert_eq!(config.colors.len(), 4);
        assert!(import_scsi(&profile[0], &[]).is_none());
        assert!(import_scsi(&profile[1], &scsi_nodes).is_none());

        let nvme_nodes = [NvmeInfo {
            path: PathBuf::from("/dev/nvme1"),
            model: "XPG SPECTRIX S40G".to_string(),
            serial: "XYZ".to_string(),
        }];
        let config = import_nvme(&profile[1], &nvme_nodes).unwrap();
        assert_eq!(config.id, "nvme:XYZ");
        assert_eq!(config.colors, [Rgb::new(0, 255, 0)]);
        assert!(import_nvme(&profile[1], &[]).is_none());
    }

    #[test]
    fn registers_both_drivers() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["ene_rog_arion", "ene_xpg_spectrix_s40g"]);
    }

    #[test]
    fn arion_modes_are_the_ene_table() {
        let layout = Layout::rog_arion();
        let modes = super::super::ene_smbus::mode_list(layout.supports_mode_14);

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 10);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[9].name, "Random Flicker");
    }
}
