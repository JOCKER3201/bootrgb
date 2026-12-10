// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA GeForce GTX 10 series (GP102/GP104) graphics cards with the EVGA
//! LED controller, lit through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `EVGAGP102GPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; original
//! driver by Fabricio Murta): the eight PCI registrations, the three zone
//! controllers, the register map and the command handshake.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, ignored address 0x00):
//! an adapter whose PCI ids match one of the cards below exactly and whose
//! OpenRGB `port_id` is 1 (`NVIDIA i2c adapter 1`). On such an adapter each
//! of the three zone controllers is probed by reading register 0x04 of its
//! address (up to three times) and must answer 0x1F or 0x91:
//!
//! | Zone | Address | Cards |
//! |---|---|---|
//! | Nameplate | 0x4A | all |
//! | Backplate | 0x2A | GTX 1080 Ti K|NGP|N |
//! | Backplate | 0x4F | GTX 1080 Ti FTW3 |
//!
//! Detection only reads. The card becomes one device with one zone (one
//! LED) per controller that answered.
//!
//! Writes happen in [`Device::set_colors`]. For every zone controller the
//! mode register 0x0C is set to 0x01 (OpenRGB's "Direct"/custom mode), then
//! the colour handshake runs: command register 0x0E gets 0xE5 (begin) and
//! 0xE9 (colour), register 0x0E must read back the controller's "ready"
//! value, the three colour registers get red, green and blue, command 0xE0
//! (end) is written and register 0x0E is read once more (OpenRGB only
//! warns when it is not the "clear" value; so does this driver, silently).
//! A controller that does not acknowledge the command is reported as an
//! error and its colour registers are not touched. There is no save command
//! on this controller (OpenRGB's `SaveSettings` is an empty stub) and none
//! is sent.
//!
//! Modes (OpenRGB's two, in its order): "Off" (value 0) and "Direct"
//! (value 1, per-LED colour). `set_mode` ports `DeviceUpdateMode`: it
//! writes the mode value to register 0x0C of every zone controller, Off
//! 0x00; Direct does what `set_colors` does (mode 0x01 and the colours).
//! Neither mode has a speed, brightness or direction.
//!
//! Differences from OpenRGB: the device id uses address 0x00 (the address
//! OpenRGB registers) so it does not change when a zone controller fails to
//! answer once; the mode register read at start-up (only used to preselect
//! the GUI mode) is not done.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, Bus, SharedBus};

const DRIVER_NAME: &str = "evga_gp102";

const EVGA_SUB_VEN: u16 = 0x3842;

/// The NVIDIA adapter that carries the LED controllers (`port_id`).
const GPU_PORT_ID: u16 = 1;

const REG_VALID: u8 = 0x04;
const REG_MODE: u8 = 0x0C;
const REG_CMD: u8 = 0x0E;

/// OpenRGB `EVGA_GP102_MODE_OFF`.
const MODE_OFF: u8 = 0x00;
/// OpenRGB `EVGA_GP102_MODE_CUSTOM`.
const MODE_CUSTOM: u8 = 0x01;

const CMD_BEGIN: u8 = 0xE5;
const CMD_COLOR: u8 = 0xE9;
const CMD_END: u8 = 0xE0;

/// Answers of [`REG_VALID`] that identify a zone controller.
const VALID_ANSWERS: [u8; 2] = [0x1F, 0x91];
const PROBE_ATTEMPTS: usize = 3;

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

const MODELS: [Model; 8] = [
    Model {
        name: "EVGA GeForce GTX 1070 FTW2 Gaming",
        device: 0x1B81,
        subsystem_device: 0x6676,
    },
    Model {
        name: "EVGA GeForce GTX 1080 FTW2 Gaming",
        device: 0x1B80,
        subsystem_device: 0x6686,
    },
    Model {
        name: "EVGA GeForce GTX 1080 FTW2 11G",
        device: 0x1B80,
        subsystem_device: 0x6687,
    },
    Model {
        name: "EVGA GeForce GTX 1080 FTW2 DT",
        device: 0x1B80,
        subsystem_device: 0x6684,
    },
    Model {
        name: "EVGA GeForce GTX 1080 Ti SC2 Gaming",
        device: 0x1B06,
        subsystem_device: 0x6593,
    },
    Model {
        name: "EVGA GeForce GTX 1080 Ti FTW3",
        device: 0x1B06,
        subsystem_device: 0x6696,
    },
    Model {
        name: "EVGA GeForce GTX 1080 Ti FTW3 Hybrid",
        device: 0x1B06,
        subsystem_device: 0x6698,
    },
    Model {
        name: "EVGA GeForce GTX 1080 Ti K|NGP|N",
        device: 0x1B06,
        subsystem_device: 0x6798,
    },
];

impl Model {
    fn matches(&self, adapter: &smbus::AdapterInfo) -> bool {
        adapter.port_id == GPU_PORT_ID
            && adapter.matches_pci(NVIDIA_VEN, self.device, EVGA_SUB_VEN, self.subsystem_device)
    }

    /// `i2c-pci:` id with OpenRGB's registered address 0x00.
    fn device_id(&self) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x00",
            NVIDIA_VEN, self.device, EVGA_SUB_VEN, self.subsystem_device
        )
    }
}

/// One LED controller of a card (OpenRGB `zoneinfo`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ZoneDef {
    name: &'static str,
    address: u8,
    /// Red, green and blue registers.
    color_registers: [u8; 3],
    /// Value of [`REG_CMD`] after the colour command was accepted.
    resp_ready: u8,
    /// Value of [`REG_CMD`] after the end command.
    resp_clear: u8,
}

const ZONES: [ZoneDef; 3] = [
    ZoneDef {
        name: "Nameplate",
        address: 0x4A,
        color_registers: [0x09, 0x0A, 0x0B],
        resp_ready: 0x03,
        resp_clear: 0x00,
    },
    // GTX 1080 Ti K|NGP|N
    ZoneDef {
        name: "Backplate",
        address: 0x2A,
        color_registers: [0x30, 0x31, 0x32],
        resp_ready: 0xE9,
        resp_clear: 0xE0,
    },
    // GTX 1080 Ti FTW3
    ZoneDef {
        name: "Backplate",
        address: 0x4F,
        color_registers: [0x30, 0x31, 0x32],
        resp_ready: 0x03,
        resp_clear: 0x00,
    },
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvgaGp102)]
}

/// The register accesses the driver needs, so the handshake can be tested
/// without hardware.
trait Port {
    fn read(&mut self, address: u8, register: u8) -> io::Result<u8>;
    fn write(&mut self, address: u8, register: u8, value: u8) -> io::Result<()>;
}

impl Port for Bus {
    fn read(&mut self, address: u8, register: u8) -> io::Result<u8> {
        self.read_byte_data(address, register)
    }

    fn write(&mut self, address: u8, register: u8, value: u8) -> io::Result<()> {
        self.write_byte_data(address, register, value)
    }
}

/// OpenRGB `IsValid`: the zone controller answers its identification
/// register with one of the known values within three reads. A failing
/// read counts as a wrong answer.
fn is_valid(port: &mut dyn Port, zone: &ZoneDef) -> bool {
    (0..PROBE_ATTEMPTS).any(|_| {
        port.read(zone.address, REG_VALID)
            .is_ok_and(|answer| VALID_ANSWERS.contains(&answer))
    })
}

/// How the colour handshake of one zone ended.
#[derive(Debug, PartialEq, Eq)]
enum Handshake {
    Done,
    /// The controller did not answer the colour command with its ready
    /// value (the value read is given); nothing was written to the colour
    /// registers.
    NotAcknowledged(u8),
    /// The colours were written, but the controller did not return to its
    /// clear value afterwards (OpenRGB only logs a warning).
    NotCleared(u8),
}

/// OpenRGB `SetMode` for one zone controller.
fn write_mode(port: &mut dyn Port, zone: &ZoneDef, mode: u8) -> io::Result<()> {
    port.write(zone.address, REG_MODE, mode)
}

/// OpenRGB `SetColor` for one zone controller.
fn set_color(port: &mut dyn Port, zone: &ZoneDef, color: Rgb) -> io::Result<Handshake> {
    port.write(zone.address, REG_CMD, CMD_BEGIN)?;
    port.write(zone.address, REG_CMD, CMD_COLOR)?;

    let answer = port.read(zone.address, REG_CMD)?;

    if answer != zone.resp_ready {
        return Ok(Handshake::NotAcknowledged(answer));
    }

    for (register, value) in zone.color_registers.iter().zip([color.r, color.g, color.b]) {
        port.write(zone.address, *register, value)?;
    }

    port.write(zone.address, REG_CMD, CMD_END)?;

    let answer = port.read(zone.address, REG_CMD)?;

    if answer == zone.resp_clear {
        Ok(Handshake::Done)
    } else {
        Ok(Handshake::NotCleared(answer))
    }
}

/// Direct mode on every zone controller, then one colour per zone.
fn apply_colors(port: &mut dyn Port, zones: &[ZoneDef], colors: &[Rgb]) -> Result<(), Error> {
    for zone in zones {
        write_mode(port, zone, MODE_CUSTOM)
            .map_err(|err| Error::io(format!("setting the mode of the {} zone", zone.name), err))?;
    }

    for (zone, &color) in zones.iter().zip(colors) {
        let result = set_color(port, zone, color).map_err(|err| {
            Error::io(format!("writing the colour of the {} zone", zone.name), err)
        })?;

        if let Handshake::NotAcknowledged(answer) = result {
            return Err(Error::protocol(format!(
                "the {} zone (0x{:02x}) did not acknowledge the colour command (read 0x{answer:02x})",
                zone.name, zone.address
            )));
        }
    }

    Ok(())
}

/// OpenRGB's mode list (`RGBController_EVGAGP102`).
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", u32::from(MODE_OFF)),
        ModeInfo::new("Direct", u32::from(MODE_CUSTOM)).with_per_led_colors(),
    ]
}

/// OpenRGB `DeviceUpdateMode` for the mode `index` of [`mode_list`]: the
/// mode register of every zone controller. Direct is the colour path.
fn apply_mode(
    port: &mut dyn Port,
    zones: &[ZoneDef],
    index: usize,
    colors: &[Rgb],
) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode number {index}")))?;

    if mode.value == u32::from(MODE_CUSTOM) {
        return apply_colors(port, zones, colors);
    }

    for zone in zones {
        write_mode(port, zone, mode.value as u8).map_err(|err| {
            Error::io(
                format!("setting the {} mode of the {} zone", mode.name, zone.name),
                err,
            )
        })?;
    }

    Ok(())
}

struct EvgaGp102;

impl EvgaGp102 {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<EvgaGpu> {
        let answering: Vec<ZoneDef> = {
            let mut bus = smbus::lock(&adapter.bus);
            ZONES
                .iter()
                .filter(|zone| is_valid(&mut *bus, zone))
                .copied()
                .collect()
        };

        let zones: Vec<ZoneDef> = answering
            .into_iter()
            .filter(|zone| {
                ctx.claim(format!(
                    "i2c-{}:0x{:02x}",
                    adapter.info.number, zone.address
                ))
            })
            .collect();

        if zones.is_empty() {
            return None;
        }

        let addresses: Vec<String> = zones
            .iter()
            .map(|zone| format!("0x{:02x}", zone.address))
            .collect();

        let info = DeviceInfo {
            id: id::i2c_pci(&adapter.info, 0x00),
            name: model.name.to_string(),
            vendor: "EVGA".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), addresses {}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                addresses.join(", ")
            ),
            driver: DRIVER_NAME.to_string(),
            zones: zones
                .iter()
                .map(|zone| ZoneInfo::fixed(zone.name, 1))
                .collect(),
        };

        Some(EvgaGpu {
            info,
            bus: adapter.bus.clone(),
            zones,
        })
    }
}

impl Driver for EvgaGp102 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<EvgaGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, model) {
                    // Two identical cards share their PCI ids
                    let same = found
                        .iter()
                        .filter(|other| other.info.name == gpu.info.name)
                        .count();

                    if same > 0 {
                        gpu.info.id = format!("{}#{}", gpu.info.id, same + 1);
                    }

                    ctx.log(format!(
                        "{}: {} zone controller(s) on {}",
                        model.name,
                        gpu.zones.len(),
                        adapter.info.name
                    ));
                    found.push(gpu);
                }
            }
        }

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let model = MODELS.iter().find(|model| model.name == controller.name)?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(model.device_id(), model.name, colors))
    }
}

/// A detected card.
struct EvgaGpu {
    info: DeviceInfo,
    bus: SharedBus,
    /// The controllers that answered, in zone order.
    zones: Vec<ZoneDef>,
}

impl Device for EvgaGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.zones.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.zones.len(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        apply_colors(&mut *bus, &self.zones, colors)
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
        if colors.len() != self.zones.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.zones.len(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        apply_mode(&mut *bus, &self.zones, index, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};
    use crate::openrgb;
    use std::collections::HashMap;

    /// A scripted bus: reads come from a map (or a queue per register),
    /// writes are recorded.
    #[derive(Default)]
    struct Fake {
        /// `(address, register)` -> answers; the last one repeats.
        reads: HashMap<(u8, u8), Vec<io::Result<u8>>>,
        read_counts: HashMap<(u8, u8), usize>,
        writes: Vec<(u8, u8, u8)>,
    }

    impl Fake {
        fn answer(mut self, address: u8, register: u8, values: &[u8]) -> Fake {
            self.reads
                .insert((address, register), values.iter().map(|&v| Ok(v)).collect());
            self
        }
    }

    impl Port for Fake {
        fn read(&mut self, address: u8, register: u8) -> io::Result<u8> {
            let key = (address, register);
            let count = self.read_counts.entry(key).or_insert(0);
            let index = *count;
            *count += 1;

            match self.reads.get(&key) {
                Some(answers) if !answers.is_empty() => {
                    match &answers[index.min(answers.len() - 1)] {
                        Ok(value) => Ok(*value),
                        Err(_) => Err(io::Error::other("nak")),
                    }
                }
                _ => Err(io::Error::other("no ack")),
            }
        }

        fn write(&mut self, address: u8, register: u8, value: u8) -> io::Result<()> {
            self.writes.push((address, register, value));
            Ok(())
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        assert_eq!(MODELS.len(), 8);
        let pairs: Vec<(u16, u16)> = MODELS
            .iter()
            .map(|model| (model.device, model.subsystem_device))
            .collect();
        assert_eq!(
            pairs,
            [
                (0x1B81, 0x6676),
                (0x1B80, 0x6686),
                (0x1B80, 0x6687),
                (0x1B80, 0x6684),
                (0x1B06, 0x6593),
                (0x1B06, 0x6696),
                (0x1B06, 0x6698),
                (0x1B06, 0x6798),
            ]
        );
        assert_eq!(MODELS[5].device_id(), "i2c-pci:10de:1b06:3842:6696:0x00");
    }

    #[test]
    fn matches_only_port_one_with_exact_ids() {
        let mut info = smbus::AdapterInfo {
            number: 3,
            name: "NVIDIA i2c adapter 1 at 1:00.0".to_string(),
            dev_path: "/dev/i2c-3".into(),
            pci_vendor: NVIDIA_VEN,
            pci_device: 0x1B06,
            pci_subsystem_vendor: EVGA_SUB_VEN,
            pci_subsystem_device: 0x6696,
            port_id: 1,
        };
        assert!(MODELS[5].matches(&info));
        assert!(!MODELS[6].matches(&info));
        info.port_id = 0;
        assert!(!MODELS[5].matches(&info));
    }

    #[test]
    fn zone_table_matches_openrgb() {
        assert_eq!(ZONES[0].address, 0x4A);
        assert_eq!(ZONES[0].color_registers, [0x09, 0x0A, 0x0B]);
        assert_eq!((ZONES[0].resp_ready, ZONES[0].resp_clear), (0x03, 0x00));
        assert_eq!(ZONES[1].address, 0x2A);
        assert_eq!((ZONES[1].resp_ready, ZONES[1].resp_clear), (0xE9, 0xE0));
        assert_eq!(ZONES[2].address, 0x4F);
        assert_eq!(ZONES[2].color_registers, [0x30, 0x31, 0x32]);
    }

    #[test]
    fn identification_accepts_both_answers_and_retries() {
        let mut fake = Fake::default().answer(0x4A, REG_VALID, &[0x1F]);
        assert!(is_valid(&mut fake, &ZONES[0]));

        let mut fake = Fake::default().answer(0x4A, REG_VALID, &[0x91]);
        assert!(is_valid(&mut fake, &ZONES[0]));

        // Third read is the first good one
        let mut fake = Fake::default().answer(0x4A, REG_VALID, &[0x00, 0xFF, 0x1F]);
        assert!(is_valid(&mut fake, &ZONES[0]));
        assert_eq!(fake.read_counts[&(0x4A, REG_VALID)], 3);

        // Four wrong reads are never made
        let mut fake = Fake::default().answer(0x4A, REG_VALID, &[0x00, 0x00, 0x00, 0x1F]);
        assert!(!is_valid(&mut fake, &ZONES[0]));
        assert_eq!(fake.read_counts[&(0x4A, REG_VALID)], 3);

        // Nothing at the address
        let mut fake = Fake::default();
        assert!(!is_valid(&mut fake, &ZONES[1]));
        assert!(fake.writes.is_empty());
    }

    #[test]
    fn colour_handshake_is_written_like_openrgb() {
        let mut fake = Fake::default().answer(0x4A, REG_CMD, &[0x03, 0x00]);
        let result = set_color(&mut fake, &ZONES[0], Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(result, Handshake::Done);
        assert_eq!(
            fake.writes,
            [
                (0x4A, 0x0E, 0xE5),
                (0x4A, 0x0E, 0xE9),
                (0x4A, 0x09, 1),
                (0x4A, 0x0A, 2),
                (0x4A, 0x0B, 3),
                (0x4A, 0x0E, 0xE0),
            ]
        );
    }

    #[test]
    fn unacknowledged_command_leaves_the_colour_registers_alone() {
        let mut fake = Fake::default().answer(0x4F, REG_CMD, &[0x77]);
        let result = set_color(&mut fake, &ZONES[2], Rgb::WHITE).unwrap();

        assert_eq!(result, Handshake::NotAcknowledged(0x77));
        assert_eq!(fake.writes.len(), 2);
        assert!(fake
            .writes
            .iter()
            .all(|&(_, register, _)| register == REG_CMD));
    }

    #[test]
    fn a_missing_clear_is_not_an_error() {
        let mut fake = Fake::default().answer(0x2A, REG_CMD, &[0xE9, 0x12]);
        let result = set_color(&mut fake, &ZONES[1], Rgb::BLACK).unwrap();
        assert_eq!(result, Handshake::NotCleared(0x12));
        assert_eq!(fake.writes.len(), 6);
    }

    #[test]
    fn apply_sets_the_mode_on_every_zone_first() {
        let zones = [ZONES[0], ZONES[2]];
        let mut fake = Fake::default().answer(0x4A, REG_CMD, &[0x03, 0x00]).answer(
            0x4F,
            REG_CMD,
            &[0x03, 0x00],
        );

        apply_colors(&mut fake, &zones, &[Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)]).unwrap();

        assert_eq!(fake.writes[0], (0x4A, REG_MODE, 1));
        assert_eq!(fake.writes[1], (0x4F, REG_MODE, 1));
        assert_eq!(fake.writes[2], (0x4A, REG_CMD, CMD_BEGIN));
        assert!(fake.writes.contains(&(0x4F, 0x30, 6)));
        assert!(fake.writes.contains(&(0x4F, 0x32, 4)));
        assert_eq!(fake.writes.len(), 2 + 6 + 6);
    }

    #[test]
    fn apply_reports_an_unacknowledged_zone() {
        let zones = [ZONES[0]];
        let mut fake = Fake::default().answer(0x4A, REG_CMD, &[0x55]);
        let err = apply_colors(&mut fake, &zones, &[Rgb::WHITE]).unwrap_err();
        assert!(matches!(err, Error::Protocol(_)));
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "EVGA GeForce GTX 1080 Ti FTW3", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "", "colors": [65280, 255]},
            {"name": "EVGA GeForce RTX 3080", "location": "I2C: x (/dev/i2c-1), address 0x49",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:1b06:3842:6696:0x00");
        assert_eq!(devices[0].name, "EVGA GeForce GTX 1080 Ti FTW3");
        assert_eq!(
            devices[0].colors,
            vec![Rgb::new(0, 255, 0), Rgb::new(255, 0, 0)]
        );
        assert_eq!(result.skipped.len(), 1);
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        assert_eq!(modes.len(), 2);
        assert_eq!((modes[0].name.as_str(), modes[0].value), ("Off", 0));
        assert_eq!((modes[1].name.as_str(), modes[1].value), ("Direct", 1));
        assert_eq!(modes[0].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::PerLed);
        assert!(modes.iter().all(|mode| !mode.has_speed()
            && !mode.has_brightness()
            && !mode.saves_automatically()));
    }

    #[test]
    fn off_writes_only_the_mode_register_of_every_zone() {
        let zones = [ZONES[0], ZONES[1]];
        let mut fake = Fake::default();

        apply_mode(&mut fake, &zones, 0, &[Rgb::WHITE, Rgb::WHITE]).unwrap();

        assert_eq!(fake.writes, [(0x4A, REG_MODE, 0), (0x2A, REG_MODE, 0)]);
    }

    #[test]
    fn direct_is_the_colour_path() {
        let zones = [ZONES[0], ZONES[2]];
        let colors = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];
        let script = |fake: Fake| {
            fake.answer(0x4A, REG_CMD, &[0x03, 0x00])
                .answer(0x4F, REG_CMD, &[0x03, 0x00])
        };

        let mut expected = script(Fake::default());
        apply_colors(&mut expected, &zones, &colors).unwrap();

        let mut fake = script(Fake::default());
        apply_mode(&mut fake, &zones, 1, &colors).unwrap();

        assert_eq!(fake.writes, expected.writes);
        assert_eq!(fake.writes[0], (0x4A, REG_MODE, 1));
    }

    /// The colour path keeps no state: after Off, `apply_colors` writes the
    /// custom mode to every zone controller again, then the colours, exactly
    /// as on a fresh card.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let zones = [ZONES[0], ZONES[1]];
        let colors = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];
        let script = |fake: Fake| {
            fake.answer(0x4A, REG_CMD, &[0x03, 0x00])
                .answer(0x2A, REG_CMD, &[0xE9, 0xE0])
        };

        let mut fresh = script(Fake::default());
        apply_colors(&mut fresh, &zones, &colors).unwrap();
        assert_eq!(fresh.writes[0], (0x4A, REG_MODE, MODE_CUSTOM));
        assert_eq!(fresh.writes[1], (0x2A, REG_MODE, MODE_CUSTOM));

        let mut fake = script(Fake::default());
        apply_mode(&mut fake, &zones, 0, &colors).unwrap();
        let before = fake.writes.len();
        apply_colors(&mut fake, &zones, &colors).unwrap();

        assert_eq!(
            fake.writes[..before],
            [(0x4A, REG_MODE, 0), (0x2A, REG_MODE, 0)]
        );
        assert_eq!(fake.writes[before..], fresh.writes[..]);
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut fake = Fake::default();
        assert!(apply_mode(&mut fake, &[ZONES[0]], 2, &[Rgb::WHITE]).is_err());
        assert!(fake.writes.is_empty());
    }
}
