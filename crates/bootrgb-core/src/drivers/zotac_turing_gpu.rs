// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ZOTAC GAMING GeForce RTX 20 series (Turing) graphics cards, lit through
//! the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB release 1.1, `Controllers/ZotacTuringGPUController`
//! (David Henry, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! the four registered cards, the packet layout and the readback quirk.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_I2C_PCI_DETECTOR` (address 0x49 on an adapter whose PCI
//! vendor, device, subsystem vendor and subsystem device match one of the
//! cards below exactly). The card has no identification register, so
//! OpenRGB's test is a write: the 8-byte block
//! `A0 F1 01 00 00 00 00 00` ("enable the RGB controller", `F1 00`
//! disables it) is sent with a plain I2C write, and the card counts as
//! found when the write is acknowledged. This write is kept exactly (same
//! bytes, same address, same adapters) because there is nothing to read
//! instead. It changes the controller's enable state, not its colour.
//!
//! In a dry run ([`DetectContext::dry_run`]) the write is replaced by a
//! plain 32-byte I2C read of the colour/mode block (the read OpenRGB makes
//! after every colour write); the card is accepted when the read succeeds.
//!
//! # Colours
//!
//! One zone with one LED ("GPU Zone"). [`Device::set_colors`] uses
//! OpenRGB's "Direct" mode, which is the firmware's static mode (value
//! 0x00): `A0 00 <mode> <r> <g> <b> 00 <speed>` as one I2C write, then the
//! block is read back. OpenRGB notes that skipping the readback hangs the
//! controller when the mode changes, so it is always done; a failing
//! readback is ignored like in OpenRGB. There is no save or flash command
//! on this controller and none is sent.
//!
//! # Lighting modes
//!
//! OpenRGB's five modes: Direct (0x00), Flashing (0x01), Rainbow Wave
//! (0x02), Breathing (0x03) and Spectrum Cycle (0x04). `set_mode` sends the
//! same packet as `set_colors` with the mode value and the speed
//! (`A0 00 <mode> <r> <g> <b> 00 <speed>`), then the readback. The colour is
//! the card's single LED colour, also for the modes that bring their own
//! colours (OpenRGB sends it for every mode). Speed runs from 9 (slowest)
//! to 0 (fastest), 4 is the initial value. OpenRGB's start-up readback of the
//! active mode and speed is not repeated (the mode lists do no I/O).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, Bus, SharedBus};

const DRIVER_NAME: &str = "zotac_turing_gpu";
const VENDOR: &str = "ZOTAC";

/// I2C address of the lighting controller (all four cards).
const ADDRESS: u8 = 0x49;

const SUBSYSTEM_VENDOR_ZOTAC: u16 = 0x19DA;

/// `ZOTAC_TURING_GPU_REG_COLOR_AND_MODE`: first byte of every packet.
const REG_COLOR_AND_MODE: u8 = 0xA0;

/// The firmware's static mode, OpenRGB's "Direct".
const MODE_STATIC: u8 = 0x00;
/// OpenRGB leaves the speed of the Direct mode at its default.
const SPEED_NONE: u8 = 0x00;

const SPEED_SLOWEST: u32 = 0x09;
const SPEED_NORMAL: u32 = 0x04;
const SPEED_FASTEST: u32 = 0x00;

/// `I2C_SMBUS_BLOCK_MAX`, the size of OpenRGB's readback buffer.
const READBACK_LEN: usize = 32;

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

const MODELS: [Model; 4] = [
    Model {
        name: "ZOTAC GAMING GeForce RTX 2070 SUPER Twin Fan",
        device: 0x1E84,
        subsystem_device: 0x7500,
    },
    Model {
        name: "ZOTAC GAMING GeForce RTX 2080 SUPER Twin Fan",
        device: 0x1E81,
        subsystem_device: 0x9500,
    },
    Model {
        name: "ZOTAC GAMING GeForce RTX 2080 AMP",
        device: 0x1E87,
        subsystem_device: 0x3500,
    },
    Model {
        name: "ZOTAC GAMING GeForce RTX 2080 Ti AMP",
        device: 0x1E07,
        subsystem_device: 0x1503,
    },
];

impl Model {
    fn matches(&self, adapter: &smbus::AdapterInfo) -> bool {
        adapter.matches_pci(
            NVIDIA_VEN,
            self.device,
            SUBSYSTEM_VENDOR_ZOTAC,
            self.subsystem_device,
        )
    }

    fn device_id(&self) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{ADDRESS:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR_ZOTAC, self.subsystem_device
        )
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ZotacTuring)]
}

/// The bus accesses the driver needs, so detection and writing can be
/// tested without hardware.
trait Port {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.bus.i2c_write(self.address, bytes)
    }

    fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
        self.bus.i2c_read(self.address, buffer)
    }
}

/// OpenRGB `TestForZotacTuringGPUController`'s packet.
fn enable_packet() -> [u8; 8] {
    [REG_COLOR_AND_MODE, 0xF1, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
}

/// OpenRGB `SetMode`'s packet. The second byte is a zone index in all
/// likelihood, but OpenRGB always sends 0 (the cards have one LED).
fn color_packet(color: Rgb, mode: u8, speed: u8) -> [u8; 8] {
    [
        REG_COLOR_AND_MODE,
        0x00,
        mode,
        color.r,
        color.g,
        color.b,
        0x00,
        speed,
    ]
}

/// OpenRGB's presence test (see the module header for the dry-run form).
fn probe(port: &mut dyn Port, dry_run: bool) -> bool {
    if dry_run {
        let mut block = [0u8; READBACK_LEN];
        port.read(&mut block).is_ok()
    } else {
        port.write(&enable_packet()).is_ok()
    }
}

/// OpenRGB's mode list.
fn mode_list() -> Vec<ModeInfo> {
    let speed = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value)).with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
    };

    vec![
        ModeInfo::new("Direct", u32::from(MODE_STATIC)).with_per_led_colors(),
        speed("Flashing", 0x01).with_per_led_colors(),
        speed("Rainbow Wave", 0x02),
        speed("Breathing", 0x03).with_per_led_colors(),
        speed("Spectrum Cycle", 0x04),
    ]
}

/// Direct colour: OpenRGB's `SetMode` for the "Direct" mode.
fn write_color(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    write_mode(port, color, MODE_STATIC, SPEED_NONE)
}

/// OpenRGB `SetMode` followed by its `GetMode` readback.
fn write_mode(port: &mut dyn Port, color: Rgb, mode: u8, speed: u8) -> io::Result<()> {
    port.write(&color_packet(color, mode, speed))?;

    let mut block = [0u8; READBACK_LEN];
    // Only done to keep the controller from hanging; the result is unused
    let _ = port.read(&mut block);
    Ok(())
}

struct ZotacTuring;

impl ZotacTuring {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<ZotacTuringGpu> {
        let present = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };
            probe(&mut port, ctx.dry_run)
        };

        if !present {
            return None;
        }

        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(),
            name: model.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: DRIVER_NAME.to_string(),
            zones: vec![ZoneInfo::fixed("GPU Zone", 1)],
        };

        Some(ZotacTuringGpu {
            info,
            bus: adapter.bus.clone(),
        })
    }
}

impl Driver for ZotacTuring {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<ZotacTuringGpu> = Vec::new();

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

        if colors.len() != 1 {
            return None;
        }

        Some(DeviceConfig::new(model.device_id(), model.name, colors))
    }
}

/// A detected card.
struct ZotacTuringGpu {
    info: DeviceInfo,
    bus: SharedBus,
}

impl Device for ZotacTuringGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_color(&mut port, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        apply_mode(&mut port, &self.info.name, index, settings, colors)
    }
}

/// `set_mode` on a port.
fn apply_mode(
    port: &mut dyn Port,
    name: &str,
    index: usize,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("{name} has no mode {index}")))?;
    let [color] = colors else {
        return Err(Error::protocol(format!(
            "{name} takes 1 colour, got {}",
            colors.len()
        )));
    };

    write_mode(
        port,
        *color,
        mode.value as u8,
        if mode.has_speed() {
            settings.speed as u8
        } else {
            SPEED_NONE
        },
    )
    .map_err(|err| Error::io(format!("setting a mode on {name}"), err))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};

    #[derive(Default)]
    struct Fake {
        acks: bool,
        reads_fail: bool,
        writes: Vec<Vec<u8>>,
        reads: usize,
    }

    impl Port for Fake {
        fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
            if !self.acks {
                return Err(io::Error::other("nak"));
            }

            self.writes.push(bytes.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            assert_eq!(buffer.len(), 32);
            self.reads += 1;

            if self.acks && !self.reads_fail {
                Ok(())
            } else {
                Err(io::Error::other("nak"))
            }
        }
    }

    #[test]
    fn models_match_openrgb_detectors() {
        let table: Vec<(&str, u16, u16)> = MODELS
            .iter()
            .map(|model| (model.name, model.device, model.subsystem_device))
            .collect();

        assert_eq!(
            table,
            [
                (
                    "ZOTAC GAMING GeForce RTX 2070 SUPER Twin Fan",
                    0x1E84,
                    0x7500
                ),
                (
                    "ZOTAC GAMING GeForce RTX 2080 SUPER Twin Fan",
                    0x1E81,
                    0x9500
                ),
                ("ZOTAC GAMING GeForce RTX 2080 AMP", 0x1E87, 0x3500),
                ("ZOTAC GAMING GeForce RTX 2080 Ti AMP", 0x1E07, 0x1503),
            ]
        );
        assert_eq!(MODELS[3].device_id(), "i2c-pci:10de:1e07:19da:1503:0x49");
    }

    #[test]
    fn packets() {
        assert_eq!(
            enable_packet(),
            [0xA0, 0xF1, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
        );
        assert_eq!(
            color_packet(Rgb::new(0x11, 0x22, 0x33), MODE_STATIC, SPEED_NONE),
            [0xA0, 0x00, 0x00, 0x11, 0x22, 0x33, 0x00, 0x00]
        );
    }

    #[test]
    fn probe_writes_the_enable_packet_outside_a_dry_run() {
        let mut port = Fake {
            acks: true,
            ..Fake::default()
        };

        assert!(probe(&mut port, false));
        assert_eq!(port.writes, [enable_packet().to_vec()]);
        assert_eq!(port.reads, 0);

        let mut silent = Fake::default();
        assert!(!probe(&mut silent, false));
    }

    #[test]
    fn dry_run_probe_only_reads() {
        let mut port = Fake {
            acks: true,
            ..Fake::default()
        };

        assert!(probe(&mut port, true));
        assert!(port.writes.is_empty());
        assert_eq!(port.reads, 1);

        let mut silent = Fake::default();
        assert!(!probe(&mut silent, true));
    }

    #[test]
    fn colour_write_is_followed_by_a_readback() {
        let mut port = Fake {
            acks: true,
            ..Fake::default()
        };

        write_color(&mut port, Rgb::new(1, 2, 3)).unwrap();
        assert_eq!(
            port.writes,
            [vec![0xA0, 0x00, 0x00, 0x01, 0x02, 0x03, 0x00, 0x00]]
        );
        assert_eq!(port.reads, 1);

        // A failing readback is not an error
        let mut flaky = Fake {
            acks: true,
            reads_fail: true,
            ..Fake::default()
        };
        write_color(&mut flaky, Rgb::WHITE).unwrap();

        // A failing write is
        assert!(write_color(&mut Fake::default(), Rgb::WHITE).is_err());
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        let table: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            table,
            [
                ("Direct", 0),
                ("Flashing", 1),
                ("Rainbow Wave", 2),
                ("Breathing", 3),
                ("Spectrum Cycle", 4),
            ]
        );
        assert!(!modes[0].has_speed());
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[2].color_modes(), [ColorMode::None]);
        assert_eq!(modes[4].color_modes(), [ColorMode::None]);

        for mode in &modes[1..] {
            assert_eq!((mode.speed_min, mode.speed_max), (9, 0));
            assert_eq!(mode.defaults.speed, 4);
        }

        assert_eq!(modes[1].color_modes(), [ColorMode::PerLed]);
        assert_eq!(modes[3].color_modes(), [ColorMode::PerLed]);
    }

    fn run(choice: ModeChoice, color: Rgb) -> Fake {
        let modes = mode_list();
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);
        let mut port = Fake {
            acks: true,
            ..Fake::default()
        };

        apply_mode(&mut port, "card", index, &settings, &[color]).unwrap();
        port
    }

    #[test]
    fn modes_send_the_colour_packet_with_mode_and_speed() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        // Direct is the colour path
        let port = run(ModeChoice::new("Direct"), color);
        assert_eq!(port.writes, [vec![0xA0, 0, 0x00, 0x11, 0x22, 0x33, 0, 0]]);
        assert_eq!(port.reads, 1);

        // Speed 7 on Breathing, per-LED colour
        let port = run(
            ModeChoice {
                speed: Some(7),
                ..ModeChoice::new("Breathing")
            },
            color,
        );
        assert_eq!(port.writes, [vec![0xA0, 0, 0x03, 0x11, 0x22, 0x33, 0, 7]]);
        assert_eq!(port.reads, 1);

        // Initial speed 4 on Flashing; out-of-range speeds are clamped
        let port = run(ModeChoice::new("Flashing"), color);
        assert_eq!(port.writes[0], [0xA0, 0, 0x01, 0x11, 0x22, 0x33, 0, 4]);
        let port = run(
            ModeChoice {
                speed: Some(200),
                ..ModeChoice::new("Rainbow Wave")
            },
            color,
        );
        assert_eq!(port.writes[0], [0xA0, 0, 0x02, 0x11, 0x22, 0x33, 0, 9]);

        // Spectrum Cycle at the fastest speed
        let port = run(
            ModeChoice {
                speed: Some(0),
                ..ModeChoice::new("Spectrum Cycle")
            },
            color,
        );
        assert_eq!(port.writes[0], [0xA0, 0, 0x04, 0x11, 0x22, 0x33, 0, 0]);
    }

    #[test]
    fn set_colors_after_mode_is_the_static_packet() {
        // The card has no state to reset: every packet names its mode and
        // speed. `Device::set_colors` and `set_mode` run `write_color` and
        // `apply_mode` on a real SMBus port, which a test cannot stand in
        // for, so those two are compared.
        let color = Rgb::new(0x11, 0x22, 0x33);
        let modes = mode_list();
        let mut fresh = Fake {
            acks: true,
            ..Fake::default()
        };

        write_color(&mut fresh, color).unwrap();

        for (index, mode) in modes.iter().enumerate().skip(1) {
            let mut port = Fake {
                acks: true,
                ..Fake::default()
            };
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            apply_mode(&mut port, "card", index, &settings, &[color]).unwrap();
            let (writes, reads) = (port.writes.len(), port.reads);
            write_color(&mut port, color).unwrap();

            assert_eq!(port.writes[writes..], fresh.writes[..], "{}", mode.name);
            assert_eq!(port.reads - reads, fresh.reads, "{}", mode.name);
            // Static mode, no speed
            assert_eq!(port.writes[writes][2], MODE_STATIC, "{}", mode.name);
            assert_eq!(port.writes[writes][7], SPEED_NONE, "{}", mode.name);
        }
    }

    #[test]
    fn set_mode_rejects_bad_input() {
        let modes = mode_list();
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        let mut port = Fake {
            acks: true,
            ..Fake::default()
        };

        assert!(apply_mode(&mut port, "card", 9, &settings, &[Rgb::WHITE]).is_err());
        assert!(apply_mode(&mut port, "card", 0, &settings, &[]).is_err());
        assert!(port.writes.is_empty());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let controller = OpenRgbController {
            name: "ZOTAC GAMING GeForce RTX 2080 AMP".to_string(),
            vendor: VENDOR.to_string(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = ZotacTuring.import_openrgb(&controller).unwrap();

        assert_eq!(config.id, "i2c-pci:10de:1e87:19da:3500:0x49");
        assert_eq!(config.colors, [Rgb::new(1, 2, 3)]);

        let other = OpenRgbController {
            name: "Something else".to_string(),
            ..controller
        };
        assert!(ZotacTuring.import_openrgb(&other).is_none());
    }

    #[test]
    fn driver_registration() {
        let list = drivers();

        assert_eq!(list.len(), 1);
        assert_eq!(list[0].name(), "zotac_turing_gpu");
    }
}
