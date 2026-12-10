// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MANLI GeForce RTX 4090 Gallardo, lit through the NVIDIA I2C adapter.
//!
//! Ported from OpenRGB's `ManliGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; derived
//! there from the ZOTAC V2 GPU driver): the single PCI registration, the
//! firmware-version gate, the zone table and the 30-byte mode packet.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x49, adapter PCI
//! ids NVIDIA 0x10DE / RTX 4090 0x2684 / subsystem vendor 0x10DE / subsystem
//! 0x167C) sends OpenRGB's identification request and nothing else:
//!
//! 1. a raw I2C write of `A0 F1 00 00 00 00 00 00` ("get version") to 0x49;
//! 2. a raw I2C read of 32 bytes; the answer is a NUL-terminated string.
//!
//! The card is only accepted when the string is a known version
//! (`N675M-1018`: one zone); OpenRGB refuses every other version with
//! "invalid zone count". The request is a query, so it is also sent in a
//! dry run. OpenRGB repeats it when it constructs the controller; this
//! driver reuses the first answer. Raw transfers are refused by the core
//! when a kernel driver owns the address.
//!
//! Writes happen in [`Device::set_colors`]: the card has no direct mode, so
//! the colour is shown in OpenRGB's "Static" mode at full brightness with
//! one SMBus I2C block write of 30 bytes to command 0xA0
//! (`01 00 00 00 00 00 <mode 00> R G B <speed 00> <brightness 100> ...`).
//! OpenRGB flags all modes "automatic save", so the firmware itself may
//! keep the last state across power cycles; no separate save command exists
//! and none is sent.
//!
//! Modes (OpenRGB's six, in its order, all flagged "automatic save"):
//! Static (0x00), Breathing (0x01), Wave (0x02), Strobing (0x03), Rainbow
//! (0x08) and Color Cycle (0x10). `set_mode` ports `DeviceUpdateMode` with
//! the same 30-byte packet: mode, the mode's colour (Static, Breathing and
//! Strobing have one, initially blue; the others send black), speed (0 to
//! 100; 0 for modes without speed) and brightness (0 to 100; Wave and
//! Rainbow have none and send 0). Color Cycle is OpenRGB's special case:
//! mode byte 0x01 (breathing), black colour and the flag byte 0x07 at
//! offset 13. The "off" flag of OpenRGB's `TurnOnOff` is never used by the
//! modes and not ported.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, Bus, SharedBus};

const DRIVER_NAME: &str = "manli_gpu";

const NAME: &str = "MANLI GeForce RTX 4090 Gallardo";

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x49;

const DEVICE_RTX4090: u16 = 0x2684;
/// OpenRGB `NVIDIA_SUB_VEN`.
const SUBSYSTEM_VENDOR_NVIDIA: u16 = 0x10DE;
const SUBSYSTEM_RTX4090_GALLARDO: u16 = 0x167C;

/// OpenRGB `MANLI_GPU_REG_RGB`.
const REG_RGB: u8 = 0xA0;

const MODE_STATIC: u8 = 0x00;
const MODE_BREATHING: u8 = 0x01;
const MODE_WAVE: u8 = 0x02;
const MODE_STROBING: u8 = 0x03;
const MODE_RAINBOW: u8 = 0x08;
const MODE_COLOR_CYCLE: u8 = 0x10;
/// The flag byte (offset 13) that turns breathing into a colour cycle.
const COLOR_CYCLE_FLAG: u8 = 0x07;

const BRIGHTNESS_FULL: u8 = 100;
/// Static mode has no speed; OpenRGB leaves the mode's speed at 0.
const SPEED_NONE: u8 = 0;

const PACKET_LEN: usize = 30;
const VERSION_REQUEST: [u8; 8] = [REG_RGB, 0xF1, 0, 0, 0, 0, 0, 0];
/// `I2C_SMBUS_BLOCK_MAX`.
const VERSION_ANSWER_LEN: usize = 32;

/// OpenRGB `MANLI_GPU_CONFIG`: firmware version -> number of zones.
const KNOWN_VERSIONS: [(&str, usize); 1] = [("N675M-1018", 1)];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ManliGpu)]
}

fn device_id_for(adapter: &smbus::AdapterInfo) -> String {
    id::i2c_pci(adapter, ADDRESS)
}

fn device_id() -> String {
    format!(
        "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{ADDRESS:02x}",
        NVIDIA_VEN, DEVICE_RTX4090, SUBSYSTEM_VENDOR_NVIDIA, SUBSYSTEM_RTX4090_GALLARDO
    )
}

/// The register accesses the driver needs, so detection and the write can
/// be tested without hardware.
trait Port {
    /// A raw I2C write of `bytes` (OpenRGB `i2c_write_block`).
    fn write_raw(&mut self, bytes: &[u8]) -> io::Result<()>;
    /// A raw I2C read filling `buffer` (OpenRGB `i2c_read_block`).
    fn read_raw(&mut self, buffer: &mut [u8]) -> io::Result<()>;
    /// An SMBus I2C block write (OpenRGB `i2c_smbus_write_i2c_block_data`).
    fn write_block(&mut self, command: u8, bytes: &[u8]) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
}

impl Port for BusPort<'_> {
    fn write_raw(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.bus.i2c_write(ADDRESS, bytes)
    }

    fn read_raw(&mut self, buffer: &mut [u8]) -> io::Result<()> {
        self.bus.i2c_read(ADDRESS, buffer)
    }

    fn write_block(&mut self, command: u8, bytes: &[u8]) -> io::Result<()> {
        self.bus.write_i2c_block_data(ADDRESS, command, bytes)
    }
}

/// The text of a NUL-terminated answer (`std::string((char*)buffer)`).
fn parse_version(answer: &[u8]) -> String {
    let end = answer
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(answer.len());

    String::from_utf8_lossy(&answer[..end]).into_owned()
}

/// What the identification request found.
#[derive(Debug, PartialEq, Eq)]
enum Probe {
    /// The write or the read failed: not this controller.
    Silent,
    /// The firmware version string.
    Version(String),
}

fn probe(port: &mut dyn Port) -> Probe {
    if port.write_raw(&VERSION_REQUEST).is_err() {
        return Probe::Silent;
    }

    let mut answer = [0u8; VERSION_ANSWER_LEN];

    if port.read_raw(&mut answer).is_err() {
        return Probe::Silent;
    }

    Probe::Version(parse_version(&answer))
}

/// The zone count OpenRGB's table gives for a firmware version.
fn zone_count(version: &str) -> Option<usize> {
    KNOWN_VERSIONS
        .iter()
        .find(|(known, _)| *known == version)
        .map(|&(_, zones)| zones)
}

/// OpenRGB `SendCommand` for a standard mode: 30 bytes, "on" flag, mode,
/// colour, speed and brightness.
fn mode_packet(mode: u8, color: Rgb, speed: u8, brightness: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = 0x01;
    packet[6] = mode;
    packet[7] = color.r;
    packet[8] = color.g;
    packet[9] = color.b;
    packet[10] = speed;
    packet[11] = brightness;
    packet
}

/// OpenRGB's mode list (`RGBController_ManliGPU`).
fn mode_list() -> Vec<ModeInfo> {
    let blue = [Rgb::new(0, 0, 255)];
    let full = u32::from(BRIGHTNESS_FULL);
    let save = ModeFlags::AUTOMATIC_SAVE;

    let brightness = |mode: ModeInfo| mode.with_brightness(0, full, full);
    let speed = |mode: ModeInfo| mode.with_speed(0, 100, 50);
    let colored = |mode: ModeInfo| mode.with_mode_colors(1, 1, &blue);

    vec![
        brightness(colored(ModeInfo::new("Static", u32::from(MODE_STATIC)))).with_flags(save),
        speed(brightness(colored(ModeInfo::new(
            "Breathing",
            u32::from(MODE_BREATHING),
        ))))
        .with_flags(save),
        // No brightness: hardware limitation
        speed(ModeInfo::new("Wave", u32::from(MODE_WAVE))).with_flags(save),
        speed(brightness(colored(ModeInfo::new(
            "Strobing",
            u32::from(MODE_STROBING),
        ))))
        .with_flags(save),
        // No brightness: hardware limitation
        speed(ModeInfo::new("Rainbow", u32::from(MODE_RAINBOW))).with_flags(save),
        speed(brightness(ModeInfo::new(
            "Color Cycle",
            u32::from(MODE_COLOR_CYCLE),
        )))
        .with_flags(save),
    ]
}

/// OpenRGB `SendCommand` for Color Cycle: breathing with the cycle flag.
fn color_cycle_packet(speed: u8, brightness: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = 0x01;
    packet[6] = MODE_BREATHING;
    packet[10] = speed;
    packet[11] = brightness;
    packet[13] = COLOR_CYCLE_FLAG;
    packet
}

/// OpenRGB `DeviceUpdateMode` for the mode `index` of [`mode_list`].
fn send_mode(port: &mut dyn Port, index: usize, settings: &ModeSettings) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode number {index}")))?;
    let value = mode.value as u8;

    let speed = if mode.has_speed() {
        settings.speed.min(100) as u8
    } else {
        0
    };
    let brightness = if mode.has_brightness() {
        settings.brightness.min(u32::from(BRIGHTNESS_FULL)) as u8
    } else {
        0
    };
    let color = if mode.has_mode_colors() && settings.color_mode == ColorMode::ModeSpecific {
        settings.colors.first().copied().unwrap_or(Rgb::BLACK)
    } else {
        Rgb::BLACK
    };

    let packet = if value == MODE_COLOR_CYCLE {
        color_cycle_packet(speed, brightness)
    } else {
        mode_packet(value, color, speed, brightness)
    };

    port.write_block(REG_RGB, &packet)
        .map_err(|err| Error::io(format!("setting the {} mode", mode.name), err))
}

struct ManliGpu;

impl Driver for ManliGpu {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for adapter in adapters.iter().filter(|adapter| {
            adapter.info.matches_pci(
                NVIDIA_VEN,
                DEVICE_RTX4090,
                SUBSYSTEM_VENDOR_NVIDIA,
                SUBSYSTEM_RTX4090_GALLARDO,
            )
        }) {
            let probed = {
                let mut bus = smbus::lock(&adapter.bus);
                probe(&mut BusPort { bus: &mut bus })
            };

            let version = match probed {
                Probe::Silent => continue,
                Probe::Version(version) => version,
            };

            let Some(zones) = zone_count(&version).filter(|&zones| zones > 0) else {
                ctx.log(format!(
                    "{NAME}: unknown firmware version `{version}` on {}, not registered",
                    adapter.info.name
                ));
                continue;
            };

            if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                continue;
            }

            let mut id = device_id_for(&adapter.info);
            let same = devices.len();

            if same > 0 {
                id = format!("{id}#{}", same + 1);
            }

            let info = DeviceInfo {
                id,
                name: NAME.to_string(),
                vendor: "MANLI".to_string(),
                kind: DeviceKind::Gpu,
                location: format!(
                    "{} ({}), address 0x{ADDRESS:02x}, firmware {version}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: DRIVER_NAME.to_string(),
                zones: (0..zones).map(|_| ZoneInfo::fixed("GPU Zone", 1)).collect(),
            };

            devices.push(Box::new(ManliDevice {
                info,
                bus: adapter.bus.clone(),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(device_id(), NAME, colors))
    }
}

/// A detected card.
struct ManliDevice {
    info: DeviceInfo,
    bus: SharedBus,
}

/// Shows `color` in Static mode at full brightness.
fn show(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    port.write_block(
        REG_RGB,
        &mode_packet(MODE_STATIC, color, SPEED_NONE, BRIGHTNESS_FULL),
    )
}

impl Device for ManliDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Some(&color) = colors.first() else {
            return Err(Error::protocol(format!(
                "{} takes one colour",
                self.info.name
            )));
        };

        let mut bus = smbus::lock(&self.bus);

        show(&mut BusPort { bus: &mut bus }, color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);

        send_mode(&mut BusPort { bus: &mut bus }, index, settings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use crate::openrgb;

    #[derive(Default)]
    struct Fake {
        fail_write: bool,
        answer: Option<Vec<u8>>,
        raw_writes: Vec<Vec<u8>>,
        blocks: Vec<(u8, Vec<u8>)>,
    }

    impl Port for Fake {
        fn write_raw(&mut self, bytes: &[u8]) -> io::Result<()> {
            if self.fail_write {
                return Err(io::Error::other("nak"));
            }

            self.raw_writes.push(bytes.to_vec());
            Ok(())
        }

        fn read_raw(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            match &self.answer {
                Some(bytes) => {
                    buffer[..bytes.len()].copy_from_slice(bytes);
                    Ok(())
                }
                None => Err(io::Error::other("nak")),
            }
        }

        fn write_block(&mut self, command: u8, bytes: &[u8]) -> io::Result<()> {
            self.blocks.push((command, bytes.to_vec()));
            Ok(())
        }
    }

    #[test]
    fn identification_sends_only_the_version_request() {
        let mut fake = Fake {
            answer: Some(b"N675M-1018\0junk".to_vec()),
            ..Fake::default()
        };

        assert_eq!(probe(&mut fake), Probe::Version("N675M-1018".into()));
        assert_eq!(fake.raw_writes, [vec![0xA0, 0xF1, 0, 0, 0, 0, 0, 0]]);
        assert!(fake.blocks.is_empty());
    }

    #[test]
    fn silent_when_the_write_or_read_fails() {
        let mut fake = Fake {
            fail_write: true,
            answer: Some(b"N675M-1018".to_vec()),
            ..Fake::default()
        };
        assert_eq!(probe(&mut fake), Probe::Silent);

        let mut fake = Fake::default();
        assert_eq!(probe(&mut fake), Probe::Silent);
    }

    #[test]
    fn versions_and_zone_counts() {
        assert_eq!(zone_count("N675M-1018"), Some(1));
        assert_eq!(zone_count("N675M-1019"), None);
        assert_eq!(zone_count(""), None);
        assert_eq!(parse_version(&[0; 32]), "");
        assert_eq!(parse_version(b"ABC"), "ABC");
    }

    #[test]
    fn static_packet_layout() {
        let packet = mode_packet(MODE_STATIC, Rgb::new(0x11, 0x22, 0x33), 0, 100);

        assert_eq!(packet.len(), 30);
        assert_eq!(
            &packet[..12],
            [1, 0, 0, 0, 0, 0, 0, 0x11, 0x22, 0x33, 0, 100]
        );
        assert!(packet[12..].iter().all(|&byte| byte == 0));
    }

    /// The colour path keeps no state: after any mode, `show` writes the full
    /// 30-byte Static packet (which also clears the Color Cycle flag at offset
    /// 13), exactly as on a fresh card.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);
        let mut fresh = Fake::default();
        show(&mut fresh, color).unwrap();
        assert_eq!(fresh.blocks.len(), 1);
        assert_eq!(fresh.blocks[0].1[6], MODE_STATIC);

        for (index, mode) in mode_list().iter().enumerate() {
            if mode.value == u32::from(MODE_STATIC) {
                continue;
            }

            let mut fake = Fake::default();
            send_mode(&mut fake, index, &mode.defaults).unwrap();
            let before = fake.blocks.len();
            show(&mut fake, color).unwrap();

            assert_eq!(
                fake.blocks[before..],
                fresh.blocks[..],
                "{} must be ended by the next colour write",
                mode.name
            );
        }

        // Color Cycle leaves the flag byte set; the colour packet resets it
        let mut fake = Fake::default();
        send_mode(&mut fake, 5, &mode_list()[5].defaults).unwrap();
        assert_eq!(fake.blocks[0].1[13], COLOR_CYCLE_FLAG);
        assert_eq!(fresh.blocks[0].1[13], 0);
    }

    #[test]
    fn show_writes_one_block_to_command_a0() {
        let mut fake = Fake::default();
        show(&mut fake, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(fake.blocks.len(), 1);
        assert_eq!(fake.blocks[0].0, 0xA0);
        assert_eq!(fake.blocks[0].1[6], 0x00);
        assert_eq!(&fake.blocks[0].1[7..10], [1, 2, 3]);
        assert_eq!(fake.blocks[0].1[11], 100);
        assert!(fake.raw_writes.is_empty());
    }

    #[test]
    fn device_id_matches_the_adapter_scheme() {
        let info = smbus::AdapterInfo {
            number: 7,
            name: "NVIDIA i2c adapter 1 at 1:00.0".to_string(),
            dev_path: "/dev/i2c-7".into(),
            pci_vendor: NVIDIA_VEN,
            pci_device: DEVICE_RTX4090,
            pci_subsystem_vendor: SUBSYSTEM_VENDOR_NVIDIA,
            pci_subsystem_device: SUBSYSTEM_RTX4090_GALLARDO,
            port_id: 1,
        };

        assert_eq!(device_id_for(&info), "i2c-pci:10de:2684:10de:167c:0x49");
        assert_eq!(device_id_for(&info), device_id());
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "MANLI GeForce RTX 4090 Gallardo", "active_mode": 0,
             "modes": [{"name": "Static"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x49",
             "colors": [16711680]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:2684:10de:167c:0x49");
        assert_eq!(devices[0].colors, vec![Rgb::new(0, 0, 255)]);
    }

    fn defaults(index: usize) -> ModeSettings {
        mode_list()[index].defaults.clone()
    }

    fn sent(index: usize, settings: &ModeSettings) -> Vec<u8> {
        let mut fake = Fake::default();
        send_mode(&mut fake, index, settings).unwrap();

        assert_eq!(fake.blocks.len(), 1);
        assert_eq!(fake.blocks[0].0, 0xA0);
        assert!(fake.raw_writes.is_empty());
        fake.blocks[0].1.clone()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Static",
                "Breathing",
                "Wave",
                "Strobing",
                "Rainbow",
                "Color Cycle"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0x00, 0x01, 0x02, 0x03, 0x08, 0x10]);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));

        // Static: brightness and a blue colour of its own, no speed
        assert!(!modes[0].has_speed());
        assert_eq!(modes[0].defaults.colors, [Rgb::new(0, 0, 255)]);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (0, 100));
        // Speed 0..100, initial 50
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (0, 100));
        assert_eq!(modes[1].defaults.speed, 50);
        // Wave and Rainbow have no brightness, Color Cycle no colour
        assert!(!modes[2].has_brightness() && !modes[4].has_brightness());
        assert!(!modes[5].has_mode_colors() && modes[5].has_brightness());
    }

    #[test]
    fn static_mode_equals_the_colour_path_at_full_brightness() {
        let mut settings = defaults(0);
        settings.colors = vec![Rgb::new(1, 2, 3)];

        let mut fake = Fake::default();
        show(&mut fake, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(sent(0, &settings), fake.blocks[0].1);
    }

    #[test]
    fn breathing_sends_colour_speed_and_brightness() {
        let mut settings = defaults(1);
        settings.speed = 20;
        settings.brightness = 60;
        settings.colors = vec![Rgb::new(0x11, 0x22, 0x33)];

        let packet = sent(1, &settings);
        assert_eq!(
            &packet[..12],
            [1, 0, 0, 0, 0, 0, 0x01, 0x11, 0x22, 0x33, 20, 60]
        );
        assert!(packet[12..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn wave_has_no_colour_and_no_brightness() {
        let mut settings = defaults(2);
        settings.speed = 75;

        let packet = sent(2, &settings);
        assert_eq!(&packet[..12], [1, 0, 0, 0, 0, 0, 0x02, 0, 0, 0, 75, 0]);
    }

    #[test]
    fn strobing_and_rainbow_modes() {
        let packet = sent(3, &defaults(3));
        assert_eq!(&packet[6..12], [0x03, 0, 0, 255, 50, 100]);

        let packet = sent(4, &defaults(4));
        assert_eq!(&packet[6..12], [0x08, 0, 0, 0, 50, 0]);
    }

    #[test]
    fn color_cycle_is_breathing_with_the_flag() {
        let mut settings = defaults(5);
        settings.speed = 10;
        settings.brightness = 80;

        let packet = sent(5, &settings);
        assert_eq!(packet.len(), 30);
        assert_eq!(packet[0], 1);
        assert_eq!(&packet[6..12], [0x01, 0, 0, 0, 10, 80]);
        assert_eq!(packet[13], 0x07);
        assert_eq!(packet[12], 0);
        assert!(packet[14..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut fake = Fake::default();
        assert!(send_mode(&mut fake, 6, &defaults(0)).is_err());
        assert!(fake.blocks.is_empty());
    }
}
