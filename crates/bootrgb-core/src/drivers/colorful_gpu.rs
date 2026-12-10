// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Colorful iGame GeForce RTX graphics cards (RTX 30, 40 and 50 series),
//! lit through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `ColorfulGPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the 39 detector
//! registrations, the handshake and the two colour packet formats.
//!
//! Detection (`REGISTER_I2C_PCI_DETECTOR`, address 0x61 on an adapter whose
//! PCI ids match a registration exactly: NVIDIA vendor, the GPU device id,
//! subsystem vendor 0x7377 and the subsystem device id of the card). The
//! handshake is the one write OpenRGB does before it accepts a card: the
//! 6-byte query `AA EF 81 02 1C 02` as a plain I2C write, then a 0x40-byte
//! plain I2C read, which must start with `AA EF 81`. The query does not
//! change the lighting, so it is also sent in a dry run. The core refuses
//! raw I2C transfers to addresses owned by a kernel driver.
//!
//! Two registrations share the PCI ids 0x2783/0x1500 ("RTX 4070 SUPER Ultra
//! W OC" and "... OC-V"); the first one names the card and the second never
//! probes the same adapter again.
//!
//! The card has one LED and only a direct mode. [`Device::set_colors`] sends
//! OpenRGB's packet: on the RTX 4070 Vulcan (subsystem 0x1200) and the RTX
//! 4090 Neptune (subsystem 0x1301) a 122-byte packet that repeats the colour
//! for all 38 LEDs (`AA EF 01 04 88 26 <rgb x 38> <crc>`), on every other
//! card the 11-byte packet `AA EF 12 03 01 FF <r> <g> <b> <crc>`. The CRC is
//! the 16-bit little-endian sum of all preceding bytes. There is no save
//! command in this protocol.
//!
//! Modes: OpenRGB offers only "Direct" (value 0, per-LED colours); `DeviceUpdateMode()` sends the colour, so
//! [`Device::set_mode`] does what [`Device::set_colors`] does.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x61;
const SUBSYSTEM_VENDOR_COLORFUL: u16 = 0x7377;

/// Subsystem ids of the cards that use the long packet.
const SUBSYSTEM_RTX4070_VULCAN_OCV: u16 = 0x1200;
const SUBSYSTEM_RTX4090_NEPTUNE_OCV: u16 = 0x1301;

const PACKET_LENGTH_V1: usize = 11;
const PACKET_LENGTH_V2: usize = 122;

const HANDSHAKE_QUERY: [u8; 6] = [0xAA, 0xEF, 0x81, 0x02, 0x1C, 0x02];
const HANDSHAKE_ANSWER_LENGTH: usize = 0x40;

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

impl Model {
    const fn new(name: &'static str, device: u16, subsystem_device: u16) -> Model {
        Model {
            name,
            device,
            subsystem_device,
        }
    }

    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            NVIDIA_VEN,
            self.device,
            SUBSYSTEM_VENDOR_COLORFUL,
            self.subsystem_device,
        )
    }

    fn device_id(&self) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{ADDRESS:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR_COLORFUL, self.subsystem_device
        )
    }
}

const MODELS: [Model; 39] = [
    Model::new("iGame GeForce RTX 3060 Advanced OC 12G L-V", 0x2504, 0x140A),
    Model::new("iGame GeForce RTX 3060 Ultra W OC 12G L-V", 0x2504, 0x150A),
    Model::new("iGame GeForce RTX 3060 Ultra W OC 12G L-V", 0x2503, 0x150A),
    Model::new("iGame GeForce RTX 3060 Ultra W OC 12G L-V", 0x2503, 0x1501),
    Model::new("iGame GeForce RTX 3060 Ultra W OC 12G L-V", 0x2504, 0x1501),
    Model::new("iGame GeForce RTX 3060 Ti Ultra W OC LHR-V", 0x2489, 0x150A),
    Model::new("iGame GeForce RTX 3060 Ti Ultra W OC LHR-V", 0x2489, 0x1501),
    Model::new("iGame GeForce RTX 3060 Ti Advanced OC-V", 0x2489, 0x140A),
    Model::new("iGame GeForce RTX 3060 Ti Advanced OC-V", 0x2489, 0x1401),
    Model::new("iGame GeForce RTX 3070 Advanced OC-V", 0x2484, 0x140A),
    Model::new("iGame GeForce RTX 3070 Advanced OC-V", 0x2484, 0x1401),
    Model::new("iGame GeForce RTX 3070 Ultra W OC-V", 0x2484, 0x150A),
    Model::new("iGame GeForce RTX 3070 Ultra W OC LHR", 0x2488, 0x150A),
    Model::new("iGame GeForce RTX 3070 Ti Ultra W OC LHR", 0x2482, 0x1581),
    Model::new("iGame GeForce RTX 3070 Ti Advanced OC-V", 0x2482, 0x1400),
    Model::new("iGame GeForce RTX 3080 Advanced OC 10G-V", 0x2206, 0x1401),
    Model::new("iGame GeForce RTX 3080 Ti Advanced OC-V", 0x2208, 0x1401),
    Model::new(
        "iGame GeForce RTX 3080 Ultra W OC 10G LHR-V",
        0x2216,
        0x1501,
    ),
    Model::new(
        "iGame GeForce RTX 3080 Ultra W OC 10G LHR-V",
        0x2216,
        0x150A,
    ),
    Model::new("iGame GeForce RTX 4070 Ti Advanced OC-V", 0x2782, 0x1400),
    Model::new(
        "iGame GeForce RTX 4070 Ti SUPER Advanced OC-V",
        0x2689,
        0x1400,
    ),
    Model::new("iGame GeForce RTX 4070 Ti SUPER Ultra W", 0x2705, 0x1500),
    Model::new("iGame GeForce RTX 4070 SUPER Ultra W OC", 0x2783, 0x1500),
    Model::new("iGame GeForce RTX 4070 Vulcan OC-V", 0x2786, 0x1200),
    Model::new("iGame GeForce RTX 4070 Ultra W OC-V", 0x2786, 0x1500),
    Model::new("iGame GeForce RTX 4070 SUPER Ultra W OC-V", 0x2783, 0x1500), // duplicate of iGame GeForce RTX 4070 SUPER Ultra W OC
    Model::new("iGame GeForce RTX 4080 Ultra W OC-V", 0x2704, 0x1500),
    Model::new("iGame GeForce RTX 4080 Ultra W OC-V", 0x2704, 0x1501),
    Model::new("iGame GeForce RTX 4090 Neptune OC-V", 0x2684, 0x1301),
    Model::new("iGame GeForce RTX 4090 Advanced OC-V", 0x2684, 0x1400),
    Model::new("iGame GeForce RTX 4090 Advanced OC-V", 0x2684, 0x1401),
    Model::new("iGame GeForce RTX 5060 Ultra W OC", 0x2D05, 0x1500),
    Model::new("iGame GeForce RTX 5060 Ultra W OC", 0x2D05, 0x1501),
    Model::new("iGame GeForce RTX 5060 Ti Ultra W DUO OC", 0x2D04, 0x1531),
    Model::new("iGame GeForce RTX 5060 Ti Ultra W DUO OC", 0x2D04, 0x1530),
    Model::new("iGame GeForce RTX 5070 Ultra W OC-V", 0x2F04, 0x1500),
    Model::new("iGame GeForce RTX 5070 Ultra W OC-V", 0x2F04, 0x1501),
    Model::new("iGame GeForce RTX 5070 Ti Ultra W OC", 0x2C05, 0x1500),
    Model::new("iGame GeForce RTX 5080 Ultra W OC", 0x2C02, 0x1501),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ColorfulGpu)]
}

/// Whether a card takes the 122-byte packet.
fn uses_long_packet(subsystem_device: u16) -> bool {
    subsystem_device == SUBSYSTEM_RTX4070_VULCAN_OCV
        || subsystem_device == SUBSYSTEM_RTX4090_NEPTUNE_OCV
}

/// Appends the 16-bit sum of the packet's bytes, low byte first.
fn finish_packet(mut packet: Vec<u8>, length: usize) -> Vec<u8> {
    let sum: u32 = packet[..length - 2]
        .iter()
        .map(|&byte| u32::from(byte))
        .sum();

    packet[length - 2] = sum as u8;
    packet[length - 1] = (sum >> 8) as u8;
    packet
}

/// `SetDirect`: the packet that shows `color` on the card.
fn color_packet(color: Rgb, long_packet: bool) -> Vec<u8> {
    if long_packet {
        let mut packet = vec![0u8; PACKET_LENGTH_V2];
        packet[..6].copy_from_slice(&[0xAA, 0xEF, 0x01, 0x04, 0x88, 0x26]);

        for at in (6..PACKET_LENGTH_V2 - 2).step_by(3) {
            packet[at..at + 3].copy_from_slice(&[color.r, color.g, color.b]);
        }

        finish_packet(packet, PACKET_LENGTH_V2)
    } else {
        let mut packet = vec![0u8; PACKET_LENGTH_V1];
        packet[..9].copy_from_slice(&[
            0xAA, 0xEF, 0x12, 0x03, 0x01, 0xFF, color.r, color.g, color.b,
        ]);

        finish_packet(packet, PACKET_LENGTH_V1)
    }
}

/// The plain I2C transfers the driver needs, so the handshake can be tested
/// without hardware.
trait Port {
    fn write_block(&mut self, bytes: &[u8]) -> io::Result<()>;
    fn read_block(&mut self, buffer: &mut [u8]) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
}

impl Port for BusPort<'_> {
    fn write_block(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.bus.i2c_write(ADDRESS, bytes)
    }

    fn read_block(&mut self, buffer: &mut [u8]) -> io::Result<()> {
        self.bus.i2c_read(ADDRESS, buffer)
    }
}

/// OpenRGB `TestForColorfulGPU`.
fn handshake(port: &mut dyn Port) -> bool {
    if port.write_block(&HANDSHAKE_QUERY).is_err() {
        return false;
    }

    let mut answer = [0u8; HANDSHAKE_ANSWER_LENGTH];

    port.read_block(&mut answer).is_ok() && answer[..3] == [0xAA, 0xEF, 0x81]
}

struct ColorfulGpu;

impl Driver for ColorfulGpu {
    fn name(&self) -> &'static str {
        "colorful_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut probed: Vec<u32> = Vec::new();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if probed.contains(&adapter.info.number) {
                    continue;
                }

                probed.push(adapter.info.number);

                let accepted = {
                    let mut bus = smbus::lock(&adapter.bus);
                    handshake(&mut BusPort { bus: &mut bus })
                };

                if !accepted {
                    continue;
                }

                if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                    continue;
                }

                let base = id::i2c_pci(&adapter.info, ADDRESS);
                let same = ids.iter().filter(|id| id.starts_with(&base)).count();
                let device_id = if same == 0 {
                    base
                } else {
                    format!("{base}#{}", same + 1)
                };
                ids.push(device_id.clone());

                let info = DeviceInfo {
                    id: device_id,
                    name: model.name.to_string(),
                    vendor: "Colorful".to_string(),
                    kind: DeviceKind::Gpu,
                    location: format!(
                        "{} ({}), address 0x{ADDRESS:02x}",
                        adapter.info.dev_path.display(),
                        adapter.info.name
                    ),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("GPU", 1)],
                };

                devices.push(Box::new(ColorfulCard {
                    info,
                    bus: adapter.bus.clone(),
                    long_packet: uses_long_packet(model.subsystem_device),
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &smbus::enumerate_adapters())
    }
}

/// Maps an OpenRGB iGame controller to the id `detect` builds. Several
/// registrations share a name, so the adapter named by the location decides
/// which PCI ids apply when the name alone is ambiguous.
fn import_with(controller: &OpenRgbController, adapters: &[AdapterInfo]) -> Option<DeviceConfig> {
    let candidates: Vec<&Model> = MODELS
        .iter()
        .filter(|model| model.name == controller.name)
        .collect();
    let (adapter_name, address) = controller.i2c_location()?;

    if candidates.is_empty() || address != ADDRESS {
        return None;
    }

    let device_id = match candidates.as_slice() {
        [only] => only.device_id(),
        _ => {
            let adapter = adapters.iter().find(|adapter| {
                adapter.name == adapter_name
                    && candidates.iter().any(|model| model.matches(adapter))
            })?;

            id::i2c_pci(adapter, ADDRESS)
        }
    };
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(device_id, candidates[0].name, colors))
}

/// OpenRGB's only mode for this controller, `Direct` (value 0), with per-LED
/// colours.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

struct ColorfulCard {
    info: DeviceInfo,
    bus: SharedBus,
    long_packet: bool,
}

impl Device for ColorfulCard {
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

        let packet = color_packet(*color, self.long_packet);
        let mut bus = smbus::lock(&self.bus);

        bus.i2c_write(ADDRESS, &packet)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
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
        match index {
            // OpenRGB's DeviceUpdateMode() sends the LED colours, like set_colors
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::collections::HashSet;
    use std::path::PathBuf;

    struct Fake {
        writes: Vec<Vec<u8>>,
        answer: Vec<u8>,
        fail_write: bool,
        fail_read: bool,
    }

    impl Fake {
        fn answering(answer: &[u8]) -> Fake {
            Fake {
                writes: Vec::new(),
                answer: answer.to_vec(),
                fail_write: false,
                fail_read: false,
            }
        }
    }

    impl Port for Fake {
        fn write_block(&mut self, bytes: &[u8]) -> io::Result<()> {
            if self.fail_write {
                return Err(io::Error::other("nak"));
            }

            self.writes.push(bytes.to_vec());
            Ok(())
        }

        fn read_block(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            if self.fail_read {
                return Err(io::Error::other("nak"));
            }

            let length = self.answer.len().min(buffer.len());
            buffer[..length].copy_from_slice(&self.answer[..length]);
            Ok(())
        }
    }

    fn adapter(name: &str, device: u16, subsystem: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: name.to_string(),
            dev_path: PathBuf::from("/dev/i2c-3"),
            pci_vendor: NVIDIA_VEN,
            pci_device: device,
            pci_subsystem_vendor: SUBSYSTEM_VENDOR_COLORFUL,
            pci_subsystem_device: subsystem,
            port_id: 1,
        }
    }

    #[test]
    fn registration_table_is_complete() {
        assert_eq!(MODELS.len(), 39);

        let ids: HashSet<(u16, u16)> = MODELS
            .iter()
            .map(|model| (model.device, model.subsystem_device))
            .collect();
        // 0x2783/0x1500 is registered twice
        assert_eq!(ids.len(), 38);

        let vulcan = MODELS
            .iter()
            .find(|model| model.name.contains("4070 Vulcan"))
            .unwrap();
        assert_eq!((vulcan.device, vulcan.subsystem_device), (0x2786, 0x1200));
        let neptune = MODELS
            .iter()
            .find(|model| model.name.contains("Neptune"))
            .unwrap();
        assert_eq!((neptune.device, neptune.subsystem_device), (0x2684, 0x1301));
    }

    #[test]
    fn short_packet() {
        let packet = color_packet(Rgb::new(1, 2, 3), false);
        let sum: u32 = [0xAA, 0xEF, 0x12, 0x03, 0x01, 0xFF, 1u8, 2, 3]
            .iter()
            .map(|&byte| u32::from(byte))
            .sum();

        assert_eq!(packet.len(), 11);
        assert_eq!(packet[..9], [0xAA, 0xEF, 0x12, 0x03, 0x01, 0xFF, 1, 2, 3]);
        assert_eq!(sum, 692);
        assert_eq!(packet[9], sum as u8);
        assert_eq!(packet[10], (sum >> 8) as u8);
    }

    #[test]
    fn long_packet() {
        let packet = color_packet(Rgb::new(10, 20, 30), true);

        assert_eq!(packet.len(), 122);
        assert_eq!(packet[..6], [0xAA, 0xEF, 0x01, 0x04, 0x88, 0x26]);
        assert!(packet[6..120].chunks(3).all(|led| led == [10, 20, 30]));

        let sum: u32 = packet[..120].iter().map(|&byte| u32::from(byte)).sum();
        assert_eq!(u32::from(packet[120]) | u32::from(packet[121]) << 8, sum);
        // 38 LEDs
        assert_eq!(packet[6..120].len() / 3, 38);
    }

    #[test]
    fn the_checksum_carries_into_the_high_byte() {
        let packet = color_packet(Rgb::WHITE, true);
        let sum: u32 = packet[..120].iter().map(|&byte| u32::from(byte)).sum();

        assert!(sum > 0xFF);
        assert_eq!(packet[121], (sum >> 8) as u8);
    }

    #[test]
    fn long_packet_cards() {
        assert!(uses_long_packet(0x1200));
        assert!(uses_long_packet(0x1301));
        assert!(!uses_long_packet(0x1500));
    }

    #[test]
    fn handshake_needs_the_signature() {
        let mut good = Fake::answering(&[0xAA, 0xEF, 0x81, 0x00]);
        assert!(handshake(&mut good));
        assert_eq!(good.writes, vec![HANDSHAKE_QUERY.to_vec()]);

        assert!(!handshake(&mut Fake::answering(&[0xAA, 0xEF, 0x82])));
        assert!(!handshake(&mut Fake::answering(&[])));

        let mut no_read = Fake::answering(&[0xAA, 0xEF, 0x81]);
        no_read.fail_read = true;
        assert!(!handshake(&mut no_read));

        let mut no_write = Fake::answering(&[0xAA, 0xEF, 0x81]);
        no_write.fail_write = true;
        assert!(!handshake(&mut no_write));
        assert!(no_write.writes.is_empty());
    }

    #[test]
    fn models_match_exact_pci_ids() {
        let model = &MODELS[0];
        assert!(model.matches(&adapter("NVIDIA i2c adapter 1", 0x2504, 0x140A)));
        assert!(!model.matches(&adapter("NVIDIA i2c adapter 1", 0x2504, 0x150A)));
        assert!(!model.matches(&adapter("NVIDIA i2c adapter 1", 0x2503, 0x140A)));
        assert_eq!(model.device_id(), "i2c-pci:10de:2504:7377:140a:0x61");
    }

    #[test]
    fn imports_by_name_or_adapter() {
        let mut controller = OpenRgbController {
            name: "iGame GeForce RTX 4090 Neptune OC-V".into(),
            location: "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-3), address 0x61".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };

        // unique name: no adapter needed
        assert_eq!(
            import_with(&controller, &[]).unwrap().id,
            "i2c-pci:10de:2684:7377:1301:0x61"
        );

        // ambiguous name: the adapter decides
        controller.name = "iGame GeForce RTX 4090 Advanced OC-V".into();
        assert!(import_with(&controller, &[]).is_none());

        let adapters = [adapter("NVIDIA i2c adapter 1 at 1:00.0", 0x2684, 0x1401)];
        assert_eq!(
            import_with(&controller, &adapters).unwrap().id,
            "i2c-pci:10de:2684:7377:1401:0x61"
        );

        controller.location =
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-3), address 0x4b".into();
        assert!(import_with(&controller, &adapters).is_none());
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
    }

    #[test]
    fn modes_other_than_direct_are_refused_before_any_write() {
        // /dev/null accepts no ioctl, so any write would fail
        let bus = Bus::open(std::path::Path::new("/dev/null"), false).unwrap();
        let mut card = ColorfulCard {
            info: DeviceInfo {
                id: "i2c-pci:test".into(),
                name: "Colorful test card".into(),
                vendor: "Colorful".into(),
                kind: DeviceKind::Gpu,
                location: String::new(),
                driver: "colorful_gpu".into(),
                zones: vec![ZoneInfo::fixed("GPU", 1)],
            },
            bus: std::sync::Arc::new(std::sync::Mutex::new(bus)),
            long_packet: false,
        };
        let modes = card.modes();

        assert_eq!(modes.len(), 1);
        assert!(card.set_mode(1, &modes[0].defaults, &[Rgb::BLACK]).is_err());
        // the direct mode goes the set_colors way, which checks the count first
        assert!(card.set_mode(0, &modes[0].defaults, &[]).is_err());
    }
}
