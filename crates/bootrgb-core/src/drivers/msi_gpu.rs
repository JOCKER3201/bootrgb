// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI graphics cards (GeForce GTX 10/16, RTX 20/30/40/50 and Radeon RX
//! 5000/6000/7000 Gaming, Trio, Suprim, Vanguard, ...) lit through the GPU's
//! I2C adapter.
//!
//! Ported from OpenRGB release 1.1, `Controllers/MSIGPUController`
//! (`MSIGPUController` for version 1, `MSIGPUv2Controller` for the ITE9
//! based version 2; GPL-2.0-or-later). The module exports two drivers,
//! `msi_gpu_v1` (83 registered cards) and `msi_gpu_v2` (47 cards); the
//! card tables are in `msi_gpu/cards.rs`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_I2C_PCI_DETECTOR`: an adapter matches a card when the
//! PCI vendor, device, subsystem vendor (always MSI, 0x1462) and subsystem
//! device agree exactly; the lighting controller is at I2C address 0x68. The
//! adapter must then pass the controller's own filter:
//!
//! * NVIDIA GPUs expose several I2C adapters; only `port_id == 1`
//!   (`NVIDIA i2c adapter 1 at ...`) is used.
//! * Version 1 on AMD GPUs (PCI vendor 0x1002) additionally needs an
//!   adapter named like OpenRGB's `is_amd_gpu_i2c_bus()` list (`AMD ADL`,
//!   `AMDGPU DM i2c OEM bus`, `AMDGPU i2c bit bus OEM 0x97`, as a prefix).
//!
//! OpenRGB writes nothing while detecting. Its version 1 controller reads
//! the mode, speed, brightness and colour registers when it is created;
//! here detection performs exactly one of those reads (register 0x22, the
//! mode register) and skips the card when it fails, so a bus that does not
//! answer is never written to. Version 2 reads nothing in OpenRGB and
//! nothing here: its detection is a pure PCI match.
//!
//! # What `set_colors` writes (OpenRGB "Direct" mode)
//!
//! The card is one zone `GPU` with one LED. Both versions have a static
//! mode (value 0x13) at full brightness (5 steps of 20 = 100). The sequence
//! is the one OpenRGB sends when the "Direct" mode is selected and its LED
//! update follows.
//!
//! Version 1, one register write each (`write_byte_data`), no pauses:
//!
//! 1. `0x36` brightness = 100
//! 2. `0x22` mode = 0x13
//! 3. `0x26` (unknown, always 0) = 0x00
//! 4. `0x30`, `0x31`, `0x32` = red, green, blue of colour 1
//!
//! Version 2, 20 ms pause after every write (the controller needs it):
//!
//! 1. `0x2E` (unknown) = 0x00
//! 2. `0x22` mode = 0x1C (idle, "programming")
//! 3. `0x30`, `0x31`, `0x32` = red, green, blue
//! 4. `0x36` brightness = 100
//! 5. `0x22` mode = 0x13
//!
//! The "Save" register 0x3F is never written (OpenRGB sends 0x01 on
//! version 1 and 0x00 on version 2 for "Save to device"); the effect modes
//! (Rainbow, Wave, Breathing, ...), their speed/direction registers (0x38,
//! 0x46) and the version 2 colour blocks 0x27-0x29 are not ported because
//! bootrgb only shows static colours. The version 1 card has three colour
//! registers sets (0x30, 0x27, 0x2A); only the first is used by the static
//! mode, so the device exposes one LED, and an OpenRGB profile's three
//! colours are cut down to the first one on import.
//!
//! The firmware keeps its brightness register across power cycles: bootrgb
//! overrides it with full brightness, like OpenRGB's Direct mode does.

mod cards;

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::pci::{ATI_VEN, NVIDIA_VEN};
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

pub use cards::{Card, MSI_SUBSYSTEM_VENDOR, V1_CARDS, V2_CARDS};

const VENDOR: &str = "MSI";

/// The register map shared by both versions; the version 1 constants carry
/// the OpenRGB names (`MSI_GPU_REG_*`, `MSI_GPU_V2_REG_*`).
const REG_MODE: u8 = 0x22;
const REG_BRIGHTNESS: u8 = 0x36;
const REG_R1: u8 = 0x30;
const REG_G1: u8 = 0x31;
const REG_B1: u8 = 0x32;
/// Version 1 `MSI_GPU_REG_UNKNOWN`.
const V1_REG_UNKNOWN: u8 = 0x26;
/// Version 2 `MSI_GPU_V2_REG_UNKNOWN`.
const V2_REG_UNKNOWN: u8 = 0x2E;

const MODE_STATIC: u8 = 0x13;
/// Version 2 `MSI_GPU_V2_MODE_IDLE`.
const V2_MODE_IDLE: u8 = 0x1C;

/// `MSI_GPU_BRIGHTNESS_MAX` steps of `MSI_GPU_BRIGHTNESS_MULTI`.
const BRIGHTNESS_FULL: u8 = 5 * 20;

/// Version 2 sleeps this long after every register write.
const V2_WRITE_PAUSE: Duration = Duration::from_millis(20);

/// `RECOGNIZED_I2C_BUS_NAMES` of OpenRGB's `i2c_amd_gpu.h`.
const AMD_GPU_BUS_NAMES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
];

/// The two controller generations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Version {
    V1,
    V2,
}

impl Version {
    fn driver_name(self) -> &'static str {
        match self {
            Version::V1 => "msi_gpu_v1",
            Version::V2 => "msi_gpu_v2",
        }
    }

    fn cards(self) -> &'static [Card] {
        match self {
            Version::V1 => &V1_CARDS,
            Version::V2 => &V2_CARDS,
        }
    }

    fn write_pause(self) -> Duration {
        match self {
            Version::V1 => Duration::ZERO,
            Version::V2 => V2_WRITE_PAUSE,
        }
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(MsiGpuDriver {
            version: Version::V1,
        }),
        Box::new(MsiGpuDriver {
            version: Version::V2,
        }),
    ]
}

/// OpenRGB `is_amd_gpu_i2c_bus()`: the adapter name starts with one of the
/// recognised names.
pub fn is_amd_gpu_i2c_bus(adapter_name: &str) -> bool {
    AMD_GPU_BUS_NAMES
        .iter()
        .any(|name| adapter_name.starts_with(name))
}

/// The bus filter of `DetectMSIGPUControllers` / `DetectMSIGPUv2Controllers`.
fn bus_accepted(version: Version, adapter: &AdapterInfo) -> bool {
    let nvidia_ok = adapter.pci_vendor != NVIDIA_VEN || adapter.port_id == 1;

    match version {
        Version::V1 => {
            nvidia_ok && (adapter.pci_vendor != ATI_VEN || is_amd_gpu_i2c_bus(&adapter.name))
        }
        Version::V2 => nvidia_ok,
    }
}

fn card_matches(card: &Card, adapter: &AdapterInfo) -> bool {
    adapter.matches_pci(
        card.vendor,
        card.device,
        MSI_SUBSYSTEM_VENDOR,
        card.subsystem_device,
    )
}

/// The register accesses the driver needs, so the detection probe and the
/// write sequences can be tested without hardware.
trait Registers {
    fn read(&mut self, register: u8) -> io::Result<u8>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

/// The registers of the controller at one address of a locked bus.
struct BusRegisters<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Registers for BusRegisters<'_> {
    fn read(&mut self, register: u8) -> io::Result<u8> {
        self.bus.read_byte_data(self.address, register)
    }

    fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write_byte_data(self.address, register, value)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// One register write followed by the version's pause.
fn write_paced(
    port: &mut impl Registers,
    version: Version,
    register: u8,
    value: u8,
) -> io::Result<()> {
    port.write(register, value)?;

    let pause = version.write_pause();

    if !pause.is_zero() {
        port.pause(pause);
    }

    Ok(())
}

/// Shows `color` in the static mode at full brightness.
fn write_static(port: &mut impl Registers, version: Version, color: Rgb) -> io::Result<()> {
    match version {
        Version::V1 => {
            write_paced(port, version, REG_BRIGHTNESS, BRIGHTNESS_FULL)?;
            write_paced(port, version, REG_MODE, MODE_STATIC)?;
            write_paced(port, version, V1_REG_UNKNOWN, 0x00)?;
            write_color(port, version, color)
        }
        Version::V2 => {
            write_paced(port, version, V2_REG_UNKNOWN, 0x00)?;
            write_paced(port, version, REG_MODE, V2_MODE_IDLE)?;
            write_color(port, version, color)?;
            write_paced(port, version, REG_BRIGHTNESS, BRIGHTNESS_FULL)?;
            write_paced(port, version, REG_MODE, MODE_STATIC)
        }
    }
}

/// `SetRGB1`.
fn write_color(port: &mut impl Registers, version: Version, color: Rgb) -> io::Result<()> {
    write_paced(port, version, REG_R1, color.r)?;
    write_paced(port, version, REG_G1, color.g)?;
    write_paced(port, version, REG_B1, color.b)
}

struct MsiGpuDriver {
    version: Version,
}

impl MsiGpuDriver {
    fn detect_on(&self, ctx: &mut DetectContext, adapter: &Adapter, card: &Card) -> Option<MsiGpu> {
        if self.version == Version::V1 {
            // Stands in for the register reads of the OpenRGB constructor
            let probe = {
                let mut bus = smbus::lock(&adapter.bus);
                BusRegisters {
                    bus: &mut bus,
                    address: card.address,
                }
                .read(REG_MODE)
            };

            if let Err(err) = probe {
                ctx.log(format!(
                    "{}: no answer from address 0x{:02x} on {}: {err}",
                    card.name, card.address, adapter.info.name
                ));
                return None;
            }
        }

        if !ctx.claim(format!(
            "i2c-{}:0x{:02x}",
            adapter.info.number, card.address
        )) {
            return None;
        }

        let info = DeviceInfo {
            id: crate::id::i2c_pci(&adapter.info, card.address),
            name: card.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                card.address
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("GPU", 1)],
        };

        Some(MsiGpu {
            info,
            bus: adapter.bus.clone(),
            address: card.address,
            version: self.version,
        })
    }
}

impl Driver for MsiGpuDriver {
    fn name(&self) -> &'static str {
        self.version.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<MsiGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for card in self.version.cards() {
            for adapter in adapters.iter().filter(|adapter| {
                card_matches(card, &adapter.info) && bus_accepted(self.version, &adapter.info)
            }) {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, card) {
                    // Two identical cards share their PCI ids
                    let same = found
                        .iter()
                        .filter(|other| other.info.id.split('#').next() == Some(&gpu.info.id))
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
        import_with(self.version.cards(), controller, smbus::enumerate_adapters)
    }
}

/// Maps an OpenRGB MSI GPU controller to its device id. Several cards share
/// a name (they differ in the PCI ids only); those are told apart by the
/// adapter the controller's location names, looked up on the running system.
fn import_with(
    cards: &[Card],
    controller: &OpenRgbController,
    adapters: impl FnOnce() -> Vec<AdapterInfo>,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let candidates: Vec<&Card> = cards
        .iter()
        .filter(|card| card.name == controller.name)
        .collect();
    let (adapter_name, _) = controller.i2c_location()?;

    let card = match candidates.as_slice() {
        [] => return None,
        [only] => *only,
        _ => {
            let adapters = adapters();

            candidates.iter().copied().find(|card| {
                adapters
                    .iter()
                    .any(|adapter| adapter.name == adapter_name && card_matches(card, adapter))
            })?
        }
    };

    let mut colors = controller.effective_colors();

    // The static mode shows the first colour only
    colors.truncate(1);

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(card.device_id(), card.name, colors))
}

/// A detected card.
struct MsiGpu {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    version: Version,
}

impl Device for MsiGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes {} colour, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusRegisters {
            bus: &mut bus,
            address: self.address,
        };

        write_static(&mut port, self.version, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[derive(Default)]
    struct Fake {
        read_result: Option<u8>,
        writes: Vec<(u8, u8)>,
        pauses: Vec<Duration>,
        fail_write_at: Option<usize>,
    }

    impl Registers for Fake {
        fn read(&mut self, _register: u8) -> io::Result<u8> {
            self.read_result.ok_or_else(|| io::Error::other("no ack"))
        }

        fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, value));
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn adapter(vendor: u16, device: u16, subsystem: u16, name: &str, port_id: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: name.to_string(),
            dev_path: "/dev/i2c-3".into(),
            pci_vendor: vendor,
            pci_device: device,
            pci_subsystem_vendor: MSI_SUBSYSTEM_VENDOR,
            pci_subsystem_device: subsystem,
            port_id,
        }
    }

    #[test]
    fn tables_match_openrgb_counts() {
        assert_eq!(V1_CARDS.len(), 83);
        assert_eq!(V2_CARDS.len(), 47);
        assert!(V1_CARDS
            .iter()
            .chain(&V2_CARDS)
            .all(|card| card.address == 0x68));
        assert_eq!(
            V1_CARDS
                .iter()
                .filter(|card| card.vendor == ATI_VEN)
                .count(),
            15
        );
        assert!(V2_CARDS.iter().all(|card| card.vendor == NVIDIA_VEN));
    }

    #[test]
    fn card_keys_are_unique_across_versions() {
        let keys: HashSet<(u16, u16, u16)> = V1_CARDS
            .iter()
            .chain(&V2_CARDS)
            .map(|card| (card.vendor, card.device, card.subsystem_device))
            .collect();

        assert_eq!(keys.len(), V1_CARDS.len() + V2_CARDS.len());
    }

    #[test]
    fn known_cards_have_their_ids() {
        let find = |cards: &'static [Card], name: &str| {
            cards
                .iter()
                .find(|card| card.name == name)
                .copied()
                .unwrap()
        };

        let suprim = find(&V2_CARDS, "MSI GeForce RTX 5090 SUPRIM SOC");
        assert_eq!(
            (suprim.vendor, suprim.device, suprim.subsystem_device),
            (0x10DE, 0x2B85, 0x5301)
        );
        assert_eq!(
            suprim.device_id(),
            "i2c-pci:10de:2b85:1462:5301:0x68".to_string()
        );

        let gtx = find(&V1_CARDS, "MSI GeForce GTX 1070 Gaming X");
        assert_eq!(
            (gtx.vendor, gtx.device, gtx.subsystem_device),
            (0x10DE, 0x1B81, 0x3306)
        );

        let radeon = find(&V1_CARDS, "MSI Radeon RX 7900 XTX Gaming X Trio");
        assert_eq!(radeon.vendor, 0x1002);
    }

    #[test]
    fn device_id_matches_the_core_scheme() {
        let card = V2_CARDS[0];
        let info = adapter(card.vendor, card.device, card.subsystem_device, "x", 1);

        assert_eq!(card.device_id(), crate::id::i2c_pci(&info, card.address));
    }

    #[test]
    fn nvidia_needs_port_one() {
        let card = V2_CARDS[0];
        let port1 = adapter(
            card.vendor,
            card.device,
            card.subsystem_device,
            "NVIDIA i2c adapter 1 at 1:00.0",
            1,
        );
        let port4 = adapter(
            card.vendor,
            card.device,
            card.subsystem_device,
            "NVIDIA i2c adapter 4 at 1:00.0",
            4,
        );

        assert!(card_matches(&card, &port1));
        assert!(bus_accepted(Version::V2, &port1));
        assert!(!bus_accepted(Version::V2, &port4));
        assert!(!bus_accepted(Version::V1, &port4));
    }

    #[test]
    fn amd_needs_a_recognised_bus_name_in_version_one() {
        let ok = adapter(ATI_VEN, 0x73BF, 0x3951, "AMDGPU DM i2c OEM bus 3", 0);
        let bit = adapter(ATI_VEN, 0x73BF, 0x3951, "AMDGPU i2c bit bus OEM 0x97", 0);
        let aux = adapter(ATI_VEN, 0x73BF, 0x3951, "AMDGPU DM aux hw bus 2", 2);

        assert!(bus_accepted(Version::V1, &ok));
        assert!(bus_accepted(Version::V1, &bit));
        assert!(!bus_accepted(Version::V1, &aux));
        assert!(is_amd_gpu_i2c_bus("AMD ADL i2c"));
        assert!(!is_amd_gpu_i2c_bus("the AMD ADL"));
    }

    #[test]
    fn version_one_writes_the_static_mode_sequence() {
        let mut fake = Fake::default();

        write_static(&mut fake, Version::V1, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            vec![
                (0x36, 100),
                (0x22, 0x13),
                (0x26, 0x00),
                (0x30, 0x11),
                (0x31, 0x22),
                (0x32, 0x33),
            ]
        );
        assert!(fake.pauses.is_empty());
    }

    #[test]
    fn version_two_writes_the_static_mode_sequence_with_pauses() {
        let mut fake = Fake::default();

        write_static(&mut fake, Version::V2, Rgb::new(0xAA, 0xBB, 0xCC)).unwrap();

        assert_eq!(
            fake.writes,
            vec![
                (0x2E, 0x00),
                (0x22, 0x1C),
                (0x30, 0xAA),
                (0x31, 0xBB),
                (0x32, 0xCC),
                (0x36, 100),
                (0x22, 0x13),
            ]
        );
        assert_eq!(fake.pauses, vec![V2_WRITE_PAUSE; 7]);
    }

    #[test]
    fn never_writes_the_save_register() {
        for version in [Version::V1, Version::V2] {
            let mut fake = Fake::default();

            write_static(&mut fake, version, Rgb::WHITE).unwrap();

            assert!(fake.writes.iter().all(|(register, _)| *register != 0x3F));
        }
    }

    #[test]
    fn a_failed_write_stops_the_sequence() {
        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };

        assert!(write_static(&mut fake, Version::V1, Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 2);
    }

    #[test]
    fn probe_reads_only() {
        let mut fake = Fake {
            read_result: Some(0x13),
            ..Fake::default()
        };

        assert_eq!(fake.read(REG_MODE).unwrap(), 0x13);
        assert!(fake.writes.is_empty());
    }

    fn profile_controller(name: &str, location: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: "MSI".to_string(),
            location: location.to_string(),
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_a_uniquely_named_card_without_looking_at_the_system() {
        let controller = profile_controller(
            "MSI GeForce RTX 5090 SUPRIM SOC",
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x68",
            vec![Rgb::new(1, 2, 3)],
        );

        let config =
            import_with(&V2_CARDS, &controller, || panic!("no enumeration needed")).unwrap();

        assert_eq!(config.id, "i2c-pci:10de:2b85:1462:5301:0x68");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
    }

    #[test]
    fn imports_keep_the_first_of_three_colours() {
        let controller = profile_controller(
            "MSI GeForce RTX 3090 Suprim X",
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x68",
            vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)],
        );

        let config = import_with(&V1_CARDS, &controller, Vec::new).unwrap();

        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
    }

    #[test]
    fn imports_tell_same_named_cards_apart_by_the_adapter() {
        let controller = profile_controller(
            "MSI GeForce RTX 2060 Gaming Z",
            "I2C: NVIDIA i2c adapter 1 at 2:00.0 (/dev/i2c-7), address 0x68",
            vec![Rgb::new(9, 9, 9)],
        );
        let candidates: Vec<&Card> = V1_CARDS
            .iter()
            .filter(|card| card.name == "MSI GeForce RTX 2060 Gaming Z")
            .collect();
        assert!(candidates.len() > 1);

        let wanted = candidates[1];
        let system = vec![
            adapter(0x10DE, 0x1111, 0x2222, "NVIDIA i2c adapter 1 at 1:00.0", 1),
            adapter(
                wanted.vendor,
                wanted.device,
                wanted.subsystem_device,
                "NVIDIA i2c adapter 1 at 2:00.0",
                1,
            ),
        ];

        let config = import_with(&V1_CARDS, &controller, || system).unwrap();
        assert_eq!(config.id, wanted.device_id());

        // Not installed: nothing to import
        assert!(import_with(&V1_CARDS, &controller, Vec::new).is_none());
    }

    #[test]
    fn imports_ignore_other_vendors_and_unknown_names() {
        let mut controller = profile_controller(
            "MSI GeForce RTX 5090 SUPRIM SOC",
            "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x68",
            vec![Rgb::WHITE],
        );

        assert!(import_with(&V1_CARDS, &controller, Vec::new).is_none());

        controller.vendor = "ASUS".to_string();
        assert!(import_with(&V2_CARDS, &controller, Vec::new).is_none());
    }

    #[test]
    fn driver_names_are_well_formed() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();

        assert_eq!(names, vec!["msi_gpu_v1", "msi_gpu_v2"]);
    }
}
