// SPDX-License-Identifier: GPL-2.0-or-later
//
//! PNY GeForce RTX 50 series "ARGB Epic-X" graphics cards, lit through the
//! NVIDIA I2C adapters.
//!
//! Ported from OpenRGB release 1.1, `Controllers/PNYARGBEpicXGPUController`
//! (Peter Berendi, Adam Honse; GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_I2C_PCI_DETECTOR` for seven cards (NVIDIA vendor id,
//! PNY subsystem vendor 0x196E, controller address 0x60). The detector
//! accepts an adapter whose four PCI ids match exactly and whose `port_id`
//! is 1 (`NVIDIA i2c adapter 1`). There is no probe: OpenRGB neither reads
//! nor writes anything during detection, and neither does this driver.
//!
//! | Card | Device | Subsystem | Variant |
//! |---|---|---|---|
//! | RTX 5060 Ti ARGB Epic-X OC | 0x2D04 | 0x143E | small |
//! | RTX 5070 ARGB Epic-X OC | 0x2F04 | 0x1439 | small |
//! | RTX 5070 Ti ARGB Epic-X | 0x2C05 | 0x143B | small |
//! | RTX 5070 Ti ARGB Epic-X OC | 0x2C05 | 0x143A | small |
//! | RTX 5070 Ti ARGB Epic-X OC | 0x2C05 | 0x144A | small |
//! | RTX 5080 ARGB Epic-X OC | 0x2C02 | 0x1435 | large |
//! | RTX 5090 ARGB Epic-X OC | 0x2B85 | 0x1446 | large |
//!
//! # LEDs
//!
//! The registers are zones (`0x02` arrow, `0x04` front, `0x0F` rear logo)
//! and every LED is addressed by an index inside its register zone:
//!
//! | Zone | LEDs | Register | Index |
//! |---|---|---|---|
//! | Logo (small) / Side Logo (large) | 4 | 0x04 | 20-23 |
//! | Front | 20 | 0x04 | 0-19 |
//! | Arrow | 17 (small), 19 (large) | 0x02 | 0-16 / 0-18 |
//! | Rear Logo (large only) | 1 | 0x0F | 0 |
//!
//! # Writes
//!
//! [`Device::set_colors`] does what OpenRGB's Direct mode does: first every
//! register zone is put into direct mode (`mode 0x09`, speed 0, brightness
//! 0xFF) with an I2C block write of `[mode, brightness, speed, 0, r, g, b]`
//! to the zone register, then each LED gets `[0x09, 0xFF, index, 0, r, g,
//! b]` written to its zone register. Colours are plain R, G, B. Nothing is
//! saved to the card (OpenRGB marks the controller "no save").

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x60;
/// `NVIDIA i2c adapter 1`: the only adapter that carries the controller.
const PORT_ID: u16 = 1;

const PNY_SUB_VEN: u16 = 0x196E;

const REG_ZONE_ARROW: u8 = 0x02;
const REG_ZONE_FRONT: u8 = 0x04;
const REG_ZONE_LOGO: u8 = 0x0F;

/// `PNY_GPU_MODE_ARGB_DIRECT`.
const MODE_DIRECT: u8 = 0x09;
const BRIGHTNESS_FULL: u8 = 0xFF;

const SIDE_LOGO_LEDS: usize = 4;
/// The side logo LEDs follow the 20 front LEDs in the FRONT register zone.
const SIDE_LOGO_INDEX_BASE: u8 = 20;
const FRONT_LEDS: usize = 20;
const ARROW_LEDS_SMALL: usize = 17;
const ARROW_LEDS_LARGE: usize = 19;

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
    /// The large variant (5080, 5090) has a rear logo and a longer arrow.
    large: bool,
}

const MODELS: [Model; 7] = [
    Model {
        name: "PNY GeForce RTX 5060Ti ARGB Epic-X OC",
        device: 0x2D04,
        subsystem_device: 0x143E,
        large: false,
    },
    Model {
        name: "PNY GeForce RTX 5070 ARGB Epic-X OC",
        device: 0x2F04,
        subsystem_device: 0x1439,
        large: false,
    },
    Model {
        name: "PNY GeForce RTX 5070Ti ARGB Epic-X",
        device: 0x2C05,
        subsystem_device: 0x143B,
        large: false,
    },
    Model {
        name: "PNY GeForce RTX 5070Ti ARGB Epic-X OC",
        device: 0x2C05,
        subsystem_device: 0x143A,
        large: false,
    },
    Model {
        name: "PNY GeForce RTX 5070Ti ARGB Epic-X OC",
        device: 0x2C05,
        subsystem_device: 0x144A,
        large: false,
    },
    Model {
        name: "PNY GeForce RTX 5080 ARGB Epic-X OC",
        device: 0x2C02,
        subsystem_device: 0x1435,
        large: true,
    },
    Model {
        name: "PNY GeForce RTX 5090 ARGB Epic-X OC",
        device: 0x2B85,
        subsystem_device: 0x1446,
        large: true,
    },
];

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(NVIDIA_VEN, self.device, PNY_SUB_VEN, self.subsystem_device)
            && adapter.port_id == PORT_ID
    }

    fn layout(&self) -> Vec<Segment> {
        layout(self.large)
    }
}

/// One zone of the card and where its LEDs live in the controller.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Segment {
    name: &'static str,
    leds: usize,
    /// Zone register the LEDs are written to.
    register: u8,
    /// Index of the first LED inside that register zone.
    first_index: u8,
}

/// The zones of a card, in OpenRGB's order.
fn layout(large: bool) -> Vec<Segment> {
    let mut segments = vec![
        Segment {
            name: if large { "Side Logo" } else { "Logo" },
            leds: SIDE_LOGO_LEDS,
            register: REG_ZONE_FRONT,
            first_index: SIDE_LOGO_INDEX_BASE,
        },
        Segment {
            name: "Front",
            leds: FRONT_LEDS,
            register: REG_ZONE_FRONT,
            first_index: 0,
        },
        Segment {
            name: "Arrow",
            leds: if large {
                ARROW_LEDS_LARGE
            } else {
                ARROW_LEDS_SMALL
            },
            register: REG_ZONE_ARROW,
            first_index: 0,
        },
    ];

    if large {
        segments.push(Segment {
            name: "Rear Logo",
            leds: 1,
            register: REG_ZONE_LOGO,
            first_index: 0,
        });
    }

    segments
}

/// The zone registers OpenRGB's `DeviceUpdateMode` switches to direct mode.
fn mode_registers(large: bool) -> Vec<u8> {
    let mut registers = vec![REG_ZONE_FRONT, REG_ZONE_ARROW];

    if large {
        registers.push(REG_ZONE_LOGO);
    }

    registers
}

/// OpenRGB `SetZoneMode`.
fn zone_mode_packet(mode: u8, speed: u8, brightness: u8, subcommand: u8, color: Rgb) -> [u8; 7] {
    [
        mode, brightness, speed, subcommand, color.r, color.g, color.b,
    ]
}

/// OpenRGB `SetLEDDirect`.
fn led_packet(index: u8, mode: u8, color: Rgb) -> [u8; 7] {
    [mode, 0xFF, index, 0x00, color.r, color.g, color.b]
}

/// The one register access the driver needs, so the write sequence can be
/// tested without hardware.
trait Port {
    /// I2C block write of `data` to `register` (OpenRGB
    /// `i2c_smbus_write_i2c_block_data`).
    fn write_block(&mut self, register: u8, data: &[u8]) -> io::Result<()>;
}

struct BusPort<'a> {
    bus: &'a mut Bus,
}

impl Port for BusPort<'_> {
    fn write_block(&mut self, register: u8, data: &[u8]) -> io::Result<()> {
        self.bus.write_i2c_block_data(ADDRESS, register, data)
    }
}

/// Direct mode, as OpenRGB `DeviceUpdateMode` followed by
/// `DeviceUpdateLEDs`. All writes are attempted; the first error is
/// returned afterwards, like OpenRGB (which ignores them) would continue.
fn write_direct(port: &mut dyn Port, large: bool, colors: &[Rgb]) -> io::Result<()> {
    let mut first_error: Option<io::Error> = None;
    let mut record = |result: io::Result<()>| {
        if let Err(err) = result {
            first_error.get_or_insert(err);
        }
    };

    let mode = zone_mode_packet(MODE_DIRECT, 0, BRIGHTNESS_FULL, 0, Rgb::BLACK);

    for register in mode_registers(large) {
        record(port.write_block(register, &mode));
    }

    let mut next = colors.iter();

    for segment in layout(large) {
        for led in 0..segment.leds {
            let color = next.next().copied().unwrap_or(Rgb::BLACK);
            let packet = led_packet(segment.first_index + led as u8, MODE_DIRECT, color);
            record(port.write_block(segment.register, &packet));
        }
    }

    first_error.map_or(Ok(()), Err)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PnyEpicXGpu)]
}

struct PnyEpicXGpu;

impl Driver for PnyEpicXGpu {
    fn name(&self) -> &'static str {
        "pny_epic_x_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<PnyGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                    continue;
                }

                let mut gpu = PnyGpu::new(self.name(), model, adapter);
                // Identical cards share their PCI ids
                let same = found
                    .iter()
                    .filter(|other| other.info.id == gpu.info.id)
                    .count();

                if same > 0 {
                    gpu.info.id = format!("{}#{}", gpu.info.id, same + 1);
                }

                found.push(gpu);
            }
        }

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &smbus::enumerate_adapters())
    }
}

/// Maps an OpenRGB "PNY ... Epic-X" controller to the id of the adapter its
/// location names. Several models share a name, so the adapter's PCI ids
/// decide.
fn import_with(controller: &OpenRgbController, adapters: &[AdapterInfo]) -> Option<DeviceConfig> {
    let (adapter_name, address) = controller.i2c_location()?;
    let adapter = adapters.iter().find(|adapter| {
        adapter.name == adapter_name
            && MODELS
                .iter()
                .any(|model| model.name == controller.name && model.matches(adapter))
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        id::i2c_pci(adapter, address),
        controller.name.as_str(),
        colors,
    ))
}

/// A detected card.
struct PnyGpu {
    info: DeviceInfo,
    bus: SharedBus,
    large: bool,
}

impl PnyGpu {
    fn new(driver: &str, model: &Model, adapter: &Adapter) -> PnyGpu {
        let info = DeviceInfo {
            id: id::i2c_pci(&adapter.info, ADDRESS),
            name: model.name.to_string(),
            vendor: "PNY".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: driver.to_string(),
            zones: model
                .layout()
                .iter()
                .map(|segment| ZoneInfo::fixed(segment.name, segment.leds))
                .collect(),
        };

        PnyGpu {
            info,
            bus: adapter.bus.clone(),
            large: model.large,
        }
    }
}

impl Device for PnyGpu {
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

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort { bus: &mut bus };

        write_direct(&mut port, self.large, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        writes: Vec<(u8, Vec<u8>)>,
        fail_at: Option<usize>,
    }

    impl Port for Recorder {
        fn write_block(&mut self, register: u8, data: &[u8]) -> io::Result<()> {
            let index = self.writes.len();
            self.writes.push((register, data.to_vec()));

            if self.fail_at == Some(index) {
                Err(io::Error::other("nak"))
            } else {
                Ok(())
            }
        }
    }

    fn adapter(device: u16, subsystem: u16, port_id: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: format!("NVIDIA i2c adapter {port_id} at 1:00.0"),
            dev_path: PathBuf::from("/dev/i2c-3"),
            pci_vendor: NVIDIA_VEN,
            pci_device: device,
            pci_subsystem_vendor: PNY_SUB_VEN,
            pci_subsystem_device: subsystem,
            port_id,
        }
    }

    #[test]
    fn has_all_seven_detectors() {
        assert_eq!(MODELS.len(), 7);
        let small = MODELS.iter().filter(|model| !model.large).count();
        assert_eq!(small, 5);
        assert!(MODELS[5].large && MODELS[6].large);
        assert_eq!(MODELS[6].device, 0x2B85);
        assert_eq!(MODELS[6].subsystem_device, 0x1446);
    }

    #[test]
    fn matches_pci_ids_and_port() {
        let model = &MODELS[6];
        assert!(model.matches(&adapter(0x2B85, 0x1446, 1)));
        assert!(!model.matches(&adapter(0x2B85, 0x1446, 0)));
        assert!(!model.matches(&adapter(0x2B85, 0x1445, 1)));
        assert!(!model.matches(&adapter(0x2C02, 0x1446, 1)));
    }

    #[test]
    fn layouts() {
        let small = layout(false);
        let counts: Vec<usize> = small.iter().map(|segment| segment.leds).collect();
        assert_eq!(counts, [4, 20, 17]);
        assert_eq!(small[0].name, "Logo");

        let large = layout(true);
        let counts: Vec<usize> = large.iter().map(|segment| segment.leds).collect();
        assert_eq!(counts, [4, 20, 19, 1]);
        assert_eq!(large[0].name, "Side Logo");
        assert_eq!(large[3].register, REG_ZONE_LOGO);
    }

    #[test]
    fn packets() {
        assert_eq!(
            zone_mode_packet(MODE_DIRECT, 0, 0xFF, 0, Rgb::BLACK),
            [0x09, 0xFF, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            led_packet(21, MODE_DIRECT, Rgb::new(1, 2, 3)),
            [0x09, 0xFF, 21, 0, 1, 2, 3]
        );
    }

    #[test]
    fn writes_mode_then_every_led() {
        let colors: Vec<Rgb> = (0..45).map(|i| Rgb::new(i as u8, 0, 0)).collect();
        let mut port = Recorder::default();
        write_direct(&mut port, true, &colors).unwrap();

        // Three mode writes, then 4 + 20 + 19 + 1 LEDs
        assert_eq!(port.writes.len(), 3 + 44);
        assert_eq!(port.writes[0], (0x04, vec![9, 0xFF, 0, 0, 0, 0, 0]));
        assert_eq!(port.writes[1].0, 0x02);
        assert_eq!(port.writes[2].0, 0x0F);

        // First LED: side logo LED 0 is index 20 of the front register
        assert_eq!(port.writes[3], (0x04, vec![9, 0xFF, 20, 0, 0, 0, 0]));
        // First front LED
        assert_eq!(port.writes[7], (0x04, vec![9, 0xFF, 0, 0, 4, 0, 0]));
        // Last arrow LED and the rear logo
        assert_eq!(
            port.writes[3 + 4 + 20 + 18],
            (0x02, vec![9, 0xFF, 18, 0, 42, 0, 0])
        );
        assert_eq!(port.writes[3 + 43], (0x0F, vec![9, 0xFF, 0, 0, 43, 0, 0]));
    }

    #[test]
    fn small_variant_has_no_logo_register() {
        let colors = vec![Rgb::WHITE; 41];
        let mut port = Recorder::default();
        write_direct(&mut port, false, &colors).unwrap();

        assert_eq!(port.writes.len(), 2 + 41);
        assert!(port
            .writes
            .iter()
            .all(|(register, _)| *register != REG_ZONE_LOGO));
    }

    #[test]
    fn failures_do_not_stop_the_sequence() {
        let colors = vec![Rgb::WHITE; 41];
        let mut port = Recorder {
            fail_at: Some(5),
            ..Recorder::default()
        };

        assert!(write_direct(&mut port, false, &colors).is_err());
        assert_eq!(port.writes.len(), 43);
    }

    #[test]
    fn imports_by_adapter_pci_ids() {
        let profile = r#"{"controllers":[{"name":"PNY GeForce RTX 5070Ti ARGB Epic-X OC",
            "location":"I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-3), address 0x60",
            "active_mode":0,"modes":[{"name":"Direct"}],"zones":[],
            "colors":[16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let adapters = [adapter(0x2C05, 0x144A, 1), adapter(0x2C05, 0x143A, 1)];

        let config = import_with(&controllers[0], &adapters[..1]).unwrap();
        assert_eq!(config.id, "i2c-pci:10de:2c05:196e:144a:0x60");

        let wrong = [adapter(0x2C05, 0x143B, 1)];
        assert!(import_with(&controllers[0], &wrong).is_none());
    }
}
