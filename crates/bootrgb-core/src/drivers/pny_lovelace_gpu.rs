//! PNY GeForce RTX 40 series (XLR8 VERTO and UPRISING) graphics cards, lit
//! through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `PNYLovelaceGPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the 12 card registrations,
//! the LED layout and the register write.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x60): an
//! adapter whose four PCI ids match one of the cards below exactly and
//! whose port id is 1 (the NVIDIA adapter number the controller sits on).
//! Like OpenRGB, detection does not talk to the card at all: the exact
//! subsystem id is the identification.
//!
//! The card has three LEDs: the fan, the right side and the left side (all
//! in one `GPU Zone`). [`Device::set_colors`] writes, per LED, the 7-byte
//! I2C block `06 FF <led> 00 R G B` to register 0x02 (OpenRGB's Static
//! mode, full brightness). OpenRGB's own modes are "no save" and there is
//! no flash command on this controller, so nothing is stored by bootrgb.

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
/// The NVIDIA adapter (OpenRGB `port_id`) the controller is on.
const PORT_ID: u16 = 1;

const PNY_SUB_VEN: u16 = 0x196E;

const NVIDIA_RTX4070TI_DEV: u16 = 0x2782;
const NVIDIA_RTX4070TIS_DEV: u16 = 0x2705;
const NVIDIA_RTX4080_DEV: u16 = 0x2704;
const NVIDIA_RTX4080S_DEV: u16 = 0x2702;
const NVIDIA_RTX4090_DEV: u16 = 0x2684;

const REG_LIGHTING: u8 = 0x02;
const MODE_STATIC: u8 = 0x06;
const BRIGHTNESS_FULL: u8 = 0xFF;

const LED_NAMES: [&str; 3] = ["Fan LED", "Right LED", "Left LED"];

/// One card OpenRGB registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

const MODELS: [Model; 12] = [
    Model {
        name: "PNY GeForce RTX 4070 Ti XLR8 VERTO Epic-X",
        device: NVIDIA_RTX4070TI_DEV,
        subsystem_device: 0x13D4,
    },
    Model {
        name: "PNY GeForce RTX 4070 Ti XLR8 VERTO REV1",
        device: NVIDIA_RTX4070TI_DEV,
        subsystem_device: 0x13B1,
    },
    Model {
        name: "PNY GeForce RTX 4070 Ti XLR8 VERTO REV2",
        device: NVIDIA_RTX4070TI_DEV,
        subsystem_device: 0x13D5,
    },
    Model {
        name: "PNY GeForce RTX 4070 Ti XLR8 VERTO OC",
        device: NVIDIA_RTX4070TI_DEV,
        subsystem_device: 0x13B2,
    },
    Model {
        name: "PNY GeForce RTX 4070 Ti Super XLR8 VERTO OC",
        device: NVIDIA_RTX4070TIS_DEV,
        subsystem_device: 0x141C,
    },
    Model {
        name: "PNY GeForce RTX 4080 XLR8 UPRISING",
        device: NVIDIA_RTX4080_DEV,
        subsystem_device: 0x13C2,
    },
    Model {
        name: "PNY GeForce RTX 4080 XLR8 VERTO",
        device: NVIDIA_RTX4080_DEV,
        subsystem_device: 0x13BB,
    },
    Model {
        name: "PNY GeForce RTX 4080 SUPER XLR8 VERTO",
        device: NVIDIA_RTX4080S_DEV,
        subsystem_device: 0x1418,
    },
    Model {
        name: "PNY GeForce RTX 4080 XLR8 Verto Epic-X",
        device: NVIDIA_RTX4080_DEV,
        subsystem_device: 0x13BC,
    },
    Model {
        name: "PNY GeForce RTX 4090 XLR8 VERTO",
        device: NVIDIA_RTX4090_DEV,
        subsystem_device: 0x13AE,
    },
    Model {
        name: "PNY GeForce RTX 4090 XLR8 Verto Epic-X",
        device: NVIDIA_RTX4090_DEV,
        subsystem_device: 0x13D8,
    },
    Model {
        name: "PNY GeForce RTX 4090 XLR8 Verto Epic-X OC",
        device: NVIDIA_RTX4090_DEV,
        subsystem_device: 0x13D9,
    },
];

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.port_id == PORT_ID
            && adapter.matches_pci(NVIDIA_VEN, self.device, PNY_SUB_VEN, self.subsystem_device)
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, PNY_SUB_VEN, self.subsystem_device
        )
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PnyLovelaceGpu)]
}

/// The register block of OpenRGB's `SetDirect` for one LED.
fn direct_block(led: u8, color: Rgb) -> [u8; 7] {
    [
        MODE_STATIC,
        BRIGHTNESS_FULL,
        led,
        0x00,
        color.r,
        color.g,
        color.b,
    ]
}

/// The bus access the driver needs, so the writes can be tested.
trait Port {
    fn write_block(&mut self, register: u8, data: &[u8]) -> io::Result<()>;
}

struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn write_block(&mut self, register: u8, data: &[u8]) -> io::Result<()> {
        self.bus.write_i2c_block_data(self.address, register, data)
    }
}

fn write_leds(port: &mut dyn Port, colors: &[Rgb]) -> io::Result<()> {
    for (led, color) in colors.iter().enumerate() {
        port.write_block(REG_LIGHTING, &direct_block(led as u8, *color))?;
    }

    Ok(())
}

struct PnyLovelaceGpu;

impl PnyLovelaceGpu {
    fn make(&self, adapter: &Adapter, model: &Model) -> PnyGpu {
        PnyGpu {
            info: DeviceInfo {
                id: id::i2c_pci(&adapter.info, ADDRESS),
                name: model.name.to_string(),
                vendor: "PNY".to_string(),
                kind: DeviceKind::Gpu,
                location: format!(
                    "{} ({}), address 0x{ADDRESS:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("GPU Zone", LED_NAMES.len())],
            },
            bus: adapter.bus.clone(),
        }
    }
}

impl Driver for PnyLovelaceGpu {
    fn name(&self) -> &'static str {
        "pny_lovelace_gpu"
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

                let mut gpu = self.make(adapter, model);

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

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let model = MODELS.iter().find(|model| model.name == controller.name)?;
        let (_, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            model.device_id(address),
            model.name,
            colors,
        ))
    }
}

/// A detected card.
struct PnyGpu {
    info: DeviceInfo,
    bus: SharedBus,
}

impl Device for PnyGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_NAMES.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                LED_NAMES.len(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_leds(&mut port, colors).map_err(|err| {
            Error::io(
                format!("{}: cannot write the LED registers", self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[derive(Default)]
    struct Recorder(Vec<(u8, Vec<u8>)>);

    impl Port for Recorder {
        fn write_block(&mut self, register: u8, data: &[u8]) -> io::Result<()> {
            self.0.push((register, data.to_vec()));
            Ok(())
        }
    }

    fn adapter(number: u32, port_id: u16, device: u16, subsystem: u16) -> AdapterInfo {
        AdapterInfo {
            number,
            name: format!("NVIDIA i2c adapter {port_id} at 1:00.0"),
            dev_path: format!("/dev/i2c-{number}").into(),
            pci_vendor: NVIDIA_VEN,
            pci_device: device,
            pci_subsystem_vendor: PNY_SUB_VEN,
            pci_subsystem_device: subsystem,
            port_id,
        }
    }

    #[test]
    fn registers_the_cards_openrgb_does() {
        assert_eq!(MODELS.len(), 12);

        let pairs: HashSet<(u16, u16)> = MODELS
            .iter()
            .map(|model| (model.device, model.subsystem_device))
            .collect();
        assert_eq!(pairs.len(), 12, "every registration is distinct");

        let names: HashSet<&str> = MODELS.iter().map(|model| model.name).collect();
        assert_eq!(names.len(), 12);

        let find = |name: &str| MODELS.iter().find(|model| model.name == name).unwrap();
        let verto = find("PNY GeForce RTX 4090 XLR8 VERTO");
        assert_eq!((verto.device, verto.subsystem_device), (0x2684, 0x13AE));
        let ti = find("PNY GeForce RTX 4070 Ti Super XLR8 VERTO OC");
        assert_eq!((ti.device, ti.subsystem_device), (0x2705, 0x141C));
        let super_ = find("PNY GeForce RTX 4080 SUPER XLR8 VERTO");
        assert_eq!((super_.device, super_.subsystem_device), (0x2702, 0x1418));
    }

    #[test]
    fn matches_exact_pci_ids_on_port_one_only() {
        let model = MODELS
            .iter()
            .find(|model| model.name == "PNY GeForce RTX 4090 XLR8 VERTO")
            .unwrap();

        assert!(model.matches(&adapter(5, 1, 0x2684, 0x13AE)));
        assert!(!model.matches(&adapter(5, 0, 0x2684, 0x13AE)));
        assert!(!model.matches(&adapter(5, 2, 0x2684, 0x13AE)));
        assert!(!model.matches(&adapter(5, 1, 0x2684, 0x13D8)));
        assert!(!model.matches(&adapter(5, 1, 0x2704, 0x13AE)));

        let mut other_vendor = adapter(5, 1, 0x2684, 0x13AE);
        other_vendor.pci_subsystem_vendor = 0x19DA;
        assert!(!model.matches(&other_vendor));
    }

    #[test]
    fn direct_block_is_openrgbs() {
        assert_eq!(
            direct_block(2, Rgb::new(0x11, 0x22, 0x33)),
            [0x06, 0xFF, 0x02, 0x00, 0x11, 0x22, 0x33]
        );
    }

    #[test]
    fn writes_one_block_per_led_to_register_two() {
        let mut port = Recorder::default();
        write_leds(
            &mut port,
            &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)],
        )
        .unwrap();

        assert_eq!(port.0.len(), 3);
        assert!(port
            .0
            .iter()
            .all(|(register, data)| *register == 0x02 && data.len() == 7));
        assert_eq!(port.0[0].1, [6, 0xFF, 0, 0, 1, 2, 3]);
        assert_eq!(port.0[2].1, [6, 0xFF, 2, 0, 7, 8, 9]);
    }

    #[test]
    fn ids_follow_the_pci_scheme() {
        let model = &MODELS[9];
        assert_eq!(model.device_id(0x60), "i2c-pci:10de:2684:196e:13ae:0x60");
        assert_eq!(
            id::i2c_pci(&adapter(5, 1, 0x2684, 0x13AE), 0x60),
            model.device_id(0x60)
        );
    }

    #[test]
    fn imports_by_model_name_and_address() {
        let controller = OpenRgbController {
            name: "PNY GeForce RTX 4090 XLR8 VERTO".into(),
            location: "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x60".into(),
            colors: vec![Rgb::new(1, 2, 3); 3],
            ..OpenRgbController::default()
        };
        let config = PnyLovelaceGpu.import_openrgb(&controller).expect("import");

        assert_eq!(config.id, "i2c-pci:10de:2684:196e:13ae:0x60");
        assert_eq!(config.colors.len(), 3);

        let other = OpenRgbController {
            name: "ZOTAC GAMING GeForce RTX 5090 SOLID OC".into(),
            ..controller
        };
        assert!(PnyLovelaceGpu.import_openrgb(&other).is_none());
    }
}
