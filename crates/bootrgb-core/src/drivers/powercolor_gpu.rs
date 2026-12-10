//! PowerColor Red Devil graphics cards (AMD Radeon RX 5700 to RX 9070 XT),
//! lit through the amdgpu I2C adapters.
//!
//! Ported from OpenRGB's `PowerColorGPUController`
//! (`PowerColorRedDevilV1Controller` and `PowerColorRedDevilV2Controller`,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! register maps, the detection table and the write sequences.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x22 on an adapter
//! whose PCI vendor, device, subsystem vendor and subsystem device match one
//! of the cards below exactly):
//!
//! 1. The adapter must be an amdgpu OEM bus (OpenRGB `is_amd_gpu_i2c_bus`):
//!    its name starts with `AMD ADL`, `AMDGPU DM i2c OEM bus` or
//!    `AMDGPU i2c bit bus OEM 0x97`.
//! 2. A 3-byte I2C block read of the magic register must return the expected
//!    identifier: V1 cards read register 0x90 and need `01 05 00`; V2 cards
//!    read register 0x82 and accept `01 05 00` (some V2 firmware reports the
//!    V1 magic) or `01 32 00`.
//!
//! Detection only reads. Writes happen in [`Device::set_colors`], which puts
//! the card into its Static mode at full brightness with motherboard sync
//! off and then sets the colours: the V1 cards take one colour for the whole
//! card (register 0x0E, the first colour is used), the V2 cards take one
//! colour per LED (registers 0x10-0x27) or, when all colours are equal, the
//! two "all" registers 0x30 and 0x31. OpenRGB marks every mode of these
//! controllers "automatic save": the firmware itself may keep the last state
//! across power cycles. There is no flash or save command and none is ever
//! sent.
//!
//! OpenRGB reads the current mode and colours of the card while it builds the
//! device. bootrgb does not, since nothing needs them and the V2 read-back
//! alone takes more than a second.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::pci::ATI_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller on every card.
const ADDRESS: u8 = 0x22;

const SUBSYSTEM_VENDOR_POWERCOLOR: u16 = 0x148C;

const AMD_NAVI10_DEV: u16 = 0x731F;
const AMD_NAVI21_DEV1: u16 = 0x73BF;
const AMD_NAVI21_DEV2: u16 = 0x73AF;
const AMD_NAVI22_DEV: u16 = 0x73DF;
const AMD_NAVI31_DEV: u16 = 0x744C;
const AMD_NAVI48_DEV: u16 = 0x7550;

const SUB_RX5700XT: u16 = 0x2398;
const SUB_RX5700: u16 = 0x2399;
const SUB_RX6700XT: u16 = 0x2409;
const SUB_RX6750XT: u16 = 0x2419;
const SUB_RX6800XT: u16 = 0x2406;
const SUB_RX6900XT: u16 = 0x2408;
const SUB_RX6900XT_ULTIMATE: u16 = 0x2414;
const SUB_RX7900XTX: u16 = 0x2422;
const SUB_RX9070XT: u16 = 0x2435;
const SUB_RX9070: u16 = 0x2436;

/// Names of the I2C buses OpenRGB accepts as the RGB bus of an AMD card
/// (`RECOGNIZED_I2C_BUS_NAMES`), matched as a prefix.
const AMD_I2C_BUS_NAMES: [&str; 3] = [
    // Windows
    "AMD ADL",
    // Linux since kernel 6.15
    "AMDGPU DM i2c OEM bus",
    // Linux since kernel 6.15, older GPUs
    "AMDGPU i2c bit bus OEM 0x97",
];

/// What a 3-byte identifier read has to return.
const MAGIC_V1: [u8; 3] = [0x01, 0x05, 0x00];
const MAGIC_V2: [u8; 3] = [0x01, 0x32, 0x00];

// V1 registers (OpenRGB `RED_DEVIL_V1_REG_*`)
const V1_REG_MODE: u8 = 0x01;
const V1_REG_LED_ALL: u8 = 0x0E;
const V1_REG_MB_SYNC: u8 = 0x12;
const V1_REG_MAGIC: u8 = 0x90;

// V2 registers (OpenRGB `RED_DEVIL_V2_*_REG_*`)
const V2_REG_MODE: u8 = 0x01;
const V2_REG_SYNC: u8 = 0x04;
const V2_REG_RGBX: u8 = 0x10;
const V2_REG_RGB1: u8 = 0x30;
const V2_REG_RGB2: u8 = 0x31;
const V2_REG_MAGIC: u8 = 0x82;

const MODE_STATIC: u8 = 0x01;
const BRIGHTNESS_MAX: u8 = 0xFF;
/// The Static mode has no speed setting; OpenRGB leaves it at 0.
const SPEED_NONE: u8 = 0x00;

/// Pause after every register transfer.
const V1_DELAY: Duration = Duration::from_millis(32);
const V2_DELAY: Duration = Duration::from_millis(50);

/// LEDs a V2 card has (OpenRGB `RED_DEVIL_V2_NUM_LEDS`).
const V2_LEDS: usize = 24;

/// The V2 zones in LED order.
const V2_ZONES: [(&str, usize); 4] = [
    ("Stripe 1", 3),
    ("Stripe 2", 3),
    ("Hellstone", 14),
    ("Devil", 4),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Generation {
    V1,
    V2,
}

impl Generation {
    fn delay(self) -> Duration {
        match self {
            Generation::V1 => V1_DELAY,
            Generation::V2 => V2_DELAY,
        }
    }

    fn magic_register(self) -> u8 {
        match self {
            Generation::V1 => V1_REG_MAGIC,
            Generation::V2 => V2_REG_MAGIC,
        }
    }

    /// OpenRGB `DetectPowerColorRedDevilGPUControllersV1` and `...V2`.
    fn accepts_magic(self, data: &[u8]) -> bool {
        match self {
            Generation::V1 => data == MAGIC_V1,
            Generation::V2 => data == MAGIC_V1 || data == MAGIC_V2,
        }
    }

    fn zones(self) -> Vec<ZoneInfo> {
        match self {
            Generation::V1 => vec![ZoneInfo::fixed("GPU", 1)],
            Generation::V2 => V2_ZONES
                .iter()
                .map(|&(name, leds)| ZoneInfo::fixed(name, leds))
                .collect(),
        }
    }
}

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    generation: Generation,
    device: u16,
    subsystem_device: u16,
}

const fn model(
    name: &'static str,
    generation: Generation,
    device: u16,
    subsystem_device: u16,
) -> Model {
    Model {
        name,
        generation,
        device,
        subsystem_device,
    }
}

/// In OpenRGB registration order.
const MODELS: [Model; 11] = [
    model(
        "PowerColor Red Devil RX5700",
        Generation::V1,
        AMD_NAVI10_DEV,
        SUB_RX5700,
    ),
    model(
        "PowerColor Red Devil RX5700XT",
        Generation::V1,
        AMD_NAVI10_DEV,
        SUB_RX5700XT,
    ),
    model(
        "PowerColor Red Devil RX6700XT",
        Generation::V1,
        AMD_NAVI22_DEV,
        SUB_RX6700XT,
    ),
    model(
        "PowerColor Red Devil RX6750XT",
        Generation::V1,
        AMD_NAVI22_DEV,
        SUB_RX6750XT,
    ),
    model(
        "PowerColor Red Devil RX6800XT",
        Generation::V1,
        AMD_NAVI21_DEV1,
        SUB_RX6800XT,
    ),
    model(
        "PowerColor Red Devil RX6900XT",
        Generation::V1,
        AMD_NAVI21_DEV1,
        SUB_RX6900XT,
    ),
    model(
        "PowerColor Red Devil RX6900XT",
        Generation::V1,
        AMD_NAVI21_DEV2,
        SUB_RX6900XT,
    ),
    model(
        "PowerColor Red Devil RX6900XT Ultimate",
        Generation::V1,
        AMD_NAVI21_DEV2,
        SUB_RX6900XT_ULTIMATE,
    ),
    model(
        "PowerColor Red Devil RX7900XTX",
        Generation::V2,
        AMD_NAVI31_DEV,
        SUB_RX7900XTX,
    ),
    model(
        "PowerColor Red Devil RX9070XT",
        Generation::V2,
        AMD_NAVI48_DEV,
        SUB_RX9070XT,
    ),
    model(
        "PowerColor Red Devil RX9070",
        Generation::V2,
        AMD_NAVI48_DEV,
        SUB_RX9070,
    ),
];

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            ATI_VEN,
            self.device,
            SUBSYSTEM_VENDOR_POWERCOLOR,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            ATI_VEN, self.device, SUBSYSTEM_VENDOR_POWERCOLOR, self.subsystem_device
        )
    }
}

/// OpenRGB `is_amd_gpu_i2c_bus`.
fn is_amd_gpu_i2c_bus(adapter: &AdapterInfo) -> bool {
    AMD_I2C_BUS_NAMES
        .iter()
        .any(|prefix| adapter.name.starts_with(prefix))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PowerColorGpu)]
}

/// The register accesses the driver needs, so the detection and write logic
/// can be tested without hardware.
trait Port {
    /// A 3-byte I2C block read.
    fn read(&mut self, register: u8) -> io::Result<Vec<u8>>;
    /// A 3-byte I2C block write.
    fn write(&mut self, register: u8, data: [u8; 3]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn read(&mut self, register: u8) -> io::Result<Vec<u8>> {
        self.bus.read_i2c_block_data(self.address, register, 3)
    }

    fn write(&mut self, register: u8, data: [u8; 3]) -> io::Result<()> {
        self.bus.write_i2c_block_data(self.address, register, &data)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// The identifier check of the detectors.
fn is_controller(port: &mut dyn Port, generation: Generation) -> bool {
    match port.read(generation.magic_register()) {
        Ok(data) => generation.accepts_magic(&data),
        Err(_) => false,
    }
}

fn write_register(
    port: &mut dyn Port,
    generation: Generation,
    register: u8,
    data: [u8; 3],
) -> io::Result<()> {
    port.write(register, data)?;
    port.pause(generation.delay());
    Ok(())
}

const fn bytes(color: Rgb) -> [u8; 3] {
    [color.r, color.g, color.b]
}

/// OpenRGB `PowerColorRedDevilV1Controller::SetMode` for the Static mode,
/// then `SetLEDColorAll`.
fn write_v1(port: &mut dyn Port, color: Rgb) -> io::Result<()> {
    let generation = Generation::V1;

    write_register(port, generation, V1_REG_MB_SYNC, [0, 0, 0])?;
    write_register(
        port,
        generation,
        V1_REG_MODE,
        [MODE_STATIC, BRIGHTNESS_MAX, SPEED_NONE],
    )?;
    write_register(port, generation, V1_REG_LED_ALL, bytes(color))
}

/// OpenRGB `PowerColorRedDevilV2Controller::SetMode` for the Static mode
/// ("Custom"), then the colours as `DeviceUpdateLEDs` writes them.
fn write_v2(port: &mut dyn Port, colors: &[Rgb]) -> io::Result<()> {
    let generation = Generation::V2;

    write_register(port, generation, V2_REG_SYNC, [0, 0, 0])?;
    write_register(
        port,
        generation,
        V2_REG_MODE,
        [MODE_STATIC, BRIGHTNESS_MAX, SPEED_NONE],
    )?;

    let all_same = colors.windows(2).all(|pair| pair[0] == pair[1]);

    if all_same {
        // Factory firmware writes both; OpenRGB does too
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        write_register(port, generation, V2_REG_RGB1, bytes(color))?;
        write_register(port, generation, V2_REG_RGB2, bytes(color))
    } else {
        for (led, &color) in colors.iter().enumerate().take(V2_LEDS) {
            write_register(port, generation, V2_REG_RGBX + led as u8, bytes(color))?;
        }

        Ok(())
    }
}

struct PowerColorGpu;

impl PowerColorGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<RedDevil> {
        let found = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };
            is_controller(&mut port, model.generation)
        };

        if !found || !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        Some(RedDevil {
            info: DeviceInfo {
                id: id::i2c_pci(&adapter.info, ADDRESS),
                name: model.name.to_string(),
                vendor: "PowerColor".to_string(),
                kind: DeviceKind::Gpu,
                location: format!(
                    "{} ({}), address 0x{ADDRESS:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: self.name().to_string(),
                zones: model.generation.zones(),
            },
            generation: model.generation,
            bus: adapter.bus.clone(),
        })
    }
}

impl Driver for PowerColorGpu {
    fn name(&self) -> &'static str {
        "powercolor_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<RedDevil> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info) && is_amd_gpu_i2c_bus(&adapter.info))
            {
                if let Some(mut card) = self.detect_on(ctx, adapter, model) {
                    // Two identical cards share their PCI ids
                    let same = found
                        .iter()
                        .filter(|other| {
                            other.info.id == card.info.id
                                || other.info.id.starts_with(&format!("{}#", card.info.id))
                        })
                        .count();

                    if same > 0 {
                        card.info.id = format!("{}#{}", card.info.id, same + 1);
                    }

                    found.push(card);
                }
            }
        }

        found
            .into_iter()
            .map(|card| Box::new(card) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import(controller, &smbus::enumerate_adapters())
    }
}

/// The address of an OpenRGB location of the form
/// `I2C:<adapter name>, address 0xNN` (these controllers have no
/// `(/dev/i2c-N)` part, so [`OpenRgbController::i2c_location`] does not
/// apply).
fn location_address(location: &str) -> Option<u8> {
    const MARKER: &str = "address 0x";

    location.strip_prefix("I2C:")?;

    let start = location.rfind(MARKER)? + MARKER.len();
    let hex: String = location[start..]
        .chars()
        .take_while(char::is_ascii_hexdigit)
        .collect();

    u8::from_str_radix(&hex, 16).ok()
}

fn import(controller: &OpenRgbController, adapters: &[AdapterInfo]) -> Option<DeviceConfig> {
    let address = location_address(&controller.location)?;
    let model = resolve_model(&controller.name, adapters)?;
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

/// The model of an OpenRGB controller name. A name that two table entries
/// share (the RX 6900 XT has two device ids) is resolved through the PCI ids
/// of the adapters on this system.
fn resolve_model<'a>(name: &str, adapters: &[AdapterInfo]) -> Option<&'a Model> {
    let candidates: Vec<&Model> = MODELS.iter().filter(|model| model.name == name).collect();

    match candidates.as_slice() {
        [] => None,
        [only] => Some(*only),
        several => several
            .iter()
            .find(|model| adapters.iter().any(|adapter| model.matches(adapter)))
            .copied(),
    }
}

/// A detected card.
struct RedDevil {
    info: DeviceInfo,
    generation: Generation,
    bus: SharedBus,
}

impl Device for RedDevil {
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
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        let result = match self.generation {
            Generation::V1 => write_v1(&mut port, colors[0]),
            Generation::V2 => write_v2(&mut port, colors),
        };

        result.map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::path::PathBuf;

    /// A scripted controller that records what is written to it.
    #[derive(Default)]
    struct Fake {
        magic: Option<Vec<u8>>,
        reads: Vec<u8>,
        writes: Vec<(u8, [u8; 3])>,
        pauses: Vec<Duration>,
        fail_write_at: Option<usize>,
    }

    impl Port for Fake {
        fn read(&mut self, register: u8) -> io::Result<Vec<u8>> {
            self.reads.push(register);
            self.magic
                .clone()
                .ok_or_else(|| io::Error::other("no answer"))
        }

        fn write(&mut self, register: u8, data: [u8; 3]) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, data));
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn adapter(name: &str, device: u16, subsystem: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: name.to_string(),
            dev_path: PathBuf::from("/dev/i2c-3"),
            pci_vendor: ATI_VEN,
            pci_device: device,
            pci_subsystem_vendor: SUBSYSTEM_VENDOR_POWERCOLOR,
            pci_subsystem_device: subsystem,
            port_id: 0,
        }
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 11);
        assert_eq!(
            MODELS
                .iter()
                .filter(|model| model.generation == Generation::V1)
                .count(),
            8
        );
        assert_eq!(
            MODELS
                .iter()
                .filter(|model| model.generation == Generation::V2)
                .count(),
            3
        );

        let xtx = &MODELS[8];
        assert_eq!(xtx.name, "PowerColor Red Devil RX7900XTX");
        assert_eq!(xtx.generation, Generation::V2);
        assert_eq!(xtx.device_id(ADDRESS), "i2c-pci:1002:744c:148c:2422:0x22");
        assert_eq!(
            MODELS[0].device_id(ADDRESS),
            "i2c-pci:1002:731f:148c:2399:0x22"
        );
        assert_eq!(
            MODELS[7].device_id(ADDRESS),
            "i2c-pci:1002:73af:148c:2414:0x22"
        );

        // Every (device, subsystem) pair is unique
        for (index, model) in MODELS.iter().enumerate() {
            assert!(MODELS[index + 1..].iter().all(|other| {
                (other.device, other.subsystem_device) != (model.device, model.subsystem_device)
            }));
        }
    }

    #[test]
    fn matches_the_exact_pci_ids() {
        let card = adapter("AMDGPU DM i2c OEM bus", AMD_NAVI31_DEV, SUB_RX7900XTX);
        assert!(MODELS[8].matches(&card));
        assert!(!MODELS[9].matches(&card));

        let mut other_vendor = card;
        other_vendor.pci_subsystem_vendor = 0x1043;
        assert!(!MODELS[8].matches(&other_vendor));
    }

    #[test]
    fn recognises_the_amd_rgb_buses() {
        for name in [
            "AMD ADL",
            "AMDGPU DM i2c OEM bus",
            "AMDGPU DM i2c OEM bus 2",
            "AMDGPU i2c bit bus OEM 0x97",
        ] {
            assert!(
                is_amd_gpu_i2c_bus(&adapter(name, 0, 0)),
                "{name} should be accepted"
            );
        }

        for name in [
            "AMDGPU DM aux hw bus 0",
            "AMDGPU i2c bit bus 0x90",
            "NVIDIA i2c adapter 1 at 1:00.0",
            "",
            "xAMD ADL",
        ] {
            assert!(
                !is_amd_gpu_i2c_bus(&adapter(name, 0, 0)),
                "{name} should be rejected"
            );
        }
    }

    #[test]
    fn v1_detection_reads_register_0x90() {
        let mut fake = Fake {
            magic: Some(MAGIC_V1.to_vec()),
            ..Fake::default()
        };
        assert!(is_controller(&mut fake, Generation::V1));
        assert_eq!(fake.reads, [0x90]);

        // V1 does not accept the V2 magic
        fake.magic = Some(MAGIC_V2.to_vec());
        assert!(!is_controller(&mut fake, Generation::V1));

        fake.magic = Some(vec![0x01, 0x05]);
        assert!(!is_controller(&mut fake, Generation::V1));

        fake.magic = None;
        assert!(!is_controller(&mut fake, Generation::V1));
        assert!(fake.writes.is_empty());
    }

    #[test]
    fn v2_detection_reads_register_0x82_and_takes_both_magics() {
        let mut fake = Fake {
            magic: Some(MAGIC_V2.to_vec()),
            ..Fake::default()
        };
        assert!(is_controller(&mut fake, Generation::V2));
        assert_eq!(fake.reads, [0x82]);

        fake.magic = Some(MAGIC_V1.to_vec());
        assert!(is_controller(&mut fake, Generation::V2));

        fake.magic = Some(vec![0x01, 0x32, 0x01]);
        assert!(!is_controller(&mut fake, Generation::V2));

        fake.magic = Some(vec![0xFF, 0xFF, 0xFF]);
        assert!(!is_controller(&mut fake, Generation::V2));

        fake.magic = None;
        assert!(!is_controller(&mut fake, Generation::V2));
        assert!(fake.writes.is_empty());
    }

    #[test]
    fn zones_are_laid_out_like_openrgb() {
        let v1 = Generation::V1.zones();
        assert_eq!(v1.len(), 1);
        assert_eq!(v1[0].name, "GPU");
        assert_eq!(v1[0].led_count, 1);

        let v2 = Generation::V2.zones();
        let names: Vec<&str> = v2.iter().map(|zone| zone.name.as_str()).collect();
        assert_eq!(names, ["Stripe 1", "Stripe 2", "Hellstone", "Devil"]);
        assert_eq!(v2.iter().map(|zone| zone.led_count).sum::<usize>(), V2_LEDS);
    }

    #[test]
    fn v1_writes_sync_off_static_mode_and_colour() {
        let mut fake = Fake::default();
        write_v1(&mut fake, Rgb::new(0x11, 0x22, 0x33)).unwrap();

        assert_eq!(
            fake.writes,
            [
                (0x12, [0, 0, 0]),
                (0x01, [1, 0xFF, 0]),
                (0x0E, [0x11, 0x22, 0x33]),
            ]
        );
        assert_eq!(fake.pauses, [V1_DELAY; 3]);
    }

    #[test]
    fn v2_uses_the_all_registers_for_one_colour() {
        let mut fake = Fake::default();
        write_v2(&mut fake, &[Rgb::new(1, 2, 3); V2_LEDS]).unwrap();

        assert_eq!(
            fake.writes,
            [
                (0x04, [0, 0, 0]),
                (0x01, [1, 0xFF, 0]),
                (0x30, [1, 2, 3]),
                (0x31, [1, 2, 3]),
            ]
        );
        assert_eq!(fake.pauses, [V2_DELAY; 4]);
    }

    #[test]
    fn v2_writes_every_led_for_different_colours() {
        let colors: Vec<Rgb> = (0..V2_LEDS as u8)
            .map(|i| Rgb::new(i, 0, 255 - i))
            .collect();
        let mut fake = Fake::default();
        write_v2(&mut fake, &colors).unwrap();

        assert_eq!(fake.writes.len(), 2 + V2_LEDS);
        assert_eq!(fake.writes[2], (0x10, [0, 0, 255]));
        assert_eq!(fake.writes[3], (0x11, [1, 0, 254]));
        assert_eq!(fake.writes[25], (0x27, [23, 0, 232]));

        // Neither the "all" registers nor anything past the 24th LED
        assert!(fake.writes[2..]
            .iter()
            .all(|&(register, _)| (0x10..=0x27).contains(&register)));
    }

    #[test]
    fn a_failed_write_stops_the_sequence() {
        let mut fake = Fake {
            fail_write_at: Some(1),
            ..Fake::default()
        };
        assert!(write_v1(&mut fake, Rgb::WHITE).is_err());
        assert_eq!(fake.writes.len(), 1);

        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };
        assert!(write_v2(&mut fake, &[Rgb::WHITE; V2_LEDS]).is_err());
        assert_eq!(fake.writes.len(), 2);
    }

    #[test]
    fn only_register_writes_the_protocol_defines_are_used() {
        let mut fake = Fake::default();
        write_v1(&mut fake, Rgb::WHITE).unwrap();
        let allowed = [V1_REG_MB_SYNC, V1_REG_MODE, V1_REG_LED_ALL];
        assert!(fake
            .writes
            .iter()
            .all(|&(register, _)| allowed.contains(&register)));
    }

    #[test]
    fn resolves_the_shared_rx6900xt_name_through_the_adapters() {
        let dev1 = adapter("AMDGPU DM i2c OEM bus", AMD_NAVI21_DEV1, SUB_RX6900XT);
        let dev2 = adapter("AMDGPU DM i2c OEM bus", AMD_NAVI21_DEV2, SUB_RX6900XT);
        let name = "PowerColor Red Devil RX6900XT";

        assert_eq!(
            resolve_model(name, &[dev1]).map(|model| model.device),
            Some(AMD_NAVI21_DEV1)
        );
        assert_eq!(
            resolve_model(name, &[dev2]).map(|model| model.device),
            Some(AMD_NAVI21_DEV2)
        );
        assert!(resolve_model(name, &[]).is_none());
        assert!(resolve_model("PowerColor Red Devil RX1", &[]).is_none());
        assert_eq!(
            resolve_model("PowerColor Red Devil RX9070", &[]).map(|model| model.subsystem_device),
            Some(SUB_RX9070)
        );
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "PowerColor Red Devil RX9070XT", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Custom"}],
             "location": "I2C:AMDGPU DM i2c OEM bus, address 0x22",
             "colors": [255, 65280]},
            {"name": "PowerColor Red Devil RX9070XT", "active_mode": 0,
             "modes": [{"name": "Off"}],
             "location": "HID: /dev/hidraw1", "colors": [1]},
            {"name": "ASUS Strix", "location": "I2C:x, address 0x22", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import(&controllers[0], &[]).unwrap();
        assert_eq!(config.id, "i2c-pci:1002:7550:148c:2435:0x22");
        assert_eq!(config.name, "PowerColor Red Devil RX9070XT");
        assert_eq!(config.colors, [Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]);

        assert!(import(&controllers[1], &[]).is_none());
        assert!(import(&controllers[2], &[]).is_none());
    }

    #[test]
    fn parses_locations() {
        assert_eq!(
            location_address("I2C:AMDGPU DM i2c OEM bus, address 0x22"),
            Some(0x22)
        );
        assert_eq!(location_address("I2C:AMD ADL, address 0x2A"), Some(0x2A));
        assert_eq!(location_address("HID: /dev/hidraw3"), None);
        assert_eq!(location_address("I2C:x, address 0x"), None);
    }
}
