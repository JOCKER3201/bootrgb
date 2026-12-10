//! EVGA GeForce RTX 30 series ("Ampere", EVGA "v3" RGB controller) graphics
//! cards over the NVIDIA I2C adapters; port of OpenRGB's
//! `EVGAAmpereGPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x2D, 60 cards):
//! the adapter's PCI vendor, device, subsystem vendor and subsystem device
//! must equal a table entry exactly and the adapter must be NVIDIA port 1
//! (`NVIDIA i2c adapter 1 ...`). The card is then identified by reading its
//! firmware version, a 6-byte I2C block at register 0xB1 (`1.<byte4>.<byte5>`
//! with two digits each); a short or failed read means "not the controller"
//! and is logged, as in OpenRGB.
//!
//! The zone layout is read from the 10-byte mode block at register 0xC0:
//! bytes 5-8 are the LED counts of the four hardware zones; a zone with a
//! count of zero is not exposed. If the block cannot be read the card is
//! skipped (OpenRGB would create a device without zones).
//!
//! **Detection only reads.** OpenRGB sends the "enable" packet (register
//! 0xB2) while it builds its controller, right after the same reads; here
//! it is sent at the start of every [`Device::set_colors`] instead, which is
//! what OpenRGB does before each mode change as well ("the card does not
//! respond to commands until this was sent", also after standby).
//!
//! Colour update, as OpenRGB's Direct mode (`DeviceUpdateMode`): the enable
//! packet, then for every exposed zone the Static packet
//! `[4, brightness, r, g, b]` at register 0xC1 + hardware zone (brightness
//! 0xFF), then the mode packet `[9, 1, 1, 1, 1, 0xFF x4, 1]` at register
//! 0xC0 (all four zones Static, zones synchronised). The card has one colour
//! per zone, so every zone is one LED.
//!
//! Never sent: the "save" packet (register 0x90) that makes OpenRGB's "save
//! to device" persistent. The LED count of the addressable header
//! (`ResizeARGB`, register 0xC0 byte 8) is not changeable either: OpenRGB
//! declares that zone with exactly one LED (minimum = maximum = 1), so no
//! client can ever reach that function, and bootrgb mirrors this.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// OpenRGB only tries NVIDIA adapter port 1 (`bus->info.port_id == 1`).
const NVIDIA_PORT: u16 = 1;

const REG_FIRMWARE: u8 = 0xB1;
const REG_ENABLE: u8 = 0xB2;
const REG_MODE: u8 = 0xC0;
const REG_STATIC: u8 = 0xC1;

const FIRMWARE_LEN: usize = 6;
const MODE_BLOCK_LEN: usize = 10;

const MODE_STATIC: u8 = 0x01;
const BRIGHTNESS_FULL: u8 = 0xFF;
/// Unused bytes of a packet are 0xFF.
const INIT: u8 = 0xFF;
/// "Send before the card responds", from a NvAPI capture of EVGA Precision X1.
const ENABLE_PACKET: [u8; 5] = [0x04, 0xC6, 0xEB, 0xEA, 0x15];

const ZONE_NAMES: [&str; 4] = [
    "Front Logo",
    "End plate Logo",
    "Back Logo",
    "Addressable Header",
];

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    vendor: u16,
    device: u16,
    subsystem_vendor: u16,
    subsystem_device: u16,
    address: u8,
}

const fn model(
    name: &'static str,
    vendor: u16,
    device: u16,
    subsystem_vendor: u16,
    subsystem_device: u16,
    address: u8,
) -> Model {
    Model {
        name,
        vendor,
        device,
        subsystem_vendor,
        subsystem_device,
        address,
    }
}

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            self.vendor,
            self.device,
            self.subsystem_vendor,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            self.vendor, self.device, self.subsystem_vendor, self.subsystem_device
        )
    }
}

/// OpenRGB's registrations, in order.
#[rustfmt::skip]
const MODELS: &[Model] = &[
    model("EVGA GeForce RTX 3060 Ti FTW3 Gaming", 0x10DE, 0x2486, 0x3842, 0x3665, 0x2D),
    model("EVGA GeForce RTX 3060 Ti FTW3 Ultra", 0x10DE, 0x2486, 0x3842, 0x3667, 0x2D),
    model("EVGA GeForce RTX 3060 Ti FTW3 Ultra LHR", 0x10DE, 0x2489, 0x3842, 0x4667, 0x2D),
    model("EVGA GeForce RTX 3060 Ti FTW3 Ultra Gaming LHR", 0x10DE, 0x2489, 0x3842, 0x4567, 0x2D),
    model("EVGA GeForce RTX 3070 Black Gaming", 0x10DE, 0x2484, 0x3842, 0x3751, 0x2D),
    model("EVGA GeForce RTX 3070 XC3 Gaming", 0x10DE, 0x2484, 0x3842, 0x3753, 0x2D),
    model("EVGA GeForce RTX 3070 XC3 Ultra", 0x10DE, 0x2484, 0x3842, 0x3755, 0x2D),
    model("EVGA GeForce RTX 3070 XC3 Ultra LHR", 0x10DE, 0x2488, 0x3842, 0x4755, 0x2D),
    model("EVGA GeForce RTX 3070 XC3 Ultra Gaming", 0x10DE, 0x2488, 0x3842, 0x4455, 0x2D),
    model("EVGA GeForce RTX 3070 FTW3 Ultra", 0x10DE, 0x2484, 0x3842, 0x3767, 0x2D),
    model("EVGA GeForce RTX 3070 FTW3 Ultra LHR", 0x10DE, 0x2488, 0x3842, 0x4767, 0x2D),
    model("EVGA GeForce RTX 3070 FTW3 Ultra LHR", 0x10DE, 0x2488, 0x3842, 0x4467, 0x2D),
    model("EVGA GeForce RTX 3070 Ti XC3 Gaming", 0x10DE, 0x2482, 0x3842, 0x3783, 0x2D),
    model("EVGA GeForce RTX 3070 Ti XC3 Ultra", 0x10DE, 0x2482, 0x3842, 0x3785, 0x2D),
    model("EVGA GeForce RTX 3070 Ti XC3 Ultra v2", 0x10DE, 0x2482, 0x3842, 0x3485, 0x2D),
    model("EVGA GeForce RTX 3070 Ti FTW3 Ultra", 0x10DE, 0x2482, 0x3842, 0x3797, 0x2D),
    model("EVGA GeForce RTX 3070 Ti FTW3 Ultra v2", 0x10DE, 0x2482, 0x3842, 0x3497, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Black", 0x10DE, 0x2206, 0x3842, 0x3881, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Black LHR", 0x10DE, 0x2216, 0x3842, 0x4881, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Gaming", 0x10DE, 0x2206, 0x3842, 0x3883, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Gaming LHR", 0x10DE, 0x2216, 0x3842, 0x4883, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Ultra", 0x10DE, 0x2206, 0x3842, 0x3885, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Ultra LHR", 0x10DE, 0x2216, 0x3842, 0x4885, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Ultra Hybrid", 0x10DE, 0x2206, 0x3842, 0x3888, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Ultra Hybrid LHR", 0x10DE, 0x2216, 0x3842, 0x4888, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Ultra Hydro Copper", 0x10DE, 0x2206, 0x3842, 0x3889, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Gaming", 0x10DE, 0x2206, 0x3842, 0x3895, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra", 0x10DE, 0x2206, 0x3842, 0x3897, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra v2 LHR", 0x10DE, 0x2216, 0x3842, 0x4297, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra LHR", 0x10DE, 0x2216, 0x3842, 0x4897, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra Hybrid", 0x10DE, 0x2206, 0x3842, 0x3898, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra Hybrid LHR", 0x10DE, 0x2216, 0x3842, 0x4898, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra Hybrid Gaming LHR", 0x10DE, 0x220A, 0x3842, 0x4878, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra Hydro Copper", 0x10DE, 0x2206, 0x3842, 0x3899, 0x2D),
    model("EVGA GeForce RTX 3080 XC3 Ultra 12G", 0x10DE, 0x220A, 0x3842, 0x4865, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra 12GB", 0x10DE, 0x220A, 0x3842, 0x4877, 0x2D),
    model("EVGA GeForce RTX 3080 FTW3 Ultra Hydro Copper 12G", 0x10DE, 0x220A, 0x3842, 0x4879, 0x2D),
    model("EVGA GeForce RTX 3080 Ti XC3 Gaming", 0x10DE, 0x2208, 0x3842, 0x3953, 0x2D),
    model("EVGA GeForce RTX 3080 Ti XC3 Ultra Gaming", 0x10DE, 0x2208, 0x3842, 0x3955, 0x2D),
    model("EVGA GeForce RTX 3080 Ti XC3 Gaming Hybrid", 0x10DE, 0x2208, 0x3842, 0x3958, 0x2D),
    model("EVGA GeForce RTX 3080 Ti XC3 Gaming Hydro Copper", 0x10DE, 0x2208, 0x3842, 0x3959, 0x2D),
    model("EVGA GeForce RTX 3080 Ti FTW3 Ultra", 0x10DE, 0x2208, 0x3842, 0x3967, 0x2D),
    model("EVGA GeForce RTX 3080 Ti FTW3 Ultra Hybrid", 0x10DE, 0x2208, 0x3842, 0x3968, 0x2D),
    model("EVGA GeForce RTX 3080 Ti FTW3 Ultra Hydro Copper", 0x10DE, 0x2208, 0x3842, 0x3969, 0x2D),
    model("EVGA GeForce RTX 3090 XC3 Black", 0x10DE, 0x2204, 0x3842, 0x3971, 0x2D),
    model("EVGA GeForce RTX 3090 XC3 Gaming", 0x10DE, 0x2204, 0x3842, 0x3973, 0x2D),
    model("EVGA GeForce RTX 3090 XC3 Ultra", 0x10DE, 0x2204, 0x3842, 0x3975, 0x2D),
    model("EVGA GeForce RTX 3090 XC3 Ultra Hybrid", 0x10DE, 0x2204, 0x3842, 0x3978, 0x2D),
    model("EVGA GeForce RTX 3090 XC3 Ultra Hydro Copper", 0x10DE, 0x2204, 0x3842, 0x3979, 0x2D),
    model("EVGA GeForce RTX 3090 FTW3 Ultra", 0x10DE, 0x2204, 0x3842, 0x3987, 0x2D),
    model("EVGA GeForce RTX 3090 FTW3 Ultra v2", 0x10DE, 0x2204, 0x3842, 0x3982, 0x2D),
    model("EVGA GeForce RTX 3090 FTW3 Ultra v3", 0x10DE, 0x2204, 0x3842, 0x3387, 0x2D),
    model("EVGA GeForce RTX 3090 FTW3 Ultra Hybrid", 0x10DE, 0x2204, 0x3842, 0x3988, 0x2D),
    model("EVGA GeForce RTX 3090 FTW3 Ultra Hydro Copper", 0x10DE, 0x2204, 0x3842, 0x3989, 0x2D),
    model("EVGA GeForce RTX 3090 K|NGP|N Hybrid", 0x10DE, 0x2204, 0x3842, 0x3998, 0x2D),
    model("EVGA GeForce RTX 3090 K|NGP|N Hydro Copper", 0x10DE, 0x2204, 0x3842, 0x3999, 0x2D),
    model("EVGA GeForce RTX 3090 Ti FTW3 Black Gaming", 0x10DE, 0x2203, 0x3842, 0x4981, 0x2D),
    model("EVGA GeForce RTX 3090 Ti FTW3 Gaming", 0x10DE, 0x2203, 0x3842, 0x4983, 0x2D),
    model("EVGA GeForce RTX 3090 Ti FTW3 Ultra Gaming", 0x10DE, 0x2203, 0x3842, 0x4985, 0x2D),
    model("EVGA GeForce RTX 3090 Ti FTW3 Ultra Hybrid Gaming", 0x10DE, 0x2203, 0x3842, 0x4988, 0x2D),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvgaAmpereGpu)]
}

/// The register accesses the driver needs, so detection and writes can be
/// tested without hardware.
trait Port {
    fn read_block(&mut self, register: u8, length: usize) -> io::Result<Vec<u8>>;
    fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn read_block(&mut self, register: u8, length: usize) -> io::Result<Vec<u8>> {
        self.bus.read_i2c_block_data(self.address, register, length)
    }

    fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()> {
        self.bus.write_i2c_block_data(self.address, register, bytes)
    }
}

/// A block read that must return exactly `length` bytes (OpenRGB compares
/// the result of `i2c_smbus_read_i2c_block_data` with the requested length).
fn read_exact(port: &mut dyn Port, register: u8, length: usize) -> Option<Vec<u8>> {
    port.read_block(register, length)
        .ok()
        .filter(|block| block.len() == length)
}

/// OpenRGB `ReadFWVersion`: `1.<major>.<minor>` from bytes 4 and 5.
fn parse_firmware(block: &[u8]) -> Option<String> {
    if block.len() != FIRMWARE_LEN {
        return None;
    }

    Some(format!("1.{:02}.{:02}", block[4], block[5]))
}

/// The hardware zones (0-3) with at least one LED, from the mode block
/// (OpenRGB `GetDeviceModes`: LED count of zone n is byte 5 + n).
fn parse_zones(block: &[u8]) -> Option<Vec<u8>> {
    if block.len() != MODE_BLOCK_LEN {
        return None;
    }

    Some(
        (0..ZONE_NAMES.len() as u8)
            .filter(|&zone| block[5 + usize::from(zone)] > 0)
            .collect(),
    )
}

/// OpenRGB `SetZone` for the Static mode: the zone's colour at full
/// brightness.
fn static_packet(color: Rgb) -> [u8; 5] {
    [4, BRIGHTNESS_FULL, color.r, color.g, color.b]
}

/// OpenRGB `SetAllModes`: the same mode for the four zones, LED counts left
/// alone (0xFF), and the zone-sync flag.
fn mode_packet(mode: u8, sync: bool) -> [u8; MODE_BLOCK_LEN] {
    [
        (MODE_BLOCK_LEN - 1) as u8,
        mode,
        mode,
        mode,
        mode,
        INIT,
        INIT,
        INIT,
        INIT,
        u8::from(sync),
    ]
}

/// Enable packet, one Static packet per exposed zone, then the mode switch.
/// Nothing is saved.
fn write_colors(port: &mut dyn Port, zones: &[u8], colors: &[Rgb]) -> io::Result<()> {
    port.write_block(REG_ENABLE, &ENABLE_PACKET)?;

    for (&zone, &color) in zones.iter().zip(colors) {
        port.write_block(REG_STATIC + zone, &static_packet(color))?;
    }

    port.write_block(REG_MODE, &mode_packet(MODE_STATIC, true))
}

struct EvgaAmpereGpu;

impl EvgaAmpereGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<EvgaGpu> {
        if adapter.info.port_id != NVIDIA_PORT {
            return None;
        }

        let (firmware, block) = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: model.address,
            };

            let firmware = read_exact(&mut port, REG_FIRMWARE, FIRMWARE_LEN)
                .as_deref()
                .and_then(parse_firmware);
            let block = firmware
                .as_ref()
                .and_then(|_| read_exact(&mut port, REG_MODE, MODE_BLOCK_LEN));

            (firmware, block)
        };

        let Some(firmware) = firmware else {
            ctx.log(format!(
                "{}: no valid firmware version at {} address 0x{:02x}",
                model.name, adapter.info.name, model.address
            ));
            return None;
        };

        let Some(zones) = block.as_deref().and_then(parse_zones) else {
            ctx.log(format!(
                "{}: cannot read the zone layout at {} address 0x{:02x}",
                model.name, adapter.info.name, model.address
            ));
            return None;
        };

        if zones.is_empty() {
            ctx.log(format!("{}: the card reports no LED zones", model.name));
            return None;
        }

        if !ctx.claim(format!(
            "i2c-{}:0x{:02x}",
            adapter.info.number, model.address
        )) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(model.address),
            name: model.name.to_string(),
            vendor: "EVGA".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{:02x}, firmware {firmware}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                model.address
            ),
            driver: self.name().to_string(),
            zones: zones
                .iter()
                .map(|&zone| ZoneInfo::fixed(ZONE_NAMES[usize::from(zone)], 1))
                .collect(),
        };

        Some(EvgaGpu {
            info,
            bus: adapter.bus.clone(),
            address: model.address,
            hardware_zones: zones,
        })
    }
}

impl Driver for EvgaAmpereGpu {
    fn name(&self) -> &'static str {
        "evga_ampere_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<EvgaGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, model) {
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
        import_with(controller, &smbus::enumerate_adapters())
    }
}

fn normalise(text: &str) -> String {
    text.split_whitespace().collect::<Vec<&str>>().join(" ")
}

/// Maps an OpenRGB "EVGA GeForce ..." controller to the card's id. Several
/// table entries share a name and differ in their PCI ids; those are told
/// apart through the PCI ids of the adapter the location names.
fn import_with(controller: &OpenRgbController, adapters: &[AdapterInfo]) -> Option<DeviceConfig> {
    let (adapter_name, address) = controller.i2c_location()?;
    let candidates: Vec<&Model> = MODELS
        .iter()
        .filter(|model| model.name == controller.name && model.address == address)
        .collect();

    let model = match candidates.as_slice() {
        [] => return None,
        [only] => *only,
        several => {
            let adapter = adapters
                .iter()
                .find(|adapter| normalise(&adapter.name) == adapter_name)?;
            *several.iter().find(|model| model.matches(adapter))?
        }
    };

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

/// A detected card.
struct EvgaGpu {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    /// Hardware zone (0-3) of each exposed zone, in `info.zones` order.
    hardware_zones: Vec<u8>,
}

impl Device for EvgaGpu {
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
            address: self.address,
        };

        write_colors(&mut port, &self.hardware_zones, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashSet;

    /// A scripted controller that records what is written to it.
    #[derive(Default)]
    struct Fake {
        writes: Vec<(u8, Vec<u8>)>,
        fail_write_at: Option<usize>,
    }

    impl Port for Fake {
        fn read_block(&mut self, _register: u8, _length: usize) -> io::Result<Vec<u8>> {
            Err(io::Error::other("reads are not scripted"))
        }

        fn write_block(&mut self, register: u8, bytes: &[u8]) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push((register, bytes.to_vec()));
            Ok(())
        }
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 60);
        assert!(MODELS.iter().all(|model| model.vendor == 0x10DE
            && model.subsystem_vendor == 0x3842
            && model.address == 0x2D
            && model.name.starts_with("EVGA GeForce RTX 30")));

        // First and last registrations
        assert_eq!(MODELS[0].name, "EVGA GeForce RTX 3060 Ti FTW3 Gaming");
        assert_eq!(MODELS[0].device, 0x2486);
        assert_eq!(MODELS[0].subsystem_device, 0x3665);
        assert_eq!(
            MODELS[59].name,
            "EVGA GeForce RTX 3090 Ti FTW3 Ultra Hybrid Gaming"
        );

        // No two registrations match the same card
        let keys: HashSet<(u16, u16, u16)> = MODELS
            .iter()
            .map(|model| {
                (
                    model.device,
                    model.subsystem_device,
                    u16::from(model.address),
                )
            })
            .collect();
        assert_eq!(keys.len(), MODELS.len());

        assert_eq!(
            MODELS[0].device_id(0x2D),
            "i2c-pci:10de:2486:3842:3665:0x2d"
        );
    }

    #[test]
    fn parses_the_firmware_version() {
        assert_eq!(
            parse_firmware(&[0, 0, 0, 0, 1, 5]),
            Some("1.01.05".to_string())
        );
        assert_eq!(
            parse_firmware(&[0xFF, 0, 0, 0, 12, 34]),
            Some("1.12.34".to_string())
        );
        assert_eq!(parse_firmware(&[0, 0, 0, 0, 1]), None);
        assert_eq!(parse_firmware(&[0; 7]), None);
        assert_eq!(parse_firmware(&[]), None);
    }

    #[test]
    fn exposes_zones_with_leds() {
        // [len, modes x4, led counts x4, sync]
        let block = [9, 1, 1, 1, 1, 1, 1, 1, 0, 1];
        assert_eq!(parse_zones(&block), Some(vec![0, 1, 2]));

        let block = [9, 0, 0, 0, 0, 0, 1, 0, 60, 0];
        assert_eq!(parse_zones(&block), Some(vec![1, 3]));

        assert_eq!(parse_zones(&[9, 0, 0, 0, 0, 0, 0, 0, 0, 0]), Some(vec![]));
        assert_eq!(parse_zones(&[0; 9]), None);
        assert_eq!(parse_zones(&[0; 11]), None);
    }

    #[test]
    fn builds_the_packets() {
        assert_eq!(
            static_packet(Rgb::new(0x11, 0x22, 0x33)),
            [4, 0xFF, 0x11, 0x22, 0x33]
        );
        assert_eq!(
            mode_packet(MODE_STATIC, true),
            [9, 1, 1, 1, 1, 0xFF, 0xFF, 0xFF, 0xFF, 1]
        );
        assert_eq!(mode_packet(0, false)[9], 0);
    }

    #[test]
    fn writes_enable_zones_then_mode_and_never_saves() {
        let mut fake = Fake::default();
        write_colors(
            &mut fake,
            &[0, 2, 3],
            &[Rgb::new(1, 2, 3), Rgb::WHITE, Rgb::BLACK],
        )
        .unwrap();

        assert_eq!(fake.writes.len(), 5);
        assert_eq!(fake.writes[0], (0xB2, vec![0x04, 0xC6, 0xEB, 0xEA, 0x15]));
        assert_eq!(fake.writes[1], (0xC1, vec![4, 0xFF, 1, 2, 3]));
        assert_eq!(fake.writes[2], (0xC3, vec![4, 0xFF, 0xFF, 0xFF, 0xFF]));
        assert_eq!(fake.writes[3], (0xC4, vec![4, 0xFF, 0, 0, 0]));
        assert_eq!(
            fake.writes[4],
            (0xC0, vec![9, 1, 1, 1, 1, 0xFF, 0xFF, 0xFF, 0xFF, 1])
        );
        assert!(fake.writes.iter().all(|(register, _)| *register != 0x90));
    }

    #[test]
    fn a_failed_write_stops_before_the_mode_switch() {
        let mut fake = Fake {
            fail_write_at: Some(2),
            ..Fake::default()
        };
        assert!(write_colors(&mut fake, &[0, 1, 2], &[Rgb::WHITE; 3]).is_err());
        assert_eq!(fake.writes.len(), 2);
        assert!(fake
            .writes
            .iter()
            .all(|(register, _)| *register != REG_MODE));
    }

    fn adapter(name: &str, device: u16, subsystem_device: u16) -> AdapterInfo {
        AdapterInfo {
            number: 5,
            name: name.to_string(),
            dev_path: "/dev/i2c-5".into(),
            pci_vendor: 0x10DE,
            pci_device: device,
            pci_subsystem_vendor: 0x3842,
            pci_subsystem_device: subsystem_device,
            port_id: 1,
        }
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "EVGA GeForce RTX 3090 K|NGP|N Hybrid", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-5), address 0x2D",
             "colors": [65280, 255, 16711680]},
            {"name": "EVGA GeForce RTX 3090 K|NGP|N Hybrid", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x4B",
             "colors": [1]},
            {"name": "EVGA GeForce RTX 2080 FTW3", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "I2C: x (/dev/i2c-1), address 0x2D", "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:10de:2204:3842:3998:0x2d");
        assert_eq!(devices[0].name, "EVGA GeForce RTX 3090 K|NGP|N Hybrid");
        assert_eq!(
            devices[0].colors,
            vec![
                Rgb::new(0, 255, 0),
                Rgb::new(255, 0, 0),
                Rgb::new(0, 0, 255)
            ]
        );
        assert_eq!(result.skipped.len(), 2);
    }

    #[test]
    fn import_tells_same_named_cards_apart_by_pci_ids() {
        let profile = r#"{"controllers": [
            {"name": "EVGA GeForce RTX 3070 FTW3 Ultra LHR", "active_mode": 1,
             "modes": [{"name": "Off"}, {"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x2D",
             "colors": [255]}
        ]}"#;
        let parsed = openrgb::parse_profile(profile).unwrap();
        let controller = &parsed[0];

        let twins: Vec<&Model> = MODELS
            .iter()
            .filter(|model| model.name == controller.name)
            .collect();
        assert_eq!(twins.len(), 2);

        // Without the adapter nothing is guessed
        assert!(import_with(controller, &[]).is_none());

        let adapters = [adapter(
            "NVIDIA i2c adapter 1 at 1:00.0",
            twins[1].device,
            twins[1].subsystem_device,
        )];
        let config = import_with(controller, &adapters).unwrap();
        assert_eq!(config.id, twins[1].device_id(0x2D));
        assert_ne!(config.id, twins[0].device_id(0x2D));
    }
}
