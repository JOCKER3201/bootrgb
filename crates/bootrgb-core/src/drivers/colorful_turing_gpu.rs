//! Colorful iGame GeForce RTX 2070 SUPER Advanced OC-V graphics cards (RGB
//! controller on the NVIDIA I2C adapter, address 0x50); port of OpenRGB's
//! `ColorfulTuringGPUController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x50): an
//! adapter with port id 1 whose PCI ids are NVIDIA 0x10DE, device 0x1E84,
//! subsystem vendor 0x7377 (Colorful) and subsystem device 0x1401 or
//! 0x140A. OpenRGB accepts such a card without any bus access; this driver
//! additionally requires that the 27-byte status packet can be read from
//! 0x50 (the read OpenRGB does when it creates the device, to learn the
//! current mode), so a missing controller is skipped. That is a plain
//! I2C read; nothing is written.
//!
//! Writing shows the colour in OpenRGB's non-saving "Direct" mode with an
//! 8-byte packet `08 00 20 10 R G B crc`, where `crc` makes the byte sum of
//! the packet plus one a multiple of 256. The "save" variant of the packet
//! (first byte 0x88) is never sent.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

const ADDRESS: u8 = 0x50;
/// OpenRGB only accepts the adapter with this port id.
const PORT_ID: u16 = 1;

const DEVICE_RTX2070S_OC: u16 = 0x1E84;
const SUBSYSTEM_VENDOR_COLORFUL: u16 = 0x7377;
const SUBSYSTEM_ADVANCED_OCV: u16 = 0x1401;
const SUBSYSTEM_ADVANCED_OCV2: u16 = 0x140A;

/// Subsystem devices OpenRGB registers, both for the same card name.
const SUBSYSTEM_DEVICES: [u16; 2] = [SUBSYSTEM_ADVANCED_OCV, SUBSYSTEM_ADVANCED_OCV2];

/// OpenRGB detector and controller name.
const NAME: &str = "iGame GeForce RTX 2070 SUPER Advanced OC-V";
const VENDOR: &str = "Colorful";

const COLOR_PACKET_LEN: usize = 8;
const STATUS_PACKET_LEN: usize = 0x1B;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ColorfulTuringGpu)]
}

fn matches(adapter: &AdapterInfo, subsystem_device: u16) -> bool {
    adapter.port_id == PORT_ID
        && adapter.matches_pci(
            NVIDIA_VEN,
            DEVICE_RTX2070S_OC,
            SUBSYSTEM_VENDOR_COLORFUL,
            subsystem_device,
        )
}

/// The checksum byte: `256 - ((1 + sum of the data bytes) mod 256)`.
fn checksum(data: &[u8]) -> u8 {
    let sum = data.iter().fold(1u8, |sum, &byte| sum.wrapping_add(byte));

    0u8.wrapping_sub(sum)
}

/// OpenRGB `SetDirect(color, false)`.
fn direct_packet(color: Rgb) -> [u8; COLOR_PACKET_LEN] {
    let mut packet = [0x08, 0x00, 0x20, 0x10, color.r, color.g, color.b, 0x00];

    packet[COLOR_PACKET_LEN - 1] = checksum(&packet[..COLOR_PACKET_LEN - 1]);
    packet
}

trait Port {
    fn read_status(&mut self) -> io::Result<[u8; STATUS_PACKET_LEN]>;
    fn write_packet(&mut self, packet: &[u8]) -> io::Result<()>;
}

struct BusPort<'a> {
    bus: &'a mut Bus,
}

impl Port for BusPort<'_> {
    fn read_status(&mut self) -> io::Result<[u8; STATUS_PACKET_LEN]> {
        let mut buffer = [0u8; STATUS_PACKET_LEN];

        self.bus.i2c_read(ADDRESS, &mut buffer)?;
        Ok(buffer)
    }

    fn write_packet(&mut self, packet: &[u8]) -> io::Result<()> {
        self.bus.i2c_write(ADDRESS, packet)
    }
}

struct ColorfulTuringGpu;

impl Driver for ColorfulTuringGpu {
    fn name(&self) -> &'static str {
        "colorful_turing_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for subsystem_device in SUBSYSTEM_DEVICES {
            for adapter in adapters
                .iter()
                .filter(|adapter| matches(&adapter.info, subsystem_device))
            {
                let readable = {
                    let mut bus = smbus::lock(&adapter.bus);
                    BusPort { bus: &mut bus }.read_status().is_ok()
                };

                if !readable {
                    ctx.log(format!(
                        "skipping {}: nothing answers at address 0x{ADDRESS:02x}",
                        adapter.info.name
                    ));
                    continue;
                }

                if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                    continue;
                }

                let base_id = id::i2c_pci(&adapter.info, ADDRESS);
                let same = devices
                    .iter()
                    .filter(|device| {
                        device.info().id == base_id
                            || device.info().id.starts_with(&format!("{base_id}#"))
                    })
                    .count();

                devices.push(Box::new(ColorfulGpu {
                    info: DeviceInfo {
                        id: if same == 0 {
                            base_id
                        } else {
                            format!("{base_id}#{}", same + 1)
                        },
                        name: NAME.to_string(),
                        vendor: VENDOR.to_string(),
                        kind: DeviceKind::Gpu,
                        location: format!(
                            "{} ({}), address 0x{ADDRESS:02x}",
                            adapter.info.dev_path.display(),
                            adapter.info.name
                        ),
                        driver: self.name().to_string(),
                        zones: vec![ZoneInfo::fixed("GPU", 1)],
                    },
                    bus: adapter.bus.clone(),
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let (_, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if address != ADDRESS || colors.len() != 1 {
            return None;
        }

        // The profile does not say which of the two subsystem ids the card
        // has: use the one that is present on the running system
        let adapters = smbus::enumerate_adapters();
        let adapter = adapters.iter().find(|adapter| {
            SUBSYSTEM_DEVICES
                .iter()
                .any(|&subsystem_device| matches(adapter, subsystem_device))
        })?;

        Some(DeviceConfig::new(
            id::i2c_pci(adapter, ADDRESS),
            NAME,
            colors,
        ))
    }
}

struct ColorfulGpu {
    info: DeviceInfo,
    bus: SharedBus,
}

impl Device for ColorfulGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{NAME} takes 1 colour, got {}",
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);

        BusPort { bus: &mut bus }
            .write_packet(&direct_packet(*color))
            .map_err(|err| Error::io(format!("writing the colour to {NAME}"), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn adapter(
        port_id: u16,
        device: u16,
        subsystem_vendor: u16,
        subsystem_device: u16,
    ) -> AdapterInfo {
        AdapterInfo {
            number: 5,
            name: "NVIDIA i2c adapter 1 at 1:00.0".to_string(),
            dev_path: PathBuf::from("/dev/i2c-5"),
            pci_vendor: NVIDIA_VEN,
            pci_device: device,
            pci_subsystem_vendor: subsystem_vendor,
            pci_subsystem_device: subsystem_device,
            port_id,
        }
    }

    #[test]
    fn packet_checksum_makes_the_sum_wrap_to_zero() {
        for color in [
            Rgb::BLACK,
            Rgb::WHITE,
            Rgb::new(1, 2, 3),
            Rgb::new(200, 100, 50),
        ] {
            let packet = direct_packet(color);
            let sum = packet.iter().fold(1u8, |sum, &byte| sum.wrapping_add(byte));

            assert_eq!(sum, 0, "{color}");
        }
    }

    #[test]
    fn builds_the_direct_packet() {
        // 8 + 0 + 0x20 + 0x10 + 1 + 2 + 3 + 1 = 0x3F -> 0x100 - 0x3F = 0xC1
        assert_eq!(
            direct_packet(Rgb::new(1, 2, 3)),
            [0x08, 0x00, 0x20, 0x10, 1, 2, 3, 0xC1]
        );
        // (8 + 0x20 + 0x10 + 3 * 255 + 1) mod 256 = 54 -> 256 - 54
        assert_eq!(direct_packet(Rgb::WHITE)[7], 0xCA);
    }

    #[test]
    fn never_builds_the_saving_packet() {
        for value in [0u8, 1, 128, 255] {
            assert_eq!(direct_packet(Rgb::new(value, value, value))[0], 0x08);
        }
    }

    #[test]
    fn matches_both_subsystems_on_port_one_only() {
        for subsystem_device in SUBSYSTEM_DEVICES {
            assert!(matches(
                &adapter(1, 0x1E84, 0x7377, subsystem_device),
                subsystem_device
            ));
        }

        assert!(!matches(&adapter(0, 0x1E84, 0x7377, 0x1401), 0x1401));
        assert!(!matches(&adapter(1, 0x1E84, 0x7377, 0x1401), 0x140A));
        assert!(!matches(&adapter(1, 0x1E87, 0x7377, 0x1401), 0x1401));
        assert!(!matches(&adapter(1, 0x1E84, 0x1043, 0x1401), 0x1401));
    }

    #[test]
    fn ids_follow_the_pci_scheme() {
        assert_eq!(
            id::i2c_pci(&adapter(1, 0x1E84, 0x7377, 0x1401), ADDRESS),
            "i2c-pci:10de:1e84:7377:1401:0x50"
        );
    }
}
