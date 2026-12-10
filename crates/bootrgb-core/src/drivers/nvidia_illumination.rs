// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NVIDIA "Illumination" graphics cards (Founders Edition and a few partner
//! models), driven through NVAPI.
//!
//! Ported from OpenRGB's `NVIDIAIlluminationController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the 38
//! cards it lists, the zone model and the per-zone colour logic. These
//! cards are not controlled over I2C but through the proprietary NVAPI call
//! pair `NvAPI_GPU_ClientIllumZonesGetControl` / `...SetControl` of
//! `libnvidia-api.so.1`.
//!
//! # What is here and what is not
//!
//! Everything that does not touch the library is implemented and tested:
//! the card table, the matching on PCI vendor/device/subsystem ids, the zone
//! types, and the translation of a colour into what each zone type takes
//! (RGB, RGBW with OpenRGB's white-channel heuristic, single and fixed
//! colour zones as brightness only). The library access is a seam:
//! [`NvapiOpener`] returns the physical GPUs with their PCI ids, each as an
//! [`NvapiGpu`] that lists its zone types and applies one [`ZoneUpdate`]
//! (read the control structure, set manual control and the zone's fields,
//! write it back; version 72012, 30 ms after every NVAPI call, as OpenRGB
//! does). `bootrgb-core` has no FFI layer for `dlopen`, and driver modules
//! may not contain unsafe code, so [`drivers`] installs an opener that reports
//! the library as unavailable; [`driver_with`] takes a real one. When no
//! library is available but a listed card is present in sysfs, detection
//! logs which card was found and why it cannot be used.
//!
//! # Detection and safety
//!
//! OpenRGB matches the NVAPI-reported PCI ids of every physical GPU against
//! its table; bootrgb does the same on the ids the opener reports. Detection
//! reads the zone types (a "get control" call) and writes nothing. Colours
//! are applied in manual control mode, nothing is saved to the card (OpenRGB
//! has no save call for this controller either).
//!
//! The device id is `nvapi:<ven>:<dev>:<subven>:<subdev>`, with `#2`, `#3`,
//! ... for several identical cards.
//!
//! # Lighting modes
//!
//! OpenRGB's controller has two modes, "Off" (value 0) and "Direct" (value
//! 1, brightness 0-100, per-LED colours). Both go through the same
//! per-zone `setZone` write as [`Device::set_colors`]: Direct with the
//! chosen brightness, Off with black and brightness 0.

use std::fs;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::sysfs;

/// Brightness of OpenRGB's Direct mode (percent).
const BRIGHTNESS_FULL: u8 = 100;

/// OpenRGB's mode values (`NVIDIA_ILLUMINATION_OFF`, `..._DIRECT`).
const MODE_OFF: u32 = 0;
const MODE_DIRECT: u32 = 1;

/// Whether a card makes use of the white channel of its RGBW zones.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WhiteChannel {
    /// OpenRGB `TREATS_RGBW_AS_RGBW`: near-grey colours go to the white LED.
    Honoured,
    /// OpenRGB `TREATS_RGBW_AS_RGB`: the white value is ignored by the
    /// card, RGBW zones are driven like RGB ones.
    Ignored,
}

/// One card of OpenRGB's `device_list`.
#[derive(Debug, PartialEq, Eq)]
pub struct GpuEntry {
    pub device: u16,
    pub subsystem_vendor: u16,
    pub subsystem_device: u16,
    pub white: WhiteChannel,
    pub name: &'static str,
}

impl GpuEntry {
    fn matches(&self, ids: PciIds) -> bool {
        ids == PciIds {
            vendor: NVIDIA_VEN,
            device: self.device,
            subsystem_vendor: self.subsystem_vendor,
            subsystem_device: self.subsystem_device,
        }
    }

    fn device_id(&self) -> String {
        format!(
            "nvapi:{NVIDIA_VEN:04x}:{:04x}:{:04x}:{:04x}",
            self.device, self.subsystem_vendor, self.subsystem_device
        )
    }
}

/// The cards OpenRGB lists (`nv_gpu_pci_device device_list[]`); all use the
/// V1 illumination protocol.
pub const GPUS: [GpuEntry; 38] = [
    GpuEntry {
        device: 0x1E89,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1E89,
        white: WhiteChannel::Honoured,
        name: "Palit GeForce RTX 2060",
    },
    GpuEntry {
        device: 0x1F08,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x12FB,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2060 FE",
    },
    GpuEntry {
        device: 0x1F06,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x13A2,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2060 SUPER FE",
    },
    GpuEntry {
        device: 0x1F07,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x12AD,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2070 FE",
    },
    GpuEntry {
        device: 0x1EC7,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x13AA,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2070 SUPER FE",
    },
    GpuEntry {
        device: 0x1E87,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x12A6,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2080 FE",
    },
    GpuEntry {
        device: 0x1E81,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x13A0,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2080 SUPER FE",
    },
    GpuEntry {
        device: 0x1E07,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x12A4,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2080 Ti FE",
    },
    GpuEntry {
        device: 0x1E07,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1435,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 2080 Ti Cyberpunk 2077",
    },
    GpuEntry {
        device: 0x1E02,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x12A3,
        white: WhiteChannel::Honoured,
        name: "NVIDIA TITAN RTX",
    },
    GpuEntry {
        device: 0x2507,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2507,
        white: WhiteChannel::Ignored,
        name: "Gainward GeForce RTX 3050 LHR",
    },
    GpuEntry {
        device: 0x2544,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2544,
        white: WhiteChannel::Ignored,
        name: "Gainward GeForce RTX 3060 Pegasus",
    },
    GpuEntry {
        device: 0x2504,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2504,
        white: WhiteChannel::Ignored,
        name: "Palit GeForce RTX 3060 LHR",
    },
    GpuEntry {
        device: 0x2504,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138E,
        white: WhiteChannel::Ignored,
        name: "PNY GeForce RTX 3060 XLR8 REVEL EPIC-X",
    },
    GpuEntry {
        device: 0x2504,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138F,
        white: WhiteChannel::Ignored,
        name: "PNY GeForce RTX 3060 XLR8 REVEL EPIC-X LHR",
    },
    GpuEntry {
        device: 0x2487,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138E,
        white: WhiteChannel::Ignored,
        name: "PNY GeForce RTX 3060 XLR8 REVEL EPIC-X",
    },
    GpuEntry {
        device: 0x2487,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2487,
        white: WhiteChannel::Ignored,
        name: "Palit GeForce RTX 3060 LHR",
    },
    GpuEntry {
        device: 0x2489,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x1389,
        white: WhiteChannel::Ignored,
        name: "PNY GeForce RTX 3060 Ti XLR8 REVEL EPIC-X",
    },
    GpuEntry {
        device: 0x2489,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1389,
        white: WhiteChannel::Ignored,
        name: "PNY GeForce RTX 3060 Ti XLR8 REVEL EPIC-X",
    },
    GpuEntry {
        device: 0x2414,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2414,
        white: WhiteChannel::Ignored,
        name: "NVIDIA GeForce RTX 3060 Ti V1 LHR",
    },
    GpuEntry {
        device: 0x2489,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2489,
        white: WhiteChannel::Ignored,
        name: "NVIDIA GeForce RTX 3060 Ti LHR",
    },
    GpuEntry {
        device: 0x2482,
        subsystem_vendor: 0x196E,
        subsystem_device: 0x138D,
        white: WhiteChannel::Honoured,
        name: "PNY GeForce RTX 3070 Ti XLR8 Uprising EPIC-X",
    },
    GpuEntry {
        device: 0x2206,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1467,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 3080 FE",
    },
    GpuEntry {
        device: 0x2208,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1535,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 3080 Ti FE",
    },
    GpuEntry {
        device: 0x2208,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2612,
        white: WhiteChannel::Ignored,
        name: "MANLI GeForce RTX 3080 Ti GALLARDO",
    },
    GpuEntry {
        device: 0x2204,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x147D,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 3090 FE",
    },
    GpuEntry {
        device: 0x2203,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1618,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 3090 Ti FE",
    },
    GpuEntry {
        device: 0x2882,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF311,
        white: WhiteChannel::Ignored,
        name: "Palit GeForce RTX 4060 Dual",
    },
    GpuEntry {
        device: 0x2786,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF302,
        white: WhiteChannel::Ignored,
        name: "Palit GeForce RTX 4070",
    },
    GpuEntry {
        device: 0x2783,
        subsystem_vendor: 0x1569,
        subsystem_device: 0xF302,
        white: WhiteChannel::Ignored,
        name: "Palit GeForce RTX 4070 SUPER Dual",
    },
    GpuEntry {
        device: 0x2786,
        subsystem_vendor: 0x10B0,
        subsystem_device: 0xF303,
        white: WhiteChannel::Honoured,
        name: "Gainward GeForce RTX 4070 Ghost",
    },
    GpuEntry {
        device: 0x2704,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x167A,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 4080 FE",
    },
    GpuEntry {
        device: 0x2704,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x1794,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 4080 FE",
    },
    GpuEntry {
        device: 0x2702,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x18CB,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 4080 SUPER FE",
    },
    GpuEntry {
        device: 0x2684,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x165B,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 4090 FE",
    },
    GpuEntry {
        device: 0x2684,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x16F4,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 4090 FE",
    },
    GpuEntry {
        device: 0x2C02,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2095,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 5080 FE",
    },
    GpuEntry {
        device: 0x2B85,
        subsystem_vendor: 0x10DE,
        subsystem_device: 0x2057,
        white: WhiteChannel::Honoured,
        name: "NVIDIA GeForce RTX 5090 FE",
    },
];

/// PCI identifiers of a GPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PciIds {
    pub vendor: u16,
    pub device: u16,
    pub subsystem_vendor: u16,
    pub subsystem_device: u16,
}

/// NVAPI `NV_GPU_CLIENT_ILLUM_ZONE_TYPE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZoneType {
    Invalid,
    Rgb,
    ColorFixed,
    Rgbw,
    SingleColor,
}

impl ZoneType {
    /// OpenRGB's `nvidia_illum_zone_names`.
    fn label(self) -> &'static str {
        match self {
            ZoneType::Invalid => "",
            ZoneType::Rgb => "RGB",
            ZoneType::ColorFixed => "FIXED COLOR",
            ZoneType::Rgbw => "RGBW",
            ZoneType::SingleColor => "SINGLE COLOR",
        }
    }
}

/// What to write into one zone of the control structure, besides selecting
/// manual control for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZoneUpdate {
    /// A zone of unknown type: only manual control is selected.
    ManualOnly,
    Rgb {
        red: u8,
        green: u8,
        blue: u8,
        brightness: u8,
    },
    Rgbw {
        red: u8,
        green: u8,
        blue: u8,
        white: u8,
        brightness: u8,
    },
    /// `manualSingleColor.singleColorParams.brightnessPct`.
    SingleColorBrightness(u8),
    /// `manualColorFixed.colorFixedParams.brightnessPct`.
    FixedColorBrightness(u8),
}

/// One GPU as NVAPI sees it.
pub trait NvapiGpu: Send {
    /// The types of the controllable zones (`numIllumZonesControl` entries
    /// of a "get control" call).
    fn zone_types(&mut self) -> io::Result<Vec<ZoneType>>;

    /// Gets the control structure, selects manual control for `zone`,
    /// applies `update` and sets the structure.
    fn update_zone(&mut self, zone: usize, update: ZoneUpdate) -> io::Result<()>;
}

/// A physical GPU found by NVAPI.
pub struct NvapiAdapter {
    pub ids: PciIds,
    pub gpu: Box<dyn NvapiGpu>,
}

/// Initialises NVAPI and lists the physical GPUs (`NvAPI_Initialize`,
/// `NvAPI_EnumPhysicalGPUs`, `NvAPI_GPU_GetPCIIdentifiers`); the error is a
/// reason for the log.
pub type NvapiOpener = fn() -> Result<Vec<NvapiAdapter>, String>;

fn nvapi_unavailable() -> Result<Vec<NvapiAdapter>, String> {
    Err("NVAPI (libnvidia-api.so.1) access is not built into this version".to_string())
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![driver_with(nvapi_unavailable)]
}

/// The driver on top of a given NVAPI access.
pub fn driver_with(opener: NvapiOpener) -> Box<dyn Driver> {
    Box::new(NvidiaIllumination { opener })
}

/// OpenRGB `setZone` for the Direct mode: what a zone of `zone_type` gets
/// for `color`.
fn zone_update(zone_type: ZoneType, color: Rgb, brightness: u8, white: WhiteChannel) -> ZoneUpdate {
    let (red, green, blue) = (color.r, color.g, color.b);

    match zone_type {
        ZoneType::Invalid => ZoneUpdate::ManualOnly,
        ZoneType::Rgb => ZoneUpdate::Rgb {
            red,
            green,
            blue,
            brightness,
        },
        ZoneType::Rgbw => {
            let lowest = red.min(green).min(blue);
            let highest = red.max(green).max(blue);

            // Near-grey colours (spread of at most 10) go to the white LED
            if white == WhiteChannel::Honoured && highest - lowest <= 10 {
                let mean = ((u16::from(highest) + u16::from(lowest)) / 2) as u8;

                ZoneUpdate::Rgbw {
                    red: 0,
                    green: 0,
                    blue: 0,
                    white: mean,
                    brightness,
                }
            } else {
                ZoneUpdate::Rgbw {
                    red,
                    green,
                    blue,
                    white: 0,
                    brightness,
                }
            }
        }
        // Brightness only; black means off (OpenRGB `allZero`)
        ZoneType::SingleColor => {
            ZoneUpdate::SingleColorBrightness(if color == Rgb::BLACK { 0 } else { brightness })
        }
        ZoneType::ColorFixed => {
            ZoneUpdate::FixedColorBrightness(if color == Rgb::BLACK { 0 } else { brightness })
        }
    }
}

/// Listed cards that sysfs shows (used only to explain why nothing was
/// found when NVAPI is not available).
fn listed_cards_in_sysfs() -> Vec<&'static GpuEntry> {
    let Ok(entries) = fs::read_dir("/sys/bus/pci/devices") else {
        return Vec::new();
    };

    let mut found = Vec::new();

    for entry in entries.flatten() {
        let path = entry.path();
        let read = |name: &str| sysfs::read_hex_u16(path.join(name));

        let (Some(vendor), Some(device), Some(subsystem_vendor), Some(subsystem_device)) = (
            read("vendor"),
            read("device"),
            read("subsystem_vendor"),
            read("subsystem_device"),
        ) else {
            continue;
        };

        let ids = PciIds {
            vendor,
            device,
            subsystem_vendor,
            subsystem_device,
        };

        found.extend(GPUS.iter().find(|card| card.matches(ids)));
    }

    found
}

/// OpenRGB's detection loop: every physical GPU against the card table.
fn build_devices(
    driver: &str,
    adapters: Vec<NvapiAdapter>,
    messages: &mut Vec<String>,
) -> Vec<NvidiaGpu> {
    let mut found: Vec<NvidiaGpu> = Vec::new();

    for mut adapter in adapters {
        let Some(card) = GPUS.iter().find(|card| card.matches(adapter.ids)) else {
            continue;
        };

        let types = match adapter.gpu.zone_types() {
            Ok(types) => types,
            Err(err) => {
                messages.push(format!("{}: cannot read the zones: {err}", card.name));
                continue;
            }
        };

        // Several identical cards share their PCI ids
        let same = found
            .iter()
            .filter(|other| other.card.device_id() == card.device_id())
            .count();
        let mut id = card.device_id();

        if same > 0 {
            id = format!("{id}#{}", same + 1);
        }

        let info = DeviceInfo {
            id,
            name: card.name.to_string(),
            vendor: "NVIDIA".to_string(),
            kind: DeviceKind::Gpu,
            location: format!("NVAPI, PCI {}", pci_ids_label(adapter.ids)),
            driver: driver.to_string(),
            zones: types
                .iter()
                .enumerate()
                .map(|(index, zone_type)| {
                    ZoneInfo::fixed(format!("{index} - {}", zone_type.label()), 1)
                })
                .collect(),
        };

        found.push(NvidiaGpu {
            info,
            card,
            types,
            gpu: adapter.gpu,
        });
    }

    found
}

struct NvidiaIllumination {
    opener: NvapiOpener,
}

impl Driver for NvidiaIllumination {
    fn name(&self) -> &'static str {
        "nvidia_illumination"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters = match (self.opener)() {
            Ok(adapters) => adapters,
            Err(reason) => {
                for card in listed_cards_in_sysfs() {
                    ctx.log(format!(
                        "found {} but cannot control it: {reason}",
                        card.name
                    ));
                }

                return Vec::new();
            }
        };

        let mut messages = Vec::new();
        let found = build_devices(self.name(), adapters, &mut messages);

        for message in messages {
            ctx.log(message);
        }

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        // OpenRGB has no PCI location for these cards, only the name, so
        // this only resolves when the name is unique in the table.
        let mut cards = GPUS.iter().filter(|card| card.name == controller.name);
        let card = cards.next()?;

        if cards.next().is_some() || controller.vendor != "NVIDIA" {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(card.device_id(), card.name, colors))
    }
}

fn pci_ids_label(ids: PciIds) -> String {
    format!(
        "{:04x}:{:04x} (subsystem {:04x}:{:04x})",
        ids.vendor, ids.device, ids.subsystem_vendor, ids.subsystem_device
    )
}

struct NvidiaGpu {
    info: DeviceInfo,
    card: &'static GpuEntry,
    types: Vec<ZoneType>,
    gpu: Box<dyn NvapiGpu>,
}

impl Device for NvidiaGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.update_zones(colors, BRIGHTNESS_FULL)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        illumination_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = illumination_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        match mode.value {
            MODE_OFF => {
                // setZone(OFF): black at brightness 0 in every zone
                let black = vec![Rgb::BLACK; self.types.len()];
                self.update_zones(&black, 0)
            }
            _ => self.update_zones(colors, settings.brightness.min(100) as u8),
        }
    }
}

impl NvidiaGpu {
    /// OpenRGB `DeviceUpdateLEDs`: `setZone` for every zone.
    fn update_zones(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        if colors.len() != self.types.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.types.len(),
                colors.len()
            )));
        }

        for (zone, (&zone_type, &color)) in self.types.iter().zip(colors).enumerate() {
            let update = zone_update(zone_type, color, brightness, self.card.white);

            self.gpu.update_zone(zone, update).map_err(|err| {
                Error::io(format!("setting zone {zone} of {}", self.info.name), err)
            })?;
        }

        Ok(())
    }
}

/// The modes of `RGBController_NVIDIAIlluminationV1`.
fn illumination_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Direct", MODE_DIRECT)
            .with_brightness(0, 100, 100)
            .with_per_led_colors(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashSet;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder {
        updates: Arc<Mutex<Vec<(usize, ZoneUpdate)>>>,
    }

    struct FakeGpu {
        types: Vec<ZoneType>,
        recorder: Recorder,
    }

    impl NvapiGpu for FakeGpu {
        fn zone_types(&mut self) -> io::Result<Vec<ZoneType>> {
            Ok(self.types.clone())
        }

        fn update_zone(&mut self, zone: usize, update: ZoneUpdate) -> io::Result<()> {
            self.recorder.updates.lock().unwrap().push((zone, update));
            Ok(())
        }
    }

    fn rtx_4090_fe() -> PciIds {
        PciIds {
            vendor: 0x10DE,
            device: 0x2684,
            subsystem_vendor: 0x10DE,
            subsystem_device: 0x165B,
        }
    }

    fn adapters(ids: &[PciIds], recorder: &Recorder) -> Vec<NvapiAdapter> {
        ids.iter()
            .map(|&ids| NvapiAdapter {
                ids,
                gpu: Box::new(FakeGpu {
                    types: vec![ZoneType::Rgbw, ZoneType::SingleColor],
                    recorder: recorder.clone(),
                }),
            })
            .collect()
    }

    #[test]
    fn card_table() {
        assert_eq!(GPUS.len(), 38);
        assert_eq!(GPUS[0].name, "Palit GeForce RTX 2060");
        assert_eq!(GPUS[0].device, 0x1E89);
        assert_eq!(GPUS[0].white, WhiteChannel::Honoured);
        assert_eq!(GPUS[10].name, "Gainward GeForce RTX 3050 LHR");
        assert_eq!(GPUS[10].white, WhiteChannel::Ignored);
        assert_eq!(GPUS[37].name, "NVIDIA GeForce RTX 5090 FE");

        let pairs: HashSet<(u16, u16, u16)> = GPUS
            .iter()
            .map(|card| (card.device, card.subsystem_vendor, card.subsystem_device))
            .collect();
        assert_eq!(pairs.len(), GPUS.len(), "PCI id triples must be unique");
        assert_eq!(
            GPUS[34].device_id(),
            "nvapi:10de:2684:10de:165b",
            "{}",
            GPUS[34].name
        );
    }

    #[test]
    fn rgb_zone() {
        assert_eq!(
            zone_update(
                ZoneType::Rgb,
                Rgb::new(1, 2, 3),
                100,
                WhiteChannel::Honoured
            ),
            ZoneUpdate::Rgb {
                red: 1,
                green: 2,
                blue: 3,
                brightness: 100
            }
        );
    }

    #[test]
    fn rgbw_white_heuristic() {
        let honoured = |color| zone_update(ZoneType::Rgbw, color, 100, WhiteChannel::Honoured);

        // Colourful: white stays off
        assert_eq!(
            honoured(Rgb::new(255, 0, 0)),
            ZoneUpdate::Rgbw {
                red: 255,
                green: 0,
                blue: 0,
                white: 0,
                brightness: 100
            }
        );
        // Spread of exactly 10: white only, mean of the extremes
        assert_eq!(
            honoured(Rgb::new(100, 110, 105)),
            ZoneUpdate::Rgbw {
                red: 0,
                green: 0,
                blue: 0,
                white: 105,
                brightness: 100
            }
        );
        // Spread of 11: colour
        assert_eq!(
            honoured(Rgb::new(100, 111, 105)),
            ZoneUpdate::Rgbw {
                red: 100,
                green: 111,
                blue: 105,
                white: 0,
                brightness: 100
            }
        );
        assert_eq!(
            honoured(Rgb::WHITE),
            ZoneUpdate::Rgbw {
                red: 0,
                green: 0,
                blue: 0,
                white: 255,
                brightness: 100
            }
        );
        assert_eq!(
            honoured(Rgb::BLACK),
            ZoneUpdate::Rgbw {
                red: 0,
                green: 0,
                blue: 0,
                white: 0,
                brightness: 100
            }
        );

        // Cards that ignore the white LED are driven like RGB
        assert_eq!(
            zone_update(ZoneType::Rgbw, Rgb::WHITE, 100, WhiteChannel::Ignored),
            ZoneUpdate::Rgbw {
                red: 255,
                green: 255,
                blue: 255,
                white: 0,
                brightness: 100
            }
        );
    }

    #[test]
    fn brightness_only_zones_and_unknown_zones() {
        for (zone_type, make) in [
            (
                ZoneType::SingleColor,
                ZoneUpdate::SingleColorBrightness as fn(u8) -> ZoneUpdate,
            ),
            (ZoneType::ColorFixed, ZoneUpdate::FixedColorBrightness),
        ] {
            assert_eq!(
                zone_update(zone_type, Rgb::new(0, 0, 1), 100, WhiteChannel::Honoured),
                make(100)
            );
            assert_eq!(
                zone_update(zone_type, Rgb::BLACK, 100, WhiteChannel::Honoured),
                make(0)
            );
        }

        assert_eq!(
            zone_update(ZoneType::Invalid, Rgb::WHITE, 100, WhiteChannel::Honoured),
            ZoneUpdate::ManualOnly
        );
    }

    #[test]
    fn detects_by_pci_ids_and_applies_zones() {
        let recorder = Recorder::default();
        let other = PciIds {
            subsystem_device: 0x0001,
            ..rtx_4090_fe()
        };
        let list = adapters(&[other, rtx_4090_fe(), rtx_4090_fe()], &recorder);

        let mut messages = Vec::new();
        let mut found = build_devices("nvidia_illumination", list, &mut messages);
        assert!(messages.is_empty());
        assert_eq!(found[1].info.id, "nvapi:10de:2684:10de:165b#2");

        assert_eq!(found.len(), 2, "the unlisted subsystem id is ignored");
        let mut gpu = found.remove(0);
        assert_eq!(gpu.info.id, "nvapi:10de:2684:10de:165b");
        assert_eq!(gpu.info.zones[0].name, "0 - RGBW");
        assert_eq!(gpu.info.zones[1].name, "1 - SINGLE COLOR");
        assert_eq!(gpu.info.name, "NVIDIA GeForce RTX 4090 FE");
        assert_eq!(gpu.info.led_count(), 2);

        assert!(gpu.set_colors(&[Rgb::WHITE]).is_err());
        gpu.set_colors(&[Rgb::new(10, 20, 30), Rgb::BLACK]).unwrap();

        let updates = recorder.updates.lock().unwrap();
        assert_eq!(
            *updates,
            [
                (
                    0,
                    ZoneUpdate::Rgbw {
                        red: 10,
                        green: 20,
                        blue: 30,
                        white: 0,
                        brightness: 100
                    }
                ),
                (1, ZoneUpdate::SingleColorBrightness(0)),
            ]
        );
    }

    #[test]
    fn modes_off_and_direct() {
        let recorder = Recorder::default();
        let mut found = build_devices(
            "nvidia_illumination",
            adapters(&[rtx_4090_fe()], &recorder),
            &mut Vec::new(),
        );
        let mut gpu = found.remove(0);
        let modes = gpu.modes();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 2);
        assert_eq!((modes[0].name.as_str(), modes[0].value), ("Off", 0));
        assert_eq!(modes[0].flags.bits(), 0);
        assert_eq!((modes[1].name.as_str(), modes[1].value), ("Direct", 1));
        assert_eq!(modes[1].flags.bits(), (1 << 4) | (1 << 5));
        assert_eq!(
            (
                modes[1].brightness_min,
                modes[1].brightness_max,
                modes[1].defaults.brightness
            ),
            (0, 100, 100)
        );
        assert!(gpu.zone_modes(0).is_empty());
        assert!(gpu
            .set_mode(2, &modes[0].defaults, &[Rgb::WHITE; 2])
            .is_err());

        // Direct with a brightness of 36: RGBW zone and single colour zone
        let mut settings = modes[1].defaults.clone();
        settings.brightness = 36;
        gpu.set_mode(1, &settings, &[Rgb::new(10, 20, 30), Rgb::WHITE])
            .unwrap();
        // Off ignores the colours: black at brightness 0 everywhere
        gpu.set_mode(0, &modes[0].defaults, &[Rgb::WHITE; 2])
            .unwrap();

        let updates = recorder.updates.lock().unwrap();
        assert_eq!(
            *updates,
            [
                (
                    0,
                    ZoneUpdate::Rgbw {
                        red: 10,
                        green: 20,
                        blue: 30,
                        white: 0,
                        brightness: 36
                    }
                ),
                (1, ZoneUpdate::SingleColorBrightness(36)),
                (
                    0,
                    ZoneUpdate::Rgbw {
                        red: 0,
                        green: 0,
                        blue: 0,
                        white: 0,
                        brightness: 0
                    }
                ),
                (1, ZoneUpdate::SingleColorBrightness(0)),
            ]
        );
    }

    /// The colour path keeps no state: after Off (black at brightness 0) or a
    /// dimmed Direct, `set_colors` writes every zone again at full
    /// brightness, exactly as on a fresh card.
    #[test]
    fn set_colors_after_mode_restores_the_zones() {
        let colors = [Rgb::new(10, 20, 30), Rgb::WHITE];
        let new_gpu = |recorder: &Recorder| {
            build_devices(
                "nvidia_illumination",
                adapters(&[rtx_4090_fe()], recorder),
                &mut Vec::new(),
            )
            .remove(0)
        };

        let fresh = Recorder::default();
        new_gpu(&fresh).set_colors(&colors).unwrap();
        let expected = fresh.updates.lock().unwrap().clone();
        assert_eq!(expected.len(), 2);

        let recorder = Recorder::default();
        let mut gpu = new_gpu(&recorder);
        let modes = gpu.modes();

        for (index, mode) in modes.iter().enumerate() {
            let mut settings = mode.defaults.clone();
            settings.brightness = 0;
            gpu.set_mode(index, &settings, &colors).unwrap();
            let before = recorder.updates.lock().unwrap().len();
            gpu.set_colors(&colors).unwrap();

            let updates = recorder.updates.lock().unwrap();
            assert_eq!(updates[before..], expected[..], "after {}", mode.name);
        }
    }

    #[test]
    fn detect_without_nvapi_finds_nothing_and_does_not_panic() {
        use crate::dmi::DmiInfo;

        let mut ctx = DetectContext::with_parts(Vec::new(), Vec::new(), DmiInfo::default(), true);

        for driver in drivers() {
            assert!(driver.detect(&mut ctx).is_empty());
        }
    }

    #[test]
    fn imports_only_unambiguous_names() {
        let profile = r#"{"controllers": [
            {"name": "NVIDIA GeForce RTX 5090 FE", "vendor": "NVIDIA", "colors": [255, 65280]},
            {"name": "NVIDIA GeForce RTX 4090 FE", "vendor": "NVIDIA", "colors": [255]},
            {"name": "Palit GeForce RTX 3060 LHR", "vendor": "NVIDIA", "colors": [255]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        // The 4090 FE (two subsystem ids) and the 3060 (two rows) are
        // ambiguous without a PCI location
        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "nvapi:10de:2b85:10de:2057");
        assert_eq!(devices[0].colors.len(), 2);
        assert_eq!(result.skipped.len(), 2);
    }
}
