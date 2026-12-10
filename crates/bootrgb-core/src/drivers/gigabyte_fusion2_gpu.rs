// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte / AORUS graphics cards with the RGB Fusion 2 controller (NVIDIA
//! GeForce RTX 20 to 50 series and AMD Radeon RX 6000 to 9000 series) over
//! the GPU's I2C adapters; port of OpenRGB's `GigabyteRGBFusion2GPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, 103 cards, addresses
//! 0x08, 0x32, 0x50, 0x51, 0x55, 0x62-0x66 and 0x70-0x73): for every
//! adapter whose PCI vendor, device, subsystem vendor and subsystem device
//! equal a table entry exactly:
//!
//! 1. AMD cards only (vendor 0x1002): the adapter must be one of the GPU's
//!    OEM buses (name starting with `AMD ADL`, `AMDGPU DM i2c OEM bus` or
//!    `AMDGPU i2c bit bus OEM 0x97`), as `is_amd_gpu_i2c_bus` in OpenRGB.
//! 2. The identification query is written, a raw I2C write of
//!    `AB 00 00 00 00 00 00 00`, and 4 bytes are read back. A controller
//!    answers `AB <version bytes>` (seen: `AB 11 52 03`, `AB 10 01 02`, ...).
//!    The device is rejected if the read fails, the first byte is not 0xAB,
//!    or the answer is `AB AB AB AB` (an echoing DDC/EDID style bus).
//!    OpenRGB ignores the result of the write itself and so does this port.
//!
//! **The query write is a detection write that cannot be avoided** (the
//! controller only answers after it); it is also done in a dry run, because
//! it only requests data and changes no lighting state. To keep it away from
//! anything else, the address is claimed first and the write only happens on
//! an adapter of a card that is listed by its exact PCI ids. The write is
//! refused by the core when a kernel driver is bound to the address.
//!
//! Colour update, as OpenRGB's Direct mode (the controller's Static mode,
//! mode byte 0x01, brightness 0x63, speed 0) for the five zones in order.
//! Per zone two raw 8-byte writes:
//!
//! - `88 mode speed brightness 00 <zone+1> 00 00`
//! - the colours: zones 1 and 2 `B0 mode <colour 1> <colour 2>`, zone 3
//!   `B1 mode <colour 3> 00 00 00`, zones 4 and 5
//!   `40 <colour> <zone+1> 00 00 00`.
//!
//! The first two zones share one packet. OpenRGB keeps the colours of the
//! four first zones from the previous writes and so sends stale or
//! uninitialised values for zone 2 with the first packet before correcting
//! it; here all five colours are known up front, so every packet carries the
//! final colours.
//!
//! Lighting modes (`RGBController_RGBFusion2GPU`): the nine modes of OpenRGB
//! in its order ("Direct", "Pulse", "Flash", "Double Flash", "Color Cycle",
//! "Gradient", "Wave", "Color Shift", "Tricolor"; "Direct" is the Static
//! mode), the same for every card, without zone-specific modes.
//! [`Device::set_mode`] sends what `DeviceUpdateMode` (`DeviceUpdateLEDs`)
//! sends, `SetZone` for the five zones in order: the mode packet and the
//! colour packet(s) of `SetMode` (Direct, Pulse, Flash, Double Flash,
//! Gradient, Wave; Pulse always at full brightness and Gradient with the
//! flag 0x08), only the mode packet (Color Cycle), or the mode packet and
//! four colour banks `0xB0 + 4 * zone` (Color Shift with the colour count as
//! flag, Tricolor with the flag 0x08; colours beyond the mode's are black,
//! OpenRGB sends uninitialised memory there). "Direct" is the Static path of
//! [`Device::set_colors`], with the brightness the mode offers (0x63 by
//! default). "Pulse" has no brightness flag in OpenRGB (its brightness stays
//! at the maximum) and keeps that. All modes carry OpenRGB's
//! `MODE_FLAG_MANUAL_SAVE`, which is not ported.
//!
//! Never sent: the "save" packet `AA 00 ...` that OpenRGB's "save to device"
//! uses.

use std::collections::HashMap;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::ATI_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

const ZONES: usize = 5;
const PACKET_LEN: usize = 8;
const ANSWER_LEN: usize = 4;

const REG_COLOR: u8 = 0x40;
const REG_MODE: u8 = 0x88;
const REG_COLOR_LEFT_MID: u8 = 0xB0;
const REG_COLOR_RIGHT: u8 = 0xB1;

/// The query (and the first byte of every answer).
const QUERY: u8 = 0xAB;

/// OpenRGB's Direct mode is the controller's Static mode.
const MODE_STATIC: u8 = 0x01;
const MODE_BREATHING: u8 = 0x02;
const MODE_COLOR_CYCLE: u8 = 0x03;
const MODE_FLASHING: u8 = 0x04;
const MODE_GRADIENT: u8 = 0x05;
const MODE_COLOR_SHIFT: u8 = 0x06;
const MODE_WAVE: u8 = 0x07;
const MODE_DUAL_FLASHING: u8 = 0x08;
const MODE_TRICOLOR: u8 = 0x0B;

const BRIGHTNESS_MAX: u8 = 0x63;
const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x05;
/// Colours the controller takes in a colour bank set (four packets of two).
const BANK_COLORS: usize = 8;
/// The Direct mode has no speed; OpenRGB leaves the mode's speed at 0.
const SPEED_NONE: u8 = 0;
const MYSTERY_FLAG: u8 = 0x00;

/// OpenRGB `RECOGNIZED_I2C_BUS_NAMES`: the buses of an AMD GPU that carry
/// the RGB controller (Windows ADL and Linux since kernel 6.15).
const AMD_BUS_NAMES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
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
    model("Gigabyte AORUS GeForce RTX 2060 SUPER", 0x10DE, 0x1F06, 0x1458, 0x3FF7, 0x50),
    model("Gigabyte AORUS GeForce RTX 2060 SUPER", 0x10DE, 0x1F06, 0x1458, 0x3FF8, 0x50),
    model("Gigabyte AORUS GeForce RTX 2070", 0x10DE, 0x1F07, 0x1458, 0x37B7, 0x50),
    model("Gigabyte AORUS GeForce RTX 2070 XTREME", 0x10DE, 0x1F07, 0x1458, 0x37B4, 0x50),
    model("Gigabyte AORUS GeForce RTX 2070 XTREME", 0x10DE, 0x1F07, 0x1458, 0x37B5, 0x50),
    model("Gigabyte AORUS GeForce RTX 2070 SUPER", 0x10DE, 0x1E84, 0x1458, 0x3FF5, 0x50),
    model("Gigabyte AORUS GeForce RTX 2070 SUPER", 0x10DE, 0x1E84, 0x1458, 0x3FF6, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080", 0x10DE, 0x1E87, 0x1458, 0x37B2, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080", 0x10DE, 0x1E87, 0x1458, 0x37B3, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 XTREME", 0x10DE, 0x1E87, 0x1458, 0x37A2, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 XTREME", 0x10DE, 0x1E87, 0x1458, 0x37B1, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 SUPER", 0x10DE, 0x1E81, 0x1458, 0x3FF3, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 SUPER", 0x10DE, 0x1E81, 0x1458, 0x3FF4, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 SUPER Waterforce WB", 0x10DE, 0x1E81, 0x1458, 0x4002, 0x51),
    model("Gigabyte AORUS GeForce RTX 2080 SUPER Waterforce WB", 0x10DE, 0x1E81, 0x1458, 0x4003, 0x51),
    model("Gigabyte AORUS GeForce RTX 2080 SUPER Waterforce", 0x10DE, 0x1E81, 0x1458, 0x4004, 0x08),
    model("Gigabyte AORUS GeForce RTX 2080 SUPER Waterforce", 0x10DE, 0x1E81, 0x1458, 0x4005, 0x08),
    model("Gigabyte AORUS GeForce RTX 2080 Ti 11G", 0x10DE, 0x1E07, 0x1458, 0x37BF, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 Ti XTREME", 0x10DE, 0x1E07, 0x1458, 0x37BC, 0x50),
    model("Gigabyte AORUS GeForce RTX 2080 Ti XTREME", 0x10DE, 0x1E07, 0x1458, 0x37BD, 0x50),
    model("Gigabyte AORUS GeForce RTX 3060 ELITE", 0x10DE, 0x2487, 0x1458, 0x407B, 0x70),
    model("Gigabyte AORUS GeForce RTX 3060 ELITE Rev A1", 0x10DE, 0x2503, 0x1458, 0x407B, 0x70),
    model("Gigabyte AORUS GeForce RTX 3060 ELITE LHR", 0x10DE, 0x2504, 0x1458, 0x407B, 0x70),
    model("Gigabyte AORUS GeForce RTX 3060 Ti ELITE LHR", 0x10DE, 0x2489, 0x1458, 0x4076, 0x70),
    model("Gigabyte GeForce RTX 3060 Ti GAMING OC", 0x10DE, 0x24C9, 0x1458, 0x40CD, 0x62),
    model("Gigabyte GeForce RTX 3060 Ti GAMING OC", 0x10DE, 0x2486, 0x1458, 0x405A, 0x62),
    model("Gigabyte GeForce RTX 3060 Ti GAMING OC LHR Rev 2", 0x10DE, 0x2489, 0x1458, 0x405A, 0x32),
    model("Gigabyte GeForce RTX 3060 Ti GAMING OC LHR", 0x10DE, 0x2489, 0x1458, 0x405A, 0x62),
    model("Gigabyte GeForce RTX 3060 Ti GAMING OC PRO", 0x10DE, 0x2486, 0x1458, 0x405E, 0x62),
    model("Gigabyte GeForce RTX 3060 Ti Gaming OC PRO LHR", 0x10DE, 0x2489, 0x1458, 0x405E, 0x62),
    model("Gigabyte GeForce RTX 3070 MASTER", 0x10DE, 0x2484, 0x1458, 0x4069, 0x66),
    model("Gigabyte GeForce RTX 3070 MASTER LHR", 0x10DE, 0x2488, 0x1458, 0x4069, 0x66),
    model("Gigabyte AORUS GeForce RTX 3070 Ti MASTER", 0x10DE, 0x2482, 0x1458, 0x408E, 0x70),
    model("Gigabyte AORUS GeForce RTX 3080 XTREME WATERFORCE WB", 0x10DE, 0x2206, 0x1458, 0x4038, 0x64),
    model("Gigabyte AORUS GeForce RTX 3080 XTREME WATERFORCE WB", 0x10DE, 0x2216, 0x1458, 0x4038, 0x64),
    model("Gigabyte AORUS GeForce RTX 3080 XTREME WATERFORCE V2", 0x10DE, 0x2216, 0x1458, 0x4037, 0x65),
    model("Gigabyte AORUS GeForce RTX 3080 12G XTREME WATERFORCE WB", 0x10DE, 0x220A, 0x1458, 0x40A3, 0x64),
    model("Gigabyte GeForce RTX 3080 Ti Vision OC", 0x10DE, 0x2208, 0x1458, 0x4087, 0x63),
    model("Gigabyte AORUS GeForce RTX 3080 Ti XTREME WATERFORCE", 0x10DE, 0x2208, 0x1458, 0x4083, 0x65),
    model("Gigabyte AORUS GeForce RTX 3080 Ti XTREME WATERFORCE", 0x10DE, 0x2208, 0x1458, 0x4082, 0x64),
    model("Gigabyte GeForce RTX 3090 VISION OC", 0x10DE, 0x2204, 0x1458, 0x4044, 0x63),
    model("Gigabyte AORUS GeForce RTX 3090 XTREME WATERFORCE", 0x10DE, 0x2204, 0x1458, 0x4039, 0x65),
    model("Gigabyte AORUS GeForce RTX 3090 XTREME WATERFORCE WB", 0x10DE, 0x2204, 0x1458, 0x403A, 0x64),
    model("Gigabyte GeForce RTX 4070 GAMING OC", 0x10DE, 0x2786, 0x1458, 0x40C6, 0x71),
    model("Gigabyte GeForce RTX 4070 GAMING OC", 0x10DE, 0x2786, 0x1458, 0x412B, 0x71),
    model("Gigabyte GeForce RTX 4070 GAMING OC", 0x10DE, 0x2709, 0x1458, 0x412B, 0x71),
    model("Gigabyte Geforce RTX 4070 Aero OC", 0x10DE, 0x2786, 0x1458, 0x40E6, 0x71),
    model("Gigabyte GeForce RTX 4070 SUPER GAMING OC", 0x10DE, 0x2783, 0x1458, 0x4138, 0x71),
    model("Gigabyte GeForce RTX 4070 SUPER Aero OC", 0x10DE, 0x2783, 0x1458, 0x4139, 0x71),
    model("Gigabyte GeForce RTX 4070 SUPER Eagle OC", 0x10DE, 0x2783, 0x1458, 0x413A, 0x71),
    model("Gigabyte GeForce RTX 4070 SUPER Eagle OC ICE", 0x10DE, 0x2783, 0x1458, 0x4148, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti GAMING", 0x10DE, 0x2782, 0x1458, 0x40DF, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti GAMING OC", 0x10DE, 0x2782, 0x1458, 0x40C6, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti GAMING OC", 0x10DE, 0x2782, 0x1458, 0x4100, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti Eagle", 0x10DE, 0x2782, 0x1458, 0x40D2, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti Eagle OC", 0x10DE, 0x2782, 0x1458, 0x40CA, 0x71),
    model("Gigabyte GeForce RTX 4070 Eagle OC", 0x10DE, 0x2786, 0x1458, 0x40ED, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti Eagle OC Rev 2", 0x10DE, 0x2782, 0x1458, 0x40EC, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti Master", 0x10DE, 0x2782, 0x1458, 0x40BB, 0x71),
    model("Gigabyte AORUS GeForce RTX 4070 Ti ELITE", 0x10DE, 0x2782, 0x1458, 0x40C9, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti SUPER GAMING OC", 0x10DE, 0x2705, 0x1458, 0x413C, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti SUPER AORUS MASTER", 0x10DE, 0x2705, 0x1458, 0x4136, 0x71),
    model("Gigabyte GeForce RTX 4070 Ti SUPER Eagle OC ICE", 0x10DE, 0x2705, 0x1458, 0x414E, 0x71),
    model("Gigabyte GeForce RTX 4080 AERO OC", 0x10DE, 0x2704, 0x1458, 0x40C5, 0x71),
    model("Gigabyte GeForce RTX 4080 Eagle OC", 0x10DE, 0x2704, 0x1458, 0x40BE, 0x71),
    model("Gigabyte GeForce RTX 4080 SUPER GAMING OC", 0x10DE, 0x2702, 0x1458, 0x4140, 0x72),
    model("Gigabyte GeForce RTX 4080 SUPER AERO OC", 0x10DE, 0x2702, 0x1458, 0x4141, 0x72),
    model("Gigabyte GeForce RTX 4080 GAMING OC", 0x10DE, 0x2704, 0x1458, 0x40BC, 0x71),
    model("Gigabyte AORUS GeForce RTX 4080 MASTER", 0x10DE, 0x2704, 0x1458, 0x40BD, 0x71),
    model("Gigabyte GeForce RTX 4090 AERO OC", 0x10DE, 0x2684, 0x1458, 0x40E4, 0x71),
    model("Gigabyte GeForce RTX 4090 GAMING OC", 0x10DE, 0x2684, 0x1458, 0x40BF, 0x71),
    model("Gigabyte AORUS GeForce RTX 4090 MASTER", 0x10DE, 0x2684, 0x1458, 0x40C0, 0x71),
    model("Gigabyte AORUS GeForce RTX 5090 D MASTER", 0x10DE, 0x2B87, 0x1458, 0x4188, 0x71),
    model("Gigabyte GeForce RTX 5080 GAMING OC", 0x10DE, 0x2C02, 0x1458, 0x4176, 0x71),
    model("Gigabyte AORUS GeForce RTX 5080 MASTER", 0x10DE, 0x2C02, 0x1458, 0x4178, 0x71),
    model("Gigabyte AORUS GeForce RTX 5080 MASTER ICE", 0x10DE, 0x2C02, 0x1458, 0x418C, 0x71),
    model("Gigabyte GeForce RTX 5090 GAMING OC", 0x10DE, 0x2B87, 0x1458, 0x416F, 0x71),
    model("Gigabyte AORUS GeForce RTX 5090 MASTER", 0x10DE, 0x2B85, 0x1458, 0x416E, 0x71),
    model("Gigabyte AORUS GeForce RTX 5090 MASTER ICE", 0x10DE, 0x2B85, 0x1458, 0x4199, 0x71),
    model("Gigabyte Radeon RX 7600 GAMING OC 8G", 0x1002, 0x7480, 0x1458, 0x240B, 0x55),
    model("Gigabyte Radeon RX 7600 GAMING OC 8G", 0x1002, 0x7480, 0x1458, 0x242B, 0x55),
    model("Gigabyte Radeon RX 7600 XT GAMING OC 16G", 0x1002, 0x7480, 0x1458, 0x2418, 0x55),
    model("Gigabyte Radeon RX 6700 XT EAGLE 12G", 0x1002, 0x73DF, 0x1458, 0x2331, 0x63),
    model("Gigabyte Radeon RX 6700 XT GAMING OC 12G", 0x1002, 0x73DF, 0x1458, 0x232D, 0x62),
    model("Gigabyte Radeon RX 6800 XT GAMING OC", 0x1002, 0x73BF, 0x1458, 0x2328, 0x62),
    model("Gigabyte Radeon RX 6900 XT GAMING OC", 0x1002, 0x73BF, 0x1458, 0x232C, 0x62),
    model("Gigabyte Radeon RX 7700 XT GAMING OC", 0x1002, 0x747E, 0x1458, 0x2414, 0x62),
    model("Gigabyte Radeon RX 7800 XT GAMING OC", 0x1002, 0x747E, 0x1458, 0x2413, 0x62),
    model("Gigabyte Radeon RX 7900 GRE GAMING OC", 0x1002, 0x744C, 0x1458, 0x2410, 0x62),
    model("Gigabyte Radeon RX 7900 XT GAMING OC", 0x1002, 0x744C, 0x1458, 0x240C, 0x62),
    model("Gigabyte Radeon RX 7900 XTX GAMING OC", 0x1002, 0x744C, 0x1458, 0x240E, 0x62),
    model("Gigabyte AORUS Radeon RX 7900 XTX ELITE 24G", 0x1002, 0x744C, 0x1458, 0x240D, 0x71),
    model("Gigabyte AORUS RX 6750 XT ELITE 12G", 0x1002, 0x73DF, 0x1458, 0x2407, 0x70),
    model("Gigabyte Radeon RX 6750 XT GAMING OC 12G", 0x1002, 0x73DF, 0x1458, 0x2408, 0x62),
    model("Gigabyte AORUS RX 6900 XT MASTER rev 2.0", 0x1002, 0x73AF, 0x1458, 0x2332, 0x70),
    model("Gigabyte AORUS RX 6900 XT EXTREME WATERFORCE WB", 0x1002, 0x73AF, 0x1458, 0x2333, 0x70),
    model("Gigabyte Radeon RX 9060 XT GAMING OC 8G", 0x1002, 0x7590, 0x1458, 0x2430, 0x73),
    model("Gigabyte Radeon RX 9060 XT GAMING OC ICE 16G", 0x1002, 0x7590, 0x1458, 0x2438, 0x73),
    model("Gigabyte Radeon RX 9070 GRE GAMING OC 12G", 0x1002, 0x7550, 0x1458, 0x242E, 0x73),
    model("Gigabyte AORUS Radeon RX 9070 XT Elite", 0x1002, 0x7550, 0x1458, 0x2426, 0x73),
    model("Gigabyte Radeon RX 9070 XT GAMING OC", 0x1002, 0x7550, 0x1458, 0x2424, 0x73),
    model("Gigabyte Radeon RX 9070 XT GAMING OC ICE", 0x1002, 0x7550, 0x1458, 0x2437, 0x73),
    model("Gigabyte Radeon RX 9070 GAMING OC", 0x1002, 0x7550, 0x1458, 0x2425, 0x73),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteFusion2Gpu)]
}

/// The raw I2C accesses the driver needs, so detection and writes can be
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

/// OpenRGB `is_amd_gpu_i2c_bus`: the adapter name starts with a known name.
fn is_amd_gpu_i2c_bus(name: &str) -> bool {
    AMD_BUS_NAMES.iter().any(|known| name.starts_with(known))
}

/// OpenRGB `TestForGigabyteRGBFusion2GPUController`, after the AMD bus
/// check: the answer to the query.
#[derive(Debug, PartialEq, Eq)]
enum Answer {
    /// `AB` followed by the version bytes.
    Controller([u8; ANSWER_LEN]),
    /// The read failed.
    Silent,
    /// Anything else; the bytes are logged.
    Other([u8; ANSWER_LEN]),
}

fn classify(answer: [u8; ANSWER_LEN]) -> Answer {
    // A DDC/EDID style bus can echo the written command byte for every
    // read; an all-0xAB answer is a mirror, not a controller.
    let mirror = answer[1] == QUERY && answer[2] == QUERY && answer[3] == QUERY;

    if answer[0] == QUERY && !mirror {
        Answer::Controller(answer)
    } else {
        Answer::Other(answer)
    }
}

fn probe(port: &mut dyn Port) -> Answer {
    let mut query = [0u8; PACKET_LEN];
    query[0] = QUERY;

    // The result of the write is ignored, as in OpenRGB
    let _ = port.write(&query);

    let mut answer = [0u8; ANSWER_LEN];

    match port.read(&mut answer) {
        Ok(()) => classify(answer),
        Err(_) => Answer::Silent,
    }
}

/// What the mode packet of a zone carries.
#[derive(Clone, Copy)]
struct ZoneParams {
    mode: u8,
    speed: u8,
    brightness: u8,
    /// OpenRGB's `mystery_flag`.
    flag: u8,
}

impl ZoneParams {
    /// The Static mode as `set_colors` and OpenRGB's Direct mode send it.
    fn direct(brightness: u8) -> ZoneParams {
        ZoneParams {
            mode: MODE_STATIC,
            speed: SPEED_NONE,
            brightness,
            flag: MYSTERY_FLAG,
        }
    }

    /// The mode packet: `88 mode speed brightness flag zone+1 00 00`.
    fn packet(&self, zone: usize) -> [u8; PACKET_LEN] {
        [
            REG_MODE,
            self.mode,
            self.speed,
            self.brightness,
            self.flag,
            zone as u8 + 1,
            0x00,
            0x00,
        ]
    }
}

/// The two packets OpenRGB's `SetMode` sends for a zone: the mode packet and
/// the colour packet. `colors` are the colours of all five zones.
fn zone_packets(zone: usize, params: &ZoneParams, colors: &[Rgb; ZONES]) -> [[u8; PACKET_LEN]; 2] {
    let mode = params.mode;
    let color_packet = match zone {
        0 | 1 => [
            REG_COLOR_LEFT_MID,
            mode,
            colors[0].r,
            colors[0].g,
            colors[0].b,
            colors[1].r,
            colors[1].g,
            colors[1].b,
        ],
        2 => [
            REG_COLOR_RIGHT,
            mode,
            colors[2].r,
            colors[2].g,
            colors[2].b,
            0x00,
            0x00,
            0x00,
        ],
        _ => [
            REG_COLOR,
            colors[zone].r,
            colors[zone].g,
            colors[zone].b,
            zone as u8 + 1,
            0x00,
            0x00,
            0x00,
        ],
    };

    [params.packet(zone), color_packet]
}

/// The four colour banks (`0xB0 + 4 * zone` and the next three) of Color
/// Shift and Tricolor, two colours each; colours the mode lacks are black.
fn bank_packets(zone: usize, mode: u8, colors: &[Rgb]) -> [[u8; PACKET_LEN]; 4] {
    let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);
    let bank = 0xB0 + (zone as u8) * 4;

    std::array::from_fn(|index| {
        let (first, second) = (color(index * 2), color(index * 2 + 1));
        [
            bank + index as u8,
            mode,
            first.r,
            first.g,
            first.b,
            second.r,
            second.g,
            second.b,
        ]
    })
}

/// Writes the five zones in order as the Static mode. Nothing is saved.
fn write_zones(port: &mut dyn Port, colors: &[Rgb; ZONES], brightness: u8) -> io::Result<()> {
    let params = ZoneParams::direct(brightness);

    for zone in 0..ZONES {
        for packet in zone_packets(zone, &params, colors) {
            port.write(&packet)?;
        }
    }

    Ok(())
}

/// OpenRGB `DeviceUpdateMode` (`DeviceUpdateLEDs`, then `SetZone` for every
/// zone in order) for every mode but Direct. Nothing is saved.
fn write_mode(
    port: &mut dyn Port,
    mode: u8,
    settings: &ModeSettings,
    colors: &[Rgb; ZONES],
) -> io::Result<()> {
    let speed = settings.speed.min(u32::from(u8::MAX)) as u8;
    let brightness = settings.brightness.min(u32::from(u8::MAX)) as u8;
    let mode_colors: &[Rgb] = if settings.color_mode == ColorMode::ModeSpecific {
        &settings.colors
    } else {
        &[]
    };
    let params = ZoneParams {
        mode,
        speed,
        brightness,
        flag: MYSTERY_FLAG,
    };

    for zone in 0..ZONES {
        match mode {
            MODE_STATIC | MODE_FLASHING | MODE_DUAL_FLASHING | MODE_WAVE => {
                for packet in zone_packets(zone, &params, colors) {
                    port.write(&packet)?;
                }
            }
            MODE_BREATHING => {
                let params = ZoneParams {
                    brightness: BRIGHTNESS_MAX,
                    ..params
                };
                for packet in zone_packets(zone, &params, colors) {
                    port.write(&packet)?;
                }
            }
            MODE_GRADIENT => {
                let params = ZoneParams {
                    flag: 0x08,
                    ..params
                };
                for packet in zone_packets(zone, &params, colors) {
                    port.write(&packet)?;
                }
            }
            MODE_COLOR_CYCLE => port.write(&params.packet(zone))?,
            MODE_COLOR_SHIFT | MODE_TRICOLOR => {
                let flag = if mode == MODE_COLOR_SHIFT {
                    mode_colors.len().min(BANK_COLORS) as u8
                } else {
                    0x08
                };
                port.write(&ZoneParams { flag, ..params }.packet(zone))?;
                for packet in bank_packets(zone, mode, mode_colors) {
                    port.write(&packet)?;
                }
            }
            _ => {}
        }
    }

    Ok(())
}

/// The modes of `RGBController_RGBFusion2GPU`, the same for every card.
fn fusion2_modes() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(0, u32::from(BRIGHTNESS_MAX), u32::from(BRIGHTNESS_MAX))
    };

    // Pulse has the brightness range and value of OpenRGB but not its flag
    let mut pulse = speed(ModeInfo::new("Pulse", u32::from(MODE_BREATHING)).with_per_led_colors());
    pulse.brightness_max = u32::from(BRIGHTNESS_MAX);
    pulse.defaults.brightness = u32::from(BRIGHTNESS_MAX);

    vec![
        brightness(ModeInfo::new("Direct", u32::from(MODE_STATIC)).with_per_led_colors()),
        pulse,
        brightness(speed(
            ModeInfo::new("Flash", u32::from(MODE_FLASHING)).with_per_led_colors(),
        )),
        brightness(speed(
            ModeInfo::new("Double Flash", u32::from(MODE_DUAL_FLASHING)).with_per_led_colors(),
        )),
        brightness(speed(ModeInfo::new(
            "Color Cycle",
            u32::from(MODE_COLOR_CYCLE),
        ))),
        brightness(speed(
            ModeInfo::new("Gradient", u32::from(MODE_GRADIENT)).with_per_led_colors(),
        )),
        brightness(speed(ModeInfo::new("Wave", u32::from(MODE_WAVE)))),
        brightness(speed(
            ModeInfo::new("Color Shift", u32::from(MODE_COLOR_SHIFT)).with_mode_colors(
                1,
                BANK_COLORS,
                &[Rgb::BLACK; BANK_COLORS],
            ),
        )),
        brightness(speed(
            ModeInfo::new("Tricolor", u32::from(MODE_TRICOLOR)).with_mode_colors(
                1,
                3,
                &[Rgb::BLACK; 3],
            ),
        )),
    ]
}

struct GigabyteFusion2Gpu;

impl GigabyteFusion2Gpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<Fusion2Gpu> {
        if adapter.info.pci_vendor == ATI_VEN && !is_amd_gpu_i2c_bus(&adapter.info.name) {
            return None;
        }

        // The query is a write: claim the address first
        if !ctx.claim(format!(
            "i2c-{}:0x{:02x}",
            adapter.info.number, model.address
        )) {
            return None;
        }

        let answer = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: model.address,
            };
            probe(&mut port)
        };

        let answer = match answer {
            Answer::Controller(answer) => answer,
            Answer::Silent => return None,
            Answer::Other(bytes) => {
                ctx.log(format!(
                    "{}: address 0x{:02x} on {} is invalid, expected 0xAB [0x*] but received \
                     {:02X} {:02X} {:02X} {:02X}",
                    model.name,
                    model.address,
                    adapter.info.name,
                    bytes[0],
                    bytes[1],
                    bytes[2],
                    bytes[3]
                ));
                return None;
            }
        };

        let info = DeviceInfo {
            id: model.device_id(model.address),
            name: model.name.to_string(),
            vendor: "Gigabyte".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{:02x}, answer {:02X} {:02X} {:02X} {:02X}",
                adapter.info.dev_path.display(),
                adapter.info.name,
                model.address,
                answer[0],
                answer[1],
                answer[2],
                answer[3]
            ),
            driver: self.name().to_string(),
            zones: (1..=ZONES)
                .map(|number| ZoneInfo::fixed(format!("GPU zone {number}"), 1))
                .collect(),
        };

        Some(Fusion2Gpu {
            info,
            bus: adapter.bus.clone(),
            address: model.address,
        })
    }
}

impl Driver for GigabyteFusion2Gpu {
    fn name(&self) -> &'static str {
        "gigabyte_fusion2_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<Fusion2Gpu> = Vec::new();
        let mut per_id: HashMap<String, usize> = HashMap::new();

        // OpenRGB walks the detectors, then the buses
        for model in MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut gpu) = self.detect_on(ctx, adapter, model) {
                    // Two identical cards share their PCI ids
                    let count = per_id.entry(gpu.info.id.clone()).or_insert(0);
                    *count += 1;

                    if *count > 1 {
                        gpu.info.id = format!("{}#{}", gpu.info.id, count);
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

/// Maps an OpenRGB Gigabyte GPU controller to the card's id. Several table
/// entries share a name and differ in their PCI ids; those are told apart
/// through the PCI ids of the adapter the location names.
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
struct Fusion2Gpu {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
}

impl Device for Fusion2Gpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Ok(colors) = <[Rgb; ZONES]>::try_from(colors) else {
            return Err(Error::protocol(format!(
                "{} takes {ZONES} colours, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        write_zones(&mut port, &colors, BRIGHTNESS_MAX)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        fusion2_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = fusion2_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        let Ok(colors) = <[Rgb; ZONES]>::try_from(colors) else {
            return Err(Error::protocol(format!(
                "{} takes {ZONES} colours, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        let result = if mode.name == "Direct" {
            // The colour path of `set_colors`, with the mode's brightness
            let brightness = settings.brightness.min(u32::from(BRIGHTNESS_MAX)) as u8;
            write_zones(&mut port, &colors, brightness)
        } else {
            write_mode(&mut port, mode.value as u8, settings, &colors)
        };

        result.map_err(|err| {
            Error::io(
                format!("setting mode {} on {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb;
    use std::collections::HashSet;

    /// A scripted bus that records what is written and answers reads.
    #[derive(Default)]
    struct Fake {
        writes: Vec<Vec<u8>>,
        answer: Option<[u8; ANSWER_LEN]>,
        fail_write_at: Option<usize>,
    }

    impl Port for Fake {
        fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
            if self.fail_write_at == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push(bytes.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            match self.answer {
                Some(answer) => {
                    buffer.copy_from_slice(&answer);
                    Ok(())
                }
                None => Err(io::Error::other("no ack")),
            }
        }
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 103);
        assert_eq!(MODELS.iter().filter(|m| m.vendor == 0x10DE).count(), 79);
        assert_eq!(MODELS.iter().filter(|m| m.vendor == ATI_VEN).count(), 24);
        assert!(MODELS.iter().all(|model| model.subsystem_vendor == 0x1458));

        let first = &MODELS[0];
        assert_eq!(first.name, "Gigabyte AORUS GeForce RTX 2060 SUPER");
        assert_eq!(
            (first.device, first.subsystem_device, first.address),
            (0x1F06, 0x3FF7, 0x50)
        );

        let last = &MODELS[102];
        assert_eq!(last.name, "Gigabyte Radeon RX 9070 GAMING OC");
        assert_eq!(last.vendor, ATI_VEN);
        assert_eq!(last.address, 0x73);

        // Odd addresses of single cards
        let waterforce = MODELS
            .iter()
            .find(|m| m.name == "Gigabyte AORUS GeForce RTX 2080 SUPER Waterforce")
            .unwrap();
        assert_eq!(waterforce.address, 0x08);

        // No two registrations match the same card at the same address
        let keys: HashSet<(u16, u16, u16, u16, u8)> = MODELS
            .iter()
            .map(|m| {
                (
                    m.vendor,
                    m.device,
                    m.subsystem_vendor,
                    m.subsystem_device,
                    m.address,
                )
            })
            .collect();
        assert_eq!(keys.len(), MODELS.len());

        assert_eq!(first.device_id(0x50), "i2c-pci:10de:1f06:1458:3ff7:0x50");
    }

    #[test]
    fn amd_bus_names() {
        assert!(is_amd_gpu_i2c_bus("AMD ADL"));
        assert!(is_amd_gpu_i2c_bus("AMDGPU DM i2c OEM bus"));
        assert!(is_amd_gpu_i2c_bus("AMDGPU i2c bit bus OEM 0x97"));
        assert!(!is_amd_gpu_i2c_bus("AMDGPU DM aux hw bus 3"));
        assert!(!is_amd_gpu_i2c_bus("NVIDIA i2c adapter 1 at 1:00.0"));
        assert!(!is_amd_gpu_i2c_bus("the AMD ADL"));
    }

    #[test]
    fn classifies_answers() {
        assert_eq!(
            classify([0xAB, 0x11, 0x52, 0x03]),
            Answer::Controller([0xAB, 0x11, 0x52, 0x03])
        );
        assert_eq!(
            classify([0xAB, 0x10, 0x01, 0x02]),
            Answer::Controller([0xAB, 0x10, 0x01, 0x02])
        );
        assert!(matches!(classify([0; 4]), Answer::Other(_)));
        assert!(matches!(
            classify([0xAB, 0xAB, 0xAB, 0xAB]),
            Answer::Other(_)
        ));
        assert!(matches!(
            classify([0x11, 0xAB, 0x00, 0x00]),
            Answer::Other(_)
        ));
        // Only a complete mirror is rejected
        assert!(matches!(
            classify([0xAB, 0xAB, 0xAB, 0x00]),
            Answer::Controller(_)
        ));
    }

    #[test]
    fn probe_writes_the_query_and_reads_four_bytes() {
        let mut fake = Fake {
            answer: Some([0xAB, 0x11, 0x52, 0x03]),
            ..Fake::default()
        };
        assert_eq!(
            probe(&mut fake),
            Answer::Controller([0xAB, 0x11, 0x52, 0x03])
        );
        assert_eq!(fake.writes, vec![vec![0xAB, 0, 0, 0, 0, 0, 0, 0]]);

        // A failed write does not decide anything (OpenRGB ignores it)
        let mut fake = Fake {
            answer: Some([0xAB, 0x10, 0x01, 0x02]),
            fail_write_at: Some(0),
            ..Fake::default()
        };
        assert!(matches!(probe(&mut fake), Answer::Controller(_)));

        let mut fake = Fake::default();
        assert_eq!(probe(&mut fake), Answer::Silent);
    }

    #[test]
    fn builds_the_zone_packets_like_openrgb() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
            Rgb::new(13, 14, 15),
        ];

        let direct = ZoneParams::direct(BRIGHTNESS_MAX);

        assert_eq!(
            zone_packets(0, &direct, &colors),
            [[0x88, 1, 0, 0x63, 0, 1, 0, 0], [0xB0, 1, 1, 2, 3, 4, 5, 6]]
        );
        assert_eq!(
            zone_packets(1, &direct, &colors),
            [[0x88, 1, 0, 0x63, 0, 2, 0, 0], [0xB0, 1, 1, 2, 3, 4, 5, 6]]
        );
        assert_eq!(
            zone_packets(2, &direct, &colors),
            [[0x88, 1, 0, 0x63, 0, 3, 0, 0], [0xB1, 1, 7, 8, 9, 0, 0, 0]]
        );
        assert_eq!(
            zone_packets(3, &direct, &colors),
            [
                [0x88, 1, 0, 0x63, 0, 4, 0, 0],
                [0x40, 10, 11, 12, 4, 0, 0, 0]
            ]
        );
        assert_eq!(
            zone_packets(4, &direct, &colors),
            [
                [0x88, 1, 0, 0x63, 0, 5, 0, 0],
                [0x40, 13, 14, 15, 5, 0, 0, 0]
            ]
        );
    }

    #[test]
    fn writes_all_zones_in_order_and_never_saves() {
        let mut fake = Fake::default();
        write_zones(&mut fake, &[Rgb::WHITE; ZONES], BRIGHTNESS_MAX).unwrap();

        assert_eq!(fake.writes.len(), 10);
        assert!(fake.writes.iter().all(|packet| packet.len() == PACKET_LEN));
        assert!(fake.writes.iter().all(|packet| packet[0] != 0xAA));
        assert_eq!(fake.writes[0][0], 0x88);
        assert_eq!(fake.writes[0][5], 1);
        assert_eq!(fake.writes[8][5], 5);
        assert_eq!(fake.writes[9][0], 0x40);

        let mut fake = Fake {
            fail_write_at: Some(3),
            ..Fake::default()
        };
        assert!(write_zones(&mut fake, &[Rgb::WHITE; ZONES], BRIGHTNESS_MAX).is_err());
        assert_eq!(fake.writes.len(), 3);
    }

    fn run_mode(name: &str, choice: ModeChoice, colors: &[Rgb; ZONES]) -> Vec<Vec<u8>> {
        let modes = fusion2_modes();
        let index = find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);
        let mut fake = Fake::default();
        write_mode(&mut fake, modes[index].value as u8, &settings, colors).unwrap();
        fake.writes
    }

    fn palette() -> [Rgb; ZONES] {
        [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
            Rgb::new(13, 14, 15),
        ]
    }

    #[test]
    fn the_mode_list_is_consistent_and_matches_openrgb() {
        let modes = fusion2_modes();
        assert!(check_modes(&modes).is_empty());

        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            listed,
            [
                ("Direct", 1),
                ("Pulse", 2),
                ("Flash", 4),
                ("Double Flash", 8),
                ("Color Cycle", 3),
                ("Gradient", 5),
                ("Wave", 7),
                ("Color Shift", 6),
                ("Tricolor", 0x0B)
            ]
        );
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(modes.iter().all(|mode| mode.directions().is_empty()));

        // Pulse: speed and per-LED colours, brightness fixed at the maximum
        let pulse = &modes[1];
        assert!(pulse.has_speed() && !pulse.has_brightness());
        assert_eq!(pulse.defaults.brightness, 0x63);
        assert_eq!(
            (pulse.speed_min, pulse.speed_max, pulse.defaults.speed),
            (0, 5, 2)
        );
        let settings = pulse.settings(&ModeChoice {
            brightness: Some(5),
            ..ModeChoice::new("Pulse")
        });
        assert_eq!(settings.brightness, 0x63);

        assert_eq!(modes[4].color_modes(), [ColorMode::None]);
        assert_eq!((modes[7].colors_min, modes[7].colors_max), (1, 8));
        assert_eq!(modes[7].defaults.colors.len(), 8);
        assert_eq!((modes[8].colors_min, modes[8].colors_max), (1, 3));
        assert_eq!(modes[8].defaults.colors.len(), 3);
        assert!(modes[1].defaults.color_mode == ColorMode::PerLed);
    }

    #[test]
    fn direct_with_a_lower_brightness_changes_only_that_byte() {
        let mut fake = Fake::default();
        write_zones(&mut fake, &palette(), 0x20).unwrap();
        assert_eq!(fake.writes.len(), 10);
        assert_eq!(fake.writes[0], vec![0x88, 1, 0, 0x20, 0, 1, 0, 0]);
        assert_eq!(fake.writes[1], vec![0xB0, 1, 1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn pulse_is_forced_to_full_brightness() {
        let choice = ModeChoice {
            speed: Some(4),
            ..ModeChoice::new("Pulse")
        };
        let writes = run_mode("Pulse", choice, &palette());
        assert_eq!(writes.len(), 10);
        assert_eq!(writes[0], vec![0x88, 2, 4, 0x63, 0, 1, 0, 0]);
        assert_eq!(writes[1], vec![0xB0, 2, 1, 2, 3, 4, 5, 6]);
        assert_eq!(writes[2], vec![0x88, 2, 4, 0x63, 0, 2, 0, 0]);
        assert_eq!(writes[5], vec![0xB1, 2, 7, 8, 9, 0, 0, 0]);
        assert_eq!(writes[9], vec![0x40, 13, 14, 15, 5, 0, 0, 0]);
    }

    #[test]
    fn flash_and_gradient_use_speed_brightness_and_the_flag() {
        let choice = ModeChoice {
            speed: Some(5),
            brightness: Some(0x30),
            ..ModeChoice::new("Flash")
        };
        let writes = run_mode("Flash", choice, &palette());
        assert_eq!(writes[0], vec![0x88, 4, 5, 0x30, 0, 1, 0, 0]);
        assert_eq!(writes[1], vec![0xB0, 4, 1, 2, 3, 4, 5, 6]);

        let writes = run_mode("Gradient", ModeChoice::new("Gradient"), &palette());
        assert_eq!(writes[0], vec![0x88, 5, 2, 0x63, 0x08, 1, 0, 0]);
        assert_eq!(writes[1], vec![0xB0, 5, 1, 2, 3, 4, 5, 6]);
        assert_eq!(writes[6], vec![0x88, 5, 2, 0x63, 0x08, 4, 0, 0]);

        let writes = run_mode("Double Flash", ModeChoice::new("Double Flash"), &palette());
        assert_eq!(writes[0][1], 8);
        let writes = run_mode("Wave", ModeChoice::new("Wave"), &palette());
        assert_eq!(writes[0], vec![0x88, 7, 2, 0x63, 0, 1, 0, 0]);
        assert_eq!(writes.len(), 10);
    }

    #[test]
    fn color_cycle_sends_only_the_mode_packets() {
        let choice = ModeChoice {
            speed: Some(1),
            brightness: Some(10),
            ..ModeChoice::new("Color Cycle")
        };
        let writes = run_mode("Color Cycle", choice, &palette());
        assert_eq!(writes.len(), 5);
        for (zone, packet) in writes.iter().enumerate() {
            assert_eq!(packet, &vec![0x88, 3, 1, 10, 0, zone as u8 + 1, 0, 0]);
        }
    }

    #[test]
    fn color_shift_sends_four_banks_per_zone() {
        let choice = ModeChoice {
            colors: Some(vec![
                Rgb::new(1, 1, 1),
                Rgb::new(2, 2, 2),
                Rgb::new(3, 3, 3),
            ]),
            ..ModeChoice::new("Color Shift")
        };
        let writes = run_mode("Color Shift", choice, &palette());
        assert_eq!(writes.len(), 25);
        assert_eq!(writes[0], vec![0x88, 6, 2, 0x63, 3, 1, 0, 0]);
        assert_eq!(writes[1], vec![0xB0, 6, 1, 1, 1, 2, 2, 2]);
        assert_eq!(writes[2], vec![0xB1, 6, 3, 3, 3, 0, 0, 0]);
        assert_eq!(writes[3], vec![0xB2, 6, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[4], vec![0xB3, 6, 0, 0, 0, 0, 0, 0]);
        // Zone 2 banks start at 0xB4, zone 5 at 0xC0
        assert_eq!(writes[5][..6], [0x88, 6, 2, 0x63, 3, 2]);
        assert_eq!(writes[6][0], 0xB4);
        assert_eq!(writes[20][..6], [0x88, 6, 2, 0x63, 3, 5]);
        assert_eq!(writes[21][0], 0xC0);
        assert_eq!(writes[24][0], 0xC3);
    }

    #[test]
    fn tricolor_uses_the_flag_0x08() {
        let choice = ModeChoice {
            speed: Some(0),
            colors: Some(vec![Rgb::new(9, 8, 7)]),
            ..ModeChoice::new("Tricolor")
        };
        let writes = run_mode("Tricolor", choice, &palette());
        assert_eq!(writes.len(), 25);
        assert_eq!(writes[0], vec![0x88, 0x0B, 0, 0x63, 0x08, 1, 0, 0]);
        assert_eq!(writes[1], vec![0xB0, 0x0B, 9, 8, 7, 0, 0, 0]);
    }

    #[test]
    fn mode_writes_never_save() {
        for (index, mode) in fusion2_modes().iter().enumerate() {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            let mut fake = Fake::default();
            write_mode(&mut fake, mode.value as u8, &settings, &palette()).unwrap();
            assert!(!fake.writes.is_empty(), "mode {index}");
            assert!(fake.writes.iter().all(|packet| packet[0] != 0xAA));
        }
    }

    /// The card is not built in tests (it needs a locked `Bus`), so this
    /// runs what `set_mode` and `set_colors` run, `write_mode` and
    /// `write_zones`, on one port. The card keeps no host-side state: the
    /// colour path rewrites the Static mode packet of every zone, which ends
    /// whatever effect the zones ran.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let mut fresh = Fake::default();
        write_zones(&mut fresh, &palette(), BRIGHTNESS_MAX).unwrap();

        for mode in fusion2_modes().iter().filter(|mode| mode.name != "Direct") {
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            let mut fake = Fake::default();
            write_mode(&mut fake, mode.value as u8, &settings, &palette()).unwrap();
            let before = fake.writes.len();

            write_zones(&mut fake, &palette(), BRIGHTNESS_MAX).unwrap();
            assert_eq!(
                fake.writes[before..],
                fresh.writes[..],
                "after {}",
                mode.name
            );
        }

        // Every zone gets its own Static mode packet
        let mode_packets: Vec<&Vec<u8>> = fresh
            .writes
            .iter()
            .filter(|packet| packet[0] == REG_MODE)
            .collect();
        assert_eq!(mode_packets.len(), ZONES);
        assert!(mode_packets.iter().all(|packet| packet[1] == MODE_STATIC));
    }

    fn adapter(name: &str, device: u16, subsystem_device: u16) -> AdapterInfo {
        AdapterInfo {
            number: 3,
            name: name.to_string(),
            dev_path: "/dev/i2c-3".into(),
            pci_vendor: 0x10DE,
            pci_device: device,
            pci_subsystem_vendor: 0x1458,
            pci_subsystem_device: subsystem_device,
            port_id: 2,
        }
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Gigabyte AORUS GeForce RTX 5090 MASTER", "active_mode": 0,
             "modes": [{"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 2 at 1:00.0 (/dev/i2c-3), address 0x71",
             "colors": [65280, 255, 1, 2, 3]},
            {"name": "Gigabyte AORUS GeForce RTX 5090 MASTER", "active_mode": 0,
             "modes": [{"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 2 at 1:00.0 (/dev/i2c-3), address 0x50",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert!(devices[0].id.starts_with("i2c-pci:10de:2b85:1458:"));
        assert!(devices[0].id.ends_with(":0x71"));
        assert_eq!(devices[0].colors.len(), 5);
        assert_eq!(devices[0].colors[0], Rgb::new(0, 255, 0));
        assert_eq!(result.skipped.len(), 1);
    }

    #[test]
    fn import_tells_same_named_cards_apart_by_pci_ids() {
        let profile = r#"{"controllers": [
            {"name": "Gigabyte AORUS GeForce RTX 2060 SUPER", "active_mode": 0,
             "modes": [{"name": "Direct"}],
             "location": "I2C: NVIDIA i2c adapter 2 at 1:00.0 (/dev/i2c-3), address 0x50",
             "colors": [255]}
        ]}"#;
        let parsed = openrgb::parse_profile(profile).unwrap();
        let controller = &parsed[0];

        let twins: Vec<&Model> = MODELS
            .iter()
            .filter(|model| model.name == controller.name)
            .collect();
        assert_eq!(twins.len(), 2);
        assert!(import_with(controller, &[]).is_none());

        let adapters = [adapter(
            "NVIDIA i2c adapter 2 at 1:00.0",
            twins[1].device,
            twins[1].subsystem_device,
        )];
        let config = import_with(controller, &adapters).unwrap();
        assert_eq!(config.id, twins[1].device_id(0x50));
        assert_ne!(config.id, twins[0].device_id(0x50));
    }
}
