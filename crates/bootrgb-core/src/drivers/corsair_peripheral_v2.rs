// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair peripherals that speak the "V2" protocol over USB: K55, K57,
//! K60, K70, K95 and K100 keyboards, Dark Core, Harpoon, Ironclaw, Katar,
//! M55, M65, M75 and Scimitar mice (wired, and behind Slipstream
//! receivers) and the MM700 mousemats.
//!
//! Ported from OpenRGB 1.1 `Controllers/CorsairPeripheralV2Controller`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! controller (`CorsairPeripheralV2Controller`), its "software" and
//! "hardware" flavours, the device list and the 38 USB registrations
//! (vendor 0x1B1C, interface 1, usage page 0xFF42). The keyboard key maps
//! of OpenRGB's `KeyboardLayoutManager` are reproduced in [`layout`], so
//! the LED order of every keyboard is OpenRGB's (keys in row-major order,
//! then the overlay keys) and the zone is a plain "Keyboard" zone.
//!
//! Protocol, as OpenRGB: 64-byte reports (plus the report id 0) starting
//! with the write command (8 wired, 9 behind a Slipstream receiver, 0x80
//! on the K57) and a command byte (1 set, 2 get, 5 stop, 6/7 block write,
//! 0x0D start). Colours go out inside a transaction as a block write:
//! planar (all red, all green, all blue) on lighting endpoint 1, and for
//! "hardware" devices on endpoint 0x22 as the 2-byte header 0x12 0x00
//! followed by RGB triplets. Every colour sits at the index of its key
//! value, positions without an LED are black.
//!
//! Lighting modes, as OpenRGB lists them: the "hardware" controllers offer
//! "Direct" (per-LED colours, the `set_colors` path) and "Static" (one mode
//! colour and a brightness of 0 to 255, initially 255); the "software"
//! controllers offer "Direct" only. Neither controller has a zone mode.
//! OpenRGB's `DeviceUpdateMode()` is empty for both, so `set_mode` of
//! "Static" sends nothing, exactly like OpenRGB: the keyboard keeps showing
//! its last colours. The hardware effects of the protocol (flashing,
//! breathing, spectrum, rainbow, rain, spiral, watercolor, reactive, ripple,
//! visor) have mode values in the OpenRGB header but no code behind them,
//! so they are not offered.
//!
//! Detection only sends GET queries: the product id (0x12, retried while
//! the device wakes up, as OpenRGB does), the vendor query 0x11 and, for a
//! keyboard, the regional layout 0x41. It is the same in a dry run. A node
//! whose product id is unknown is dropped without having been written to.
//!
//! The first `set_colors` of a device then sends what OpenRGB's
//! constructor sends: the lighting endpoint probe (a start/stop
//! transaction on endpoint 0x22, falling back to endpoint 1 when the
//! device refuses it; not for the K100 and K57), the switch to software
//! render mode and the lighting control query 0x5F. Nothing is ever saved
//! to the device.
//!
//! Differences from OpenRGB, all on the safe side or forced by the
//! one-shot use of bootrgb:
//! - The writes of the constructor are deferred to the first colour
//!   write, so detection (and `bootrgb list`) never changes a device.
//! - OpenRGB hands rendering back to the firmware when the device object
//!   is destroyed. bootrgb does not: the colours would vanish at once
//!   when the boot service exits. The device stays in software render mode
//!   until it re-enumerates (replug, power cycle).
//! - OpenRGB re-sends the colours every 30 s (the K55 falls back to its
//!   rainbow after a minute without a packet). bootrgb has no background
//!   thread; a K55 that is only set at boot may revert after about a
//!   minute.
//! - OpenRGB's "Static" mode of the hardware controllers does nothing
//!   there (`DeviceUpdateMode` is empty), so only the direct path sends
//!   colours here as well.
//! - A product that is not in the device list is never written to (OpenRGB
//!   puts the device in software mode before it drops it).

mod devices;
mod layout;

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use devices::{DeviceSpec, Flavor, Leds};
use layout::KeyboardLayout;

const DRIVER_NAME: &str = "corsair_peripheral_v2";
const CORSAIR_VID: u16 = 0x1B1C;
const VENDOR_USAGE_PAGE: u16 = 0xFF42;
const VENDOR_INTERFACE: u8 = 1;

/// A failed or empty query (OpenRGB `NA`).
const NA: u32 = 0xFFFF_FFFF;

const TIMEOUT: Duration = Duration::from_millis(50);
const TIMEOUT_SHORT: Duration = Duration::from_millis(3);
/// Report id 0 plus 64 bytes.
const WRITE_SIZE: usize = 65;
const READ_SIZE_LARGE: usize = 1024;
const WRITE_PACE: Duration = Duration::from_millis(2);
const PID_RETRIES: usize = 8;
const PID_RETRY_DELAY: Duration = Duration::from_millis(120);
/// Bound on the reports dropped before a transaction (OpenRGB loops until
/// the device is quiet).
const MAX_DRAINED_REPORTS: usize = 256;

const WRITE_WIRED: u8 = 8;
const WRITE_WIRELESS: u8 = 9;
const WRITE_K57: u8 = 0x80;

const CMD_SET: u8 = 0x01;
const CMD_GET: u8 = 0x02;
const CMD_STOP_TX: u8 = 0x05;
const CMD_BLOCK_WRITE_FIRST: u8 = 0x06;
const CMD_BLOCK_WRITE_NEXT: u8 = 0x07;
const CMD_START_TX: u8 = 0x0D;

const VALUE_MODE: u8 = 0x03;
const RENDER_MODE_SW: u8 = 0x02;
const QUERY_VENDOR: u8 = 0x11;
const QUERY_PRODUCT: u8 = 0x12;
const QUERY_KEYBOARD_LAYOUT: u8 = 0x41;
const QUERY_LIGHTING_CONTROL: u8 = 0x5F;

const LIGHT_CTRL1: u8 = 1;
const LIGHT_CTRL2: u8 = 0x22;

/// OpenRGB `CORSAIR_V2_MODE_DIRECT` and `CORSAIR_V2_MODE_STATIC`.
const MODE_DIRECT: u32 = 0x0012;
const MODE_STATIC: u32 = 0x207E;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 0xFF;

/// Header of the direct colour block on endpoint 0x22 (mode 0x0012).
const DIRECT_MODE_HEADER: [u8; 2] = [0x12, 0x00];

/// Data bytes of the first block-write packet and of the following ones.
const FIRST_PACKET_DATA: usize = 57;
const NEXT_PACKET_DATA: usize = 61;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairPeripheralV2)]
}

// ---------------------------------------------------------------------------
// Transport and protocol
// ---------------------------------------------------------------------------

/// The report I/O the protocol needs (a hidraw node, or a fake in tests).
trait Transport {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;

    /// Returns 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// A connection to one device (OpenRGB `CorsairPeripheralV2Controller`).
struct Link<T: Transport> {
    io: T,
    name: String,
    write_cmd: u8,
    light_ctrl: u8,
    /// The K57 does not answer writes.
    skip_reads: bool,
    pace: Duration,
    retry_delay: Duration,
}

impl<T: Transport> Link<T> {
    fn new(io: T, name: &str) -> Link<T> {
        Link {
            io,
            name: name.to_string(),
            write_cmd: WRITE_WIRED,
            light_ctrl: LIGHT_CTRL2,
            skip_reads: false,
            pace: WRITE_PACE,
            retry_delay: PID_RETRY_DELAY,
        }
    }

    fn write(&mut self, report: &[u8; WRITE_SIZE]) -> Result<(), Error> {
        self.io
            .write_report(report)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.name), err))
    }

    /// A read that failed is a read that got no answer.
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> usize {
        self.io.read_report(buffer, timeout).unwrap_or(0)
    }

    /// A GET query. Returns [`NA`] on a protocol error, 0 when the device
    /// did not answer (OpenRGB `GetAddress`).
    fn get_address(&mut self, address: u8) -> u32 {
        let mut report = [0u8; WRITE_SIZE];
        report[1] = self.write_cmd;
        report[2] = CMD_GET;
        report[3] = address;

        if self.write(&report).is_err() {
            return NA;
        }

        let mut answer = [0u8; WRITE_SIZE];
        self.read(&mut answer, TIMEOUT);

        if answer[2] > 0 {
            return NA;
        }

        u32::from_le_bytes([answer[3], answer[4], answer[5], answer[6]])
    }

    /// Straight after enumeration a device answers with an error or zero;
    /// poll before believing it.
    fn get_address_retry(&mut self, address: u8) -> u32 {
        let mut value = NA;

        for attempt in 0..PID_RETRIES {
            value = self.get_address(address);

            if value != NA && value != 0 {
                return value;
            }

            if attempt + 1 < PID_RETRIES {
                thread::sleep(self.retry_delay);
            }
        }

        value
    }

    /// The vendor query of the constructor; the answer is not used.
    fn query_vendor(&mut self) {
        let mut report = [0u8; WRITE_SIZE];
        report[1] = self.write_cmd;
        report[2] = CMD_GET;
        report[3] = QUERY_VENDOR;

        if self.write(&report).is_ok() {
            let mut answer = [0u8; READ_SIZE_LARGE];
            self.read(&mut answer, TIMEOUT);
        }
    }

    fn set_render_mode(&mut self, mode: u8) -> Result<(), Error> {
        let mut report = [0u8; WRITE_SIZE];
        report[1] = self.write_cmd;
        report[2] = CMD_SET;
        report[3] = VALUE_MODE;
        report[5] = mode;

        self.write(&report)?;

        if !self.skip_reads {
            self.read(&mut report, TIMEOUT);
        }

        Ok(())
    }

    fn lighting_control(&mut self, option: u8) -> Result<(), Error> {
        let mut report = [0u8; WRITE_SIZE];
        report[1] = self.write_cmd;
        report[2] = CMD_GET;
        report[3] = option;
        report[5] = 0;

        self.write(&report)?;

        if !self.skip_reads {
            self.read(&mut report, TIMEOUT);
        }

        Ok(())
    }

    /// Returns the result byte of the answer; without an answer the
    /// request's own command byte stays in the buffer and reads as a
    /// failure, like in OpenRGB.
    fn start_transaction(&mut self, option: u8) -> Result<u8, Error> {
        let mut report = [0u8; WRITE_SIZE];
        report[1] = self.write_cmd;
        report[2] = CMD_START_TX;
        report[3] = option;
        report[4] = self.light_ctrl;

        self.write(&report)?;

        if !self.skip_reads {
            self.read(&mut report, TIMEOUT);
        }

        Ok(report[2])
    }

    fn stop_transaction(&mut self, option: u8) -> Result<(), Error> {
        let mut report = [0u8; WRITE_SIZE];
        report[1] = self.write_cmd;
        report[2] = CMD_STOP_TX;
        report[3] = 0x01;
        report[4] = option;

        self.write(&report)?;

        if !self.skip_reads {
            self.read(&mut report, TIMEOUT);
        }

        Ok(())
    }

    fn clear_packet_buffer(&mut self) {
        if self.skip_reads {
            return;
        }

        let mut buffer = [0u8; WRITE_SIZE];

        for _ in 0..MAX_DRAINED_REPORTS {
            if self.read(&mut buffer, TIMEOUT_SHORT) == 0 {
                break;
            }
        }
    }

    /// Sends `data` as one transaction of block-write packets
    /// (OpenRGB `SetLEDs`).
    fn set_leds(&mut self, data: &[u8]) -> Result<(), Error> {
        let packets = block_write_packets(self.write_cmd, data)?;

        self.clear_packet_buffer();
        self.start_transaction(0)?;

        for (index, packet) in packets.iter().enumerate() {
            self.write(packet)?;

            if index == 0 {
                // Some devices (K100) drop packets that arrive back to
                // back: wait for the transaction answer, or a moment
                if !self.skip_reads {
                    let mut answer = [0u8; WRITE_SIZE];

                    if self.read(&mut answer, TIMEOUT_SHORT) == 0 {
                        thread::sleep(self.pace);
                    }
                }
            } else {
                // Continuation packets are not acknowledged
                thread::sleep(self.pace);
            }
        }

        self.stop_transaction(0)
    }
}

/// Splits `data` into the packets OpenRGB sends: a first packet with the
/// total length in bytes 4-5 and 57 data bytes at offset 8, then packets
/// of 61 data bytes at offset 4, the last one zero padded.
fn block_write_packets(write_cmd: u8, data: &[u8]) -> Result<Vec<[u8; WRITE_SIZE]>, Error> {
    let size = u16::try_from(data.len())
        .map_err(|_| Error::protocol(format!("{} bytes of colour data", data.len())))?;
    let mut packets = Vec::new();
    let mut buffer = [0u8; WRITE_SIZE];

    buffer[1] = write_cmd;
    buffer[2] = CMD_BLOCK_WRITE_FIRST;
    buffer[4] = (size & 0xFF) as u8;
    buffer[5] = (size >> 8) as u8;

    let first = data.len().min(FIRST_PACKET_DATA);
    buffer[8..8 + first].copy_from_slice(&data[..first]);
    packets.push(buffer);

    buffer[2] = CMD_BLOCK_WRITE_NEXT;

    for chunk in data[first..].chunks(NEXT_PACKET_DATA) {
        if chunk.len() < NEXT_PACKET_DATA {
            buffer[4..].fill(0);
        }

        buffer[4..4 + chunk.len()].copy_from_slice(chunk);
        packets.push(buffer);
    }

    Ok(packets)
}

/// Colours as the planar block of lighting endpoint 1: all red values,
/// then all green, then all blue.
fn planar_payload(colors: &[Rgb]) -> Vec<u8> {
    let count = colors.len();
    let mut data = vec![0u8; count * 3];

    for (index, color) in colors.iter().enumerate() {
        data[index] = color.r;
        data[count + index] = color.g;
        data[2 * count + index] = color.b;
    }

    data
}

/// Colours as the triplet block of lighting endpoint 0x22: the direct mode
/// header, then R, G, B per position.
fn triplet_payload(colors: &[Rgb]) -> Vec<u8> {
    let mut data = Vec::with_capacity(DIRECT_MODE_HEADER.len() + colors.len() * 3);

    data.extend_from_slice(&DIRECT_MODE_HEADER);

    for color in colors {
        data.extend_from_slice(&[color.r, color.g, color.b]);
    }

    data
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// What the constructor of OpenRGB's controller learns from the device.
struct Identified {
    spec: &'static DeviceSpec,
    regional: KeyboardLayout,
}

/// The product id behind `link`, with the constructor's write command
/// switches applied.
fn read_product<T: Transport>(link: &mut Link<T>) -> u32 {
    let mut pid = link.get_address_retry(QUERY_PRODUCT);

    if devices::RECEIVER_PIDS.contains(&pid) {
        link.write_cmd = WRITE_WIRELESS;
        pid = link.get_address_retry(QUERY_PRODUCT);
    } else if pid == devices::K57_WIRED_PID {
        link.write_cmd = WRITE_K57;
        link.light_ctrl = LIGHT_CTRL1;
        link.skip_reads = true;
    }

    pid
}

/// Identifies the product and reads the keyboard layout. `None` when the
/// product id is not in the device list.
fn identify<T: Transport>(link: &mut Link<T>) -> Option<Identified> {
    let pid = read_product(link);

    link.query_vendor();

    let spec = devices::find_spec(pid)?;
    let regional = if devices::has_matrix(spec) {
        KeyboardLayout::from_device(link.get_address(QUERY_KEYBOARD_LAYOUT))
    } else {
        KeyboardLayout::Ansi
    };

    Some(Identified { spec, regional })
}

fn is_candidate(info: &HidDeviceInfo) -> Option<&'static devices::Registration> {
    if info.vendor_id != CORSAIR_VID
        || info.interface_number != Some(VENDOR_INTERFACE)
        || !info.has_usage_page(VENDOR_USAGE_PAGE)
    {
        return None;
    }

    devices::registration(info.product_id)
}

fn display_name(registration: &devices::Registration) -> &'static str {
    registration
        .name
        .strip_prefix("Corsair ")
        .unwrap_or(registration.name)
}

fn build_info(
    node: &HidDeviceInfo,
    registration: &devices::Registration,
    identified: &Identified,
    leds: &Leds,
    wireless: bool,
) -> DeviceInfo {
    let mut location = node.location();

    if wireless {
        location.push_str(", wireless");
    }

    DeviceInfo {
        id: node.stable_id(),
        name: display_name(registration).to_string(),
        vendor: "Corsair".to_string(),
        kind: identified.spec.kind,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: leds
            .zones
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.leds.len()))
            .collect(),
    }
}

struct CorsairPeripheralV2;

impl Driver for CorsairPeripheralV2 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static devices::Registration)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| is_candidate(info).map(|registration| (info.clone(), registration)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, registration) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };
            let mut link = Link::new(io, registration.name);

            let Some(identified) = identify(&mut link) else {
                ctx.log(format!(
                    "{path}: {} reports a product that is not in the device list",
                    registration.name
                ));
                continue;
            };

            let leds = devices::build_leds(identified.spec, identified.regional);
            let info = build_info(
                &node,
                registration,
                &identified,
                &leds,
                link.write_cmd == WRITE_WIRELESS,
            );

            ctx.log(format!(
                "{path}: {} (product 0x{:04x}) with {} LED(s)",
                registration.name,
                identified.spec.pid,
                leds.count()
            ));
            devices.push(Box::new(CorsairV2Device::new(
                info,
                link,
                registration.flavor,
                identified.spec.pid,
                &leds,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB "Corsair Peripheral V2" controller to the node its
/// location names. The colours come in OpenRGB's LED order, which is the
/// order of this driver.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Corsair"
        || !matches!(
            controller.description.as_str(),
            "Corsair Peripheral V2 HW Device" | "Corsair Peripheral V2 SW Device"
        )
    {
        return None;
    }

    let path = controller.hid_path()?;
    let (node, registration) = nodes
        .iter()
        .filter(|node| node.path.as_os_str() == path)
        .find_map(|node| is_candidate(node).map(|registration| (node, registration)))?;

    if registration.name != controller.name {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        display_name(registration),
        colors,
    ))
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct CorsairV2Device<T: Transport> {
    info: DeviceInfo,
    link: Link<T>,
    flavor: Flavor,
    /// Position of every LED's colour in the data sent to the device.
    values: Vec<usize>,
    /// Number of colours sent.
    data_len: usize,
    /// The K100 skips the lighting endpoint probe.
    probe_endpoint: bool,
    /// The constructor sequence has been sent.
    ready: bool,
}

impl<T: Transport> CorsairV2Device<T> {
    fn new(
        info: DeviceInfo,
        link: Link<T>,
        flavor: Flavor,
        pid: u16,
        leds: &Leds,
    ) -> CorsairV2Device<T> {
        CorsairV2Device {
            info,
            link,
            flavor,
            values: leds
                .zones
                .iter()
                .flat_map(|zone| zone.leds.iter().map(|led| led.value as usize))
                .collect(),
            data_len: leds.data_len,
            probe_endpoint: !devices::K100_PIDS.contains(&u32::from(pid)),
            ready: false,
        }
    }

    /// What OpenRGB's constructors send: pick lighting endpoint 2, or 1
    /// when the device refuses it, switch to software rendering and ask for
    /// the lighting control state.
    fn prepare(&mut self) -> Result<(), Error> {
        if self.ready {
            return Ok(());
        }

        if self.link.light_ctrl == LIGHT_CTRL2 && self.probe_endpoint {
            if self.link.start_transaction(0)? > 0 {
                self.link.light_ctrl = LIGHT_CTRL1;
                self.link.start_transaction(0)?;
            }

            self.link.stop_transaction(0)?;
        }

        self.link.set_render_mode(RENDER_MODE_SW)?;
        self.link.lighting_control(QUERY_LIGHTING_CONTROL)?;
        self.ready = true;

        Ok(())
    }

    /// The data of one colour update: one colour per data position.
    fn payload(&self, data: &[Rgb]) -> Result<Vec<u8>, Error> {
        match (self.flavor, self.link.light_ctrl) {
            (Flavor::Software, _) | (Flavor::Hardware, LIGHT_CTRL1) => Ok(planar_payload(data)),
            (Flavor::Hardware, LIGHT_CTRL2) => Ok(triplet_payload(data)),
            (Flavor::Hardware, other) => Err(Error::unsupported(format!(
                "{}: lighting endpoint {other}",
                self.info.name
            ))),
        }
    }
}

impl<T: Transport + Send> Device for CorsairV2Device<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.values.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.values.len(),
                colors.len()
            )));
        }

        let mut data = vec![Rgb::BLACK; self.data_len];

        for (&value, &color) in self.values.iter().zip(colors) {
            data[value] = color;
        }

        self.prepare()?;

        let payload = self.payload(&data)?;
        self.link.set_leds(&payload)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.flavor)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let _ = settings;
        let mode = mode_list(self.flavor)
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        match mode.value {
            MODE_DIRECT => self.set_colors(colors),
            // OpenRGB's DeviceUpdateMode() is empty: nothing is sent
            _ => Ok(()),
        }
    }
}

/// The modes OpenRGB's `RGBController_CorsairV2HW` and
/// `RGBController_CorsairV2SW` push in their constructors.
fn mode_list(flavor: Flavor) -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()];

    if flavor == Flavor::Hardware {
        modes.push(
            ModeInfo::new("Static", MODE_STATIC)
                .with_mode_colors(1, 1, &[Rgb::BLACK])
                .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
        );
    }

    modes
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use crate::openrgb;
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Handler = Box<dyn FnMut(&[u8]) -> Option<Vec<u8>> + Send>;
    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A scripted device: answers every report from a handler and records
    /// the reports written (with the leading report id).
    struct FakeNode {
        handler: Handler,
        written: Written,
        queue: VecDeque<Vec<u8>>,
    }

    impl Transport for FakeNode {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());

            if let Some(answer) = (self.handler)(&report[1..]) {
                self.queue.push_back(answer);
            }

            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            let Some(report) = self.queue.pop_front() else {
                return Ok(0);
            };
            let length = report.len().min(buffer.len());

            buffer[..length].copy_from_slice(&report[..length]);
            Ok(length)
        }
    }

    /// The answer to a GET: the request header echoed, result 0, value LE.
    fn answer(request: &[u8], value: u32) -> Vec<u8> {
        let mut report = vec![0u8; 64];

        report[0] = request[0];
        report[1] = request[1];
        report[3..7].copy_from_slice(&value.to_le_bytes());
        report
    }

    /// The answer to anything else: header echoed, result `result`.
    fn status(request: &[u8], result: u8) -> Vec<u8> {
        let mut report = vec![0u8; 64];

        report[0] = request[0];
        report[1] = request[1];
        report[2] = result;
        report
    }

    fn fake(handler: Handler) -> (FakeNode, Written) {
        let written: Written = Arc::default();
        let node = FakeNode {
            handler,
            written: Arc::clone(&written),
            queue: VecDeque::new(),
        };

        (node, written)
    }

    fn link(node: FakeNode) -> Link<FakeNode> {
        let mut link = Link::new(node, "Test");

        link.pace = Duration::ZERO;
        link.retry_delay = Duration::ZERO;
        link
    }

    /// A device that reports `pid` for 0x12 and `layout` for 0x41, and
    /// accepts everything else.
    fn device_script(pid: u32, layout: u32, endpoint_result: u8) -> Handler {
        Box::new(move |request| {
            if request[1] == CMD_GET {
                return Some(answer(
                    request,
                    match request[2] {
                        QUERY_PRODUCT => pid,
                        QUERY_KEYBOARD_LAYOUT => layout,
                        _ => 0,
                    },
                ));
            }

            if request[1] == CMD_START_TX && request[3] == LIGHT_CTRL2 {
                return Some(status(request, endpoint_result));
            }

            Some(status(request, 0))
        })
    }

    fn node(pid: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: CORSAIR_VID,
            product_id: pid,
            interface_number: Some(1),
            serial: "ABCDEF0123456789".to_string(),
            name: "Corsair device".to_string(),
            manufacturer: "Corsair".to_string(),
            product: "Corsair device".to_string(),
            physical_path: "usb-0000:0d:00.0-3/input1".to_string(),
            usages: vec![HidUsage {
                page: VENDOR_USAGE_PAGE,
                usage: 1,
            }],
        }
    }

    fn make_device(pid: u16, layout: u32, endpoint_result: u8) -> (Box<dyn Device>, Written) {
        let (node_io, written) = fake(device_script(u32::from(pid), layout, endpoint_result));
        let mut link = link(node_io);
        let identified = identify(&mut link).expect("known product");
        let registration = devices::registration(pid).unwrap();
        let leds = devices::build_leds(identified.spec, identified.regional);
        let info = build_info(&node(pid), registration, &identified, &leds, false);
        let device = CorsairV2Device::new(info, link, registration.flavor, pid, &leds);

        (Box::new(device), written)
    }

    fn commands(written: &Written) -> Vec<(u8, u8, u8)> {
        written
            .lock()
            .unwrap()
            .iter()
            .map(|report| (report[1], report[2], report[3]))
            .collect()
    }

    #[test]
    fn matches_the_openrgb_registrations() {
        let candidate = node(0x1BFD);
        assert_eq!(
            is_candidate(&candidate).unwrap().name,
            "Corsair K70 Core RGB"
        );

        let mut other_vendor = node(0x1BFD);
        other_vendor.vendor_id = 0x046D;
        assert!(is_candidate(&other_vendor).is_none());

        let mut other_interface = node(0x1BFD);
        other_interface.interface_number = Some(0);
        assert!(is_candidate(&other_interface).is_none());

        let mut other_page = node(0x1BFD);
        other_page.usages = vec![HidUsage {
            page: 0xFF00,
            usage: 1,
        }];
        assert!(is_candidate(&other_page).is_none());

        assert!(is_candidate(&node(0x1234)).is_none());
        // The K57 wireless has no registration in OpenRGB 1.1
        assert!(is_candidate(&node(0x1B62)).is_none());
    }

    #[test]
    fn splits_data_into_block_write_packets() {
        let data: Vec<u8> = (0..150u32).map(|n| n as u8 + 1).collect();
        let packets = block_write_packets(8, &data).unwrap();

        assert_eq!(packets.len(), 3);

        // First: header, total length 150, 57 bytes at offset 8
        assert_eq!(
            &packets[0][..8],
            &[0, 8, CMD_BLOCK_WRITE_FIRST, 0, 150, 0, 0, 0]
        );
        assert_eq!(&packets[0][8..], &data[..57]);

        // Second: a full packet of 61 bytes at offset 4
        assert_eq!(&packets[1][..4], &[0, 8, CMD_BLOCK_WRITE_NEXT, 0]);
        assert_eq!(&packets[1][4..], &data[57..118]);

        // Third: the remaining 32 bytes, zero padded
        assert_eq!(&packets[2][..4], &[0, 8, CMD_BLOCK_WRITE_NEXT, 0]);
        assert_eq!(&packets[2][4..36], &data[118..]);
        assert!(packets[2][36..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn small_data_is_one_packet() {
        let packets = block_write_packets(9, &[1, 2, 3]).unwrap();

        assert_eq!(packets.len(), 1);
        assert_eq!(&packets[0][..11], &[0, 9, 6, 0, 3, 0, 0, 0, 1, 2, 3]);
        assert!(packets[0][11..].iter().all(|&byte| byte == 0));

        // Exactly one full first packet needs no second one
        assert_eq!(block_write_packets(8, &[7; 57]).unwrap().len(), 1);
        assert_eq!(block_write_packets(8, &[7; 58]).unwrap().len(), 2);
        assert!(block_write_packets(8, &vec![0; 70_000]).is_err());
    }

    #[test]
    fn payload_layouts() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        assert_eq!(planar_payload(&colors), [1, 4, 2, 5, 3, 6]);
        assert_eq!(triplet_payload(&colors), [0x12, 0, 1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn detection_only_sends_get_queries() {
        let (device, written) = make_device(0x1BFD, 1, 0);

        assert_eq!(device.info().name, "K70 Core RGB");
        assert_eq!(device.info().vendor, "Corsair");
        assert_eq!(device.info().kind, crate::device::DeviceKind::Keyboard);
        assert_eq!(device.info().id, "hid:1b1c:1bfd:ABCDEF0123456789");
        assert_eq!(device.info().zones, vec![ZoneInfo::fixed("Keyboard", 104)]);

        // Product (0x12), vendor (0x11), keyboard layout (0x41)
        assert_eq!(
            commands(&written),
            [
                (WRITE_WIRED, CMD_GET, QUERY_PRODUCT),
                (WRITE_WIRED, CMD_GET, QUERY_VENDOR),
                (WRITE_WIRED, CMD_GET, QUERY_KEYBOARD_LAYOUT),
            ]
        );
    }

    #[test]
    fn iso_keyboards_get_the_iso_key_set() {
        let (device, _) = make_device(0x1BFD, 2, 0);

        assert_eq!(device.info().zones[0].led_count, 105);
    }

    #[test]
    fn a_mouse_is_not_asked_for_a_keyboard_layout() {
        let (device, written) = make_device(0x1B4B, 0, 0);

        assert_eq!(device.info().name, "Dark Core RGB SE (Wired)");
        assert_eq!(device.info().led_count(), 12);
        assert_eq!(commands(&written).len(), 2);
    }

    #[test]
    fn retries_the_product_query_and_gives_up() {
        let (silent, written) = fake(Box::new(|_| None));
        let mut link = link(silent);

        assert!(identify(&mut link).is_none());
        // 8 product queries, then the vendor query
        assert_eq!(written.lock().unwrap().len(), PID_RETRIES + 1);

        // An unknown product is dropped, nothing but GETs sent
        let (unknown, written) = fake(device_script(0x1234, 0, 0));
        let mut link = self::link(unknown);

        assert!(identify(&mut link).is_none());
        assert!(commands(&written).iter().all(|&(_, cmd, _)| cmd == CMD_GET));
    }

    #[test]
    fn a_receiver_switches_to_the_wireless_command() {
        let script: Handler = Box::new(|request| {
            let value = if request[0] == WRITE_WIRELESS {
                0x1BF1
            } else {
                0x1BA6
            };

            Some(answer(
                request,
                if request[2] == QUERY_PRODUCT {
                    value
                } else {
                    0
                },
            ))
        });
        let (node_io, written) = fake(script);
        let mut link = link(node_io);
        let identified = identify(&mut link).unwrap();

        assert_eq!(identified.spec.pid, 0x1BF1);
        assert_eq!(link.write_cmd, WRITE_WIRELESS);
        assert_eq!(
            commands(&written),
            [
                (WRITE_WIRED, CMD_GET, QUERY_PRODUCT),
                (WRITE_WIRELESS, CMD_GET, QUERY_PRODUCT),
                (WRITE_WIRELESS, CMD_GET, QUERY_VENDOR),
            ]
        );
    }

    #[test]
    fn k57_switches_to_its_own_command_and_does_not_read_back() {
        let (mut device, written) = make_device(0x1B6E, 1, 0);

        assert_eq!(device.info().zones[0].led_count, 112);

        let before = written.lock().unwrap().len();
        let colors = vec![Rgb::new(9, 8, 7); 112];
        device.set_colors(&colors).unwrap();

        let all = commands(&written);
        // No endpoint probe: endpoint 1 is pinned. Mode, lighting control,
        // clear, start, data, stop
        let sent = &all[before..];
        assert_eq!(sent[0], (WRITE_K57, CMD_SET, VALUE_MODE));
        assert_eq!(sent[1], (WRITE_K57, CMD_GET, QUERY_LIGHTING_CONTROL));
        assert_eq!(sent[2], (WRITE_K57, CMD_START_TX, 0));
        assert_eq!(written.lock().unwrap()[before + 2][4], LIGHT_CTRL1);
        assert_eq!(sent[3].1, CMD_BLOCK_WRITE_FIRST);
        assert_eq!(sent.last().unwrap(), &(WRITE_K57, CMD_STOP_TX, 1));
    }

    #[test]
    fn the_first_colour_write_probes_the_endpoint_and_sets_software_mode() {
        let (mut device, written) = make_device(0x1B70, 0, 0);
        let detection = written.lock().unwrap().len();

        device
            .set_colors(&[Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)])
            .unwrap();

        let all = written.lock().unwrap().clone();
        let sent = &all[detection..];

        // Probe on endpoint 0x22 accepted: start, stop; mode; control query
        assert_eq!((sent[0][2], sent[0][4]), (CMD_START_TX, LIGHT_CTRL2));
        assert_eq!(sent[1][2], CMD_STOP_TX);
        assert_eq!(
            &sent[2][1..7],
            &[WRITE_WIRED, CMD_SET, VALUE_MODE, 0, RENDER_MODE_SW, 0]
        );
        assert_eq!(
            &sent[3][1..4],
            &[WRITE_WIRED, CMD_GET, QUERY_LIGHTING_CONTROL]
        );

        // Then the transaction: start, one data packet, stop (the M55 is a
        // software device: planar)
        assert_eq!(sent[4][2], CMD_START_TX);
        assert_eq!(&sent[5][1..3], &[WRITE_WIRED, CMD_BLOCK_WRITE_FIRST]);
        assert_eq!(&sent[5][4..6], &[6, 0]);
        assert_eq!(&sent[5][8..14], &[255, 0, 0, 0, 0, 255]);
        assert_eq!(sent[6][2], CMD_STOP_TX);
        assert_eq!(sent.len(), 7);

        // The second write is the transaction only
        let before = written.lock().unwrap().len();
        device
            .set_colors(&[Rgb::new(1, 1, 1), Rgb::new(2, 2, 2)])
            .unwrap();
        assert_eq!(written.lock().unwrap().len() - before, 3);
    }

    #[test]
    fn hardware_devices_send_triplets_on_endpoint_2_and_planes_on_endpoint_1() {
        // Endpoint 2 accepted: header + triplets, on a keyboard with holes
        let (mut device, written) = make_device(0x1BFD, 1, 0);
        let detection = written.lock().unwrap().len();
        let mut colors = vec![Rgb::BLACK; 104];

        // Escape has value 41, F1 value 58
        colors[0] = Rgb::new(10, 20, 30);
        colors[1] = Rgb::new(40, 50, 60);
        device.set_colors(&colors).unwrap();

        let all = written.lock().unwrap().clone();
        let data: Vec<&Vec<u8>> = all[detection..]
            .iter()
            .filter(|report| {
                report[2] == CMD_BLOCK_WRITE_FIRST || report[2] == CMD_BLOCK_WRITE_NEXT
            })
            .collect();
        let mut stream = Vec::new();

        for (index, packet) in data.iter().enumerate() {
            stream.extend_from_slice(if index == 0 {
                &packet[8..]
            } else {
                &packet[4..]
            });
        }

        // 123 positions of 3 bytes plus the 2 byte header
        let length = 123 * 3 + 2;
        assert_eq!(
            u16::from_le_bytes([data[0][4], data[0][5]]) as usize,
            length
        );
        assert_eq!(&stream[..2], &[0x12, 0]);
        assert_eq!(&stream[2 + 41 * 3..2 + 41 * 3 + 3], &[10, 20, 30]);
        assert_eq!(&stream[2 + 58 * 3..2 + 58 * 3 + 3], &[40, 50, 60]);
        assert!(stream[length..].iter().all(|&byte| byte == 0));
        assert_eq!(data.len(), (length - 57).div_ceil(61) + 1);

        // Endpoint 2 refused: falls back to endpoint 1 and planar data
        let (mut device, written) = make_device(0x1BFD, 1, 3);
        let detection = written.lock().unwrap().len();
        device.set_colors(&vec![Rgb::new(1, 2, 3); 104]).unwrap();

        let all = written.lock().unwrap().clone();
        let sent = &all[detection..];
        assert_eq!((sent[0][2], sent[0][4]), (CMD_START_TX, LIGHT_CTRL2));
        assert_eq!((sent[1][2], sent[1][4]), (CMD_START_TX, LIGHT_CTRL1));
        assert_eq!(sent[2][2], CMD_STOP_TX);

        let first = sent
            .iter()
            .find(|report| report[2] == CMD_BLOCK_WRITE_FIRST)
            .unwrap();
        assert_eq!(u16::from_le_bytes([first[4], first[5]]) as usize, 123 * 3);
    }

    #[test]
    fn the_k100_skips_the_endpoint_probe() {
        let (mut device, written) = make_device(0x1BC5, 1, 3);
        let detection = written.lock().unwrap().len();

        device.set_colors(&vec![Rgb::WHITE; 173]).unwrap();

        let all = written.lock().unwrap().clone();
        // The first thing sent is the render mode, not a transaction
        assert_eq!(all[detection][2], CMD_SET);
        // Still endpoint 2: triplets
        let first = all
            .iter()
            .find(|report| report[2] == CMD_BLOCK_WRITE_FIRST)
            .unwrap();
        assert_eq!(&first[8..10], &[0x12, 0]);
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let (mut device, written) = make_device(0x1B70, 0, 0);
        let detection = written.lock().unwrap().len();

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert_eq!(written.lock().unwrap().len(), detection);
    }

    #[test]
    fn hardware_devices_offer_direct_and_static() {
        let (device, _) = make_device(0x1BFD, 1, 0);
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 2);
        assert_eq!((modes[0].name.as_str(), modes[0].value), ("Direct", 0x0012));
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!((modes[1].name.as_str(), modes[1].value), ("Static", 0x207E));
        assert_eq!(
            modes[1].flags,
            ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        assert_eq!(modes[1].defaults.colors, vec![Rgb::BLACK]);
        assert_eq!(
            (
                modes[1].brightness_min,
                modes[1].brightness_max,
                modes[1].defaults.brightness
            ),
            (0, 255, 255)
        );
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert!(!modes[1].saves_automatically());
        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn software_devices_offer_direct_only() {
        // M55: a software controller
        let (device, _) = make_device(0x1B70, 0, 0);
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
    }

    #[test]
    fn both_mode_lists_are_consistent() {
        for flavor in [Flavor::Software, Flavor::Hardware] {
            assert!(check_modes(&mode_list(flavor)).is_empty());
        }
    }

    #[test]
    fn direct_mode_sends_the_set_colors_bytes() {
        let colors = [Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)];
        let (mut reference, reference_written) = make_device(0x1B70, 0, 0);
        let (mut device, written) = make_device(0x1B70, 0, 0);
        let detection = written.lock().unwrap().len();

        reference.set_colors(&colors).unwrap();

        let modes = device.modes();
        let settings = modes[0].settings(&ModeChoice::default());
        device.set_mode(0, &settings, &colors).unwrap();

        assert_eq!(
            written.lock().unwrap()[detection..],
            reference_written.lock().unwrap()[detection..]
        );
        assert!(written.lock().unwrap().len() > detection);
    }

    #[test]
    fn static_mode_sends_nothing_like_openrgb() {
        let (mut device, written) = make_device(0x1BFD, 1, 0);
        let detection = written.lock().unwrap().len();
        let modes = device.modes();
        let choice = ModeChoice {
            name: "Static".to_string(),
            brightness: Some(100),
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::default()
        };
        let settings = modes[1].settings(&choice);

        assert_eq!(settings.brightness, 100);
        assert_eq!(settings.colors, vec![Rgb::new(1, 2, 3)]);

        device
            .set_mode(1, &settings, &vec![Rgb::WHITE; 104])
            .unwrap();
        assert_eq!(written.lock().unwrap().len(), detection);

        assert!(device.set_mode(2, &settings, &[]).is_err());
        assert_eq!(written.lock().unwrap().len(), detection);
    }

    #[test]
    fn set_colors_after_mode_sends_what_a_fresh_instance_sends() {
        // "Static" is the only non-direct mode and sends nothing (like
        // OpenRGB), so it cannot start an effect; it must not disturb the
        // constructor sequence either, which the next set_colors still has
        // to send exactly as a fresh instance does
        let colors = vec![Rgb::new(1, 2, 3); 104];

        let (mut fresh, fresh_written) = make_device(0x1BFD, 1, 0);
        let detection = fresh_written.lock().unwrap().len();

        fresh.set_colors(&colors).unwrap();

        let expected: Vec<Vec<u8>> = fresh_written.lock().unwrap()[detection..].to_vec();

        assert!(!expected.is_empty());

        let (mut device, written) = make_device(0x1BFD, 1, 0);
        let settings = device.modes()[1].settings(&ModeChoice::new("Static"));

        device.set_mode(1, &settings, &colors).unwrap();
        device.set_colors(&colors).unwrap();
        assert_eq!(written.lock().unwrap()[detection..], expected[..]);

        // Once the device is set up, a mode in between changes nothing for
        // the following update
        let before = written.lock().unwrap().len();

        device.set_colors(&colors).unwrap();

        let plain: Vec<Vec<u8>> = written.lock().unwrap()[before..].to_vec();

        device.set_mode(1, &settings, &colors).unwrap();
        device.set_colors(&colors).unwrap();
        assert_eq!(written.lock().unwrap()[before + plain.len()..], plain[..]);
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "Corsair K70 Core RGB", "vendor": "Corsair",
            "description": "Corsair Peripheral V2 HW Device", "location": "HID: /dev/hidraw5",
            "active_mode": 0, "modes": [{"name": "Direct"}, {"name": "Static"}],
            "zones": [{"name": "Keyboard", "leds_count": 2}],
            "colors": [255, 16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node(0x1BFD)];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:1b1c:1bfd:ABCDEF0123456789");
        assert_eq!(config.name, "K70 Core RGB");
        assert_eq!(
            config.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)]
        );

        assert!(import_with(&controllers[0], &[]).is_none());
        assert!(import_with(&controllers[0], &[node(0x1BC4)]).is_none());

        let mut other = controllers[0].clone();
        other.description = "Logitech HID++ 2.0 Device".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }
}
