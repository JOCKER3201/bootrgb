// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair iCUE LINK System Hub (USB 0x1B1C:0x0C3F) and the iCUE LINK
//! devices on its chain: fans, AIO coolers, pump caps, and so on.
//!
//! Ported from OpenRGB 1.1 `Controllers/CorsairICueLinkController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `CorsairICueLinkController` (command framing, endpoint read, colour
//! write), `CorsairICueLinkProtocol` (the known-device table) and
//! `RGBController_CorsairICueLink` (zones, keepalive).
//!
//! Matching is OpenRGB's `REGISTER_HID_DETECTOR_IPU("Corsair iCUE Link
//! System Hub", ..., 0x1B1C, 0x0C3F, 0, 0xFF42, 0x01)`: interface 0, usage
//! page 0xFF42, usage 1. The Windows-only Corsair device guard (a named
//! mutex shared with iCUE) has no Linux counterpart and is skipped.
//!
//! Protocol: every command is one 513-byte output report (report id 0,
//! byte 2 = 0x01, the command at byte 3 followed by its data) answered by
//! one 512-byte input report (1 s timeout). Endpoints are opened with
//! `0d 01 <endpoint>` (`0d 00` for the colour endpoint), read with
//! `08 01` and closed with `05 01 01 <endpoint>`.
//!
//! Detection (the same as OpenRGB's constructor):
//! 1. `02 13` reads the firmware version (logged);
//! 2. `01 03 00 02` switches the hub to software mode (skipped in a dry
//!    run; a hub that yields no usable device is put back with
//!    `01 03 00 01`);
//! 3. endpoint 0x36 (data type `21 00`) lists the chain: one entry per
//!    device, `<8 bytes: .., .., type, model, .., .., .., id length>` plus
//!    the device id string. Types and models are looked up in the known
//!    device table; unknown devices, devices without LEDs and internal
//!    devices (the LCD of the XD5 ELITE) are skipped.
//!
//! Layout: one zone per device with its LED count, in chain order. As in
//! OpenRGB, the `COOLER PUMP LCD` (type 0x06) has no zone of its own; its 24
//! LEDs form a zone right after each AIO (type 0x07 or 0x11) in the chain.
//!
//! `set_colors` writes the whole chain through the colour endpoint 0x22
//! (data type `12 00`): close, open colour endpoint (`0d 00`), the payload
//! `<len lo> <len hi> 00 00 12 00 <RGB...>` in chunks of 508 bytes
//! (`06 00` for the first chunk, `07 00` for the following), close. Colour
//! byte order is RGB. Nothing is stored in flash.
//!
//! Lighting modes: OpenRGB offers the single mode `Direct` (per-LED colours,
//! value 0) for this controller; `set_mode` is `set_colors`, which also
//! hands the colours to the keepalive thread.
//!
//! The hub falls back to its own lighting when it is not refreshed, so like
//! OpenRGB a background thread resends the last colours after 5 s without a
//! write, until the device is dropped. The device does not return the hub to
//! hardware mode when it is dropped (OpenRGB does): a one-shot
//! `bootrgb apply` would otherwise undo itself immediately. A short-lived
//! process therefore leaves the hub in software mode with the last colours
//! until the hub itself falls back.

use std::io;
use std::path::Path;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const CORSAIR_VID: u16 = 0x1B1C;
const SYSTEM_HUB_PID: u16 = 0x0C3F;
const HUB_INTERFACE: u8 = 0;
const HUB_USAGE_PAGE: u16 = 0xFF42;
const HUB_USAGE: u16 = 0x01;

const DRIVER_NAME: &str = "corsair_icue_link";
const VENDOR: &str = "Corsair";
const HUB_NAME: &str = "Corsair iCUE Link System Hub";
const OPENRGB_DESCRIPTION: &str = "iCUE Link Device";

const WRITE_LEN: usize = 513;
const READ_LEN: usize = 512;
const WRITE_HEADER_LEN: usize = 4;
const MAX_CHUNK: usize = 508;
const READ_TIMEOUT: Duration = Duration::from_millis(1000);
const WAIT_TRIES: usize = 5;
const KEEPALIVE_AFTER: Duration = Duration::from_secs(5);
const KEEPALIVE_POLL: Duration = Duration::from_secs(1);

const CMD_OPEN_ENDPOINT: [u8; 2] = [0x0D, 0x01];
const CMD_OPEN_COLOR_ENDPOINT: [u8; 2] = [0x0D, 0x00];
const CMD_CLOSE_ENDPOINT: [u8; 3] = [0x05, 0x01, 0x01];
const CMD_GET_FIRMWARE: [u8; 2] = [0x02, 0x13];
const CMD_SOFTWARE_MODE: [u8; 4] = [0x01, 0x03, 0x00, 0x02];
const CMD_HARDWARE_MODE: [u8; 4] = [0x01, 0x03, 0x00, 0x01];
const CMD_WRITE_COLOR: [u8; 2] = [0x06, 0x00];
const CMD_WRITE_COLOR_NEXT: [u8; 2] = [0x07, 0x00];
const CMD_READ: [u8; 2] = [0x08, 0x01];

/// The only mode of `RGBController_CorsairICueLink`: `Direct`, value 0.
const MODE_DIRECT: u32 = 0;

const ENDPOINT_GET_DEVICES: [u8; 1] = [0x36];
const ENDPOINT_SET_COLOR: [u8; 1] = [0x22];
const DATA_TYPE_GET_DEVICES: [u8; 2] = [0x21, 0x00];
const DATA_TYPE_SET_COLOR: [u8; 2] = [0x12, 0x00];

/// Device type of the pump cap LCD, which has no zone of its own.
const TYPE_LCD: u8 = 0x06;
/// Device types of the AIO coolers that own the LCD's LEDs.
const TYPE_AIO_H: u8 = 0x07;
const TYPE_AIO_TITAN: u8 = 0x11;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairICueLink)]
}

/// One entry of `known_devices`.
#[derive(Debug, PartialEq, Eq)]
struct KnownDevice {
    kind: u8,
    model: u8,
    name: &'static str,
    leds: u8,
    internal: bool,
}

const fn known(kind: u8, model: u8, name: &'static str, leds: u8) -> KnownDevice {
    KnownDevice {
        kind,
        model,
        name,
        leds,
        internal: false,
    }
}

const KNOWN_DEVICES: [KnownDevice; 30] = [
    known(0x05, 0x02, "iCUE LINK 5000T RGB", 160),
    known(0x05, 0x01, "iCUE LINK 9000D RGB AIRFLOW", 22),
    known(0x05, 0x00, "iCUE LINK ADAPTER", 0),
    known(0x06, 0x00, "iCUE LINK COOLER PUMP LCD", 24),
    known(0x11, 0x00, "iCUE LINK TITAN 240", 20),
    known(0x11, 0x04, "iCUE LINK TITAN 240", 20),
    known(0x07, 0x00, "iCUE LINK H100i RGB", 20),
    known(0x07, 0x04, "iCUE LINK H100i RGB", 20),
    known(0x11, 0x01, "iCUE LINK TITAN 280", 20),
    known(0x07, 0x01, "iCUE LINK H115i RGB", 20),
    known(0x11, 0x02, "iCUE LINK TITAN 360", 20),
    known(0x11, 0x05, "iCUE LINK TITAN 360", 20),
    known(0x07, 0x02, "iCUE LINK H150i RGB", 20),
    known(0x07, 0x05, "iCUE LINK H150i RGB", 20),
    known(0x11, 0x03, "iCUE LINK TITAN 420", 20),
    known(0x07, 0x03, "iCUE LINK H170i RGB", 20),
    known(0x10, 0x00, "VRM COOLER MODULE", 0),
    known(0x02, 0x00, "iCUE LINK LX RGB", 18),
    known(0x14, 0x00, "ORIGIN OA", 0),
    known(0x01, 0x00, "iCUE LINK QX RGB", 34),
    known(0x13, 0x00, "iCUE LINK RX", 0),
    known(0x04, 0x00, "iCUE LINK RX MAX", 0),
    known(0x0F, 0x00, "iCUE LINK RX RGB", 8),
    known(0x03, 0x00, "iCUE LINK RX RGB MAX", 8),
    known(0x09, 0x00, "iCUE LINK XC7 ELITE", 24),
    known(0x0C, 0x00, "iCUE LINK XD5 ELITE", 22),
    KnownDevice {
        kind: 0x0E,
        model: 0x00,
        name: "iCUE LINK XD5 ELITE LCD",
        leds: 22,
        internal: true,
    },
    known(0x19, 0x00, "iCUE LINK XD6 ELITE", 22),
    known(0x0A, 0x00, "iCUE LINK XG3 HYBRID", 0),
    known(0x0D, 0x00, "iCUE LINK XG7 RGB", 16),
];

/// `FindCorsairICueLinkDevice`.
fn find_known(kind: u8, model: u8) -> Option<&'static KnownDevice> {
    KNOWN_DEVICES
        .iter()
        .find(|device| device.kind == kind && device.model == model)
}

/// A device of the chain that gets LEDs.
#[derive(Debug, PartialEq, Eq)]
struct Endpoint {
    device: &'static KnownDevice,
    /// The device id string the hub reports.
    serial: String,
}

/// Why `parse_endpoints` skipped an entry; `Unknown` and `NoLeds` are
/// logged like OpenRGB's warnings.
#[derive(Debug, PartialEq, Eq)]
enum Skipped {
    Unknown { kind: u8, model: u8 },
    NoLeds(&'static str),
}

/// Parses the answer to the device list read (`GetControllerDevices`):
/// `data[6]` is the number of chain slots, the entries start at `data[7]`.
/// A truncated list ends parsing instead of reading out of bounds.
fn parse_endpoints(data: &[u8]) -> (Vec<Endpoint>, Vec<Skipped>) {
    let mut endpoints = Vec::new();
    let mut skipped = Vec::new();
    let Some(&slots) = data.get(6) else {
        return (endpoints, skipped);
    };
    let index = data.get(7..).unwrap_or(&[]);
    let mut pos = 0usize;

    for _ in 0..slots {
        let Some(&id_length) = index.get(pos + 7) else {
            break;
        };
        let id_length = usize::from(id_length);

        if id_length == 0 {
            pos += 8;
            continue;
        }

        let Some(metadata) = index.get(pos..pos + 8) else {
            break;
        };
        let Some(id) = index.get(pos + 8..pos + 8 + id_length) else {
            break;
        };

        pos += 8 + id_length;

        let (kind, model) = (metadata[2], metadata[3]);
        let Some(device) = find_known(kind, model) else {
            skipped.push(Skipped::Unknown { kind, model });
            continue;
        };

        // The internal device would duplicate its parent's LEDs
        if device.internal {
            continue;
        }

        if device.leds == 0 {
            skipped.push(Skipped::NoLeds(device.name));
            continue;
        }

        endpoints.push(Endpoint {
            device,
            serial: String::from_utf8_lossy(id).into_owned(),
        });
    }

    (endpoints, skipped)
}

/// Zones in `RGBController_CorsairICueLink::SetupZones` order; the colours
/// are sent in this order.
fn zone_layout(endpoints: &[Endpoint]) -> Vec<(String, usize)> {
    let mut zones = Vec::new();

    for endpoint in endpoints {
        let device = endpoint.device;

        // The LCD has no zone of its own
        if device.kind == TYPE_LCD {
            continue;
        }

        zones.push((device.name.to_string(), usize::from(device.leds)));

        if device.kind == TYPE_AIO_H || device.kind == TYPE_AIO_TITAN {
            for lcd in endpoints.iter().filter(|e| e.device.kind == TYPE_LCD) {
                zones.push((lcd.device.name.to_string(), usize::from(lcd.device.leds)));
            }
        }
    }

    zones
}

/// The payload of the colour write: `<len lo> <len hi> 00 00 12 00 <RGB>`.
fn color_payload(colors: &[Rgb]) -> Vec<u8> {
    let data_len = colors.len() * 3 + DATA_TYPE_SET_COLOR.len();
    let mut payload = Vec::with_capacity(WRITE_HEADER_LEN + data_len);

    payload.push(data_len as u8);
    payload.push((data_len >> 8) as u8);
    payload.extend([0x00, 0x00]);
    payload.extend(DATA_TYPE_SET_COLOR);

    for color in colors {
        payload.extend([color.r, color.g, color.b]);
    }

    payload
}

/// Raw report I/O; the hidraw node, or a script in tests.
trait Transport: Send {
    fn write(&mut self, report: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write(&mut self, report: &[u8]) -> io::Result<()> {
        HidDevice::write(self, report).map(|_| ())
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

struct Hub<T: Transport> {
    io: T,
}

impl<T: Transport> Hub<T> {
    /// `SendCommand`: one command and its answer. With `wait` the answer
    /// is read again (up to 5 times) until its byte 4 equals `wait[0]`.
    fn command(
        &mut self,
        command: &[u8],
        data: &[u8],
        wait: Option<[u8; 2]>,
    ) -> Result<Vec<u8>, Error> {
        if 3 + command.len() + data.len() > WRITE_LEN {
            return Err(Error::protocol("iCUE LINK command too long"));
        }

        let mut write_buf = vec![0u8; WRITE_LEN];

        write_buf[2] = 0x01;
        write_buf[3..3 + command.len()].copy_from_slice(command);
        write_buf[3 + command.len()..3 + command.len() + data.len()].copy_from_slice(data);

        self.io
            .write(&write_buf)
            .map_err(|err| Error::io("iCUE LINK hub write", err))?;

        let mut read_buf = vec![0u8; READ_LEN];

        self.read_report(&mut read_buf)?;

        if let Some(wait) = wait {
            let mut tries = 0;

            while read_buf[4] != wait[0] && tries < WAIT_TRIES {
                read_buf.fill(0);
                self.read_report(&mut read_buf)?;
                tries += 1;
            }
        }

        Ok(read_buf)
    }

    /// A read that times out leaves the buffer zeroed, like hidapi.
    fn read_report(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        self.io
            .read(buffer, READ_TIMEOUT)
            .map(|_| ())
            .map_err(|err| Error::io("iCUE LINK hub read", err))
    }

    /// `Read`: close, open, read the data type, close.
    fn read_endpoint(&mut self, endpoint: &[u8], data_type: [u8; 2]) -> Result<Vec<u8>, Error> {
        self.command(&CMD_CLOSE_ENDPOINT, endpoint, None)?;
        self.command(&CMD_OPEN_ENDPOINT, endpoint, None)?;
        let answer = self.command(&CMD_READ, &[], Some(data_type))?;
        self.command(&CMD_CLOSE_ENDPOINT, endpoint, None)?;
        Ok(answer)
    }

    fn firmware(&mut self) -> Result<String, Error> {
        let answer = self.command(&CMD_GET_FIRMWARE, &[], None)?;

        Ok(format!(
            "v{}.{}.{}",
            answer[4],
            answer[5],
            u16::from(answer[6]) | (u16::from(answer[7]) << 8)
        ))
    }

    fn set_software_mode(&mut self) -> Result<(), Error> {
        self.command(&CMD_SOFTWARE_MODE, &[], None).map(|_| ())
    }

    fn set_hardware_mode(&mut self) -> Result<(), Error> {
        self.command(&CMD_HARDWARE_MODE, &[], None).map(|_| ())
    }

    fn endpoints(&mut self) -> Result<(Vec<Endpoint>, Vec<Skipped>), Error> {
        let answer = self.read_endpoint(&ENDPOINT_GET_DEVICES, DATA_TYPE_GET_DEVICES)?;

        Ok(parse_endpoints(&answer))
    }

    /// `Write` of the colour endpoint.
    fn write_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let payload = color_payload(colors);

        self.command(&CMD_CLOSE_ENDPOINT, &ENDPOINT_SET_COLOR, None)?;
        self.command(&CMD_OPEN_COLOR_ENDPOINT, &ENDPOINT_SET_COLOR, None)?;

        for (index, chunk) in payload.chunks(MAX_CHUNK).enumerate() {
            let command = if index == 0 {
                &CMD_WRITE_COLOR
            } else {
                &CMD_WRITE_COLOR_NEXT
            };

            self.command(command, chunk, None)?;
        }

        self.command(&CMD_CLOSE_ENDPOINT, &ENDPOINT_SET_COLOR, None)
            .map(|_| ())
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// What the keepalive thread needs to know.
struct KeepState {
    stop: bool,
    colors: Vec<Rgb>,
    last_write: Instant,
}

struct Shared<T: Transport> {
    hub: Mutex<Hub<T>>,
    state: Mutex<KeepState>,
    wake: Condvar,
}

struct IcueLinkDevice<T: Transport + 'static> {
    info: DeviceInfo,
    shared: Arc<Shared<T>>,
    keepalive: Option<JoinHandle<()>>,
}

impl<T: Transport + 'static> IcueLinkDevice<T> {
    fn new(info: DeviceInfo, hub: Hub<T>) -> IcueLinkDevice<T> {
        IcueLinkDevice {
            info,
            shared: Arc::new(Shared {
                hub: Mutex::new(hub),
                state: Mutex::new(KeepState {
                    stop: false,
                    colors: Vec::new(),
                    last_write: Instant::now(),
                }),
                wake: Condvar::new(),
            }),
            keepalive: None,
        }
    }

    fn start_keepalive(&mut self) {
        if self.keepalive.is_some() {
            return;
        }

        let shared = Arc::clone(&self.shared);

        self.keepalive = thread::Builder::new()
            .name("icue-link-keepalive".into())
            .spawn(move || keepalive_loop(&shared))
            .ok();
    }
}

/// Resends the last colours after `KEEPALIVE_AFTER` without a write.
fn keepalive_loop<T: Transport>(shared: &Shared<T>) {
    let mut state = lock(&shared.state);

    loop {
        if state.stop {
            return;
        }

        if state.last_write.elapsed() > KEEPALIVE_AFTER && !state.colors.is_empty() {
            let colors = state.colors.clone();

            drop(state);
            // A failed refresh is retried at the next poll
            let _ = lock(&shared.hub).write_colors(&colors);
            state = lock(&shared.state);
            state.last_write = Instant::now();
            continue;
        }

        state = shared
            .wake
            .wait_timeout(state, KEEPALIVE_POLL)
            .map(|(guard, _)| guard)
            .unwrap_or_else(|poisoned| poisoned.into_inner().0);
    }
}

impl<T: Transport + 'static> Device for IcueLinkDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        lock(&self.shared.hub).write_colors(colors)?;

        {
            let mut state = lock(&self.shared.state);

            state.colors = colors.to_vec();
            state.last_write = Instant::now();
        }

        self.start_keepalive();
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported("no such mode")),
        }
    }
}

impl<T: Transport + 'static> Drop for IcueLinkDevice<T> {
    fn drop(&mut self) {
        lock(&self.shared.state).stop = true;
        self.shared.wake.notify_all();

        if let Some(handle) = self.keepalive.take() {
            let _ = handle.join();
        }
    }
}

fn is_system_hub(info: &HidDeviceInfo) -> bool {
    info.matches(CORSAIR_VID, SYSTEM_HUB_PID)
        && info.interface_number == Some(HUB_INTERFACE)
        && info.has_usage(HUB_USAGE_PAGE, HUB_USAGE)
}

/// One id per node; a second node with the same base id gets `#2`, ...
fn assign_ids<'a>(nodes: &[&'a HidDeviceInfo]) -> Vec<(&'a HidDeviceInfo, String)> {
    let mut result: Vec<(&HidDeviceInfo, String)> = Vec::new();

    for node in nodes {
        let base = node.stable_id();
        let prefix = format!("{base}#");
        let taken = result
            .iter()
            .filter(|(_, id)| *id == base || id.starts_with(&prefix))
            .count();
        let id = if taken == 0 {
            base
        } else {
            format!("{base}#{}", taken + 1)
        };

        result.push((node, id));
    }

    result
}

fn make_info(id: String, node: &HidDeviceInfo, endpoints: &[Endpoint]) -> DeviceInfo {
    DeviceInfo {
        id,
        name: HUB_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: zone_layout(endpoints)
            .into_iter()
            .map(|(name, leds)| ZoneInfo::fixed(name, leds))
            .collect(),
    }
}

struct CorsairICueLink;

impl CorsairICueLink {
    /// OpenRGB's constructor sequence on one hub.
    fn probe(ctx: &mut DetectContext, node: &HidDeviceInfo, id: String) -> Option<Box<dyn Device>> {
        let path = node.path.display().to_string();
        let io = match node.open() {
            Ok(io) => io,
            Err(err) => {
                ctx.log(format!("cannot open {path}: {err}"));
                return None;
            }
        };
        let mut hub = Hub { io };

        match hub.firmware() {
            Ok(version) => ctx.log(format!("{path}: hub firmware {version}")),
            Err(err) => {
                ctx.log(format!("{path}: {err}"));
                return None;
            }
        }

        let software = !ctx.dry_run;

        if software {
            if let Err(err) = hub.set_software_mode() {
                ctx.log(format!("{path}: {err}"));
                return None;
            }
        }

        let result = hub.endpoints();
        let endpoints = match result {
            Ok((endpoints, skipped)) => {
                for entry in skipped {
                    match entry {
                        Skipped::Unknown { kind, model } => ctx.log(format!(
                            "{path}: unknown device type 0x{kind:02x}, model 0x{model:02x}"
                        )),
                        Skipped::NoLeds(name) => {
                            ctx.log(format!("{path}: {name} has no LEDs, skipped"))
                        }
                    }
                }

                endpoints
            }
            Err(err) => {
                ctx.log(format!("{path}: {err}"));
                Vec::new()
            }
        };

        if endpoints.is_empty() {
            ctx.log(format!("{path}: no iCUE LINK devices with LEDs found"));

            if software {
                let _ = hub.set_hardware_mode();
            }

            return None;
        }

        for endpoint in &endpoints {
            ctx.log(format!(
                "{path}: {} ({})",
                endpoint.device.name, endpoint.serial
            ));
        }

        let info = make_info(id, node, &endpoints);

        ctx.log(format!(
            "{path}: {} device(s), {} LEDs",
            endpoints.len(),
            info.led_count()
        ));
        Some(Box::new(IcueLinkDevice::new(info, hub)))
    }
}

impl Driver for CorsairICueLink {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_system_hub(info))
            .cloned()
            .collect();
        let refs: Vec<&HidDeviceInfo> = candidates.iter().collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in assign_ids(&refs) {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            if let Some(device) = CorsairICueLink::probe(ctx, node, id) {
                devices.push(device);
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let candidates: Vec<&HidDeviceInfo> = nodes.iter().filter(|node| is_system_hub(node)).collect();
    let (_, id) = assign_ids(&candidates)
        .into_iter()
        .find(|(node, _)| node.path == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(id, controller.name.clone(), colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode};
    use std::collections::VecDeque;
    use std::path::PathBuf;

    /// Records writes and answers reads from a queue (zeros when empty).
    #[derive(Clone, Default)]
    struct Script {
        writes: Arc<Mutex<Vec<Vec<u8>>>>,
        answers: Arc<Mutex<VecDeque<Vec<u8>>>>,
    }

    impl Transport for Script {
        fn write(&mut self, report: &[u8]) -> io::Result<()> {
            self.writes.lock().unwrap().push(report.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.answers.lock().unwrap().pop_front() {
                Some(answer) => {
                    buffer[..answer.len()].copy_from_slice(&answer);
                    Ok(answer.len())
                }
                None => Ok(0),
            }
        }
    }

    fn entry(kind: u8, model: u8, id: &str) -> Vec<u8> {
        let mut bytes = vec![0, 0, kind, model, 0, 0, 0, id.len() as u8];

        bytes.extend(id.bytes());
        bytes
    }

    fn device_list(slots: u8, entries: &[Vec<u8>]) -> Vec<u8> {
        let mut data = vec![0u8; 6];

        data.push(slots);
        data.extend(entries.iter().flatten());
        data.resize(READ_LEN, 0);
        data
    }

    fn node(path: &str, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: CORSAIR_VID,
            product_id: SYSTEM_HUB_PID,
            interface_number: interface,
            serial: "HUB123".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[test]
    fn table_lookups() {
        assert_eq!(find_known(0x07, 0x02).unwrap().name, "iCUE LINK H150i RGB");
        assert_eq!(find_known(0x05, 0x02).unwrap().leds, 160);
        assert!(find_known(0x0E, 0x00).unwrap().internal);
        assert!(find_known(0x99, 0x00).is_none());

        // The AIO ids that own the LCD LEDs have LEDs of their own
        assert!(KNOWN_DEVICES
            .iter()
            .filter(|d| d.kind == TYPE_AIO_H || d.kind == TYPE_AIO_TITAN)
            .all(|d| d.leds == 20));
    }

    #[test]
    fn parses_the_device_list() {
        let data = device_list(
            6,
            &[
                entry(0x02, 0x00, "FAN1"),
                entry(0x00, 0x00, ""),
                entry(0x99, 0x01, "ODD"),
                entry(0x05, 0x00, "ADAPTER"),
                entry(0x0E, 0x00, "INTERNAL"),
                entry(0x0C, 0x00, "XD5"),
            ],
        );
        let (endpoints, skipped) = parse_endpoints(&data);

        let names: Vec<&str> = endpoints.iter().map(|e| e.device.name).collect();
        assert_eq!(names, ["iCUE LINK LX RGB", "iCUE LINK XD5 ELITE"]);
        assert_eq!(endpoints[0].serial, "FAN1");
        assert_eq!(
            skipped,
            vec![
                Skipped::Unknown {
                    kind: 0x99,
                    model: 0x01
                },
                Skipped::NoLeds("iCUE LINK ADAPTER"),
            ]
        );
    }

    #[test]
    fn truncated_lists_do_not_panic() {
        assert!(parse_endpoints(&[]).0.is_empty());
        assert!(parse_endpoints(&[0; 6]).0.is_empty());

        // Claims 200 slots, carries one entry whose id is cut off
        let mut data = vec![0u8; 6];
        data.push(200);
        data.extend(entry(0x02, 0x00, "FAN1"));
        data.truncate(data.len() - 2);
        assert!(parse_endpoints(&data).0.is_empty());

        // Claims 200 slots with only one real entry
        let mut data = vec![0u8; 6];
        data.push(200);
        data.extend(entry(0x02, 0x00, "FAN1"));
        assert_eq!(parse_endpoints(&data).0.len(), 1);
    }

    #[test]
    fn zones_follow_openrgb_order() {
        let data = device_list(
            4,
            &[
                entry(0x02, 0x00, "FAN1"),
                entry(0x07, 0x02, "AIO"),
                entry(0x06, 0x00, "LCD"),
                entry(0x03, 0x00, "FAN2"),
            ],
        );
        let (endpoints, _) = parse_endpoints(&data);
        let zones = zone_layout(&endpoints);

        // The LCD has no zone of its own; it follows the AIO
        assert_eq!(
            zones,
            vec![
                ("iCUE LINK LX RGB".to_string(), 18),
                ("iCUE LINK H150i RGB".to_string(), 20),
                ("iCUE LINK COOLER PUMP LCD".to_string(), 24),
                ("iCUE LINK RX RGB MAX".to_string(), 8),
            ]
        );

        let info = make_info(
            "id".into(),
            &node("/dev/hidraw5", Some(0), 0xFF42),
            &endpoints,
        );
        assert_eq!(info.led_count(), 18 + 20 + 24 + 8);
        assert_eq!(info.kind, DeviceKind::Cooler);
    }

    #[test]
    fn command_framing() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let mut hub = Hub { io: script };

        hub.command(&CMD_OPEN_ENDPOINT, &[0x36], None).unwrap();

        let writes = writes.lock().unwrap();
        assert_eq!(writes[0].len(), WRITE_LEN);
        assert_eq!(&writes[0][..7], &[0x00, 0x00, 0x01, 0x0D, 0x01, 0x36, 0x00]);
    }

    #[test]
    fn waits_for_the_expected_data_type() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let answers = Arc::clone(&script.answers);
        let mut hub = Hub { io: script };

        // Two unrelated reports, then the one with data type 0x21
        answers.lock().unwrap().extend([
            vec![0, 0, 0, 0, 0x99],
            vec![0, 0, 0, 0, 0x98],
            vec![0, 0, 0, 0, 0x21, 0x00, 7],
        ]);

        let answer = hub.command(&CMD_READ, &[], Some([0x21, 0x00])).unwrap();

        assert_eq!(answer[4], 0x21);
        assert_eq!(answer[6], 7);
        assert_eq!(writes.lock().unwrap().len(), 1);

        // Gives up after five more reads
        let mut hub = Hub {
            io: Script::default(),
        };
        assert_eq!(
            hub.command(&CMD_READ, &[], Some([0x21, 0x00])).unwrap()[4],
            0
        );
    }

    #[test]
    fn reads_an_endpoint_in_four_steps() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let answers = Arc::clone(&script.answers);
        let mut hub = Hub { io: script };

        answers.lock().unwrap().extend([
            vec![],
            vec![],
            device_list(1, &[entry(0x02, 0x00, "FAN")]),
        ]);
        // The answer must have byte 4 == 0x21 to end the wait
        answers.lock().unwrap()[2][4] = 0x21;

        let (endpoints, _) = hub.endpoints().unwrap();
        assert_eq!(endpoints.len(), 1);

        let writes = writes.lock().unwrap();
        let commands: Vec<&[u8]> = writes.iter().map(|w| &w[3..8]).collect();
        assert_eq!(
            commands,
            [
                &[0x05, 0x01, 0x01, 0x36, 0x00][..],
                &[0x0D, 0x01, 0x36, 0x00, 0x00][..],
                &[0x08, 0x01, 0x00, 0x00, 0x00][..],
                &[0x05, 0x01, 0x01, 0x36, 0x00][..],
            ]
        );
    }

    #[test]
    fn color_payload_layout() {
        let payload = color_payload(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        // data_len = 2 colours * 3 bytes + 2 bytes of data type
        assert_eq!(payload, vec![8, 0, 0, 0, 0x12, 0x00, 1, 2, 3, 4, 5, 6]);

        let big = color_payload(&vec![Rgb::WHITE; 100]);
        assert_eq!(&big[..2], &[0x2E, 0x01]);
        assert_eq!(big.len(), 4 + 2 + 300);
    }

    #[test]
    fn color_write_sequence_single_chunk() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let mut hub = Hub { io: script };

        hub.write_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        let writes = writes.lock().unwrap();
        assert_eq!(writes.len(), 4);
        assert_eq!(&writes[0][3..7], &[0x05, 0x01, 0x01, 0x22]);
        assert_eq!(&writes[1][3..6], &[0x0D, 0x00, 0x22]);
        assert_eq!(
            &writes[2][3..15],
            &[0x06, 0x00, 5, 0, 0, 0, 0x12, 0x00, 1, 2, 3, 0]
        );
        assert_eq!(&writes[3][3..7], &[0x05, 0x01, 0x01, 0x22]);
    }

    #[test]
    fn color_write_sequence_chunks() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let mut hub = Hub { io: script };

        // 160 LEDs: 6 + 480 bytes = 1 chunk; 200 LEDs: 606 bytes = 2 chunks
        hub.write_colors(&vec![Rgb::WHITE; 160]).unwrap();
        assert_eq!(writes.lock().unwrap().len(), 4);
        writes.lock().unwrap().clear();

        hub.write_colors(&vec![Rgb::WHITE; 200]).unwrap();

        let writes = writes.lock().unwrap();
        assert_eq!(writes.len(), 5);
        assert_eq!(&writes[2][3..5], &[0x06, 0x00]);
        assert_eq!(&writes[3][3..5], &[0x07, 0x00]);
        // The first chunk is full, the second carries the 98 remaining bytes
        assert_eq!(writes[2][5 + MAX_CHUNK - 1], 0xFF);
        assert_eq!(writes[3][5 + 97], 0xFF);
        assert_eq!(writes[3][5 + 98], 0x00);
        assert_eq!(&writes[4][3..7], &[0x05, 0x01, 0x01, 0x22]);
    }

    #[test]
    fn firmware_and_modes() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let answers = Arc::clone(&script.answers);
        let mut hub = Hub { io: script };

        answers
            .lock()
            .unwrap()
            .push_back(vec![0, 0, 0, 0, 1, 2, 0x34, 0x01]);
        assert_eq!(hub.firmware().unwrap(), "v1.2.308");

        hub.set_software_mode().unwrap();
        hub.set_hardware_mode().unwrap();

        let writes = writes.lock().unwrap();
        assert_eq!(&writes[0][3..5], &[0x02, 0x13]);
        assert_eq!(&writes[1][3..7], &[0x01, 0x03, 0x00, 0x02]);
        assert_eq!(&writes[2][3..7], &[0x01, 0x03, 0x00, 0x01]);
    }

    #[test]
    fn oversized_commands_are_refused() {
        let mut hub = Hub {
            io: Script::default(),
        };

        assert!(hub.command(&CMD_WRITE_COLOR, &[0u8; 509], None).is_err());
        assert!(hub.command(&CMD_WRITE_COLOR, &[0u8; 508], None).is_ok());
    }

    #[test]
    fn device_writes_and_stops_its_thread() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let info = make_info("id".into(), &node("/dev/hidraw5", Some(0), 0xFF42), &[]);
        let mut device = IcueLinkDevice::new(info, Hub { io: script });

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert!(device.keepalive.is_some());
        assert_eq!(writes.lock().unwrap().len(), 4);

        // Dropping joins the keepalive thread without hanging
        drop(device);
        assert_eq!(writes.lock().unwrap().len(), 4);
    }

    #[test]
    fn direct_is_the_only_mode() {
        let script = Script::default();
        let writes = Arc::clone(&script.writes);
        let info = make_info("id".into(), &node("/dev/hidraw5", Some(0), 0xFF42), &[]);
        let mut device = IcueLinkDevice::new(info, Hub { io: script });
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].saves_automatically());

        let colors = [Rgb::new(1, 2, 3)];
        device.set_mode(0, &modes[0].defaults, &colors).unwrap();

        // Same sequence as set_colors: close, open, one data chunk, close
        let sent = writes.lock().unwrap().clone();
        assert_eq!(sent.len(), 4);
        assert_eq!(&sent[1][3..6], &[0x0D, 0x00, 0x22]);
        assert_eq!(&sent[2][3..5], &CMD_WRITE_COLOR);
        assert_eq!(&sent[2][5..], {
            let mut expected = color_payload(&colors);
            expected.resize(WRITE_LEN - 5, 0);
            expected
        });
        assert_eq!(device.shared.state.lock().unwrap().colors, colors);
        assert!(device.keepalive.is_some());
        assert!(device.set_mode(1, &modes[0].defaults, &colors).is_err());
    }

    #[test]
    fn detector_matches_interface_and_usage() {
        assert!(is_system_hub(&node("/dev/hidraw5", Some(0), 0xFF42)));
        assert!(!is_system_hub(&node("/dev/hidraw5", Some(1), 0xFF42)));
        assert!(!is_system_hub(&node("/dev/hidraw5", Some(0), 0xFF43)));
        assert!(!is_system_hub(&node("/dev/hidraw5", None, 0xFF42)));
    }

    #[test]
    fn import_maps_the_hub() {
        let nodes = vec![node("/dev/hidraw5", Some(0), 0xFF42)];
        let controller = OpenRgbController {
            name: "Corsair iCUE Link System Hub".into(),
            vendor: "Corsair".into(),
            description: "iCUE Link Device".into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 2, 3); 26],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:1b1c:0c3f:HUB123");
        assert_eq!(config.colors.len(), 26);

        let other = OpenRgbController {
            description: "Something".into(),
            ..controller
        };
        assert!(import_with(&other, &nodes).is_none());
    }
}
