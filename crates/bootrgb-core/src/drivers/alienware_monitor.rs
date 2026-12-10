// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Alienware monitors with a lit logo, number and power button (AW3225QF
//! and AW3423DWF) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/AlienwareMonitorController`
//! (Adam Honse and Ferréol DUBOIS COLI, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): `AlienwareMonitorController`
//! (AW3225QF) and `AlienwareAW3423DWFController`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR` (vendor and product id only, any
//! interface or usage) for 187c:1013 (AW3225QF) and 187c:100e (AW3423DWF).
//! OpenRGB creates one controller per matching hidraw node. So does this
//! driver: the node that exposes the vendor usage 0xFFDA/0x00DA (defined
//! but unused in OpenRGB's detector) comes first and gets the plain id, any
//! further node of the same monitor gets `#2`, `#3`, ... Only configured
//! devices are ever written to.
//!
//! Detection only opens the node. OpenRGB's AW3225QF controller sends its
//! three initialisation packets from the constructor; this driver sends
//! them lazily before the first colour write instead, so detection is
//! read-only. The AW3423DWF needs no initialisation.
//!
//! # Zones
//!
//! Three single-LED zones: `Logo` (LED 0x01), `Number` (0x02) and
//! `Power Button` (0x08). OpenRGB's only mode is Direct. When all three
//! colours are equal the ALL target 0x0B sets them with one packet.
//!
//! # Protocol
//!
//! AW3225QF: 65 byte output reports (report id 0, filled with 0xFF)
//! `92 37 0A 00 51 87 D0 04 <led> <r> <g> <b> 64 <checksum>`, the checksum
//! is 110 xor bytes 5..=13 of the report; 50 ms after every packet.
//!
//! AW3423DWF: 193 byte output reports (report id 0 plus a 192 byte frame).
//! Every colour write first logs in: send `40 E1 01`, read the 17 byte
//! answer with a `GET_REPORT(input)` request, derive an 8 byte key from the
//! answer and OpenRGB's constant OEM key, send `40 E1 02` with the key at
//! offset 64. Then the colour frame (`40 C6 ...`, payload at offset 64:
//! `51 87 D0 04 <led> <r> <g> <b> 64 <led2>`) follows and the driver waits
//! 200 ms. If the answer to the login request is missing or short, nothing
//! more is sent (OpenRGB would continue with a zero answer).
//!
//! Nothing is saved to the monitor; both models are direct-only.
//!
//! # Modes
//!
//! Both OpenRGB controllers have exactly one mode, `Direct` (value 0, per-LED
//! colours), whose `DeviceUpdateMode` sends nothing by itself; this driver
//! lists it and runs it like `set_colors`.

use std::collections::HashMap;
use std::io;
use std::thread::sleep;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "Alienware";
const ALIENWARE_VID: u16 = 0x187C;
const USAGE_PAGE: u16 = 0xFFDA;
const USAGE: u16 = 0x00DA;

/// OpenRGB leaves the value of the only mode at its default.
const MODE_DIRECT: u32 = 0;

const LED_LOGO: u8 = 0x01;
const LED_NUMBER: u8 = 0x02;
const LED_POWER_BUTTON: u8 = 0x08;
const LED_ALL: u8 = 0x0B;
const LEDS: [(u8, &str); 3] = [
    (LED_LOGO, "Logo"),
    (LED_NUMBER, "Number"),
    (LED_POWER_BUTTON, "Power Button"),
];

const AW3225QF_PACKET_LEN: usize = 65;
const AW3225QF_DELAY: Duration = Duration::from_millis(50);

const AW3423DWF_FRAME_LEN: usize = 192;
const AW3423DWF_DELAY: Duration = Duration::from_millis(200);
/// Length of the login answer including the report id byte.
const AW3423DWF_ANSWER_REPORT_LEN: usize = 193;
const AW3423DWF_ANSWER_LEN: usize = 17;
const AW3423DWF_OEM_KEY: [u8; 12] = [
    0xF5, 0x3F, 0xC1, 0x39, 0x44, 0x3A, 0x31, 0x79, 0x0D, 0xB1, 0x82, 0x76,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    Aw3225qf,
    Aw3423dwf,
}

/// One monitor the OpenRGB detectors register.
struct Model {
    /// `Driver::name()`.
    driver: &'static str,
    /// OpenRGB detector and controller name.
    name: &'static str,
    description: &'static str,
    product_id: u16,
    protocol: Protocol,
}

const MODELS: [Model; 2] = [
    Model {
        driver: "alienware_monitor_aw3225qf",
        name: "Alienware AW3225QF",
        description: "Alienware Monitor",
        product_id: 0x1013,
        protocol: Protocol::Aw3225qf,
    },
    Model {
        driver: "alienware_monitor_aw3423dwf",
        name: "Alienware AW3423DWF",
        description: "Alienware AW3423DWF Monitor Device",
        product_id: 0x100E,
        protocol: Protocol::Aw3423dwf,
    },
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    MODELS
        .iter()
        .map(|model| {
            Box::new(AlienwareMonitor {
                name: model.driver,
                model,
            }) as Box<dyn Driver>
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// The AW3225QF checksum: 110 xor bytes 5..=13.
fn aw3225qf_checksum(packet: &[u8; AW3225QF_PACKET_LEN]) -> u8 {
    packet[5..=13].iter().fold(110, |sum, byte| sum ^ byte)
}

fn aw3225qf_color_packet(led: u8, color: Rgb) -> [u8; AW3225QF_PACKET_LEN] {
    let mut packet = [0xFF; AW3225QF_PACKET_LEN];
    packet[0] = 0x00;
    packet[1] = 0x92;
    packet[2] = 0x37;
    packet[3] = 0x0A;
    packet[4] = 0x00;
    packet[5] = 0x51;
    packet[6] = 0x87;
    packet[7] = 0xD0;
    packet[8] = 0x04;
    packet[9] = led;
    packet[10] = color.r;
    packet[11] = color.g;
    packet[12] = color.b;
    packet[13] = 0x64;
    packet[14] = aw3225qf_checksum(&packet);
    packet
}

fn aw3225qf_init_packets() -> [[u8; AW3225QF_PACKET_LEN]; 3] {
    let mut first = [0xFF; AW3225QF_PACKET_LEN];
    first[..5].copy_from_slice(&[0x00, 0x95, 0x00, 0x00, 0x00]);

    let mut second = [0xFF; AW3225QF_PACKET_LEN];
    second[..13].copy_from_slice(&[
        0x00, 0x92, 0x37, 0x08, 0x00, 0x51, 0x85, 0x01, 0xFE, 0x03, 0x00, 0x06, 0x40,
    ]);

    let mut third = [0x00; AW3225QF_PACKET_LEN];
    third[..4].copy_from_slice(&[0x00, 0x93, 0x37, 0x12]);

    [first, second, third]
}

/// A 193 byte output report: report id 0 and the 192 byte frame.
fn aw3423dwf_report(frame: &[u8; AW3423DWF_FRAME_LEN]) -> [u8; AW3423DWF_FRAME_LEN + 1] {
    let mut report = [0u8; AW3423DWF_FRAME_LEN + 1];
    report[1..].copy_from_slice(frame);
    report
}

fn aw3423dwf_login_request() -> [u8; AW3423DWF_FRAME_LEN] {
    let mut frame = [0u8; AW3423DWF_FRAME_LEN];
    frame[0] = 0x40;
    frame[1] = 0xE1;
    frame[2] = 0x01;
    frame
}

fn aw3423dwf_login(key: &[u8; 8]) -> [u8; AW3423DWF_FRAME_LEN] {
    let mut frame = [0u8; AW3423DWF_FRAME_LEN];
    frame[0] = 0x40;
    frame[1] = 0xE1;
    frame[2] = 0x02;
    frame[64..72].copy_from_slice(key);
    frame
}

/// The second LED code of the colour frame (OpenRGB `led_id_2`).
fn aw3423dwf_second_led(led: u8) -> u8 {
    match led {
        LED_LOGO => 0xF6,
        LED_NUMBER => 0xF5,
        LED_POWER_BUTTON => 0xFF,
        _ => 0xFC,
    }
}

fn aw3423dwf_color_frame(led: u8, color: Rgb) -> [u8; AW3423DWF_FRAME_LEN] {
    let mut frame = [0u8; AW3423DWF_FRAME_LEN];
    frame[0] = 0x40;
    frame[1] = 0xC6;
    frame[6] = 0x0A;
    frame[8] = 0x6E;
    frame[10] = 0x82;
    frame[64] = 0x51;
    frame[65] = 0x87;
    frame[66] = 0xD0;
    frame[67] = 0x04;
    frame[68] = led;
    frame[69] = color.r;
    frame[70] = color.g;
    frame[71] = color.b;
    frame[72] = 0x64;
    frame[73] = aw3423dwf_second_led(led);
    frame
}

/// OpenRGB `GenerateKey`: the constant OEM key is folded into an 8 byte
/// base, which is mixed with 8 bytes of the 17 byte login answer chosen by
/// the parity of `answer[0] << 8 | answer[15]`.
fn aw3423dwf_key(answer: &[u8; AW3423DWF_ANSWER_LEN]) -> [u8; 8] {
    let oem = &AW3423DWF_OEM_KEY;
    let mut key = [0u8; 8];
    let mut key_index = 0;
    let mut oem_index = 0;

    while oem_index < oem.len() && key_index < key.len() {
        let sub_len = usize::from((oem[oem_index] & 1) + ((oem[oem_index] & 0x10) >> 4));

        for _ in 0..sub_len {
            if key_index >= key.len() {
                break;
            }

            let next = oem.get(oem_index + 1).copied().unwrap_or(0);
            key[key_index] = next ^ oem[oem_index];
            oem_index += 1;
            key_index += 1;
        }

        oem_index += 1;
    }

    let seed = u16::from(answer[15]) | (u16::from(answer[0]) << 8);
    let mut mix = [0u8; 8];

    if seed.count_ones() % 2 != 0 {
        mix.copy_from_slice(&answer[..8]);
        let index = usize::from(answer[14] & 0x07);

        if index + 8 < answer.len() {
            mix[index] ^= answer[index + 8];
        }
    } else {
        mix.copy_from_slice(&answer[8..16]);
        let index = usize::from(answer[6] & 0x07);

        if index < answer.len() {
            mix[index] ^= answer[index];
        }
    }

    for (byte, mixed) in key.iter_mut().zip(mix) {
        *byte ^= mixed;
    }

    key
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

/// What the protocols need from a hidraw node.
trait Port: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
    fn get_input_report(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }

    fn get_input_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        HidDevice::get_input_report(self, buffer)
    }
}

fn io_error(context: &str, source: io::Error) -> Error {
    Error::io(context, source)
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct MonitorDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    protocol: Protocol,
    initialized: bool,
    pause: Duration,
}

impl<P: Port> MonitorDevice<P> {
    fn new(info: DeviceInfo, port: P, protocol: Protocol) -> MonitorDevice<P> {
        let pause = match protocol {
            Protocol::Aw3225qf => AW3225QF_DELAY,
            Protocol::Aw3423dwf => AW3423DWF_DELAY,
        };

        MonitorDevice {
            info,
            port,
            protocol,
            initialized: false,
            pause,
        }
    }

    fn write(&mut self, data: &[u8]) -> Result<(), Error> {
        self.port
            .write(data)
            .map_err(|err| io_error("alienware monitor: write failed", err))
    }

    fn pause(&self) {
        if !self.pause.is_zero() {
            sleep(self.pause);
        }
    }

    /// OpenRGB sends these from the AW3225QF constructor.
    fn initialize(&mut self) -> Result<(), Error> {
        if self.initialized || self.protocol != Protocol::Aw3225qf {
            return Ok(());
        }

        for packet in aw3225qf_init_packets() {
            self.write(&packet)?;
            self.pause();
        }

        self.initialized = true;
        Ok(())
    }

    fn login(&mut self) -> Result<(), Error> {
        self.write(&aw3423dwf_report(&aw3423dwf_login_request()))?;

        let mut buffer = [0u8; AW3423DWF_ANSWER_REPORT_LEN];
        let read = self
            .port
            .get_input_report(&mut buffer)
            .map_err(|err| io_error("alienware monitor: reading the login answer failed", err))?;

        if read < 1 + AW3423DWF_ANSWER_LEN {
            return Err(Error::protocol(format!(
                "alienware monitor: login answer has {read} bytes, expected {}",
                1 + AW3423DWF_ANSWER_LEN
            )));
        }

        let mut answer = [0u8; AW3423DWF_ANSWER_LEN];
        answer.copy_from_slice(&buffer[1..=AW3423DWF_ANSWER_LEN]);
        let key = aw3423dwf_key(&answer);
        self.write(&aw3423dwf_report(&aw3423dwf_login(&key)))
    }

    fn send_color(&mut self, led: u8, color: Rgb) -> Result<(), Error> {
        match self.protocol {
            Protocol::Aw3225qf => {
                self.write(&aw3225qf_color_packet(led, color))?;
            }
            Protocol::Aw3423dwf => {
                self.login()?;
                self.write(&aw3423dwf_report(&aw3423dwf_color_frame(led, color)))?;
            }
        }

        self.pause();
        Ok(())
    }
}

impl<P: Port> Device for MonitorDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LEDS.len() {
            return Err(Error::config(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                LEDS.len(),
                colors.len()
            )));
        }

        self.initialize()?;

        // One packet through the ALL target when the colours agree
        if colors.iter().all(|color| *color == colors[0]) {
            return self.send_color(LED_ALL, colors[0]);
        }

        for ((led, _), color) in LEDS.iter().zip(colors) {
            self.send_color(*led, *color)?;
        }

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
            _ => Err(Error::unsupported(format!(
                "{}: no such mode",
                self.info.name
            ))),
        }
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// `id` for each node: the plain stable id for the first node of a monitor,
/// `#2`, `#3`, ... for the others.
fn assign_ids(nodes: Vec<&HidDeviceInfo>) -> Vec<(&HidDeviceInfo, String)> {
    let mut seen: HashMap<String, usize> = HashMap::new();

    nodes
        .into_iter()
        .map(|node| {
            let base = node.stable_id();
            let count = seen.entry(base.clone()).or_insert(0);
            *count += 1;
            let id = if *count == 1 {
                base
            } else {
                format!("{base}#{count}")
            };
            (node, id)
        })
        .collect()
}

/// The nodes of `model` with their ids, the nodes with the vendor usage
/// first.
fn candidates<'a>(nodes: &'a [HidDeviceInfo], model: &Model) -> Vec<(&'a HidDeviceInfo, String)> {
    let mut matching: Vec<&HidDeviceInfo> = nodes
        .iter()
        .filter(|node| node.matches(ALIENWARE_VID, model.product_id))
        .collect();
    matching.sort_by_key(|node| !node.has_usage(USAGE_PAGE, USAGE));
    assign_ids(matching)
}

fn device_info(model: &Model, node: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: model.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: model.driver.to_string(),
        zones: LEDS
            .iter()
            .map(|(_, name)| ZoneInfo::fixed(*name, 1))
            .collect(),
    }
}

struct AlienwareMonitor {
    /// `Driver::name()`, the model's driver name.
    name: &'static str,
    model: &'static Model,
}

impl Driver for AlienwareMonitor {
    fn name(&self) -> &'static str {
        self.name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in candidates(&nodes, self.model) {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    let info = device_info(self.model, node, id);
                    devices.push(Box::new(MonitorDevice::new(
                        info,
                        port,
                        self.model.protocol,
                    )));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.model, controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller of `model` to the id of the node its location
/// names on the running system.
fn import_with(
    model: &Model,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR
        || controller.name != model.name
        || controller.description != model.description
    {
        return None;
    }

    let path = controller.hid_path()?;
    let (_, id) = candidates(nodes, model)
        .into_iter()
        .find(|(node, _)| node.path.as_os_str() == path)?;
    let colors = controller.effective_colors();

    if colors.len() != LEDS.len() {
        return None;
    }

    Some(DeviceConfig::new(id, model.name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Mock {
        writes: Vec<Vec<u8>>,
        answer: Vec<u8>,
    }

    impl Port for Mock {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }

        fn get_input_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            let len = self.answer.len().min(buffer.len());
            buffer[..len].copy_from_slice(&self.answer[..len]);
            Ok(len)
        }
    }

    fn device(protocol: Protocol, mock: Mock) -> MonitorDevice<Mock> {
        let model = &MODELS[usize::from(protocol == Protocol::Aw3423dwf)];
        let node = node(0x1013, "/dev/hidraw3", 0xFFDA);
        let mut device = MonitorDevice::new(device_info(model, &node, "id".into()), mock, protocol);
        device.pause = Duration::ZERO;
        device
    }

    fn node(product_id: u16, path: &str, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: ALIENWARE_VID,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-2/input{}", path.len() % 3),
            usages: vec![HidUsage { page, usage: USAGE }],
        }
    }

    #[test]
    fn direct_is_the_only_mode() {
        for protocol in [Protocol::Aw3225qf, Protocol::Aw3423dwf] {
            let dev = device(protocol, Mock::default());
            let modes = dev.modes();
            assert!(check_modes(&modes).is_empty());
            assert_eq!(modes.len(), 1);
            assert_eq!(modes[0].name, "Direct");
            assert_eq!(modes[0].value, 0);
            assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        }
    }

    #[test]
    fn direct_mode_sends_the_same_as_set_colors() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let mut direct = device(Protocol::Aw3225qf, Mock::default());
        let mut plain = device(Protocol::Aw3225qf, Mock::default());
        let settings = direct.modes()[0].settings(&ModeChoice::new("Direct"));
        direct.set_mode(0, &settings, &colors).unwrap();
        plain.set_colors(&colors).unwrap();
        assert_eq!(direct.port.writes, plain.port.writes);
        assert!(direct.set_mode(1, &settings, &colors).is_err());
    }

    #[test]
    fn aw3225qf_packet_layout() {
        let packet = aw3225qf_color_packet(LED_LOGO, Rgb::new(1, 2, 3));
        assert_eq!(packet.len(), 65);
        assert_eq!(
            packet[..15],
            [0x00, 0x92, 0x37, 0x0A, 0x00, 0x51, 0x87, 0xD0, 0x04, 0x01, 1, 2, 3, 0x64, 0x09]
        );
        assert!(packet[15..].iter().all(|&byte| byte == 0xFF));
    }

    #[test]
    fn aw3225qf_checksum_matches_openrgb() {
        // 110 ^ 0x51 ^ 0x87 ^ 0xD0 ^ 0x04 ^ 0x01 ^ 1 ^ 2 ^ 3 ^ 0x64
        let mut sum = 110u8;
        for byte in [0x51, 0x87, 0xD0, 0x04, 0x01, 1, 2, 3, 0x64] {
            sum ^= byte;
        }
        assert_eq!(sum, 0x09);
    }

    #[test]
    fn aw3225qf_init_packets_layout() {
        let [first, second, third] = aw3225qf_init_packets();
        assert_eq!(first[..6], [0x00, 0x95, 0, 0, 0, 0xFF]);
        assert_eq!(
            second[..14],
            [0x00, 0x92, 0x37, 0x08, 0x00, 0x51, 0x85, 0x01, 0xFE, 0x03, 0x00, 0x06, 0x40, 0xFF]
        );
        assert_eq!(third[..5], [0x00, 0x93, 0x37, 0x12, 0x00]);
        assert!(third.iter().skip(4).all(|&byte| byte == 0));
    }

    #[test]
    fn aw3225qf_initializes_once_and_batches_equal_colours() {
        let mut dev = device(Protocol::Aw3225qf, Mock::default());
        dev.set_colors(&[Rgb::new(9, 8, 7); 3]).unwrap();
        assert_eq!(dev.port.writes.len(), 4);
        assert_eq!(dev.port.writes[0][1], 0x95);
        assert_eq!(dev.port.writes[3][9], LED_ALL);
        assert_eq!(dev.port.writes[3][10..13], [9, 8, 7]);

        dev.port.writes.clear();
        dev.set_colors(&[Rgb::new(1, 0, 0), Rgb::new(0, 1, 0), Rgb::new(0, 0, 1)])
            .unwrap();
        let leds: Vec<u8> = dev.port.writes.iter().map(|write| write[9]).collect();
        assert_eq!(leds, [LED_LOGO, LED_NUMBER, LED_POWER_BUTTON]);
        assert!(dev.set_colors(&[Rgb::BLACK]).is_err());
    }

    #[test]
    fn aw3423dwf_key_for_even_parity_answer() {
        // Base key from the OEM key: ca fe 7d 7e 48 74 33 f4
        let mut answer = [0u8; 17];
        answer[8..16].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 3]);
        // answer[0] << 8 | answer[15] = 3, even parity: mix = answer[8..16],
        // index = answer[6] & 7 = 0, mix[0] ^= answer[0] (zero)
        let key = aw3423dwf_key(&answer);
        assert_eq!(
            key,
            [
                0xCA ^ 1,
                0xFE ^ 2,
                0x7D ^ 3,
                0x7E ^ 4,
                0x48 ^ 5,
                0x74 ^ 6,
                0x33 ^ 7,
                0xF4 ^ 3
            ]
        );
    }

    #[test]
    fn aw3423dwf_key_for_odd_parity_answer() {
        let mut answer = [0u8; 17];
        answer[..8].copy_from_slice(&[0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80]);
        answer[15] = 0x03; // 0x1003 has three bits set: odd parity
        answer[14] = 0x02; // index 2: mix[2] ^= answer[10]
        answer[10] = 0x0F;
        let key = aw3423dwf_key(&answer);
        assert_eq!(key[0], 0xCA ^ 0x10);
        assert_eq!(key[2], 0x7D ^ 0x30 ^ 0x0F);
        assert_eq!(key[7], 0xF4 ^ 0x80);
    }

    #[test]
    fn aw3423dwf_logs_in_before_every_colour() {
        let mut answer = vec![0u8; 193];
        answer[9..17].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
        let mut dev = device(
            Protocol::Aw3423dwf,
            Mock {
                answer,
                ..Mock::default()
            },
        );
        dev.set_colors(&[Rgb::new(5, 6, 7); 3]).unwrap();

        let writes = &dev.port.writes;
        assert_eq!(writes.len(), 3);
        assert!(writes.iter().all(|write| write.len() == 193));
        assert_eq!(writes[0][..4], [0x00, 0x40, 0xE1, 0x01]);
        assert_eq!(writes[1][..4], [0x00, 0x40, 0xE1, 0x02]);
        assert_eq!(writes[1][65..73].len(), 8);
        assert_eq!(writes[2][..3], [0x00, 0x40, 0xC6]);
        // Frame offsets are shifted by the report id
        assert_eq!(
            writes[2][65..75],
            [0x51, 0x87, 0xD0, 0x04, 0x0B, 5, 6, 7, 0x64, 0xFC]
        );
    }

    #[test]
    fn aw3423dwf_second_led_codes() {
        assert_eq!(aw3423dwf_second_led(LED_LOGO), 0xF6);
        assert_eq!(aw3423dwf_second_led(LED_NUMBER), 0xF5);
        assert_eq!(aw3423dwf_second_led(LED_POWER_BUTTON), 0xFF);
        assert_eq!(aw3423dwf_second_led(LED_ALL), 0xFC);
    }

    #[test]
    fn aw3423dwf_short_answer_sends_nothing_more() {
        let mut dev = device(
            Protocol::Aw3423dwf,
            Mock {
                answer: vec![0; 5],
                ..Mock::default()
            },
        );
        assert!(dev.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert_eq!(dev.port.writes.len(), 1);
    }

    #[test]
    fn candidates_prefer_the_vendor_usage_and_number_duplicates() {
        let mut other = node(0x1013, "/dev/hidraw4", 0x0001);
        other.physical_path = "usb-0000:0d:00.0-2/input1".into();
        let mut vendor = node(0x1013, "/dev/hidraw5", USAGE_PAGE);
        vendor.physical_path = "usb-0000:0d:00.0-2/input2".into();
        let unrelated = node(0x100E, "/dev/hidraw6", USAGE_PAGE);
        let nodes = vec![other, vendor, unrelated];

        let found = candidates(&nodes, &MODELS[0]);
        assert_eq!(found.len(), 2);
        assert_eq!(found[0].0.path, PathBuf::from("/dev/hidraw5"));
        assert_eq!(found[0].1, "hid:187c:1013:usb-0000:0d:00.0-2");
        assert_eq!(found[1].1, "hid:187c:1013:usb-0000:0d:00.0-2#2");
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![node(0x100E, "/dev/hidraw7", USAGE_PAGE)];
        let controller = OpenRgbController {
            name: "Alienware AW3423DWF".into(),
            vendor: "Alienware".into(),
            description: "Alienware AW3423DWF Monitor Device".into(),
            location: "HID: /dev/hidraw7".into(),
            colors: vec![Rgb::new(1, 2, 3); 3],
            ..OpenRgbController::default()
        };

        let config = import_with(&MODELS[1], &controller, &nodes).unwrap();
        assert!(config.id.starts_with("hid:187c:100e:"));
        assert_eq!(config.colors.len(), 3);
        assert!(import_with(&MODELS[0], &controller, &nodes).is_none());
    }

    #[test]
    fn driver_names_are_distinct() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(
            names,
            ["alienware_monitor_aw3225qf", "alienware_monitor_aw3423dwf"]
        );
    }
}
