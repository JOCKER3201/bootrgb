// SPDX-License-Identifier: GPL-2.0-or-later
//
//! FanBus fan controllers on a serial port.
//!
//! Ported from OpenRGB release 1.1 `Controllers/FanBusController` (Adam
//! Honse, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `FanBusInterface` (the serial framing and the address scan),
//! `FanBusController` (the colour registers) and the "Fan LEDs" zone of
//! `RGBController_FanBus`.
//!
//! FanBus devices cannot be found without knowing the port; OpenRGB reads
//! it from its settings (`FanBusDevices.devices[].port`). This driver reads
//! the same field from the bootrgb configuration file.
//!
//! # Configuration
//!
//! The system configuration (`/etc/bootrgb/config.json`) is tried first, then
//! the user configuration; the first file that has the key wins (the same
//! rule as the other drivers with configured endpoints). The key is
//! `network.fanbus`, a list of serial ports; an entry is either the port as
//! a string or an object with a `port` member:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "network": {
//!     "fanbus": [
//!       { "port": "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0" }
//!     ]
//!   }
//! }
//! ```
//!
//! Use a `/dev/serial/by-id/...` path: `/dev/ttyUSBn` numbers change
//! between boots and the port is part of the device id.
//!
//! # Protocol
//!
//! 38400 baud, 8N1. Every message is five bytes, `[command, register,
//! device address, value, 0xFF]` with command 0 = write and 1 = read.
//! Detection first drains the receive queue, sends a lone `0xFF` and waits
//! 10 ms: when that byte comes back the line is half duplex (everything
//! sent is echoed). Then every address from 0x03 to 0xFE is asked for
//! register 0; a device is present when it answers (half duplex: five echo
//! bytes plus the value, full duplex: the value alone).
//!
//! A device has four RGB LEDs. `set_colors` writes red, green and blue of
//! LED `n` to registers `0x10 + 3n`, `0x11 + 3n` and `0x12 + 3n` and then
//! `1` to register `0x0C` (latch), as one 65 byte burst. OpenRGB's
//! "Direct" mode (value 0, per-LED colours, no parameters) is the only mode,
//! and `set_mode` sends the same burst; nothing is ever stored.
//!
//! # Differences from OpenRGB
//!
//! - Every address that answers is accepted. OpenRGB stores the answer in
//!   a signed `char` and drops devices that answer with 0x80 or more on
//!   x86.
//! - Pending input is drained before every read request, so the echo of an
//!   earlier write cannot be taken for an answer on a half duplex line.
//!
//! # Serial ports
//!
//! The port is opened `O_RDWR | O_NOCTTY | O_NDELAY` and locked with an
//! advisory exclusive lock like OpenRGB; a port locked by another process
//! is skipped. The line (8N1, raw, no flow control, 38400 baud) is set up
//! by running `stty` on the opened descriptor, since the core has no
//! termios layer and this module must not add `unsafe`; `stty` must be
//! present where bootrgb runs. The port is claimed as `tty:<port>`, the
//! same resource the `serial_led_strip` driver claims. The `O_NOCTTY` and
//! `O_NDELAY` values are those of the generic Linux ABI (x86, ARM, RISC-V,
//! PowerPC, s390x).
//!
//! # Detection writes
//!
//! Detection sends a lone `0xFF` and read requests (command 1); it never
//! sends a write command. That is the same as OpenRGB and does not depend
//! on `dry_run`.
//!
//! Device ids: `fanbus:<port>:0x<address>`.

use std::fs::{self, File, OpenOptions};
use std::io::{self, ErrorKind, Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread::sleep;
use std::time::{Duration, Instant};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "fanbus";
const DEVICE_NAME: &str = "FanBus Device";
const VENDOR: &str = "FanBus";
const CONFIG_KEY: &str = "fanbus";
const ZONE_NAME: &str = "Fan LEDs";

const BAUD: u32 = 38400;
const O_NOCTTY: i32 = 0o400;
const O_NDELAY: i32 = 0o4000;
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);

/// OpenRGB waits this long after every request.
const SETTLE: Duration = Duration::from_millis(10);
const FIRST_ADDRESS: u8 = 0x03;
const LAST_ADDRESS: u8 = 0xFE;
const LED_COUNT: usize = 4;

const COMMAND_WRITE: u8 = 0x00;
const COMMAND_READ: u8 = 0x01;
const TERMINATOR: u8 = 0xFF;
const REG_ID: u8 = 0x00;
const REG_LATCH: u8 = 0x0C;
const REG_FIRST_COLOR: u8 = 0x10;

/// The `RGBController_FanBus` constructor: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

/// The LED names OpenRGB gives the four LEDs.
pub const LED_NAMES: [&str; LED_COUNT] = ["LED 0", "LED 1", "LED 2", "LED 3"];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(FanBusDriver { ports: None })]
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// The ports of a configuration document, or `None` when it has no
/// `network.fanbus` list. Invalid entries go to `problems`.
fn ports_from_config(root: &Value, problems: &mut Vec<String>) -> Option<Vec<String>> {
    let list = root.get("network")?.get(CONFIG_KEY)?.as_array()?;
    let mut ports = Vec::new();

    for (index, entry) in list.iter().enumerate() {
        let port = entry
            .as_str()
            .or_else(|| entry.get("port").and_then(Value::as_str))
            .filter(|port| !port.is_empty());

        match port {
            Some(port) if !ports.iter().any(|known| known == port) => ports.push(port.to_string()),
            Some(_) => {}
            None => problems.push(format!("entry {}: no `port`", index + 1)),
        }
    }

    Some(ports)
}

/// The ports of the first configuration file that lists some, system
/// configuration before the user's.
fn load_ports(problems: &mut Vec<String>) -> Vec<String> {
    let paths = [config::system_config_path()]
        .into_iter()
        .chain(config::user_config_path());

    for path in paths {
        let text = match fs::read_to_string(&path) {
            Ok(text) => text,
            Err(err) if err.kind() == ErrorKind::NotFound => continue,
            Err(err) => {
                problems.push(format!("cannot read {}: {err}", path.display()));
                continue;
            }
        };

        match json::parse(&text) {
            Ok(root) => {
                if let Some(ports) = ports_from_config(&root, problems) {
                    return ports;
                }
            }
            Err(err) => problems.push(format!("{}: {err}", path.display())),
        }
    }

    Vec::new()
}

// ---------------------------------------------------------------------------
// The serial line
// ---------------------------------------------------------------------------

/// A byte pipe to the bus; the real one is a tty, tests use a model.
trait Port: Send {
    /// Reads what is available; 0 when nothing is.
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize>;

    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()>;

    fn pause(&mut self, duration: Duration) {
        sleep(duration);
    }
}

struct TtyPort {
    file: File,
}

impl Port for TtyPort {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        loop {
            match self.file.read(buffer) {
                Ok(count) => return Ok(count),
                Err(err) if err.kind() == ErrorKind::WouldBlock => return Ok(0),
                Err(err) if err.kind() == ErrorKind::Interrupted => {}
                Err(err) => return Err(err),
            }
        }
    }

    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        // The port is non-blocking (O_NDELAY): wait while its buffer is full
        let deadline = Instant::now() + WRITE_TIMEOUT;
        let mut rest = bytes;

        while !rest.is_empty() {
            match self.file.write(rest) {
                Ok(0) => return Err(ErrorKind::WriteZero.into()),
                Ok(written) => rest = &rest[written..],
                Err(err) if err.kind() == ErrorKind::WouldBlock => {
                    if Instant::now() >= deadline {
                        return Err(ErrorKind::TimedOut.into());
                    }

                    sleep(Duration::from_millis(1));
                }
                Err(err) if err.kind() == ErrorKind::Interrupted => {}
                Err(err) => return Err(err),
            }
        }

        Ok(())
    }
}

/// The `stty` arguments equivalent to OpenRGB's `TCSETS2` setup: 8N1, no
/// flow control, raw, no echo, no waiting reads, 38400 baud.
fn stty_arguments() -> Vec<String> {
    [
        "raw", "-echo", "-echoe", "-echonl", "-iexten", "cs8", "-parenb", "-cstopb", "-crtscts",
        "clocal", "cread", "min", "0", "time", "0",
    ]
    .iter()
    .map(|argument| argument.to_string())
    .chain(std::iter::once(BAUD.to_string()))
    .collect()
}

/// Opens and configures a serial port like OpenRGB's `serial_port`.
fn open_serial(port: &str) -> Result<File, String> {
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(O_NOCTTY | O_NDELAY)
        .open(port)
        .map_err(|err| format!("cannot open {port}: {err}"))?;

    file.try_lock()
        .map_err(|err| format!("cannot lock {port}: {err}"))?;

    let stdin = file
        .try_clone()
        .map_err(|err| format!("cannot duplicate {port}: {err}"))?;
    let status = Command::new("stty")
        .args(stty_arguments())
        .stdin(Stdio::from(stdin))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map_err(|err| format!("cannot run stty to set up {port}: {err}"))?;

    if !status.success() {
        return Err(format!("stty could not set {BAUD} baud, 8N1 on {port}"));
    }

    Ok(file)
}

// ---------------------------------------------------------------------------
// Protocol
// ---------------------------------------------------------------------------

/// `[command, register, device address, value, 0xFF]`.
fn message(command: u8, address: u8, register: u8, value: u8) -> [u8; 5] {
    [command, register, address, value, TERMINATOR]
}

/// The burst `set_colors` sends: three colour registers per LED, then the
/// latch.
fn color_frame(address: u8, colors: &[Rgb]) -> Vec<u8> {
    let mut frame = Vec::with_capacity((colors.len() * 3 + 1) * 5);

    for (index, color) in colors.iter().enumerate() {
        let register = REG_FIRST_COLOR + (index as u8) * 3;

        for (offset, value) in [color.r, color.g, color.b].into_iter().enumerate() {
            frame.extend(message(
                COMMAND_WRITE,
                address,
                register + offset as u8,
                value,
            ));
        }
    }

    frame.extend(message(COMMAND_WRITE, address, REG_LATCH, 0x01));
    frame
}

struct Interface<P: Port> {
    port: P,
    half_duplex: bool,
}

impl<P: Port> Interface<P> {
    /// Drains the line and finds out whether it echoes.
    fn new(mut port: P) -> io::Result<Interface<P>> {
        let mut buffer = [0u8; 6];

        Interface::drain(&mut port)?;
        port.write_all(&[TERMINATOR])?;
        port.pause(SETTLE);
        let half_duplex = port.read(&mut buffer[..1])? > 0;

        Ok(Interface { port, half_duplex })
    }

    fn drain(port: &mut P) -> io::Result<()> {
        let mut buffer = [0u8; 6];

        // A line that never stops talking is not a FanBus
        for _ in 0..1024 {
            if port.read(&mut buffer)? == 0 {
                return Ok(());
            }
        }

        Err(io::Error::new(
            ErrorKind::InvalidData,
            "the line does not stop sending",
        ))
    }

    /// Register `register` of the device at `address`; `None` when nothing
    /// answers.
    fn read_register(&mut self, address: u8, register: u8) -> io::Result<Option<u8>> {
        Interface::drain(&mut self.port)?;
        self.port
            .write_all(&message(COMMAND_READ, address, register, 0x00))?;
        self.port.pause(SETTLE);

        let wanted = if self.half_duplex { 6 } else { 1 };
        let mut answer = [0u8; 6];
        let mut have = 0;

        while have < wanted {
            let count = self.port.read(&mut answer[have..wanted])?;

            if count == 0 {
                break;
            }

            have += count;
        }

        Ok((have == wanted).then(|| answer[wanted - 1]))
    }

    /// The addresses that answer a read of register 0.
    fn scan(&mut self) -> io::Result<Vec<u8>> {
        let mut found = Vec::new();

        for address in FIRST_ADDRESS..=LAST_ADDRESS {
            if self.read_register(address, REG_ID)?.is_some() {
                found.push(address);
            }
        }

        Ok(found)
    }

    fn send(&mut self, frame: &[u8]) -> io::Result<()> {
        self.port.write_all(frame)?;

        // Let the burst leave the UART (ten bits per byte)
        let bits = frame.len() as u64 * 10;
        self.port
            .pause(Duration::from_micros(bits * 1_000_000 / u64::from(BAUD)));

        if self.half_duplex {
            Interface::drain(&mut self.port)?;
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct FanBusDevice<P: Port> {
    info: DeviceInfo,
    interface: Arc<Mutex<Interface<P>>>,
    address: u8,
}

impl<P: Port> Device for FanBusDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let frame = color_frame(self.address, colors);
        let mut interface = self
            .interface
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());

        interface
            .send(&frame)
            .map_err(|err| Error::io(format!("{}: write failed", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index >= mode_list().len() {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        }

        self.set_colors(colors)
    }
}

fn device_id(port: &str, address: u8) -> String {
    format!("fanbus:{port}:0x{address:02x}")
}

fn device_info(port: &str, address: u8) -> DeviceInfo {
    DeviceInfo {
        id: device_id(port, address),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: format!("FanBus: {port}:{address}"),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, LED_COUNT)],
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// Scans one opened port and builds the devices on it.
fn probe_port<P: Port + 'static>(
    ctx: &mut DetectContext,
    name: &str,
    port: P,
) -> Vec<Box<dyn Device>> {
    let mut interface = match Interface::new(port) {
        Ok(interface) => interface,
        Err(err) => {
            ctx.log(format!("{name}: cannot talk to the port: {err}"));
            return Vec::new();
        }
    };

    let addresses = match interface.scan() {
        Ok(addresses) => addresses,
        Err(err) => {
            ctx.log(format!("{name}: scan failed: {err}"));
            return Vec::new();
        }
    };

    let interface = Arc::new(Mutex::new(interface));

    addresses
        .into_iter()
        .map(|address| {
            Box::new(FanBusDevice {
                info: device_info(name, address),
                interface: Arc::clone(&interface),
                address,
            }) as Box<dyn Device>
        })
        .collect()
}

struct FanBusDriver {
    /// Fixed ports for tests; `None` reads the configuration files.
    ports: Option<Vec<String>>,
}

impl Driver for FanBusDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut problems = Vec::new();
        let ports = match &self.ports {
            Some(ports) => ports.clone(),
            None => load_ports(&mut problems),
        };

        for problem in problems {
            ctx.log(problem);
        }

        let mut devices = Vec::new();

        for port in ports {
            if !ctx.claim(format!("tty:{port}")) {
                continue;
            }

            match open_serial(&port) {
                Ok(file) => devices.extend(probe_port(ctx, &port, TtyPort { file })),
                Err(problem) => ctx.log(problem),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != DEVICE_NAME {
            return None;
        }

        // `FanBus: <port>:<address in decimal>`
        let (port, address) = controller
            .location
            .strip_prefix("FanBus: ")?
            .rsplit_once(':')?;
        let address: u8 = address.trim().parse().ok()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            device_id(port, address),
            controller.name.clone(),
            colors,
        ))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::{HashSet, VecDeque};

    use super::*;
    use crate::dmi::DmiInfo;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use crate::openrgb::OpenRgbMode;

    /// A bus with devices at some addresses, seen through a serial line.
    #[derive(Default)]
    struct Model {
        half_duplex: bool,
        present: HashSet<u8>,
        incoming: VecDeque<u8>,
        writes: Vec<Vec<u8>>,
        pauses: Vec<Duration>,
    }

    struct SharedModel(Arc<Mutex<Model>>);

    impl Port for SharedModel {
        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            let mut model = self.0.lock().unwrap();
            let mut count = 0;

            while count < buffer.len() {
                match model.incoming.pop_front() {
                    Some(byte) => buffer[count] = byte,
                    None => break,
                }

                count += 1;
            }

            Ok(count)
        }

        fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
            let mut model = self.0.lock().unwrap();
            model.writes.push(bytes.to_vec());

            if model.half_duplex {
                model.incoming.extend(bytes.iter().copied());
            }

            if bytes.len() == 5 && bytes[0] == COMMAND_READ && model.present.contains(&bytes[2]) {
                model.incoming.push_back(0x5A);
            }

            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.0.lock().unwrap().pauses.push(duration);
        }
    }

    fn model(half_duplex: bool, present: &[u8]) -> Arc<Mutex<Model>> {
        Arc::new(Mutex::new(Model {
            half_duplex,
            present: present.iter().copied().collect(),
            ..Model::default()
        }))
    }

    fn context() -> DetectContext {
        DetectContext::with_parts(Vec::new(), Vec::new(), DmiInfo::default(), true)
    }

    #[test]
    fn messages_and_color_frame() {
        assert_eq!(message(COMMAND_READ, 0x42, 0, 0), [1, 0, 0x42, 0, 0xFF]);

        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let frame = color_frame(0x20, &colors);

        assert_eq!(frame.len(), 13 * 5);
        assert_eq!(&frame[..5], &[0, 0x10, 0x20, 1, 0xFF]);
        assert_eq!(&frame[5..10], &[0, 0x11, 0x20, 2, 0xFF]);
        assert_eq!(&frame[10..15], &[0, 0x12, 0x20, 3, 0xFF]);
        // LED 3 starts at register 0x19
        assert_eq!(&frame[45..50], &[0, 0x19, 0x20, 10, 0xFF]);
        assert_eq!(&frame[60..], &[0, 0x0C, 0x20, 1, 0xFF]);
    }

    #[test]
    fn scans_a_full_duplex_line() {
        let model = model(false, &[0x10, 0xFE, 0x80]);
        let mut interface = Interface::new(SharedModel(Arc::clone(&model))).unwrap();

        assert!(!interface.half_duplex);
        assert_eq!(interface.scan().unwrap(), vec![0x10, 0x80, 0xFE]);

        let model = model.lock().unwrap();
        // The probe byte, then one request per address 0x03..=0xFE
        assert_eq!(model.writes[0], vec![0xFF]);
        assert_eq!(model.writes.len(), 1 + 252);
        assert_eq!(model.writes[1], vec![1, 0, 0x03, 0, 0xFF]);
        assert!(model.writes[1..]
            .iter()
            .all(|write| write[0] == COMMAND_READ));
        assert!(model.pauses.iter().all(|pause| *pause == SETTLE));
    }

    #[test]
    fn scans_a_half_duplex_line() {
        let model = model(true, &[0x07]);
        let mut interface = Interface::new(SharedModel(Arc::clone(&model))).unwrap();

        assert!(interface.half_duplex);
        assert_eq!(interface.scan().unwrap(), vec![0x07]);
    }

    #[test]
    fn a_silent_line_has_no_devices() {
        let model = model(false, &[]);
        let mut interface = Interface::new(SharedModel(model)).unwrap();

        assert!(interface.scan().unwrap().is_empty());
    }

    #[test]
    fn detects_and_writes_colors() {
        let model = model(true, &[0x21, 0x22]);
        let mut ctx = context();
        let mut devices = probe_port(&mut ctx, "/dev/ttyUSB0", SharedModel(Arc::clone(&model)));

        assert_eq!(devices.len(), 2);
        let info = devices[1].info();
        assert_eq!(info.id, "fanbus:/dev/ttyUSB0:0x22");
        assert_eq!(info.name, "FanBus Device");
        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.location, "FanBus: /dev/ttyUSB0:34");
        assert_eq!(info.zones, vec![ZoneInfo::fixed("Fan LEDs", 4)]);
        assert_eq!(info.led_count(), 4);

        let before = model.lock().unwrap().writes.len();
        devices[1].set_colors(&[Rgb::new(9, 8, 7); 4]).unwrap();

        let model = model.lock().unwrap();
        assert_eq!(model.writes.len(), before + 1);
        let frame = &model.writes[before];
        assert_eq!(frame.len(), 65);
        assert_eq!(&frame[..5], &[0, 0x10, 0x22, 9, 0xFF]);
        assert_eq!(&frame[60..], &[0, 0x0C, 0x22, 1, 0xFF]);
        // 65 bytes at 38400 baud take about 17 ms
        assert_eq!(*model.pauses.last().unwrap(), Duration::from_micros(16927));
    }

    #[test]
    fn the_only_mode_is_direct_and_sends_the_colour_burst() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].has_speed() && !modes[0].has_brightness());

        let model = model(false, &[0x21]);
        let mut ctx = context();
        let mut devices = probe_port(&mut ctx, "/dev/ttyUSB0", SharedModel(Arc::clone(&model)));
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        let before = model.lock().unwrap().writes.len();

        devices[0]
            .set_mode(0, &settings, &[Rgb::new(9, 8, 7); 4])
            .unwrap();
        assert!(devices[0].set_mode(1, &settings, &[Rgb::BLACK; 4]).is_err());

        let model = model.lock().unwrap();
        assert_eq!(model.writes.len(), before + 1);
        assert_eq!(
            model.writes[before],
            color_frame(0x21, &[Rgb::new(9, 8, 7); 4])
        );
    }

    #[test]
    fn rejects_a_wrong_color_count() {
        let model = model(false, &[0x05]);
        let mut ctx = context();
        let mut devices = probe_port(&mut ctx, "/dev/ttyUSB0", SharedModel(model));

        assert!(devices[0].set_colors(&[Rgb::WHITE]).is_err());
    }

    #[test]
    fn reads_the_configured_ports() {
        let root = json::parse(
            r#"{"network": {"fanbus": [
                {"port": "/dev/ttyUSB0"},
                "/dev/ttyUSB1",
                {"port": "/dev/ttyUSB0"},
                {"name": "no port"},
                {"port": ""}
            ]}}"#,
        )
        .unwrap();
        let mut problems = Vec::new();

        assert_eq!(
            ports_from_config(&root, &mut problems).unwrap(),
            vec!["/dev/ttyUSB0".to_string(), "/dev/ttyUSB1".to_string()]
        );
        assert_eq!(problems.len(), 2);
        assert!(problems[0].starts_with("entry 4"));

        let other = json::parse(r#"{"version": 1, "network": {"kasa_smart": []}}"#).unwrap();
        assert!(ports_from_config(&other, &mut problems).is_none());
    }

    #[test]
    fn stty_arguments_end_with_the_speed() {
        let arguments = stty_arguments();

        assert_eq!(arguments.first().map(String::as_str), Some("raw"));
        assert_eq!(arguments.last().map(String::as_str), Some("38400"));
        assert!(arguments.iter().any(|argument| argument == "-crtscts"));
    }

    #[test]
    fn imports_openrgb_controllers() {
        let driver = FanBusDriver { ports: None };
        let controller = OpenRgbController {
            name: "FanBus Device".into(),
            location: "FanBus: /dev/ttyUSB0:33".into(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Direct".into(),
                colors: Vec::new(),
            }],
            colors: vec![Rgb::new(1, 2, 3); 4],
            ..OpenRgbController::default()
        };

        let imported = driver.import_openrgb(&controller).unwrap();
        assert_eq!(imported.id, "fanbus:/dev/ttyUSB0:0x21");
        assert_eq!(imported.colors.len(), 4);

        let other = OpenRgbController {
            name: "Something else".into(),
            ..controller.clone()
        };
        assert!(driver.import_openrgb(&other).is_none());

        let broken = OpenRgbController {
            location: "FanBus: nonsense".into(),
            ..controller
        };
        assert!(driver.import_openrgb(&broken).is_none());
    }

    #[test]
    fn driver_with_no_ports_finds_nothing() {
        let driver = FanBusDriver {
            ports: Some(Vec::new()),
        };

        assert!(driver.detect(&mut context()).is_empty());
        assert_eq!(driver.name(), "fanbus");
        assert_eq!(LED_NAMES.len(), LED_COUNT);
    }
}
