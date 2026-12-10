// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Serial, UDP and I2C LED strips (Arduino and similar controllers) that
//! speak the Keyboard Visualizer, Adalight, TPM2 or "basic I2C" protocol.
//!
//! Ported from OpenRGB release 1.1 `Controllers/LEDStripController` (Adam
//! Honse, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//! These strips cannot be discovered; OpenRGB reads them from its settings
//! (`LEDStripDevices.devices[]`). This driver reads the same fields from the
//! bootrgb configuration file.
//!
//! # Configuration
//!
//! The system configuration (`/etc/bootrgb/config.json`) is tried first, then
//! the user configuration; the first file that has the key wins (the same
//! rule as the other drivers with configured endpoints). The key is
//! `network.serial_led_strip`, although the strips need not be on a network:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "network": {
//!     "serial_led_strip": [
//!       { "name": "Desk strip", "port": "/dev/ttyUSB0", "baud": 115200,
//!         "num_leds": 60, "protocol": "adalight" },
//!       { "name": "Shelf", "port": "udp:192.168.1.60", "baud": 4210,
//!         "num_leds": 30, "protocol": "keyboard_visualizer" },
//!       { "name": "I2C strip", "port": "SMBus PIIX4 adapter port 1 at 0b00",
//!         "baud": 64, "num_leds": 24, "protocol": "basic_i2c" }
//!     ]
//!   }
//! }
//! ```
//!
//! The fields are OpenRGB's, with the same quirks: `port` is a serial device
//! node, `udp:<host>` for a UDP target (then `baud` is the UDP port) or, for
//! `basic_i2c`, the exact name of an I2C adapter (then `baud` is the 7-bit
//! I2C address, decimal or `0x..`). `num_leds` is required, `protocol`
//! defaults to `keyboard_visualizer` and `name` to `LED Strip`. An invalid
//! entry is logged and skipped (OpenRGB stops reading at the first invalid
//! entry).
//!
//! Stricter than OpenRGB: UDP is only accepted with Keyboard Visualizer
//! (OpenRGB silently sends nothing for the other protocols), `basic_i2c`
//! takes at most 90 LEDs (the start offset is one byte; OpenRGB wraps),
//! TPM2 at most 21845 LEDs and Adalight at most 65535 (the length fields are
//! 16 bits), and `basic_i2c` refuses reserved addresses (below 0x08, above
//! 0x77) and 0x50-0x57 (EEPROM/SPD space) on every adapter.
//!
//! Device ids: `serial:<port>`, `udp:<host>:<port>` and, for I2C strips,
//! `smbus:<adapter name>:0x<address>`.
//!
//! # Protocols
//!
//! One frame per `set_colors`, colours in RGB order, no flash writes:
//!
//! - Keyboard Visualizer: `AA`, the colour bytes, then the 16-bit sum of
//!   all previous bytes (big endian, wrapping) as checksum. Serial or UDP.
//! - Adalight: `'A' 'd' 'a'`, LED count (big endian), `hi ^ lo ^ 0x55`, the
//!   colour bytes (OpenRGB sends the count, not count - 1). Serial only.
//! - TPM2: `C9 DA`, payload size (big endian), colour bytes, `36`. Serial
//!   only.
//! - Basic I2C: SMBus I2C block writes of 30 colour bytes at a time with the
//!   byte offset as command, the rest in a last shorter block, then a
//!   single byte `FF` to latch.
//!
//! # Serial ports
//!
//! The port is opened `O_RDWR | O_NOCTTY | O_NDELAY` and locked with an
//! advisory exclusive lock like OpenRGB; a port locked by another process is
//! skipped. OpenRGB then configures the line with `TCSETS2`: 8N1, no flow
//! control, raw mode, `baud` for both directions. The core has no termios
//! layer and this module must not add `unsafe`, so the same settings are
//! applied by running `stty` (coreutils or the BSD tools, whichever is
//! installed) on the opened descriptor. `stty` must therefore be present
//! where bootrgb runs. A proper termios helper in the core would remove
//! this dependency. Opening the port can reset an Arduino through its DTR
//! line, as with OpenRGB. The `O_NOCTTY` and `O_NDELAY` values are those of
//! the generic Linux ABI (x86, ARM, RISC-V, PowerPC, s390x).
//!
//! Detection writes nothing; there is no way to ask a strip whether it is
//! there.
//!
//! # Modes
//!
//! OpenRGB's controller has exactly one mode, `Direct` (value 0, per-LED
//! colours); its `DeviceUpdateMode` sends nothing by itself. The driver lists
//! it and runs it like `set_colors`.

use std::collections::HashSet;
use std::fs::{self, File, OpenOptions};
use std::io::{self, ErrorKind, Write};
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::os::unix::fs::OpenOptionsExt;
use std::process::{Command, Stdio};
use std::thread::sleep;
use std::time::{Duration, Instant};

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, SharedBus};

const DRIVER_NAME: &str = "serial_led_strip";
const DESCRIPTION: &str = "Serial LED Strip Device";
const DEFAULT_NAME: &str = "LED Strip";
const VENDOR: &str = "Generic";
const CONFIG_KEY: &str = "serial_led_strip";

const O_NOCTTY: i32 = 0o400;
const O_NDELAY: i32 = 0o4000;
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);

const MAX_LEDS_KEYBOARD_VISUALIZER: usize = 65535;
const MAX_LEDS_ADALIGHT: usize = 65535;
const MAX_LEDS_TPM2: usize = 21845;
const MAX_LEDS_I2C: usize = 90;
const I2C_BLOCK: usize = 30;
const I2C_LATCH: u8 = 0xFF;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SerialLedStrip { specs: None })]
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    KeyboardVisualizer,
    Adalight,
    Tpm2,
    BasicI2c,
}

impl Protocol {
    fn parse(text: &str) -> Option<Protocol> {
        match text {
            "keyboard_visualizer" => Some(Protocol::KeyboardVisualizer),
            "adalight" => Some(Protocol::Adalight),
            "tpm2" => Some(Protocol::Tpm2),
            "basic_i2c" => Some(Protocol::BasicI2c),
            _ => None,
        }
    }

    fn max_leds(self) -> usize {
        match self {
            Protocol::KeyboardVisualizer => MAX_LEDS_KEYBOARD_VISUALIZER,
            Protocol::Adalight => MAX_LEDS_ADALIGHT,
            Protocol::Tpm2 => MAX_LEDS_TPM2,
            Protocol::BasicI2c => MAX_LEDS_I2C,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Endpoint {
    Serial { port: String, baud: u32 },
    Udp { host: String, port: u16 },
    I2c { adapter: String, address: u8 },
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct StripSpec {
    name: String,
    endpoint: Endpoint,
    num_leds: usize,
    protocol: Protocol,
}

/// A number given as a JSON number or a decimal/`0x` hexadecimal string.
fn number_field(value: &Value) -> Option<u64> {
    match value {
        Value::Number(number) if *number >= 0.0 && number.fract() == 0.0 => Some(*number as u64),
        Value::String(text) => {
            let text = text.trim();

            match text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")) {
                Some(hex) => u64::from_str_radix(hex, 16).ok(),
                None => text.parse().ok(),
            }
        }
        _ => None,
    }
}

/// Addresses `basic_i2c` may write to.
fn i2c_address_allowed(address: u64) -> bool {
    (0x08..=0x77).contains(&address) && !(0x50..=0x57).contains(&address)
}

/// Validates one entry of the `serial_led_strip` list.
fn parse_entry(entry: &Value) -> Result<StripSpec, String> {
    let name = entry
        .get("name")
        .and_then(Value::as_str)
        .unwrap_or(DEFAULT_NAME)
        .to_string();

    let protocol = match entry.get("protocol") {
        None => Protocol::KeyboardVisualizer,
        Some(value) => {
            let text = value.as_str().unwrap_or("");
            Protocol::parse(text)
                .ok_or_else(|| format!("'{text}' is not a valid value for protocol"))?
        }
    };

    let port = entry
        .get("port")
        .and_then(Value::as_str)
        .filter(|port| !port.is_empty())
        .ok_or("port value cannot be left empty")?;
    let baud = entry
        .get("baud")
        .and_then(number_field)
        .filter(|baud| *baud > 0)
        .ok_or("baud value cannot be left empty")?;
    let num_leds = entry
        .get("num_leds")
        .and_then(number_field)
        .filter(|leds| *leds > 0)
        .ok_or("num_leds value cannot be left empty")? as usize;

    if num_leds > protocol.max_leds() {
        return Err(format!(
            "num_leds {num_leds} is more than the protocol takes ({})",
            protocol.max_leds()
        ));
    }

    let endpoint = if let Some(host) = port.strip_prefix("udp:") {
        if protocol != Protocol::KeyboardVisualizer {
            return Err("UDP is only supported with the keyboard_visualizer protocol".into());
        }

        if host.is_empty() {
            return Err("udp: needs a host".into());
        }

        let udp_port = u16::try_from(baud).map_err(|_| "the UDP port (baud) is above 65535")?;
        Endpoint::Udp {
            host: host.to_string(),
            port: udp_port,
        }
    } else if protocol == Protocol::BasicI2c {
        if !i2c_address_allowed(baud) {
            return Err(format!(
                "I2C address 0x{baud:02x} (baud) is reserved or in the EEPROM range"
            ));
        }

        Endpoint::I2c {
            adapter: port.to_string(),
            address: baud as u8,
        }
    } else {
        let baud = u32::try_from(baud).map_err(|_| "baud is too large")?;
        Endpoint::Serial {
            port: port.to_string(),
            baud,
        }
    };

    Ok(StripSpec {
        name,
        endpoint,
        num_leds,
        protocol,
    })
}

/// The strips of a configuration document, or `None` when it has no
/// `network.serial_led_strip` list. Invalid entries go to `problems`.
fn specs_from_config(root: &Value, problems: &mut Vec<String>) -> Option<Vec<StripSpec>> {
    let list = root.get("network")?.get(CONFIG_KEY)?.as_array()?;
    let mut specs = Vec::new();

    for (index, entry) in list.iter().enumerate() {
        match parse_entry(entry) {
            Ok(spec) => specs.push(spec),
            Err(problem) => problems.push(format!("entry {}: {problem}", index + 1)),
        }
    }

    Some(specs)
}

/// The strips of the first configuration file that lists some, system
/// configuration before the user's.
fn load_specs(problems: &mut Vec<String>) -> Vec<StripSpec> {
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
                if let Some(specs) = specs_from_config(&root, problems) {
                    return specs;
                }
            }
            Err(err) => problems.push(format!("{}: {err}", path.display())),
        }
    }

    Vec::new()
}

// ---------------------------------------------------------------------------
// Frames
// ---------------------------------------------------------------------------

/// Keyboard Visualizer: `AA`, RGB bytes, 16-bit big-endian byte sum.
fn keyboard_visualizer_frame(colors: &[Rgb]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(colors.len() * 3 + 3);
    frame.push(0xAA);

    for color in colors {
        frame.extend([color.r, color.g, color.b]);
    }

    let sum = frame
        .iter()
        .fold(0u16, |sum, byte| sum.wrapping_add(u16::from(*byte)));
    frame.extend(sum.to_be_bytes());
    frame
}

/// Adalight: `Ada`, LED count, `hi ^ lo ^ 0x55`, RGB bytes.
fn adalight_frame(colors: &[Rgb]) -> Vec<u8> {
    let count = (colors.len() as u16).to_be_bytes();
    let mut frame = Vec::with_capacity(colors.len() * 3 + 6);
    frame.extend([
        0x41,
        0x64,
        0x61,
        count[0],
        count[1],
        count[0] ^ count[1] ^ 0x55,
    ]);

    for color in colors {
        frame.extend([color.r, color.g, color.b]);
    }

    frame
}

/// TPM2: `C9 DA`, payload size, RGB bytes, `36`.
fn tpm2_frame(colors: &[Rgb]) -> Vec<u8> {
    let size = ((colors.len() * 3) as u16).to_be_bytes();
    let mut frame = Vec::with_capacity(colors.len() * 3 + 5);
    frame.extend([0xC9, 0xDA, size[0], size[1]]);

    for color in colors {
        frame.extend([color.r, color.g, color.b]);
    }

    frame.push(0x36);
    frame
}

/// Basic I2C: `(offset, bytes)` blocks of up to 30 bytes.
fn basic_i2c_blocks(colors: &[Rgb]) -> Vec<(u8, Vec<u8>)> {
    let bytes: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.r, color.g, color.b])
        .collect();

    bytes
        .chunks(I2C_BLOCK)
        .enumerate()
        .map(|(index, chunk)| ((index * I2C_BLOCK) as u8, chunk.to_vec()))
        .collect()
}

// ---------------------------------------------------------------------------
// Transports
// ---------------------------------------------------------------------------

/// Where frames go.
trait Sink: Send {
    /// One stream frame (serial or UDP).
    fn stream(&mut self, frame: &[u8]) -> io::Result<()>;
    /// An I2C block write with `offset` as the command byte.
    fn i2c_block(&mut self, offset: u8, bytes: &[u8]) -> io::Result<()>;
    /// The single latch byte after the blocks.
    fn i2c_latch(&mut self) -> io::Result<()>;
}

fn not_for_this_endpoint() -> io::Error {
    io::Error::new(
        ErrorKind::Unsupported,
        "the protocol does not fit this endpoint",
    )
}

struct SerialSink {
    file: File,
}

impl Sink for SerialSink {
    fn stream(&mut self, frame: &[u8]) -> io::Result<()> {
        // The port is non-blocking (O_NDELAY): wait while its buffer is full
        let deadline = Instant::now() + WRITE_TIMEOUT;
        let mut rest = frame;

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

    fn i2c_block(&mut self, _offset: u8, _bytes: &[u8]) -> io::Result<()> {
        Err(not_for_this_endpoint())
    }

    fn i2c_latch(&mut self) -> io::Result<()> {
        Err(not_for_this_endpoint())
    }
}

struct UdpSink {
    socket: UdpSocket,
    target: SocketAddr,
}

impl Sink for UdpSink {
    fn stream(&mut self, frame: &[u8]) -> io::Result<()> {
        self.socket.send_to(frame, self.target).map(|_| ())
    }

    fn i2c_block(&mut self, _offset: u8, _bytes: &[u8]) -> io::Result<()> {
        Err(not_for_this_endpoint())
    }

    fn i2c_latch(&mut self) -> io::Result<()> {
        Err(not_for_this_endpoint())
    }
}

struct I2cSink {
    bus: SharedBus,
    address: u8,
}

impl Sink for I2cSink {
    fn stream(&mut self, _frame: &[u8]) -> io::Result<()> {
        Err(not_for_this_endpoint())
    }

    fn i2c_block(&mut self, offset: u8, bytes: &[u8]) -> io::Result<()> {
        smbus::lock(&self.bus).write_i2c_block_data(self.address, offset, bytes)
    }

    fn i2c_latch(&mut self) -> io::Result<()> {
        smbus::lock(&self.bus).write_byte(self.address, I2C_LATCH)
    }
}

/// The `stty` arguments equivalent to OpenRGB's `TCSETS2` setup: 8N1, no
/// flow control, raw, no echo, the given speed.
fn stty_arguments(baud: u32) -> Vec<String> {
    [
        "raw", "-echo", "-echoe", "-echonl", "-iexten", "cs8", "-parenb", "-cstopb", "-crtscts",
        "clocal", "cread",
    ]
    .iter()
    .map(|argument| argument.to_string())
    .chain(std::iter::once(baud.to_string()))
    .collect()
}

/// Opens and configures a serial port like OpenRGB's `serial_port`.
fn open_serial(port: &str, baud: u32) -> Result<File, String> {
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
        .args(stty_arguments(baud))
        .stdin(Stdio::from(stdin))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map_err(|err| format!("cannot run stty to set up {port}: {err}"))?;

    if !status.success() {
        return Err(format!("stty could not set {baud} baud, 8N1 on {port}"));
    }

    Ok(file)
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// OpenRGB's value of the only mode.
const MODE_DIRECT: u32 = 0;

struct StripDevice<S: Sink> {
    info: DeviceInfo,
    sink: S,
    protocol: Protocol,
}

impl<S: Sink> Device for StripDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let result = match self.protocol {
            Protocol::KeyboardVisualizer => self.sink.stream(&keyboard_visualizer_frame(colors)),
            Protocol::Adalight => self.sink.stream(&adalight_frame(colors)),
            Protocol::Tpm2 => self.sink.stream(&tpm2_frame(colors)),
            Protocol::BasicI2c => basic_i2c_blocks(colors)
                .iter()
                .try_for_each(|(offset, bytes)| self.sink.i2c_block(*offset, bytes))
                .and_then(|()| self.sink.i2c_latch()),
        };

        result.map_err(|err| Error::io(format!("{}: write failed", self.info.name), err))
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

fn device_info(spec: &StripSpec, id: String, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: spec.name.clone(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(DEFAULT_NAME, spec.num_leds)],
    }
}

fn serial_id(port: &str) -> String {
    format!("serial:{port}")
}

fn udp_id(host: &str, port: u16) -> String {
    format!("udp:{host}:{port}")
}

struct SerialLedStrip {
    /// Fixed strips for tests; `None` reads the configuration files.
    specs: Option<Vec<StripSpec>>,
}

impl SerialLedStrip {
    fn open(&self, ctx: &mut DetectContext, spec: &StripSpec) -> Option<Box<dyn Device>> {
        match &spec.endpoint {
            Endpoint::Serial { port, baud } => {
                if !ctx.claim(format!("tty:{port}")) {
                    return None;
                }

                match open_serial(port, *baud) {
                    Ok(file) => Some(Box::new(StripDevice {
                        info: device_info(spec, serial_id(port), format!("COM: {port}")),
                        sink: SerialSink { file },
                        protocol: spec.protocol,
                    })),
                    Err(problem) => {
                        ctx.log(format!("{}: {problem}", spec.name));
                        None
                    }
                }
            }
            Endpoint::Udp { host, port } => {
                let target = match (host.as_str(), *port)
                    .to_socket_addrs()
                    .ok()
                    .and_then(|mut addresses| addresses.next())
                {
                    Some(target) => target,
                    None => {
                        ctx.log(format!("{}: cannot resolve {host}", spec.name));
                        return None;
                    }
                };
                let bind = if target.is_ipv4() {
                    "0.0.0.0:0"
                } else {
                    "[::]:0"
                };

                match UdpSocket::bind(bind) {
                    Ok(socket) => Some(Box::new(StripDevice {
                        info: device_info(spec, udp_id(host, *port), format!("UDP: {host}:{port}")),
                        sink: UdpSink { socket, target },
                        protocol: spec.protocol,
                    })),
                    Err(err) => {
                        ctx.log(format!("{}: cannot create a UDP socket: {err}", spec.name));
                        None
                    }
                }
            }
            Endpoint::I2c { adapter, address } => {
                let found = ctx
                    .adapters()
                    .iter()
                    .find(|candidate| candidate.info.name == *adapter)
                    .cloned();

                let Some(found) = found else {
                    ctx.log(format!("{}: no I2C adapter named '{adapter}'", spec.name));
                    return None;
                };

                if !ctx.claim(format!("i2c-{}:0x{address:02x}", found.info.number)) {
                    return None;
                }

                Some(Box::new(StripDevice {
                    info: device_info(
                        spec,
                        id::smbus(&found.info, *address),
                        format!("I2C: {adapter}, Address {address}"),
                    ),
                    sink: I2cSink {
                        bus: found.bus,
                        address: *address,
                    },
                    protocol: spec.protocol,
                }))
            }
        }
    }
}

impl Driver for SerialLedStrip {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let specs = match &self.specs {
            Some(specs) => specs.clone(),
            None => {
                let mut problems = Vec::new();
                let specs = load_specs(&mut problems);

                for problem in problems {
                    ctx.log(problem);
                }

                specs
            }
        };
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids = HashSet::new();

        for spec in &specs {
            if let Some(device) = self.open(ctx, spec) {
                // Two entries for one endpoint would fight over it
                if ids.insert(device.info().id.clone()) {
                    devices.push(device);
                } else {
                    ctx.log(format!("{}: endpoint listed twice", spec.name));
                }
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != DESCRIPTION {
            return None;
        }

        let id = match controller.location.split_once(": ") {
            Some(("COM", port)) => serial_id(port),
            Some(("UDP", target)) => {
                let (host, port) = target.rsplit_once(':')?;
                udp_id(host, port.parse().ok()?)
            }
            _ => return None,
        };
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(id, controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};

    #[derive(Default)]
    struct Mock {
        frames: Vec<Vec<u8>>,
        blocks: Vec<(u8, Vec<u8>)>,
        latches: usize,
    }

    impl Sink for Mock {
        fn stream(&mut self, frame: &[u8]) -> io::Result<()> {
            self.frames.push(frame.to_vec());
            Ok(())
        }

        fn i2c_block(&mut self, offset: u8, bytes: &[u8]) -> io::Result<()> {
            self.blocks.push((offset, bytes.to_vec()));
            Ok(())
        }

        fn i2c_latch(&mut self) -> io::Result<()> {
            self.latches += 1;
            Ok(())
        }
    }

    fn strip(protocol: Protocol, leds: usize) -> StripDevice<Mock> {
        let spec = StripSpec {
            name: "Test".into(),
            endpoint: Endpoint::Serial {
                port: "/dev/ttyUSB0".into(),
                baud: 115200,
            },
            num_leds: leds,
            protocol,
        };

        StripDevice {
            info: device_info(
                &spec,
                "serial:/dev/ttyUSB0".into(),
                "COM: /dev/ttyUSB0".into(),
            ),
            sink: Mock::default(),
            protocol,
        }
    }

    fn json_entries(text: &str) -> (Vec<StripSpec>, Vec<String>) {
        let root = json::parse(text).unwrap();
        let mut problems = Vec::new();
        let specs = specs_from_config(&root, &mut problems).unwrap();
        (specs, problems)
    }

    #[test]
    fn direct_is_the_only_mode() {
        let dev = strip(Protocol::Adalight, 3);
        let modes = dev.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn direct_mode_sends_the_same_as_set_colors() {
        let colors = [Rgb::new(1, 2, 3); 3];
        let mut direct = strip(Protocol::Tpm2, 3);
        let mut plain = strip(Protocol::Tpm2, 3);
        let settings = direct.modes()[0].settings(&ModeChoice::new("Direct"));
        direct.set_mode(0, &settings, &colors).unwrap();
        plain.set_colors(&colors).unwrap();
        assert_eq!(direct.sink.frames, plain.sink.frames);
        assert_eq!(direct.sink.frames.len(), 1);
        assert!(direct.set_mode(1, &settings, &colors).is_err());
    }

    #[test]
    fn keyboard_visualizer_frame_layout() {
        let frame = keyboard_visualizer_frame(&[Rgb::new(1, 2, 3), Rgb::new(255, 255, 255)]);
        // AA + 1+2+3 + 3*255 = 170 + 6 + 765 = 941 = 0x03AD
        assert_eq!(frame, [0xAA, 1, 2, 3, 255, 255, 255, 0x03, 0xAD]);
    }

    #[test]
    fn keyboard_visualizer_checksum_wraps_at_16_bits() {
        let colors = vec![Rgb::WHITE; 100];
        let frame = keyboard_visualizer_frame(&colors);
        let sum: u32 = 0xAA + 100 * 3 * 255;
        assert_eq!(frame.len(), 303);
        assert_eq!(frame[301..], ((sum & 0xFFFF) as u16).to_be_bytes());
    }

    #[test]
    fn adalight_frame_layout() {
        let frame = adalight_frame(&[Rgb::new(9, 8, 7); 258]);
        // 258 = 0x0102; checksum 0x01 ^ 0x02 ^ 0x55
        assert_eq!(frame[..6], [0x41, 0x64, 0x61, 0x01, 0x02, 0x56]);
        assert_eq!(frame.len(), 6 + 258 * 3);
        assert_eq!(frame[6..9], [9, 8, 7]);
    }

    #[test]
    fn tpm2_frame_layout() {
        let frame = tpm2_frame(&[Rgb::new(1, 2, 3); 2]);
        assert_eq!(frame, [0xC9, 0xDA, 0x00, 0x06, 1, 2, 3, 1, 2, 3, 0x36]);
    }

    #[test]
    fn basic_i2c_blocks_split_at_30_bytes() {
        let colors: Vec<Rgb> = (0..12).map(|v| Rgb::new(v, v, v)).collect();
        let blocks = basic_i2c_blocks(&colors);
        assert_eq!(blocks.len(), 2);
        assert_eq!(blocks[0].0, 0);
        assert_eq!(blocks[0].1.len(), 30);
        assert_eq!(blocks[1].0, 30);
        assert_eq!(blocks[1].1.len(), 6);
        assert_eq!(blocks[1].1[..3], [10, 10, 10]);

        assert_eq!(basic_i2c_blocks(&colors[..10]).len(), 1);
        let big = basic_i2c_blocks(&vec![Rgb::BLACK; MAX_LEDS_I2C]);
        assert_eq!(big.last().unwrap().0, 240);
    }

    #[test]
    fn devices_send_the_right_frames() {
        let mut dev = strip(Protocol::Adalight, 2);
        dev.set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)])
            .unwrap();
        assert_eq!(dev.sink.frames.len(), 1);
        assert_eq!(dev.sink.frames[0][0..3], *b"Ada");

        let mut dev = strip(Protocol::BasicI2c, 11);
        dev.set_colors(&[Rgb::WHITE; 11]).unwrap();
        assert_eq!(dev.sink.blocks.len(), 2);
        assert_eq!(dev.sink.latches, 1);
        assert!(dev.sink.frames.is_empty());

        let mut dev = strip(Protocol::Tpm2, 3);
        assert!(dev.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(dev.sink.frames.is_empty());
    }

    #[test]
    fn parses_configuration() {
        let (specs, problems) = json_entries(
            r#"{"network": {"serial_led_strip": [
                {"name": "Desk", "port": "/dev/ttyUSB0", "baud": 115200, "num_leds": 60, "protocol": "adalight"},
                {"port": "udp:192.168.1.60", "baud": 4210, "num_leds": 30},
                {"port": "SMBus PIIX4 adapter port 1 at 0b00", "baud": "0x40", "num_leds": 24, "protocol": "basic_i2c"}
            ]}}"#,
        );

        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(specs.len(), 3);
        assert_eq!(
            specs[0],
            StripSpec {
                name: "Desk".into(),
                endpoint: Endpoint::Serial {
                    port: "/dev/ttyUSB0".into(),
                    baud: 115200
                },
                num_leds: 60,
                protocol: Protocol::Adalight,
            }
        );
        assert_eq!(specs[1].name, "LED Strip");
        assert_eq!(specs[1].protocol, Protocol::KeyboardVisualizer);
        assert_eq!(
            specs[1].endpoint,
            Endpoint::Udp {
                host: "192.168.1.60".into(),
                port: 4210
            }
        );
        assert_eq!(
            specs[2].endpoint,
            Endpoint::I2c {
                adapter: "SMBus PIIX4 adapter port 1 at 0b00".into(),
                address: 0x40
            }
        );
    }

    #[test]
    fn skips_invalid_entries_and_keeps_the_rest() {
        let (specs, problems) = json_entries(
            r#"{"network": {"serial_led_strip": [
                {"port": "/dev/ttyUSB0", "baud": 9600, "num_leds": 10, "protocol": "nope"},
                {"port": "", "baud": 9600, "num_leds": 10},
                {"port": "/dev/ttyUSB1", "baud": 0, "num_leds": 10},
                {"port": "/dev/ttyUSB1", "baud": 9600, "num_leds": 0},
                {"port": "udp:host", "baud": 70000, "num_leds": 3},
                {"port": "udp:host", "baud": 4210, "num_leds": 3, "protocol": "tpm2"},
                {"port": "adapter", "baud": 80, "num_leds": 3, "protocol": "basic_i2c"},
                {"port": "adapter", "baud": 3, "num_leds": 3, "protocol": "basic_i2c"},
                {"port": "adapter", "baud": 64, "num_leds": 91, "protocol": "basic_i2c"},
                {"port": "/dev/ttyUSB2", "baud": 9600, "num_leds": 21846, "protocol": "tpm2"},
                {"port": "/dev/ttyUSB3", "baud": 9600, "num_leds": 5}
            ]}}"#,
        );

        assert_eq!(problems.len(), 10, "{problems:?}");
        assert!(problems[0].contains("'nope'"));
        assert_eq!(specs.len(), 1);
        assert_eq!(specs[0].num_leds, 5);
    }

    #[test]
    fn no_key_means_no_strips() {
        let root = json::parse(r#"{"version": 1, "network": {"kasa_smart": []}}"#).unwrap();
        assert!(specs_from_config(&root, &mut Vec::new()).is_none());
    }

    #[test]
    fn i2c_address_rules() {
        assert!(i2c_address_allowed(0x40));
        assert!(i2c_address_allowed(0x08));
        assert!(i2c_address_allowed(0x77));
        assert!(!i2c_address_allowed(0x07));
        assert!(!i2c_address_allowed(0x78));
        assert!(!i2c_address_allowed(0x50));
        assert!(!i2c_address_allowed(0x57));
        assert!(i2c_address_allowed(0x58));
    }

    #[test]
    fn stty_arguments_end_with_the_speed() {
        let arguments = stty_arguments(250000);
        assert_eq!(arguments.last().unwrap(), "250000");
        assert!(arguments.contains(&"raw".to_string()));
        assert!(arguments.contains(&"cs8".to_string()));
    }

    #[test]
    fn imports_openrgb_controllers() {
        let driver = SerialLedStrip { specs: None };
        let mut controller = OpenRgbController {
            name: "Desk".into(),
            description: "Serial LED Strip Device".into(),
            location: "COM: /dev/ttyUSB0".into(),
            colors: vec![Rgb::new(0, 0, 255); 4],
            ..OpenRgbController::default()
        };

        let config = driver.import_openrgb(&controller).unwrap();
        assert_eq!(config.id, "serial:/dev/ttyUSB0");
        assert_eq!(config.colors.len(), 4);

        controller.location = "UDP: 192.168.1.60:4210".into();
        assert_eq!(
            driver.import_openrgb(&controller).unwrap().id,
            "udp:192.168.1.60:4210"
        );

        controller.location = "HID: /dev/hidraw0".into();
        assert!(driver.import_openrgb(&controller).is_none());
    }

    #[test]
    fn udp_detection_sends_frames() {
        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let port = receiver.local_addr().unwrap().port();

        let driver = SerialLedStrip {
            specs: Some(vec![StripSpec {
                name: "Local".into(),
                endpoint: Endpoint::Udp {
                    host: "127.0.0.1".into(),
                    port,
                },
                num_leds: 1,
                protocol: Protocol::KeyboardVisualizer,
            }]),
        };
        let mut ctx =
            DetectContext::with_parts(Vec::new(), Vec::new(), crate::dmi::DmiInfo::default(), true);
        let mut devices = driver.detect(&mut ctx);
        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].info().id, format!("udp:127.0.0.1:{port}"));
        assert_eq!(devices[0].info().kind, DeviceKind::LedStrip);

        devices[0].set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        let mut buffer = [0u8; 16];
        let (read, _) = receiver.recv_from(&mut buffer).unwrap();
        assert_eq!(buffer[..read], [0xAA, 1, 2, 3, 0x00, 0xB0]);
    }
}
