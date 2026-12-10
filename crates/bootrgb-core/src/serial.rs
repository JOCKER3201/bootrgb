// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Serial ports (USB CDC ACM such as `/dev/ttyACM0`, USB UART bridges) for
//! drivers whose devices take colours over a serial line, like OpenRGB's
//! `serial_port` and `find_usb_serial_port` on Linux.
//!
//! Discovery ([`enumerate_usb_serial_ports`], [`find_usb_serial_ports`])
//! only reads sysfs (`/sys/class/tty/*/device` up to the USB device) and
//! opens nothing. [`SerialPort`] opens the node without becoming its
//! controlling terminal, switches it to raw 8N1 mode at the requested baud
//! rate (no output processing, no echo, no flow control) and clears
//! `HUPCL`, so closing the port at the end of a one-shot run does not drop
//! DTR. Writes and reads wait a bounded time, so a stalled device cannot
//! hang the boot service. Only the Linux termios layout shared by x86, ARM,
//! RISC-V and LoongArch is supported; on other architectures
//! [`SerialPort::open`] returns an error.
//!
//! Device ids of serial devices use the scheme
//! `serial:<vid>:<pid>:<USB serial or bus id>` ([`UsbSerialPort::stable_id`]).

use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use crate::sys::{self, PollFd, POLLIN};

/// How long a write may wait for a device that does not take data.
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);

// <asm-generic/fcntl.h>, <asm-generic/termbits.h>
const O_NOCTTY: i32 = 0o400;
const O_NONBLOCK: i32 = 0o4000;

const IGNBRK: u32 = 0o1;
const BRKINT: u32 = 0o2;
const PARMRK: u32 = 0o10;
const ISTRIP: u32 = 0o40;
const INLCR: u32 = 0o100;
const IGNCR: u32 = 0o200;
const ICRNL: u32 = 0o400;
const IXON: u32 = 0o2000;
const IXANY: u32 = 0o4000;
const IXOFF: u32 = 0o10000;

const OPOST: u32 = 0o1;

const ISIG: u32 = 0o1;
const ICANON: u32 = 0o2;
const ECHO: u32 = 0o10;
const ECHOE: u32 = 0o20;
const ECHONL: u32 = 0o100;
const IEXTEN: u32 = 0o100000;

const CBAUD: u32 = 0o10017;
const CSIZE: u32 = 0o60;
const CS8: u32 = 0o60;
const CSTOPB: u32 = 0o100;
const CREAD: u32 = 0o200;
const PARENB: u32 = 0o400;
const HUPCL: u32 = 0o2000;
const CLOCAL: u32 = 0o4000;
const CRTSCTS: u32 = 0o20000000000;

const VTIME: usize = 5;
const VMIN: usize = 6;

const TCSANOW: i32 = 0;

/// `struct termios` of glibc and musl on Linux (60 bytes).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Termios {
    c_iflag: u32,
    c_oflag: u32,
    c_cflag: u32,
    c_lflag: u32,
    c_line: u8,
    c_cc: [u8; 32],
    c_ispeed: u32,
    c_ospeed: u32,
}

extern "C" {
    fn tcgetattr(fd: i32, termios: *mut Termios) -> i32;
    fn tcsetattr(fd: i32, actions: i32, termios: *const Termios) -> i32;
}

/// The `B<rate>` constant for a baud rate, `None` if unsupported.
fn baud_constant(baud: u32) -> Option<u32> {
    match baud {
        9_600 => Some(0o15),
        19_200 => Some(0o16),
        38_400 => Some(0o17),
        57_600 => Some(0o10001),
        115_200 => Some(0o10002),
        230_400 => Some(0o10003),
        460_800 => Some(0o10004),
        500_000 => Some(0o10005),
        576_000 => Some(0o10006),
        921_600 => Some(0o10007),
        1_000_000 => Some(0o10010),
        1_500_000 => Some(0o10012),
        2_000_000 => Some(0o10013),
        _ => None,
    }
}

/// Raw 8N1 mode without flow control (`cfmakeraw` plus the settings of
/// OpenRGB's `serial_port`) without hang-up on close; reading returns as
/// soon as one byte is there.
fn make_raw(termios: &mut Termios, baud: u32) -> io::Result<()> {
    let speed = baud_constant(baud).ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("unsupported baud rate {baud}"),
        )
    })?;

    termios.c_iflag &= !(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    termios.c_iflag &= !(IXON | IXOFF | IXANY);
    termios.c_oflag &= !OPOST;
    termios.c_lflag &= !(ECHO | ECHOE | ECHONL | ICANON | ISIG | IEXTEN);
    termios.c_cflag &= !(CBAUD | CSIZE | PARENB | CSTOPB | CRTSCTS | HUPCL);
    termios.c_cflag |= speed | CS8 | CREAD | CLOCAL;
    termios.c_cc[VMIN] = 1;
    termios.c_cc[VTIME] = 0;
    Ok(())
}

/// An open serial port in raw mode.
pub struct SerialPort {
    file: File,
}

impl SerialPort {
    /// Opens `path` (for example `/dev/ttyACM0`) at `baud`, 8N1.
    pub fn open(path: &Path, baud: u32) -> io::Result<SerialPort> {
        if !cfg!(any(
            target_arch = "x86",
            target_arch = "x86_64",
            target_arch = "arm",
            target_arch = "aarch64",
            target_arch = "riscv32",
            target_arch = "riscv64",
            target_arch = "loongarch64"
        )) {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "serial ports are not supported on this architecture",
            ));
        }

        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(O_NOCTTY | O_NONBLOCK)
            .open(path)?;
        let fd = file.as_raw_fd();
        let mut termios = Termios::default();

        // SAFETY: `termios` is a valid, writable `struct termios` of the
        // size libc expects, `fd` is open.
        if unsafe { tcgetattr(fd, &mut termios) } < 0 {
            return Err(io::Error::last_os_error());
        }

        make_raw(&mut termios, baud)?;

        // SAFETY: as above, read-only.
        if unsafe { tcsetattr(fd, TCSANOW, &termios) } < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(SerialPort { file })
    }

    /// Reads what is available, waiting up to `timeout` for the first byte.
    /// Returns 0 on timeout.
    pub fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let deadline = Instant::now() + timeout;

        loop {
            match self.file.read(buffer) {
                Ok(count) => return Ok(count),
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                    let left = deadline.saturating_duration_since(Instant::now());

                    if left.is_zero() {
                        return Ok(0);
                    }

                    let mut poll = PollFd {
                        fd: self.file.as_raw_fd(),
                        events: POLLIN,
                        revents: 0,
                    };
                    let millis = i32::try_from(left.as_millis().max(1)).unwrap_or(i32::MAX);

                    // SAFETY: `poll` is one valid pollfd for the open port.
                    if unsafe { sys::poll(&mut poll, 1, millis) } < 0 {
                        let err = io::Error::last_os_error();

                        if err.kind() != io::ErrorKind::Interrupted {
                            return Err(err);
                        }
                    }
                }
                Err(err) => return Err(err),
            }
        }
    }

    /// Discards bytes the device sent earlier and nobody read.
    pub fn flush_input(&mut self) -> io::Result<()> {
        let mut scratch = [0u8; 256];

        loop {
            match self.file.read(&mut scratch) {
                Ok(0) => return Ok(()),
                Ok(_) => {}
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => return Ok(()),
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) => return Err(err),
            }
        }
    }
}

impl Write for SerialPort {
    /// Writes all of `data`, waiting for a slow device for up to two
    /// seconds in total.
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let deadline = Instant::now() + WRITE_TIMEOUT;
        let mut written = 0;

        while written < data.len() {
            match self.file.write(&data[written..]) {
                Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
                Ok(count) => written += count,
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                    if Instant::now() >= deadline {
                        return Err(io::ErrorKind::TimedOut.into());
                    }

                    thread::sleep(Duration::from_millis(1));
                }
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) => return Err(err),
            }
        }

        Ok(written)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// A USB device that exposes a tty.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UsbSerialPort {
    /// `/dev/ttyACM0`, `/dev/ttyUSB0`, ...
    pub path: PathBuf,
    pub vendor_id: u16,
    pub product_id: u16,
    /// USB serial number string; empty when the device has none.
    pub serial: String,
    /// The USB device name in sysfs (`1-2.3`): the bus topology, stable
    /// across boots while the device stays in the same port.
    pub bus_id: String,
}

impl UsbSerialPort {
    /// `serial:<vid>:<pid>:<serial or bus id>`, the device id scheme for
    /// serial devices.
    pub fn stable_id(&self) -> String {
        let suffix = if self.serial.trim().is_empty() {
            self.bus_id.as_str()
        } else {
            self.serial.as_str()
        };

        format!(
            "serial:{:04x}:{:04x}:{}",
            self.vendor_id, self.product_id, suffix
        )
    }
}

/// Every tty that belongs to a USB device, sorted by path.
pub fn enumerate_usb_serial_ports() -> Vec<UsbSerialPort> {
    enumerate_usb_serial_ports_in(Path::new("/sys/class/tty"), Path::new("/dev"))
}

/// The ttys of USB devices with the given ids.
pub fn find_usb_serial_ports(vendor_id: u16, product_id: u16) -> Vec<UsbSerialPort> {
    enumerate_usb_serial_ports()
        .into_iter()
        .filter(|port| port.vendor_id == vendor_id && port.product_id == product_id)
        .collect()
}

fn read_trimmed(path: PathBuf) -> Option<String> {
    Some(fs::read_to_string(path).ok()?.trim().to_string())
}

fn enumerate_usb_serial_ports_in(class_dir: &Path, dev_dir: &Path) -> Vec<UsbSerialPort> {
    let Ok(entries) = fs::read_dir(class_dir) else {
        return Vec::new();
    };
    let mut ports = Vec::new();

    for entry in entries.flatten() {
        // Only ttys that have a parent device can belong to USB
        let Ok(device) = fs::canonicalize(entry.path().join("device")) else {
            continue;
        };

        // Walk up to the USB device: the directory with idVendor/idProduct
        let Some(usb) = device
            .ancestors()
            .find(|dir| dir.join("idVendor").is_file() && dir.join("idProduct").is_file())
        else {
            continue;
        };

        let (Some(vendor), Some(product)) = (
            read_trimmed(usb.join("idVendor")).and_then(|text| u16::from_str_radix(&text, 16).ok()),
            read_trimmed(usb.join("idProduct"))
                .and_then(|text| u16::from_str_radix(&text, 16).ok()),
        ) else {
            continue;
        };

        ports.push(UsbSerialPort {
            path: dev_dir.join(entry.file_name()),
            vendor_id: vendor,
            product_id: product,
            serial: read_trimmed(usb.join("serial")).unwrap_or_default(),
            bus_id: usb
                .file_name()
                .map(|name| name.to_string_lossy().into_owned())
                .unwrap_or_default(),
        });
    }

    ports.sort_by(|a, b| a.path.cmp(&b.path));
    ports
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;

    #[test]
    fn termios_has_the_libc_size() {
        assert_eq!(std::mem::size_of::<Termios>(), 60);
    }

    #[test]
    fn raw_mode_clears_translation_and_echo() {
        let mut termios = Termios {
            c_iflag: ICRNL | IXON | INLCR,
            c_oflag: OPOST | 0o4,
            c_cflag: PARENB | CSTOPB | 0o17,
            c_lflag: ECHO | ICANON | ISIG | IEXTEN,
            ..Termios::default()
        };
        make_raw(&mut termios, 115_200).unwrap();

        assert_eq!(termios.c_iflag & (ICRNL | IXON | INLCR), 0);
        assert_eq!(termios.c_oflag & OPOST, 0);
        assert_eq!(termios.c_oflag & 0o4, 0o4, "other output flags are kept");
        assert_eq!(termios.c_lflag & (ECHO | ICANON | ISIG | IEXTEN), 0);
        assert_eq!(termios.c_cflag & (PARENB | CSTOPB), 0);
        assert_eq!(termios.c_cflag & CBAUD, 0o10002);
        assert_eq!(termios.c_cflag & CSIZE, CS8);
        assert_ne!(termios.c_cflag & (CREAD | CLOCAL), 0);
        assert_eq!(termios.c_cc[VMIN], 1);
        assert_eq!(termios.c_cc[VTIME], 0);
    }

    #[test]
    fn rejects_unknown_baud_rates() {
        let mut termios = Termios::default();
        assert!(make_raw(&mut termios, 12_345).is_err());
        assert_eq!(baud_constant(9_600), Some(0o15));
        assert_eq!(baud_constant(1_000_000), Some(0o10010));
    }

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("bootrgb-serial-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A USB device with one interface and one tty, like cdc_acm makes.
    fn fake_usb_tty(
        root: &Path,
        tty: &str,
        bus_id: &str,
        vid: &str,
        pid: &str,
        serial: Option<&str>,
    ) {
        let usb = root
            .join("devices/pci0000:00/0000:00:14.0/usb1")
            .join(bus_id);
        let interface = usb.join(format!("{bus_id}:1.0"));
        let tty_dir = interface.join("tty").join(tty);

        fs::create_dir_all(&tty_dir).unwrap();
        fs::write(usb.join("idVendor"), format!("{vid}\n")).unwrap();
        fs::write(usb.join("idProduct"), format!("{pid}\n")).unwrap();

        if let Some(serial) = serial {
            fs::write(usb.join("serial"), format!("{serial}\n")).unwrap();
        }

        let class = root.join("class/tty");
        fs::create_dir_all(&class).unwrap();
        symlink(&tty_dir, class.join(tty)).unwrap();
        symlink(&interface, tty_dir.join("device")).unwrap();
    }

    #[test]
    fn finds_usb_ttys_by_ids() {
        let root = temp_dir("find");

        fake_usb_tty(&root, "ttyACM0", "1-2.3", "1209", "2201", Some("RAISE-1"));
        fake_usb_tty(&root, "ttyACM1", "1-4", "1a86", "7523", None);

        // A virtual tty without a device
        fs::create_dir_all(root.join("virtual/tty0")).unwrap();
        symlink(root.join("virtual/tty0"), root.join("class/tty/tty0")).unwrap();

        let ports = enumerate_usb_serial_ports_in(&root.join("class/tty"), Path::new("/dev"));

        assert_eq!(ports.len(), 2);
        assert_eq!(ports[0].path, PathBuf::from("/dev/ttyACM0"));
        assert_eq!((ports[0].vendor_id, ports[0].product_id), (0x1209, 0x2201));
        assert_eq!(ports[0].serial, "RAISE-1");
        assert_eq!(ports[0].bus_id, "1-2.3");
        assert_eq!(ports[0].stable_id(), "serial:1209:2201:RAISE-1");
        assert_eq!(ports[1].stable_id(), "serial:1a86:7523:1-4");

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn missing_class_directory_is_empty() {
        assert!(
            enumerate_usb_serial_ports_in(Path::new("/nonexistent/tty"), Path::new("/dev"))
                .is_empty()
        );
    }
}
