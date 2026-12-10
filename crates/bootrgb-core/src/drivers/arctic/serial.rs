// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A minimal Linux serial port layer for the Arctic and DMX drivers: USB
//! serial port discovery through sysfs and raw 8N1/8N2 port I/O with
//! modem-control and break support.
//!
//! Port setup follows OpenRGB's `serial_port` (Linux path): the node is
//! opened read/write, without controlling terminal, non-blocking; an
//! exclusive advisory `flock` keeps two programs (bootrgb and OpenRGB) from
//! driving the same port; the baud rate is set with `TCSETS2` (`BOTHER`,
//! which also covers the non-standard 250000 baud of DMX and the Arctic
//! controller) and the line is put into raw mode. Unlike OpenRGB the
//! hang-up-on-close flag is cleared, so closing the port at the end of a
//! one-shot run does not lower the modem control lines (DTR, RTS) of the
//! device.
//!
//! The termios2 layout and the ioctl numbers are those of the asm-generic
//! ABI (x86, ARM, AArch64, RISC-V, LoongArch); other architectures get an
//! `Unsupported` error when a port is opened.
//!
//! This module holds the only `unsafe` code of the Arctic and DMX drivers
//! (ioctl, poll, flock), in the style of the core's `hid` layer. It is
//! self-contained so it can move into the core unchanged.

use std::ffi::{c_int, c_short, c_ulong};
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::sys::{self, ioctl, IoctlRequest, PollFd, IOC_READ, IOC_WRITE, POLLIN};
use crate::sysfs;

const SYS_CLASS_TTY: &str = "/sys/class/tty";

const POLLOUT: c_short = 0x004;

/// How long a write may wait for the port to take more data.
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);

/// OpenRGB holds the break for 1 ms (`usleep(1000)`).
const BREAK_DURATION: Duration = Duration::from_millis(1);

// <asm-generic/fcntl.h>
const O_NOCTTY: i32 = 0o400;
const O_NONBLOCK: i32 = 0o4000;

// <sys/file.h>
const LOCK_EX: c_int = 2;
const LOCK_NB: c_int = 4;

// <asm-generic/ioctls.h>
const TIOCMBIS: u32 = 0x5416;
const TIOCMBIC: u32 = 0x5417;
const TIOCSBRK: u32 = 0x5427;
const TIOCCBRK: u32 = 0x5428;
const TCSBRK: u32 = 0x5409;
const TCFLSH: u32 = 0x540B;
const TCIFLUSH: usize = 0;

const TIOCM_DTR: c_int = 0x002;
const TIOCM_RTS: c_int = 0x004;

const TCGETS2: u32 = sys::ioc(IOC_READ, b'T', 0x2A, std::mem::size_of::<Termios2>());
const TCSETS2: u32 = sys::ioc(IOC_WRITE, b'T', 0x2B, std::mem::size_of::<Termios2>());

// <asm-generic/termbits.h>
const CBAUD: u32 = 0o010017;
const BOTHER: u32 = 0o010000;
const CSIZE: u32 = 0o000060;
const CS8: u32 = 0o000060;
const CSTOPB: u32 = 0o000100;
const CREAD: u32 = 0o000200;
const PARENB: u32 = 0o000400;
const PARODD: u32 = 0o001000;
const HUPCL: u32 = 0o002000;
const CLOCAL: u32 = 0o004000;
const CRTSCTS: u32 = 0o20000000000;

const ISIG: u32 = 0o000001;
const ICANON: u32 = 0o000002;
const ECHO: u32 = 0o000010;
const ECHOE: u32 = 0o000020;
const ECHONL: u32 = 0o000100;
const IEXTEN: u32 = 0o100000;

const IGNBRK: u32 = 0o000001;
const BRKINT: u32 = 0o000002;
const PARMRK: u32 = 0o000010;
const ISTRIP: u32 = 0o000040;
const INLCR: u32 = 0o000100;
const IGNCR: u32 = 0o000200;
const ICRNL: u32 = 0o000400;
const IXON: u32 = 0o002000;
const IXANY: u32 = 0o004000;
const IXOFF: u32 = 0o010000;

const OPOST: u32 = 0o000001;

/// `struct termios2` of the asm-generic ABI (44 bytes).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Termios2 {
    c_iflag: u32,
    c_oflag: u32,
    c_cflag: u32,
    c_lflag: u32,
    c_line: u8,
    c_cc: [u8; 19],
    c_ispeed: u32,
    c_ospeed: u32,
}

/// Raw mode, 8 data bits, no parity, no flow control, `baud` (and a second
/// stop bit if asked): what OpenRGB's `serial_port` sets up (plus
/// `CREAD | CLOCAL`, and without `HUPCL`).
fn configure(options: &mut Termios2, baud: u32, two_stop_bits: bool) {
    options.c_cflag &= !(CBAUD | PARENB | PARODD | CSIZE | CSTOPB | CRTSCTS | HUPCL);
    options.c_cflag |= BOTHER | CS8 | CREAD | CLOCAL;

    if two_stop_bits {
        options.c_cflag |= CSTOPB;
    }

    options.c_ispeed = baud;
    options.c_ospeed = baud;

    options.c_lflag &= !(ICANON | ECHO | ECHOE | ECHONL | ISIG | IEXTEN);
    options.c_iflag &=
        !(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    options.c_oflag &= !OPOST;
}

extern "C" {
    fn flock(fd: c_int, operation: c_int) -> c_int;
}

/// A raw serial port.
pub struct SerialPort {
    file: File,
}

impl SerialPort {
    /// Opens `path` at `baud`, 8 data bits, no parity, one or two stop bits.
    /// Fails with `WouldBlock` when another process holds the port's
    /// advisory lock.
    pub fn open(path: &Path, baud: u32, two_stop_bits: bool) -> io::Result<SerialPort> {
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
                "serial port setup is not implemented for this architecture",
            ));
        }

        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(O_NOCTTY | O_NONBLOCK)
            .open(path)?;
        let fd = file.as_raw_fd();

        // SAFETY: `fd` is a valid open descriptor owned by `file`.
        if unsafe { flock(fd, LOCK_EX | LOCK_NB) } < 0 {
            return Err(io::Error::last_os_error());
        }

        let mut options = Termios2::default();

        // SAFETY: the kernel writes one `struct termios2` into `options`.
        let ret = unsafe { ioctl(fd, TCGETS2 as IoctlRequest, &mut options as *mut Termios2) };

        if ret < 0 {
            return Err(io::Error::last_os_error());
        }

        configure(&mut options, baud, two_stop_bits);

        // SAFETY: the kernel reads one `struct termios2` from `options`.
        let ret = unsafe { ioctl(fd, TCSETS2 as IoctlRequest, &options as *const Termios2) };

        if ret < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(SerialPort { file })
    }

    /// Raises or lowers one modem control line (`TIOCMBIS`/`TIOCMBIC`).
    fn set_modem_line(&mut self, line: c_int, on: bool) -> io::Result<()> {
        let request = if on { TIOCMBIS } else { TIOCMBIC };

        // SAFETY: the kernel reads one int through the pointer.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                request as IoctlRequest,
                &line as *const c_int,
            )
        };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    /// Raises or lowers DTR.
    pub fn set_dtr(&mut self, on: bool) -> io::Result<()> {
        self.set_modem_line(TIOCM_DTR, on)
    }

    /// Raises or lowers RTS.
    pub fn set_rts(&mut self, on: bool) -> io::Result<()> {
        self.set_modem_line(TIOCM_RTS, on)
    }

    fn break_ioctl(&mut self, request: u32) -> io::Result<()> {
        // SAFETY: TIOCSBRK and TIOCCBRK take no argument.
        let ret = unsafe { ioctl(self.file.as_raw_fd(), request as IoctlRequest) };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    /// Holds the line in the break state for 1 ms, like OpenRGB's
    /// `serial_break` (`TIOCSBRK`, sleep, `TIOCCBRK`).
    pub fn send_break(&mut self) -> io::Result<()> {
        self.break_ioctl(TIOCSBRK)?;
        thread::sleep(BREAK_DURATION);
        self.break_ioctl(TIOCCBRK)
    }

    /// Discards received but unread data (`tcflush(TCIFLUSH)`).
    pub fn flush_input(&mut self) -> io::Result<()> {
        // SAFETY: TCFLSH takes the queue selector by value.
        let ret = unsafe { ioctl(self.file.as_raw_fd(), TCFLSH as IoctlRequest, TCIFLUSH) };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    /// Waits up to `timeout` for the descriptor to become ready for `events`.
    fn wait(&self, events: c_short, timeout: Duration) -> io::Result<bool> {
        let mut fds = PollFd {
            fd: self.file.as_raw_fd(),
            events,
            revents: 0,
        };
        let millis = i32::try_from(timeout.as_millis()).unwrap_or(i32::MAX);

        // SAFETY: one valid pollfd structure.
        let ret = unsafe { sys::poll(&mut fds, 1 as c_ulong, millis) };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(ret > 0)
        }
    }

    /// Reads what arrives within `timeout`; 0 when nothing did.
    pub fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        if !self.wait(POLLIN, timeout)? {
            return Ok(0);
        }

        match self.file.read(buffer) {
            Ok(count) => Ok(count),
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => Ok(0),
            Err(err) => Err(err),
        }
    }

    /// Writes all of `data`, then waits until it has left the port
    /// (`tcdrain`).
    pub fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        let mut written = 0;

        while written < data.len() {
            match self.file.write(&data[written..]) {
                Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
                Ok(count) => written += count,
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                    if !self.wait(POLLOUT, WRITE_TIMEOUT)? {
                        return Err(io::ErrorKind::TimedOut.into());
                    }
                }
                Err(err) => return Err(err),
            }
        }

        // SAFETY: TCSBRK with a non-zero argument is `tcdrain`.
        let ret = unsafe { ioctl(self.file.as_raw_fd(), TCSBRK as IoctlRequest, 1usize) };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }
}

/// A tty node that belongs to a USB device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UsbSerialPort {
    /// `ttyUSB0`.
    pub name: String,
    /// `/dev/ttyUSB0`.
    pub path: PathBuf,
    /// The USB port path of the device (`1-2.3`), stable while the device
    /// stays in the same socket.
    pub usb_port: String,
}

/// The closest ancestor of a tty's real sysfs path that is a USB device
/// (`is_usb_device` tells that), as its directory.
fn usb_device_dir(real_path: &Path, is_usb_device: impl Fn(&Path) -> bool) -> Option<PathBuf> {
    real_path
        .ancestors()
        .skip(1)
        .find(|dir| is_usb_device(dir))
        .map(Path::to_path_buf)
}

fn is_usb_device(dir: &Path) -> bool {
    dir.join("idVendor").is_file() && dir.join("idProduct").is_file()
}

fn port_name(usb_dir: &Path) -> Option<String> {
    Some(usb_dir.file_name()?.to_str()?.to_string())
}

/// The USB port path behind `/sys/class/tty/<tty_name>`.
pub fn usb_port_of(tty_name: &str) -> Option<String> {
    let real = fs::canonicalize(Path::new(SYS_CLASS_TTY).join(tty_name)).ok()?;
    port_name(&usb_device_dir(&real, is_usb_device)?)
}

/// Every tty node of a USB device with the given ids, sorted by name
/// (OpenRGB `find_usb_serial_port`).
pub fn find_usb_serial_ports(vendor_id: u16, product_id: u16) -> Vec<UsbSerialPort> {
    let Ok(entries) = fs::read_dir(SYS_CLASS_TTY) else {
        return Vec::new();
    };
    let mut ports = Vec::new();

    for entry in entries.flatten() {
        let Some(name) = entry.file_name().to_str().map(str::to_string) else {
            continue;
        };
        let Ok(real) = fs::canonicalize(entry.path()) else {
            continue;
        };
        let Some(usb_dir) = usb_device_dir(&real, is_usb_device) else {
            continue;
        };

        if sysfs::read_hex_u16(usb_dir.join("idVendor")) != Some(vendor_id)
            || sysfs::read_hex_u16(usb_dir.join("idProduct")) != Some(product_id)
        {
            continue;
        }

        let Some(usb_port) = port_name(&usb_dir) else {
            continue;
        };

        ports.push(UsbSerialPort {
            path: Path::new("/dev").join(&name),
            name,
            usb_port,
        });
    }

    ports.sort_by(|a, b| a.name.cmp(&b.name));
    ports
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn termios2_matches_the_kernel_layout() {
        assert_eq!(std::mem::size_of::<Termios2>(), 44);
        assert_eq!(TCGETS2, 0x802C_542A);
        assert_eq!(TCSETS2, 0x402C_542B);
    }

    #[test]
    fn configures_raw_8n1_and_8n2() {
        let original = Termios2 {
            c_iflag: IXON | ICRNL | IGNBRK | 0o40000000,
            c_oflag: OPOST | 0o000004,
            // 9600 baud, 7E1 with parity odd, 2 stop bits, flow control,
            // hang-up on close
            c_cflag: 0o000015 | 0o000040 | PARENB | PARODD | CSTOPB | CRTSCTS | HUPCL,
            c_lflag: ISIG | ICANON | ECHO | ECHOE | ECHONL | IEXTEN | 0o001000,
            c_line: 0,
            c_cc: [1; 19],
            c_ispeed: 9600,
            c_ospeed: 9600,
        };

        let mut options = original;
        configure(&mut options, 250_000, false);

        assert_eq!(
            options.c_cflag,
            BOTHER | CS8 | CREAD | CLOCAL,
            "8N1, one stop bit, custom baud, no flow control, no hang-up"
        );
        assert_eq!((options.c_ispeed, options.c_ospeed), (250_000, 250_000));
        // Unrelated bits survive
        assert_eq!(options.c_lflag, 0o001000);
        assert_eq!(options.c_iflag, 0o40000000);
        assert_eq!(options.c_oflag, 0o000004);
        assert_eq!(options.c_cc, [1; 19]);

        let mut options = original;
        configure(&mut options, 250_000, true);
        assert_eq!(options.c_cflag, BOTHER | CS8 | CSTOPB | CREAD | CLOCAL);
    }

    #[test]
    fn finds_the_usb_device_above_a_tty() {
        let real = Path::new(
            "/sys/devices/pci0000:00/0000:00:14.0/usb1/1-2/1-2.3/1-2.3:1.0/ttyUSB0/tty/ttyUSB0",
        );
        let dir = usb_device_dir(real, |dir| dir.ends_with("1-2.3") || dir.ends_with("usb1"))
            .expect("usb device");

        assert_eq!(
            dir,
            Path::new("/sys/devices/pci0000:00/0000:00:14.0/usb1/1-2/1-2.3")
        );
        assert_eq!(port_name(&dir).as_deref(), Some("1-2.3"));

        // The tty itself is never taken for the device
        assert_eq!(usb_device_dir(real, |dir| dir == real), None);
        assert_eq!(
            usb_device_dir(Path::new("/sys/devices/virtual/tty/tty0"), |_| false),
            None
        );
    }
}
