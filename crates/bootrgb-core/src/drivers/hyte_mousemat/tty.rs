// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A raw USB CDC ACM serial port, the smallest amount of tty handling the
//! HYTE mousemat needs.
//!
//! OpenRGB detaches the kernel's `cdc_acm` driver and talks to the bulk
//! endpoint through libusb. bootrgb keeps `cdc_acm` and writes to the tty
//! node instead, which needs the line discipline out of the way: a cooked
//! tty would turn every 0x0A byte of a colour packet into 0x0D 0x0A. That
//! takes two `TCGETS`/`TCSETS` ioctls, the only `unsafe` code of the driver.
//! It has no dependency on the driver and is meant to move into the core as
//! a `serial` module when more serial devices are ported.
//!
//! The termios layout and request numbers are the kernel's generic ones
//! (x86, ARM, RISC-V); on other architectures [`open_raw`] reports
//! `Unsupported`.

/// `struct termios` of <asm-generic/termbits.h> (`NCCS` is 19).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Termios {
    pub input: u32,
    pub output: u32,
    pub control: u32,
    pub local: u32,
    pub line: u8,
    pub chars: [u8; 19],
}

// c_iflag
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
// c_oflag
const OPOST: u32 = 0o1;
// c_cflag
const CSIZE: u32 = 0o60;
const CS8: u32 = 0o60;
const CREAD: u32 = 0o200;
const PARENB: u32 = 0o400;
const HUPCL: u32 = 0o2000;
const CLOCAL: u32 = 0o4000;
// c_lflag
const ISIG: u32 = 0o1;
const ICANON: u32 = 0o2;
const ECHO: u32 = 0o10;
const ECHONL: u32 = 0o100;
const IEXTEN: u32 = 0o100000;
// c_cc indices
const VTIME: usize = 5;
const VMIN: usize = 6;

impl Termios {
    /// glibc's `cfmakeraw`, plus: ignore modem control lines (`CLOCAL`),
    /// no software flow control, and do not drop DTR when the port is
    /// closed (`HUPCL`), so the device does not see a disconnect when the
    /// boot service exits.
    pub fn make_raw(&mut self) {
        self.input &=
            !(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXANY | IXOFF);
        self.output &= !OPOST;
        self.local &= !(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
        self.control &= !(CSIZE | PARENB | HUPCL);
        self.control |= CS8 | CREAD | CLOCAL;
        self.chars[VMIN] = 1;
        self.chars[VTIME] = 0;
    }
}

#[cfg(any(
    target_arch = "x86",
    target_arch = "x86_64",
    target_arch = "arm",
    target_arch = "aarch64",
    target_arch = "riscv64"
))]
mod imp {
    use super::Termios;
    use crate::sys::{ioctl, IoctlRequest};
    use std::fs::{File, OpenOptions};
    use std::io;
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;
    use std::path::Path;

    const TCGETS: u32 = 0x5401;
    const TCSETS: u32 = 0x5402;
    const O_NOCTTY: i32 = 0o400;
    const O_NONBLOCK: i32 = 0o4000;

    /// Opens `path` write-only without waiting for a carrier and puts it in
    /// raw mode. Writes can return `WouldBlock`.
    pub fn open_raw(path: &Path) -> io::Result<File> {
        let file = OpenOptions::new()
            .write(true)
            .custom_flags(O_NOCTTY | O_NONBLOCK)
            .open(path)?;
        let fd = file.as_raw_fd();
        let mut termios = Termios::default();

        // SAFETY: `termios` has the kernel's `struct termios` layout and
        // outlives the call; TCGETS writes at most its size.
        if unsafe { ioctl(fd, TCGETS as IoctlRequest, &mut termios as *mut Termios) } < 0 {
            return Err(io::Error::last_os_error());
        }

        termios.make_raw();

        // SAFETY: as above; TCSETS only reads the structure.
        if unsafe { ioctl(fd, TCSETS as IoctlRequest, &termios as *const Termios) } < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(file)
    }
}

#[cfg(not(any(
    target_arch = "x86",
    target_arch = "x86_64",
    target_arch = "arm",
    target_arch = "aarch64",
    target_arch = "riscv64"
)))]
mod imp {
    use std::fs::File;
    use std::io;
    use std::path::Path;

    pub fn open_raw(_path: &Path) -> io::Result<File> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "raw serial ports are not supported on this architecture",
        ))
    }
}

pub use imp::open_raw;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_mode_clears_cooking_and_keeps_eight_bits() {
        let mut termios = Termios {
            input: ICRNL | IXON | INLCR | 0o20,
            output: OPOST | 0o4,
            control: HUPCL | PARENB | 0o17 | CREAD,
            local: ICANON | ECHO | ISIG | IEXTEN | 0o20,
            line: 0,
            chars: [0; 19],
        };

        termios.make_raw();

        assert_eq!(termios.input & (ICRNL | IXON | INLCR | IGNCR), 0);
        assert_eq!(termios.input & 0o20, 0o20, "unrelated flags are kept");
        assert_eq!(termios.output & OPOST, 0);
        assert_eq!(termios.local & (ICANON | ECHO | ISIG | IEXTEN), 0);
        assert_eq!(termios.local & 0o20, 0o20);
        assert_eq!(termios.control & CSIZE, CS8);
        assert_eq!(termios.control & (HUPCL | PARENB), 0);
        assert_ne!(termios.control & CLOCAL, 0);
        assert_eq!((termios.chars[VMIN], termios.chars[VTIME]), (1, 0));
    }

    #[test]
    fn layout_is_the_kernels() {
        assert_eq!(std::mem::size_of::<Termios>(), 36);
    }
}
