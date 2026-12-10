// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The few libc functions used, declared here so the crate needs no
//! dependencies.

use std::ffi::{c_int, c_short, c_ulong};

/// The ioctl request argument is `int` on musl and `unsigned long` on glibc.
#[cfg(target_env = "musl")]
pub type IoctlRequest = c_int;
#[cfg(not(target_env = "musl"))]
pub type IoctlRequest = c_ulong;

/// `struct pollfd` from <poll.h>.
#[repr(C)]
pub struct PollFd {
    pub fd: c_int,
    pub events: c_short,
    pub revents: c_short,
}

pub const POLLIN: c_short = 0x001;

extern "C" {
    pub fn ioctl(fd: c_int, request: IoctlRequest, ...) -> c_int;
    pub fn poll(fds: *mut PollFd, nfds: c_ulong, timeout: c_int) -> c_int;
}

/// `_IOC(dir, type, nr, size)` from <asm-generic/ioctl.h>.
pub const fn ioc(dir: u32, kind: u8, nr: u8, size: usize) -> u32 {
    (dir << 30) | ((size as u32 & 0x3FFF) << 16) | ((kind as u32) << 8) | nr as u32
}

pub const IOC_WRITE: u32 = 1;
pub const IOC_READ: u32 = 2;
