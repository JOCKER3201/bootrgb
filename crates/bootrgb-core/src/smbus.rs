// SPDX-License-Identifier: GPL-2.0-or-later
//
//! SMBus/I2C access through the Linux i2c-dev interface and enumeration of
//! the adapters, following OpenRGB `i2c_smbus/Linux/i2c_smbus_linux.cpp`.
//!
//! Safety rules enforced here, for every driver:
//! - The slave address is selected with `I2C_SLAVE`, never with
//!   `I2C_SLAVE_FORCE`, so addresses owned by kernel drivers (spd5118,
//!   ee1004, ...) are reported as busy instead of being taken over. Raw
//!   `I2C_RDWR` transfers, which the kernel does not check, are refused for
//!   addresses that have a bound kernel driver.
//! - On DIMM buses ([`AdapterInfo::is_dram_smbus`]) addresses 0x48-0x57
//!   (DDR5 PMICs and SPD hubs) are refused; only [`crate::spd`] reads SPD
//!   data there, through sysfs first. The PMIC half, 0x48-0x4F, is opened
//!   only once the SPD data of that adapter shows nothing but DDR4 or older
//!   memory ([`Bus::set_pmic_protection`]); motherboard controllers such as
//!   ASUS Aura at 0x4E/0x4F live there on DDR4 boards.
//! - On every other bus, data writes to 0x50-0x57 are refused when that
//!   address, or 0x50 of the same bus, answers like a monitor's EDID
//!   EEPROM ([`EEPROM_ADDRESSES`]). GPU adapters include the display DDC
//!   buses, and many monitor EEPROMs are not write-protected. The check
//!   only reads (no register pointer is written) and runs once per address.

use std::ffi::c_ulong;
use std::fs::{self, File, OpenOptions};
use std::io;
use std::ops::{Deref, DerefMut};
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use crate::pci;
use crate::sys::{ioctl, IoctlRequest};
use crate::sysfs;

const I2C_SLAVE: c_ulong = 0x0703;
const I2C_FUNCS: c_ulong = 0x0705;
const I2C_RDWR: c_ulong = 0x0707;
const I2C_SMBUS: c_ulong = 0x0720;

const I2C_M_RD: u16 = 0x0001;

const I2C_SMBUS_READ: u8 = 1;
const I2C_SMBUS_WRITE: u8 = 0;

const I2C_SMBUS_QUICK: u32 = 0;
const I2C_SMBUS_BYTE: u32 = 1;
const I2C_SMBUS_BYTE_DATA: u32 = 2;
const I2C_SMBUS_WORD_DATA: u32 = 3;
const I2C_SMBUS_BLOCK_DATA: u32 = 5;
const I2C_SMBUS_I2C_BLOCK_DATA: u32 = 8;

/// Largest payload of an SMBus block transfer.
pub const SMBUS_BLOCK_MAX: usize = 32;

/// Addresses refused on DIMM buses outside [`crate::spd`].
pub const PROTECTED_DIMM_ADDRESSES: std::ops::RangeInclusive<u8> = 0x48..=0x57;
/// The DDR5 PMIC part of [`PROTECTED_DIMM_ADDRESSES`].
pub const PMIC_ADDRESSES: std::ops::RangeInclusive<u8> = 0x48..=0x4F;

/// EEPROM addresses (EDID, SPD) guarded on buses without the DIMM
/// protection.
pub const EEPROM_ADDRESSES: std::ops::RangeInclusive<u8> = 0x50..=0x57;

/// The fixed header every EDID base block starts with.
pub const EDID_HEADER: [u8; 8] = [0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00];

/// Bytes read sequentially to look for an EDID header: twice a 24C02, or
/// all of a 24C04, whose address counter wraps around, so the header shows
/// up wherever the counter stood.
const EDID_SCAN_LEN: usize = 512;
/// Size of one read message of the EDID scan.
const EDID_SCAN_CHUNK: usize = 32;

/// True when `bytes`, read sequentially from a wrapping EEPROM, contain
/// the EDID header at any rotation.
pub fn contains_edid_header(bytes: &[u8]) -> bool {
    let len = bytes.len();

    len >= EDID_HEADER.len()
        && (0..len).any(|start| {
            EDID_HEADER
                .iter()
                .enumerate()
                .all(|(offset, &byte)| bytes[(start + offset) % len] == byte)
        })
}

/// `union i2c_smbus_data` from <linux/i2c.h>.
#[repr(C)]
union SmbusData {
    byte: u8,
    word: u16,
    block: [u8; SMBUS_BLOCK_MAX + 2],
}

/// `struct i2c_smbus_ioctl_data` from <linux/i2c-dev.h>.
#[repr(C)]
struct SmbusIoctlData {
    read_write: u8,
    command: u8,
    size: u32,
    data: *mut SmbusData,
}

/// `struct i2c_msg` from <linux/i2c.h>.
#[repr(C)]
struct I2cMsg {
    addr: u16,
    flags: u16,
    len: u16,
    buf: *mut u8,
}

/// `struct i2c_rdwr_ioctl_data` from <linux/i2c-dev.h>.
#[repr(C)]
struct I2cRdwrIoctlData {
    msgs: *mut I2cMsg,
    nmsgs: u32,
}

/// An open SMBus adapter (`/dev/i2c-N`).
pub struct Bus {
    file: File,
    number: Option<u32>,
    selected: Option<u8>,
    protect_dimms: bool,
    /// Whether [`PMIC_ADDRESSES`] stay refused on a DIMM bus.
    protect_pmic: bool,
    /// Per address of [`EEPROM_ADDRESSES`]: `Some(true)` once it was found
    /// to hold (or share a bus with) an EDID EEPROM.
    edid: [Option<bool>; 8],
}

/// A bus shared by every device on one adapter. Lock it for a whole
/// multi-transaction register sequence so that sequences of different
/// devices cannot interleave.
pub type SharedBus = Arc<Mutex<Bus>>;

/// How long [`lock`] waits for another process to release the adapter.
const PROCESS_LOCK_TIMEOUT: Duration = Duration::from_secs(3);
const PROCESS_LOCK_POLL: Duration = Duration::from_millis(5);

/// Exclusive access to a shared bus: the in-process mutex plus an advisory
/// `flock` on the open `/dev/i2c-N`, so that the boot service, the CLI and
/// the GUI never interleave their register sequences on one adapter.
/// OpenRGB takes no such lock; running both at once is still unsafe.
pub struct BusGuard<'a> {
    bus: MutexGuard<'a, Bus>,
    file_locked: bool,
}

impl Deref for BusGuard<'_> {
    type Target = Bus;

    fn deref(&self) -> &Bus {
        &self.bus
    }
}

impl DerefMut for BusGuard<'_> {
    fn deref_mut(&mut self) -> &mut Bus {
        &mut self.bus
    }
}

impl Drop for BusGuard<'_> {
    fn drop(&mut self) {
        if self.file_locked {
            let _ = self.bus.file.unlock();
        }
    }
}

/// Locks a shared bus, recovering from a poisoned lock (a panicking driver
/// cannot leave the bus in a state worse than an interrupted transfer), and
/// then takes the cross-process lock on the adapter. When another process
/// holds the adapter for longer than [`PROCESS_LOCK_TIMEOUT`] (or the file
/// cannot be locked at all) the sequence goes ahead without it rather than
/// stalling the boot service.
pub fn lock(bus: &SharedBus) -> BusGuard<'_> {
    let bus = bus.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    let deadline = Instant::now() + PROCESS_LOCK_TIMEOUT;

    let file_locked = loop {
        match bus.file.try_lock() {
            Ok(()) => break true,
            Err(fs::TryLockError::WouldBlock) if Instant::now() < deadline => {
                thread::sleep(PROCESS_LOCK_POLL);
            }
            Err(_) => break false,
        }
    };

    BusGuard { bus, file_locked }
}

fn adapter_number(path: &Path) -> Option<u32> {
    path.file_name()?
        .to_str()?
        .strip_prefix("i2c-")?
        .parse()
        .ok()
}

impl Bus {
    /// Opens `/dev/i2c-N`. `protect_dimms` refuses 0x48-0x57 (set it for
    /// DIMM buses; [`Adapter`] does that automatically).
    pub fn open(path: &Path, protect_dimms: bool) -> io::Result<Bus> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;

        Ok(Bus {
            file,
            number: adapter_number(path),
            selected: None,
            protect_dimms,
            protect_pmic: true,
            edid: [None; 8],
        })
    }

    /// Opens or closes [`PMIC_ADDRESSES`] on a DIMM bus; the SPD hub range
    /// 0x50-0x57 stays refused. Only for a bus whose SPD data shows DDR4 or
    /// older memory and no DDR5 ([`crate::detect::DetectContext::spd`]
    /// does this).
    pub fn set_pmic_protection(&mut self, protect: bool) {
        self.protect_pmic = protect;
    }

    /// Refuses data writes to a monitor EEPROM; see the module docs.
    fn check_write(&mut self, address: u8) -> io::Result<()> {
        self.check_address(address)?;

        if self.protect_dimms || !EEPROM_ADDRESSES.contains(&address) {
            return Ok(());
        }

        let on_ddc_bus = self.holds_edid(0x50) || (address != 0x50 && self.holds_edid(address));

        if on_ddc_bus {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                format!("address 0x{address:02x} is on a bus with a monitor EDID EEPROM"),
            ));
        }

        Ok(())
    }

    /// Whether `address` answers like an EDID EEPROM. Reads only: plain
    /// I2C reads continue from the EEPROM's address counter, and SMBus
    /// "receive byte" is the fallback for adapters without `I2C_RDWR`. A
    /// device that does not answer reads at all is no EEPROM.
    fn holds_edid(&mut self, address: u8) -> bool {
        let slot = usize::from(address - EEPROM_ADDRESSES.start());

        if let Some(known) = self.edid[slot] {
            return known;
        }

        // A kernel client (at24, ee1004, ...) on a non-DIMM bus is an EEPROM
        if self.kernel_driver_bound(address) {
            self.edid[slot] = Some(true);
            return true;
        }

        let mut bytes = vec![0u8; EDID_SCAN_LEN];
        let mut complete = bytes
            .chunks_mut(EDID_SCAN_CHUNK)
            .try_for_each(|chunk| self.i2c_read(address, chunk))
            .is_ok();

        if !complete {
            complete = bytes
                .iter_mut()
                .try_for_each(|byte| {
                    *byte = self.read_byte(address)?;
                    Ok::<(), io::Error>(())
                })
                .is_ok();
        }

        let found = complete && contains_edid_header(&bytes);
        self.edid[slot] = Some(found);
        found
    }

    fn check_address(&self, address: u8) -> io::Result<()> {
        if address > 0x7F {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "I2C addresses are 7-bit",
            ));
        }

        let refused = self.protect_dimms
            && PROTECTED_DIMM_ADDRESSES.contains(&address)
            && (self.protect_pmic || !PMIC_ADDRESSES.contains(&address));

        if refused {
            let what = if PMIC_ADDRESSES.contains(&address) {
                "a possible DDR5 PMIC"
            } else {
                "SPD"
            };

            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                format!("address 0x{address:02x} on a DIMM bus is reserved for {what}"),
            ));
        }

        Ok(())
    }

    /// True when a kernel driver is bound to `address` on this adapter.
    pub fn kernel_driver_bound(&self, address: u8) -> bool {
        match self.number {
            Some(number) => Path::new(&format!(
                "/sys/bus/i2c/devices/{number}-{address:04x}/driver"
            ))
            .exists(),
            // Unknown adapter number: assume the worst for raw transfers
            None => true,
        }
    }

    fn select(&mut self, address: u8) -> io::Result<()> {
        if self.selected == Some(address) {
            return Ok(());
        }

        // SAFETY: I2C_SLAVE takes the 7-bit slave address as an integer.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                I2C_SLAVE as IoctlRequest,
                c_ulong::from(address),
            )
        };

        if ret < 0 {
            self.selected = None;
            return Err(io::Error::last_os_error());
        }

        self.selected = Some(address);
        Ok(())
    }

    fn transfer_unchecked(
        &mut self,
        address: u8,
        read_write: u8,
        command: u8,
        size: u32,
        data: &mut SmbusData,
    ) -> io::Result<()> {
        self.select(address)?;

        let mut args = SmbusIoctlData {
            read_write,
            command,
            size,
            data: data as *mut SmbusData,
        };

        // SAFETY: `args` and the data union it points to stay valid for the
        // whole call, and their layout matches the kernel structures.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                I2C_SMBUS as IoctlRequest,
                &mut args as *mut SmbusIoctlData,
            )
        };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    fn transfer(
        &mut self,
        address: u8,
        read_write: u8,
        command: u8,
        size: u32,
        data: &mut SmbusData,
    ) -> io::Result<()> {
        self.check_address(address)?;
        self.transfer_unchecked(address, read_write, command, size, data)
    }

    /// [`Self::transfer`] for transactions that carry data to the device.
    fn transfer_write(
        &mut self,
        address: u8,
        command: u8,
        size: u32,
        data: &mut SmbusData,
    ) -> io::Result<()> {
        self.check_write(address)?;
        self.transfer_unchecked(address, I2C_SMBUS_WRITE, command, size, data)
    }

    fn empty_data() -> SmbusData {
        SmbusData {
            block: [0; SMBUS_BLOCK_MAX + 2],
        }
    }

    /// The adapter's `I2C_FUNC_*` bit mask.
    pub fn functionality(&mut self) -> io::Result<c_ulong> {
        let mut funcs: c_ulong = 0;

        // SAFETY: I2C_FUNCS stores an unsigned long through the pointer.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                I2C_FUNCS as IoctlRequest,
                &mut funcs as *mut c_ulong,
            )
        };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(funcs)
        }
    }

    /// SMBus "quick command"; `read` selects the R/W bit.
    pub fn write_quick(&mut self, address: u8, read: bool) -> io::Result<()> {
        let mut data = Self::empty_data();
        let read_write = if read {
            I2C_SMBUS_READ
        } else {
            I2C_SMBUS_WRITE
        };
        self.transfer(address, read_write, 0, I2C_SMBUS_QUICK, &mut data)
    }

    /// SMBus "receive byte".
    pub fn read_byte(&mut self, address: u8) -> io::Result<u8> {
        let mut data = Self::empty_data();
        self.transfer(address, I2C_SMBUS_READ, 0, I2C_SMBUS_BYTE, &mut data)?;

        // SAFETY: the kernel stored the result in the byte member.
        Ok(unsafe { data.byte })
    }

    /// SMBus "send byte".
    pub fn write_byte(&mut self, address: u8, value: u8) -> io::Result<()> {
        let mut data = Self::empty_data();
        self.transfer_write(address, value, I2C_SMBUS_BYTE, &mut data)
    }

    /// SMBus "read byte data".
    pub fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8> {
        let mut data = Self::empty_data();
        self.transfer(
            address,
            I2C_SMBUS_READ,
            command,
            I2C_SMBUS_BYTE_DATA,
            &mut data,
        )?;

        // SAFETY: the kernel stored the result in the byte member.
        Ok(unsafe { data.byte })
    }

    /// "read byte data" without the DIMM-range check; for [`crate::spd`].
    pub(crate) fn spd_read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8> {
        let mut data = Self::empty_data();
        self.transfer_unchecked(
            address,
            I2C_SMBUS_READ,
            command,
            I2C_SMBUS_BYTE_DATA,
            &mut data,
        )?;

        // SAFETY: the kernel stored the result in the byte member.
        Ok(unsafe { data.byte })
    }

    /// SMBus "write byte data".
    pub fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        let mut data = Self::empty_data();
        data.byte = value;
        self.transfer_write(address, command, I2C_SMBUS_BYTE_DATA, &mut data)
    }

    /// SMBus "read word data" (the low byte comes first on the wire).
    pub fn read_word_data(&mut self, address: u8, command: u8) -> io::Result<u16> {
        let mut data = Self::empty_data();
        self.transfer(
            address,
            I2C_SMBUS_READ,
            command,
            I2C_SMBUS_WORD_DATA,
            &mut data,
        )?;

        // SAFETY: the kernel stored the result in the word member.
        Ok(unsafe { data.word })
    }

    /// SMBus "write word data" (the low byte goes out first).
    pub fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
        let mut data = Self::empty_data();
        data.word = value;
        self.transfer_write(address, command, I2C_SMBUS_WORD_DATA, &mut data)
    }

    /// SMBus "block read"; returns the bytes the device sent (up to 32).
    pub fn read_block_data(&mut self, address: u8, command: u8) -> io::Result<Vec<u8>> {
        let mut data = Self::empty_data();
        self.transfer(
            address,
            I2C_SMBUS_READ,
            command,
            I2C_SMBUS_BLOCK_DATA,
            &mut data,
        )?;

        // SAFETY: the kernel stored a length byte and the data in `block`.
        let block = unsafe { data.block };
        let length = usize::from(block[0]).min(SMBUS_BLOCK_MAX);
        Ok(block[1..=length].to_vec())
    }

    /// SMBus "block write" of 1 to 32 bytes.
    pub fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
        let mut data = Self::block_from(bytes)?;
        self.transfer_write(address, command, I2C_SMBUS_BLOCK_DATA, &mut data)
    }

    /// I2C "block read" of `length` (1 to 32) bytes starting at `command`.
    pub fn read_i2c_block_data(
        &mut self,
        address: u8,
        command: u8,
        length: usize,
    ) -> io::Result<Vec<u8>> {
        if length == 0 || length > SMBUS_BLOCK_MAX {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "I2C block reads take 1 to 32 bytes",
            ));
        }

        // The kernel reads the requested length from block[0]
        let mut block = [0u8; SMBUS_BLOCK_MAX + 2];
        block[0] = length as u8;
        let mut data = SmbusData { block };
        self.transfer(
            address,
            I2C_SMBUS_READ,
            command,
            I2C_SMBUS_I2C_BLOCK_DATA,
            &mut data,
        )?;

        // SAFETY: the kernel stored a length byte and the data in `block`.
        let block = unsafe { data.block };
        let length = usize::from(block[0]).min(SMBUS_BLOCK_MAX);
        Ok(block[1..=length].to_vec())
    }

    /// I2C "block write" of 1 to 32 bytes starting at `command`.
    pub fn write_i2c_block_data(
        &mut self,
        address: u8,
        command: u8,
        bytes: &[u8],
    ) -> io::Result<()> {
        let mut data = Self::block_from(bytes)?;
        self.transfer_write(address, command, I2C_SMBUS_I2C_BLOCK_DATA, &mut data)
    }

    fn block_from(bytes: &[u8]) -> io::Result<SmbusData> {
        if bytes.is_empty() || bytes.len() > SMBUS_BLOCK_MAX {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "block writes take 1 to 32 bytes",
            ));
        }

        let mut block = [0u8; SMBUS_BLOCK_MAX + 2];
        block[0] = bytes.len() as u8;
        block[1..=bytes.len()].copy_from_slice(bytes);
        Ok(SmbusData { block })
    }

    fn raw_transfer(&mut self, address: u8, flags: u16, buffer: &mut [u8]) -> io::Result<()> {
        self.check_address(address)?;

        if self.kernel_driver_bound(address) {
            return Err(io::Error::new(
                io::ErrorKind::ResourceBusy,
                format!("a kernel driver owns address 0x{address:02x}"),
            ));
        }

        let len = u16::try_from(buffer.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "I2C transfer too long"))?;

        let mut message = I2cMsg {
            addr: u16::from(address),
            flags,
            len,
            buf: buffer.as_mut_ptr(),
        };
        let mut args = I2cRdwrIoctlData {
            msgs: &mut message as *mut I2cMsg,
            nmsgs: 1,
        };

        // SAFETY: the message and its buffer outlive the call and match the
        // kernel layout; the kernel reads or writes at most `len` bytes.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                I2C_RDWR as IoctlRequest,
                &mut args as *mut I2cRdwrIoctlData,
            )
        };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    /// Plain I2C read of `buffer.len()` bytes (one `I2C_RDWR` message), like
    /// OpenRGB `i2c_read_block`.
    pub fn i2c_read(&mut self, address: u8, buffer: &mut [u8]) -> io::Result<()> {
        self.raw_transfer(address, I2C_M_RD, buffer)
    }

    /// Plain I2C write (one `I2C_RDWR` message), like OpenRGB
    /// `i2c_write_block`.
    pub fn i2c_write(&mut self, address: u8, bytes: &[u8]) -> io::Result<()> {
        self.check_write(address)?;
        let mut buffer = bytes.to_vec();
        self.raw_transfer(address, 0, &mut buffer)
    }
}

/// An I2C adapter as OpenRGB sees it (`i2c_smbus_interface::info`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AdapterInfo {
    /// N of `/dev/i2c-N`.
    pub number: u32,
    /// sysfs `name`, e.g. `SMBus PIIX4 adapter port 0 at 0b00`.
    pub name: String,
    pub dev_path: PathBuf,
    pub pci_vendor: u16,
    pub pci_device: u16,
    pub pci_subsystem_vendor: u16,
    pub pci_subsystem_device: u16,
    /// OpenRGB `port_id`: the N of `SMBus PIIX4 adapter port N at`,
    /// `NVIDIA i2c adapter N at` or `AMDGPU DM aux hw bus N`, else 0.
    pub port_id: u16,
}

impl AdapterInfo {
    /// OpenRGB `IF_DRAM_SMBUS`.
    pub fn is_dram_smbus(&self) -> bool {
        pci::is_dram_smbus(self.pci_vendor, self.pci_device)
    }

    /// OpenRGB `IF_MOBO_SMBUS`.
    pub fn is_mobo_smbus(&self) -> bool {
        pci::is_mobo_smbus(self.pci_vendor, self.pci_device)
    }

    /// True when all four PCI ids match.
    pub fn matches_pci(
        &self,
        vendor: u16,
        device: u16,
        subsystem_vendor: u16,
        subsystem_device: u16,
    ) -> bool {
        self.pci_vendor == vendor
            && self.pci_device == device
            && self.pci_subsystem_vendor == subsystem_vendor
            && self.pci_subsystem_device == subsystem_device
    }

    /// `ven:dev:subven:subdev` in lower-case hex, for `i2c-pci:` device ids.
    pub fn pci_ids(&self) -> String {
        format!(
            "{:04x}:{:04x}:{:04x}:{:04x}",
            self.pci_vendor, self.pci_device, self.pci_subsystem_vendor, self.pci_subsystem_device
        )
    }

    /// Opens the adapter; DIMM buses get the 0x48-0x57 protection.
    pub fn open(&self) -> io::Result<Bus> {
        Bus::open(&self.dev_path, self.is_dram_smbus())
    }
}

/// An adapter with its bus, shared by every device found on it.
#[derive(Clone)]
pub struct Adapter {
    pub info: AdapterInfo,
    pub bus: SharedBus,
}

fn port_id(name: &str) -> u16 {
    const PREFIXES: [(&str, &str); 3] = [
        ("AMDGPU DM aux hw bus ", ""),
        ("NVIDIA i2c adapter ", " at"),
        ("SMBus PIIX4 adapter port ", " at"),
    ];

    for (prefix, suffix) in PREFIXES {
        if let Some(rest) = name.strip_prefix(prefix) {
            let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
            let after = &rest[digits.len()..];

            if !digits.is_empty() && (suffix.is_empty() || after.starts_with(suffix)) {
                return digits.parse().unwrap_or(0);
            }
        }
    }

    0
}

/// Walks up from the adapter's sysfs directory to the nearest device with
/// PCI `vendor` and `device` attributes.
fn pci_parent(adapter_dir: &Path) -> Option<PathBuf> {
    let mut path = fs::canonicalize(adapter_dir).ok()?;

    loop {
        if path.join("vendor").is_file() && path.join("device").is_file() {
            return Some(path);
        }

        if !path.pop() || path.as_os_str() == "/" {
            return None;
        }
    }
}

/// Lists the I2C adapters the way OpenRGB does: `i2c-N` entries of
/// `/sys/bus/i2c/devices` with a PCI parent, skipping `DPMST`, sorted by
/// N. Nothing is opened. Adapters without a `/dev/i2c-N` node (i2c-dev not
/// loaded) are included; opening them fails later.
pub fn enumerate_adapters() -> Vec<AdapterInfo> {
    let Ok(entries) = fs::read_dir("/sys/bus/i2c/devices") else {
        return Vec::new();
    };

    let mut adapters = Vec::new();

    for entry in entries.flatten() {
        let file_name = entry.file_name();
        let Some(number) = file_name
            .to_str()
            .and_then(|name| name.strip_prefix("i2c-"))
            .filter(|digits| !digits.is_empty() && digits.bytes().all(|byte| byte.is_ascii_digit()))
            .and_then(|digits| digits.parse::<u32>().ok())
        else {
            continue;
        };

        let Some(name) = sysfs::read_string(entry.path().join("name")) else {
            continue;
        };

        if name == "DPMST" {
            continue;
        }

        let Some(pci) = pci_parent(&entry.path()) else {
            continue;
        };

        adapters.push(AdapterInfo {
            number,
            port_id: port_id(&name),
            name,
            dev_path: PathBuf::from(format!("/dev/i2c-{number}")),
            pci_vendor: sysfs::read_hex_u16(pci.join("vendor")).unwrap_or(0),
            pci_device: sysfs::read_hex_u16(pci.join("device")).unwrap_or(0),
            pci_subsystem_vendor: sysfs::read_hex_u16(pci.join("subsystem_vendor")).unwrap_or(0),
            pci_subsystem_device: sysfs::read_hex_u16(pci.join("subsystem_device")).unwrap_or(0),
        });
    }

    adapters.sort_by_key(|adapter| adapter.number);
    adapters
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edid_header_found_at_any_rotation() {
        let mut eeprom = [0x5Au8; 256];
        eeprom[..8].copy_from_slice(&EDID_HEADER);

        for start in [0, 1, 7, 128, 250, 255] {
            let mut rotated = eeprom;
            rotated.rotate_left(start);
            assert!(contains_edid_header(&rotated), "rotation {start}");
        }

        // A controller answering 0xAB or zeros is not an EEPROM
        assert!(!contains_edid_header(&[0xAB; 512]));
        assert!(!contains_edid_header(&[0x00; 512]));
        assert!(!contains_edid_header(&[0xFF; 512]));
        assert!(!contains_edid_header(&EDID_HEADER[..7]));
    }

    #[test]
    fn port_ids() {
        assert_eq!(port_id("SMBus PIIX4 adapter port 2 at 0b00"), 2);
        assert_eq!(port_id("NVIDIA i2c adapter 5 at 1:00.0"), 5);
        assert_eq!(port_id("AMDGPU DM aux hw bus 3"), 3);
        assert_eq!(port_id("Synopsys DesignWare I2C adapter"), 0);
    }

    #[test]
    fn adapter_numbers() {
        assert_eq!(adapter_number(Path::new("/dev/i2c-12")), Some(12));
        assert_eq!(adapter_number(Path::new("/dev/null")), None);
    }
}
