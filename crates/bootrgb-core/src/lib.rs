// SPDX-License-Identifier: GPL-2.0-or-later
//
//! bootrgb-core: detection, protocols and configuration for bootrgb.
//!
//! Sets RGB colours of DRAM, motherboards, graphics cards and peripherals
//! early during boot, with device protocols ported from OpenRGB
//! (https://gitlab.com/CalcProgrammer1/OpenRGB, GPL-2.0-or-later). No
//! external dependencies. See ARCHITECTURE.md for the driver contract.

pub mod config;
pub mod detect;
pub mod device;
pub mod dmi;
pub mod drivers;
pub mod error;
pub mod hid;
pub mod id;
pub mod json;
pub mod mode;
pub mod nvme;
pub mod openrgb;
pub mod pci;
pub mod profiles;
pub mod scsi;
pub mod serial;
pub mod smbus;
pub mod spd;
pub mod sysfs;
pub mod usb;

mod sys;

pub use config::{Config, DeviceConfig};
pub use detect::{DetectContext, Driver};
pub use device::{Device, DeviceInfo, DeviceKind, DeviceOption, OptionChoice, Rgb, ZoneInfo};
pub use error::Error;
pub use mode::{ColorMode, Direction, ModeChoice, ModeFlags, ModeInfo, ModeSettings};

/// Enumerates the system and runs every driver `config` does not disable,
/// handing the drivers the configured endpoints and settings. With
/// `exclude_shared_buses` set (for example while OpenRGB runs; the text
/// is the reason that goes into the messages), I2C/SMBus and Super I/O
/// devices are not probed at all; see
/// [`DetectContext::exclude_shared_buses`]. Returns the devices and the
/// diagnostic messages.
pub fn detect_configured(
    dry_run: bool,
    config: &Config,
    exclude_shared_buses: Option<&str>,
) -> (Vec<Box<dyn Device>>, Vec<String>) {
    detect_configured_each(dry_run, config, exclude_shared_buses, |_| ())
}

/// [`detect_configured`], handing each driver's new devices to `found`
/// right after that driver ran (see [`detect::detect_each`]).
pub fn detect_configured_each(
    dry_run: bool,
    config: &Config,
    exclude_shared_buses: Option<&str>,
    found: impl FnMut(&mut [Box<dyn Device>]),
) -> (Vec<Box<dyn Device>>, Vec<String>) {
    let mut ctx = DetectContext::new(dry_run);
    ctx.set_config(config);

    if let Some(reason) = exclude_shared_buses {
        ctx.exclude_shared_buses(reason);
    }

    let drivers = drivers::enabled(&config.effective_disabled_drivers());
    let devices = detect::detect_each(&mut ctx, &drivers, found);
    (devices, ctx.messages().to_vec())
}
