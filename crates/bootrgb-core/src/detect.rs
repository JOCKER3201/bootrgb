// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Drivers, the detection context they work with, and the detection run.

use std::collections::HashSet;
use std::panic::{self, AssertUnwindSafe};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crate::config::{Config, DeviceConfig};
use crate::device::Device;
use crate::dmi::DmiInfo;
use crate::hid::{self, HidDeviceInfo};
use crate::json::Value;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, AdapterInfo};
use crate::spd::{self, SpdSlot};

/// A family of devices bootrgb can detect and drive.
pub trait Driver: Sync {
    /// Unique, stable, `snake_case`; used in `disabled_drivers` and shown in
    /// `bootrgb list`. Normally the module name.
    fn name(&self) -> &'static str;

    /// Finds the driver's devices. Must stay read-only up to positive
    /// identification wherever the protocol allows it, and must honour
    /// [`DetectContext::dry_run`].
    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>>;

    /// Maps one controller of an OpenRGB profile to a device configuration
    /// (`bootrgb import-openrgb`), or `None` if it is not this driver's.
    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let _ = controller;
        None
    }
}

/// Everything detection needs: the buses, HID devices, SPD and DMI data.
pub struct DetectContext {
    adapters: Vec<Adapter>,
    unopened: Vec<(AdapterInfo, String)>,
    hid: Vec<HidDeviceInfo>,
    dmi: DmiInfo,
    spd: Vec<Option<Vec<SpdSlot>>>,
    claimed: HashSet<String>,
    endpoints: Vec<(String, Value)>,
    settings: Vec<(String, Value)>,
    messages: Vec<String>,
    current_driver: &'static str,
    shared_buses_excluded: bool,
    /// No state-changing writes during detection: no address remapping, no
    /// SPD page selection, no mode/colour writes. Register-pointer writes
    /// needed to read identification registers are still allowed.
    pub dry_run: bool,
}

impl DetectContext {
    /// Enumerates the system: opens every I2C adapter (those that cannot
    /// be opened are listed in the messages), lists hidraw nodes, reads DMI.
    pub fn new(dry_run: bool) -> DetectContext {
        let mut adapters = Vec::new();
        let mut unopened = Vec::new();

        for info in smbus::enumerate_adapters() {
            match info.open() {
                Ok(bus) => adapters.push(Adapter {
                    info,
                    bus: Arc::new(Mutex::new(bus)),
                }),
                Err(err) => {
                    let reason = err.to_string();
                    unopened.push((info, reason));
                }
            }
        }

        let mut ctx =
            DetectContext::with_parts(adapters, hid::enumerate(), DmiInfo::read(), dry_run);

        for (info, reason) in &unopened {
            ctx.messages.push(format!(
                "core: cannot open {} ({}): {reason}",
                info.dev_path.display(),
                info.name
            ));
        }

        ctx.unopened = unopened;
        ctx
    }

    /// A context from given parts, for tests and front ends that enumerate
    /// themselves.
    pub fn with_parts(
        adapters: Vec<Adapter>,
        hid: Vec<HidDeviceInfo>,
        dmi: DmiInfo,
        dry_run: bool,
    ) -> DetectContext {
        let spd = vec![None; adapters.len()];

        DetectContext {
            adapters,
            unopened: Vec::new(),
            hid,
            dmi,
            spd,
            claimed: HashSet::new(),
            endpoints: Vec::new(),
            settings: Vec::new(),
            messages: Vec::new(),
            current_driver: "core",
            shared_buses_excluded: false,
            dry_run,
        }
    }

    /// Leaves out every bus another program may be using without a lock:
    /// the I2C adapters (SMBus, GPU and SPD-matched drivers then find
    /// nothing) and the Super I/O ports. For runs while OpenRGB is active,
    /// which takes no lock, so register sequences of the two programs could
    /// interleave even in a dry run. HID, USB and network drivers still run.
    pub fn exclude_shared_buses(&mut self, reason: &str) {
        self.adapters.clear();
        self.spd.clear();
        self.unopened.clear();
        self.shared_buses_excluded = true;
        self.messages.push(format!(
            "core: {reason}; I2C/SMBus and Super I/O devices were not probed"
        ));
    }

    /// True after [`Self::exclude_shared_buses`]; drivers that use raw I/O
    /// ports (Super I/O) must then do nothing.
    pub fn shared_buses_excluded(&self) -> bool {
        self.shared_buses_excluded
    }

    /// Hands the drivers the `endpoints` and `settings` of `config` (the
    /// file `bootrgb apply` or the GUI loaded).
    pub fn set_config(&mut self, config: &Config) {
        self.endpoints = config.endpoints.clone();
        self.settings = config.settings.clone();
    }

    /// The configured endpoints of `driver` (`endpoints.<driver>` in the
    /// configuration): devices it cannot discover, such as network lamps.
    /// Empty when there are none.
    pub fn endpoints(&self, driver: &str) -> &[Value] {
        self.endpoints
            .iter()
            .find(|(name, _)| name == driver)
            .and_then(|(_, list)| list.as_array())
            .unwrap_or(&[])
    }

    /// The free-form settings of `driver` (`settings.<driver>`).
    pub fn settings(&self, driver: &str) -> Option<&Value> {
        self.settings
            .iter()
            .find(|(name, _)| name == driver)
            .map(|(_, value)| value)
    }

    /// Opened I2C adapters, in adapter-number order. Clone an adapter's
    /// `bus` into every device found on it.
    pub fn adapters(&self) -> &[Adapter] {
        &self.adapters
    }

    /// Adapters that exist but could not be opened, with the reason.
    pub fn unopened_adapters(&self) -> &[(AdapterInfo, String)] {
        &self.unopened
    }

    /// All hidraw nodes, in node-number order.
    pub fn hid_devices(&self) -> &[HidDeviceInfo] {
        &self.hid
    }

    pub fn dmi(&self) -> &DmiInfo {
        &self.dmi
    }

    /// The occupied DIMM slots of adapter `index` (into [`Self::adapters`]);
    /// read once and cached. Empty for non-DIMM buses.
    pub fn spd(&mut self, index: usize) -> &[SpdSlot] {
        if index >= self.adapters.len() {
            return &[];
        }

        if self.spd[index].is_none() {
            let adapter = &self.adapters[index];
            let slots = spd::read_slots(&adapter.info, &adapter.bus, !self.dry_run);

            // The PMIC range opens only when the SPD data proves the bus
            // carries no DDR5; unknown or empty SPD data keeps it closed.
            if adapter.info.is_dram_smbus() && spd::only_pre_ddr5(&slots) {
                smbus::lock(&adapter.bus).set_pmic_protection(false);
            }

            self.spd[index] = Some(slots);
        }

        self.spd[index].as_deref().unwrap_or(&[])
    }

    /// Claims a hardware resource (for example `i2c-0:0x71` or
    /// `/dev/hidraw7`) for the current driver. Returns false when another
    /// driver already claimed it; the caller must then leave it alone.
    pub fn claim(&mut self, resource: impl Into<String>) -> bool {
        self.claimed.insert(resource.into())
    }

    /// Whether `resource` was claimed by an earlier driver (or this one).
    pub fn is_claimed(&self, resource: &str) -> bool {
        self.claimed.contains(resource)
    }

    /// Whether any hidraw node of the USB device `node` belongs to (same
    /// vendor and product id and the same serial number or, without one,
    /// the same port path) was claimed. Generic drivers that match by
    /// usage alone use it to leave devices to vendor drivers.
    pub fn hid_device_claimed(&self, node: &HidDeviceInfo) -> bool {
        self.hid
            .iter()
            .filter(|other| {
                other.matches(node.vendor_id, node.product_id)
                    && if node.has_serial() {
                        other.serial == node.serial
                    } else {
                        other.port_path() == node.port_path()
                    }
            })
            .chain(std::iter::once(node))
            .any(|other| self.is_claimed(&other.path.display().to_string()))
    }

    /// Records a diagnostic message, prefixed with the current driver name.
    pub fn log(&mut self, message: impl AsRef<str>) {
        let line = format!("{}: {}", self.current_driver, message.as_ref());
        self.messages.push(line);
    }

    /// Diagnostic messages collected so far.
    pub fn messages(&self) -> &[String] {
        &self.messages
    }
}

/// Detection of one driver that takes at least this long is reported in
/// the messages, so slow probes at boot can be found with `list -v`.
const SLOW_DRIVER: Duration = Duration::from_millis(100);

/// Runs the drivers in order and collects their devices. A device whose id
/// was already taken by an earlier device is dropped (and logged), so ids
/// are unique in the result.
pub fn detect(ctx: &mut DetectContext, drivers: &[Box<dyn Driver>]) -> Vec<Box<dyn Device>> {
    detect_each(ctx, drivers, |_| ())
}

/// [`detect`], handing the new devices of every driver to `found` as soon
/// as that driver is done, so `bootrgb apply` can set the colours of fast
/// local devices (DRAM, boards, graphics cards) before slow or network
/// drivers run. A driver that panics is logged and skipped; the others
/// still run.
pub fn detect_each(
    ctx: &mut DetectContext,
    drivers: &[Box<dyn Driver>],
    mut found: impl FnMut(&mut [Box<dyn Device>]),
) -> Vec<Box<dyn Device>> {
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
    let mut ids = HashSet::new();

    for driver in drivers {
        ctx.current_driver = driver.name();

        let started = Instant::now();
        let result = panic::catch_unwind(AssertUnwindSafe(|| driver.detect(ctx)));
        let elapsed = started.elapsed();

        if elapsed >= SLOW_DRIVER {
            ctx.log(format!("detection took {} ms", elapsed.as_millis()));
        }

        let Ok(candidates) = result else {
            ctx.log("detection panicked; this driver's devices are skipped");
            continue;
        };

        let mut new_devices: Vec<Box<dyn Device>> = Vec::new();

        for device in candidates {
            let id = device.info().id.clone();

            if ids.insert(id.clone()) {
                new_devices.push(device);
            } else {
                ctx.log(format!("dropping a second device with id `{id}`"));
            }
        }

        if !new_devices.is_empty() {
            found(&mut new_devices);
        }

        devices.append(&mut new_devices);
    }

    ctx.current_driver = "core";
    devices
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::{DeviceInfo, DeviceKind, Rgb, ZoneInfo};
    use crate::error::Error;

    struct Fake(DeviceInfo);

    impl Device for Fake {
        fn info(&self) -> &DeviceInfo {
            &self.0
        }

        fn set_colors(&mut self, _colors: &[Rgb]) -> Result<(), Error> {
            Ok(())
        }
    }

    struct FakeDriver(&'static str, &'static [&'static str]);

    impl Driver for FakeDriver {
        fn name(&self) -> &'static str {
            self.0
        }

        fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
            ctx.log("probing");
            self.1
                .iter()
                .map(|id| {
                    Box::new(Fake(DeviceInfo {
                        id: id.to_string(),
                        name: id.to_string(),
                        vendor: String::new(),
                        kind: DeviceKind::Other,
                        location: String::new(),
                        driver: self.0.to_string(),
                        zones: vec![ZoneInfo::fixed("all", 1)],
                    })) as Box<dyn Device>
                })
                .collect()
        }
    }

    #[test]
    fn drops_duplicate_ids_and_logs() {
        let drivers: Vec<Box<dyn Driver>> = vec![
            Box::new(FakeDriver("first", &["a", "b"])),
            Box::new(FakeDriver("second", &["b", "c"])),
        ];
        let mut ctx = DetectContext::with_parts(Vec::new(), Vec::new(), DmiInfo::default(), true);
        let devices = detect(&mut ctx, &drivers);

        let ids: Vec<&str> = devices
            .iter()
            .map(|device| device.info().id.as_str())
            .collect();
        assert_eq!(ids, ["a", "b", "c"]);
        assert_eq!(devices[1].info().driver, "first");
        assert!(ctx.messages().contains(&"first: probing".to_string()));
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.starts_with("second: dropping")));
        assert!(ctx.spd(5).is_empty());
        assert!(ctx.claim("i2c-0:0x71"));
        assert!(!ctx.claim("i2c-0:0x71"));

        let config = Config::parse(
            r#"{"version": 1, "endpoints": {"lifx": [{"ip": "10.0.0.2"}]}, "settings": {"qmk": {"delay": 5}}}"#,
        )
        .unwrap();
        ctx.set_config(&config);
        assert_eq!(ctx.endpoints("lifx").len(), 1);
        assert!(ctx.endpoints("qmk").is_empty());
        assert!(ctx.settings("qmk").is_some());
    }
}
