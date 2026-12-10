//! The GUI state model, free of GTK: detected devices with their editable
//! colours, the saved configuration, and the translation of edits into
//! requests for the device worker.

use bootrgb_core::{Config, DeviceConfig, DeviceInfo, DeviceOption, Rgb};

use crate::endpoints::{self, Endpoint};
use crate::gui_state::{DeviceExtra, GuiState};

pub const FULL_BRIGHTNESS: u8 = 100;

/// Colour of LEDs nothing is known about yet.
pub const DEFAULT_COLOR: Rgb = Rgb::WHITE;

/// What the worker shows on one device: zone sizes first, then colours
/// (exactly the LED count after resizing).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ApplyRequest {
    pub id: String,
    pub name: String,
    /// Sizes of all zones when the device has resizable zones, else empty.
    pub zone_sizes: Vec<usize>,
    pub colors: Vec<Rgb>,
}

/// What a detected device reports besides its colours: its options with
/// their current values, why it takes no colours now (its LEDs follow
/// another controller), and whether it can report its LED counts.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LiveOptions {
    pub options: Vec<DeviceOption>,
    pub external: Option<String>,
    pub detects_led_counts: bool,
}

/// The outcome of [`Model::revert`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Revert {
    pub requests: Vec<ApplyRequest>,
    /// Devices changed live that have no saved colours; they keep what they
    /// show now.
    pub unsaved: usize,
    /// The saved driver selection or network endpoints differ from the
    /// ones in use, so the devices have to be detected again.
    pub detect_again: bool,
}

impl ApplyRequest {
    /// A one-entry configuration for [`bootrgb_core::config::apply`].
    pub fn to_config(&self) -> Config {
        let mut entry = DeviceConfig::new(self.id.clone(), self.name.clone(), self.colors.clone());
        entry.zone_sizes = self.zone_sizes.clone();

        Config {
            devices: vec![entry],
            ..Config::default()
        }
    }
}

/// Scales a colour by a percentage, rounding to nearest.
pub fn scale(color: Rgb, percent: u8) -> Rgb {
    let percent = u32::from(percent.min(FULL_BRIGHTNESS));
    let channel = |value: u8| ((u32::from(value) * percent + 50) / 100) as u8;
    Rgb::new(channel(color.r), channel(color.g), channel(color.b))
}

/// Exactly `count` colours: the last one repeats, extra ones are dropped;
/// `fallback` everywhere when `colors` is empty.
pub fn expand(colors: &[Rgb], count: usize, fallback: Rgb) -> Vec<Rgb> {
    let last = colors.last().copied().unwrap_or(fallback);
    (0..count)
        .map(|led| colors.get(led).copied().unwrap_or(last))
        .collect()
}

/// The shortest list that [`expand`] turns back into `colors`: trailing
/// repeats of the last colour are dropped (one colour when all are equal).
pub fn compress(colors: &[Rgb]) -> Vec<Rgb> {
    let mut end = colors.len();

    while end > 1 && colors[end - 1] == colors[end - 2] {
        end -= 1;
    }

    colors[..end].to_vec()
}

fn uniform(colors: &[Rgb]) -> Option<Rgb> {
    let first = *colors.first()?;
    colors.iter().all(|&color| color == first).then_some(first)
}

/// A detected device and everything the user can change about it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceState {
    /// The detected device, with zone sizes taken from the configuration.
    pub info: DeviceInfo,
    /// One colour per LED before brightness scaling.
    base: Vec<Rgb>,
    brightness: u8,
    on: bool,
    /// `DeviceConfig::enabled`: BootRGB sets the device at boot.
    enabled: bool,
    include_in_all: bool,
    /// There is (or will be on save) a configuration entry.
    configured: bool,
    /// The entry holds colours. An entry made only for an option has none,
    /// so the device keeps the colours it shows.
    has_colors: bool,
    /// `DeviceConfig::options`: wanted option values.
    options: Vec<(String, String)>,
}

impl DeviceState {
    pub fn new(info: DeviceInfo) -> DeviceState {
        let base = vec![DEFAULT_COLOR; info.led_count()];

        DeviceState {
            info,
            base,
            brightness: FULL_BRIGHTNESS,
            on: true,
            enabled: true,
            include_in_all: true,
            configured: false,
            has_colors: false,
            options: Vec::new(),
        }
    }

    /// Rebuilds the state from a configuration entry and the GUI extras. The
    /// extras are used only when they still produce the configured colours,
    /// so editing `config.json` by hand always wins.
    pub fn restore(
        mut info: DeviceInfo,
        entry: Option<&DeviceConfig>,
        extra: Option<&DeviceExtra>,
    ) -> DeviceState {
        if let Some(entry) = entry {
            for (zone, &size) in entry.zone_sizes.iter().enumerate() {
                if let Some(zone) = info.zones.get_mut(zone) {
                    if let Some((min, max)) = zone.resizable {
                        zone.led_count = size.clamp(min, max);
                    }
                }
            }
        }

        let mut state = DeviceState::new(info);

        if let Some(extra) = extra {
            state.include_in_all = extra.include_in_all;
        }

        let Some(entry) = entry else {
            return state;
        };

        let count = state.info.led_count();
        state.configured = true;
        state.enabled = entry.enabled;
        state.options = entry.options.clone();

        if entry.colors.is_empty() {
            return state;
        }

        state.has_colors = true;

        let configured = entry.colors_for(count);
        state.base = configured.clone();

        if let Some(extra) = extra {
            let candidate = DeviceState {
                base: expand(&extra.base, count, DEFAULT_COLOR),
                brightness: extra.brightness.min(FULL_BRIGHTNESS),
                on: extra.on,
                ..state.clone()
            };

            if candidate.output() == configured {
                return candidate;
            }
        }

        state
    }

    pub fn id(&self) -> &str {
        &self.info.id
    }

    #[cfg(test)]
    pub fn base(&self) -> &[Rgb] {
        &self.base
    }

    pub fn zone_base(&self, zone: usize) -> &[Rgb] {
        let start = self.info.zone_offset(zone).min(self.base.len());
        let count = self.info.zones.get(zone).map_or(0, |zone| zone.led_count);
        &self.base[start..(start + count).min(self.base.len())]
    }

    /// The colour of every LED when they are all equal.
    pub fn uniform_color(&self) -> Option<Rgb> {
        uniform(&self.base)
    }

    pub fn zone_uniform_color(&self, zone: usize) -> Option<Rgb> {
        uniform(self.zone_base(zone))
    }

    /// The colour to show on a device-wide colour button.
    pub fn display_color(&self) -> Rgb {
        self.uniform_color()
            .or_else(|| self.base.first().copied())
            .unwrap_or(DEFAULT_COLOR)
    }

    pub fn brightness(&self) -> u8 {
        self.brightness
    }

    pub fn is_on(&self) -> bool {
        self.on
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn is_included(&self) -> bool {
        self.include_in_all
    }

    pub fn is_configured(&self) -> bool {
        self.configured
    }

    /// BootRGB sets this device's colours (or will after saving).
    pub fn has_colors(&self) -> bool {
        self.has_colors
    }

    /// The wanted value of option `key`, when one is set.
    pub fn option_value(&self, key: &str) -> Option<&str> {
        self.options
            .iter()
            .find(|(known, _)| known == key)
            .map(|(_, value)| value.as_str())
    }

    /// Sets the wanted value of option `key`; returns whether it changed.
    /// Colours are not touched.
    pub fn set_option_value(&mut self, key: &str, value: &str) -> bool {
        if self.option_value(key) == Some(value) {
            return false;
        }

        match self.options.iter_mut().find(|(known, _)| known == key) {
            Some((_, known)) => *known = value.to_string(),
            None => self.options.push((key.to_string(), value.to_string())),
        }
        self.configured = true;
        true
    }

    /// Puts option `key` back to `value` (`None`: no wanted value) and the
    /// entry back to `configured`, after the device refused a change.
    pub fn restore_option(&mut self, key: &str, value: Option<&str>, configured: bool) {
        match value {
            Some(value) => {
                self.set_option_value(key, value);
            }
            None => self.options.retain(|(known, _)| known != key),
        }
        self.configured = configured;
    }

    /// The colours sent to the device: scaled by brightness, black when off.
    pub fn output(&self) -> Vec<Rgb> {
        if self.on {
            self.base
                .iter()
                .map(|&color| scale(color, self.brightness))
                .collect()
        } else {
            vec![Rgb::BLACK; self.base.len()]
        }
    }

    /// Sizes of all zones when any zone is resizable, else empty.
    pub fn zone_sizes(&self) -> Vec<usize> {
        if self.info.zones.iter().any(|zone| zone.resizable.is_some()) {
            self.info.zones.iter().map(|zone| zone.led_count).collect()
        } else {
            Vec::new()
        }
    }

    pub fn set_all(&mut self, color: Rgb) {
        self.base.fill(color);
        self.mark_colors();
    }

    pub fn set_zone(&mut self, zone: usize, color: Rgb) {
        let start = self.info.zone_offset(zone).min(self.base.len());
        let count = self.info.zones.get(zone).map_or(0, |zone| zone.led_count);
        let end = (start + count).min(self.base.len());
        self.base[start..end].fill(color);
        self.mark_colors();
    }

    /// `led` counts over all zones.
    pub fn set_led(&mut self, led: usize, color: Rgb) {
        if let Some(slot) = self.base.get_mut(led) {
            *slot = color;
            self.mark_colors();
        }
    }

    pub fn set_brightness(&mut self, percent: u8) {
        self.brightness = percent.min(FULL_BRIGHTNESS);
        self.mark_colors();
    }

    pub fn set_on(&mut self, on: bool) {
        self.on = on;
        self.mark_colors();
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        self.mark_colors();
    }

    /// A colour, brightness, on/off, control or zone size change: the entry
    /// now holds colours.
    fn mark_colors(&mut self) {
        self.configured = true;
        self.has_colors = true;
    }

    /// Membership in the "All devices" page; does not touch the hardware.
    pub fn set_included(&mut self, included: bool) {
        self.include_in_all = included;
    }

    /// Changes the LED count of a resizable zone: new LEDs take the zone's
    /// last colour. Returns whether anything changed.
    pub fn resize_zone(&mut self, zone: usize, leds: usize) -> bool {
        let Some(info) = self.info.zones.get(zone) else {
            return false;
        };
        let Some((min, max)) = info.resizable else {
            return false;
        };

        let leds = leds.clamp(min, max);
        let old = info.led_count;

        if leds == old {
            return false;
        }

        let start = self.info.zone_offset(zone);
        let fill = self.base[start..start + old]
            .last()
            .copied()
            .unwrap_or_else(|| self.display_color());

        if leds > old {
            let insert = start + old;
            self.base
                .splice(insert..insert, std::iter::repeat_n(fill, leds - old));
        } else {
            self.base.drain(start + leds..start + old);
        }

        self.info.zones[zone].led_count = leds;
        self.mark_colors();
        true
    }

    /// The worker request for the current state; `None` while the device is
    /// not controlled by BootRGB or BootRGB does not set its colours.
    pub fn apply_request(&self) -> Option<ApplyRequest> {
        (self.enabled && self.has_colors).then(|| ApplyRequest {
            id: self.info.id.clone(),
            name: self.info.name.clone(),
            zone_sizes: self.zone_sizes(),
            colors: self.output(),
        })
    }

    pub fn to_device_config(&self) -> DeviceConfig {
        DeviceConfig {
            id: self.info.id.clone(),
            name: self.info.name.clone(),
            enabled: self.enabled,
            colors: if self.has_colors {
                compress(&self.output())
            } else {
                Vec::new()
            },
            zone_sizes: self.zone_sizes(),
            options: self.options.clone(),
        }
    }

    /// GUI extras worth storing: for configured devices, or to remember an
    /// exclusion from "All devices".
    pub fn to_extra(&self) -> Option<DeviceExtra> {
        (self.configured || !self.include_in_all).then(|| DeviceExtra {
            id: self.info.id.clone(),
            brightness: self.brightness,
            on: self.on,
            include_in_all: self.include_in_all,
            base: compress(&self.base),
        })
    }
}

/// An option change on its way to the device, with what to go back to.
#[derive(Clone, Debug)]
struct PendingOption {
    id: String,
    key: String,
    before: Option<String>,
    was_configured: bool,
}

/// Everything the window edits.
#[derive(Clone, Debug, Default)]
pub struct Model {
    devices: Vec<DeviceState>,
    /// The devices as detected, before the configuration changed zone sizes.
    detected: Vec<DeviceInfo>,
    /// Entries of all devices, including ones not detected now; detected
    /// devices override their entries in [`Model::to_config`].
    config: Config,
    gui: GuiState,
    saved_config: Config,
    saved_gui: GuiState,
    /// Values shown on the "All devices" page.
    all_color: Rgb,
    all_brightness: u8,
    all_on: bool,
    /// Option changes sent to the worker, restored when the device refuses
    /// them.
    pending_options: Vec<PendingOption>,
}

impl Model {
    /// A model with the saved files loaded and no devices yet.
    pub fn new(config: Config, gui: GuiState) -> Model {
        Model {
            devices: Vec::new(),
            detected: Vec::new(),
            saved_config: config.clone(),
            saved_gui: gui.clone(),
            config,
            gui,
            all_color: DEFAULT_COLOR,
            all_brightness: FULL_BRIGHTNESS,
            all_on: true,
            pending_options: Vec::new(),
        }
    }

    pub fn devices(&self) -> &[DeviceState] {
        &self.devices
    }

    pub fn device(&self, index: usize) -> Option<&DeviceState> {
        self.devices.get(index)
    }

    pub fn all_color(&self) -> Rgb {
        self.all_color
    }

    pub fn all_brightness(&self) -> u8 {
        self.all_brightness
    }

    pub fn all_on(&self) -> bool {
        self.all_on
    }

    /// Every driver that is not run, including the default-disabled ones
    /// the user did not switch on.
    pub fn disabled_drivers(&self) -> Vec<String> {
        self.config.effective_disabled_drivers()
    }

    pub fn is_driver_enabled(&self, name: &str) -> bool {
        !self.config.is_driver_disabled(name)
    }

    pub fn set_driver_enabled(&mut self, name: &str, enabled: bool) {
        self.config.set_driver_enabled(name, enabled);
    }

    /// The configuration detection runs with: the driver selection and the
    /// network endpoints as edited, saved or not.
    pub fn detect_config(&self) -> Config {
        self.config.clone()
    }

    /// The configured network devices of `driver`.
    pub fn endpoints(&self, driver: &str) -> Vec<Endpoint> {
        endpoints::endpoints(&self.config, driver)
    }

    /// Changes the network devices of `driver`; returns `false` when
    /// `index` does not exist.
    pub fn edit_endpoints(
        &mut self,
        driver: &str,
        change: impl FnOnce(&mut Vec<Endpoint>) -> bool,
    ) -> bool {
        // A member that is not a list is not ours to rewrite.
        if self
            .config
            .endpoints
            .iter()
            .any(|(name, value)| name == driver && value.as_array().is_none())
        {
            return false;
        }

        let mut list = self.endpoints(driver);

        if !change(&mut list) {
            return false;
        }

        let keep_empty = self
            .saved_config
            .endpoints
            .iter()
            .any(|(name, _)| name == driver);
        endpoints::set_endpoints(&mut self.config, driver, &list, keep_empty);
        true
    }

    /// Appends an entry with an empty address; returns its index.
    pub fn add_endpoint(&mut self, driver: &str, port: u16) -> Option<usize> {
        let mut index = None;
        self.edit_endpoints(driver, |list| {
            list.push(Endpoint::new(port));
            index = Some(list.len() - 1);
            true
        });
        index
    }

    pub fn remove_endpoint(&mut self, driver: &str, index: usize) -> bool {
        self.edit_endpoints(driver, |list| {
            if index < list.len() {
                list.remove(index);
                true
            } else {
                false
            }
        })
    }

    pub fn set_endpoint_host(&mut self, driver: &str, index: usize, host: &str) -> bool {
        self.edit_endpoints(driver, |list| match list.get_mut(index) {
            Some(entry) if entry.host() != host => {
                entry.set_host(host);
                true
            }
            _ => false,
        })
    }

    pub fn set_endpoint_port(&mut self, driver: &str, index: usize, port: u16) -> bool {
        self.edit_endpoints(driver, |list| match list.get_mut(index) {
            Some(entry) if entry.port() != Some(port) => {
                entry.set_port(port);
                true
            }
            _ => false,
        })
    }

    /// The configuration to save: the stored entries with every detected,
    /// configured device written over its own entry.
    pub fn to_config(&self) -> Config {
        let mut config = self.config.clone();

        for device in &self.devices {
            if device.is_configured() {
                config.set_device(device.to_device_config());
            } else {
                config.devices.retain(|entry| entry.id != device.id());
            }
        }

        config
    }

    pub fn to_gui_state(&self) -> GuiState {
        let mut gui = self.gui.clone();

        for device in &self.devices {
            match device.to_extra() {
                Some(extra) => gui.set_device(extra),
                None => gui.remove_device(device.id()),
            }
        }

        gui
    }

    /// Something differs from the saved files: the configuration, or what a
    /// detected device would look like after loading them again (brightness,
    /// on/off and "All devices" membership live only in the GUI state).
    pub fn is_dirty(&self) -> bool {
        self.to_config() != self.saved_config
            || self
                .devices
                .iter()
                .zip(&self.detected)
                .any(|(device, info)| {
                    *device
                        != DeviceState::restore(
                            info.clone(),
                            self.saved_config.device(&info.id),
                            self.saved_gui.device(&info.id),
                        )
                })
    }

    /// Records that `config` and `gui` were written to disk.
    pub fn mark_saved(&mut self, config: Config, gui: GuiState) {
        self.saved_config = config;
        self.saved_gui = gui;
    }

    fn rebuild(&mut self, infos: Vec<DeviceInfo>, config: Config, gui: GuiState) {
        self.devices = infos
            .iter()
            .map(|info| {
                DeviceState::restore(info.clone(), config.device(&info.id), gui.device(&info.id))
            })
            .collect();
        self.detected = infos;
        self.config = config;
        self.gui = gui;
        self.update_all_values();
    }

    /// Replaces the detected devices, keeping unsaved edits of devices that
    /// are still there. Nothing is applied.
    pub fn set_devices(&mut self, infos: Vec<DeviceInfo>) {
        let config = self.to_config();
        let gui = self.to_gui_state();
        self.rebuild(infos, config, gui);
    }

    /// Requests that show the given states on the hardware.
    fn requests_for(&self, ids: &[String]) -> Vec<ApplyRequest> {
        self.devices
            .iter()
            .filter(|device| ids.iter().any(|id| id == device.id()))
            .filter_map(DeviceState::apply_request)
            .collect()
    }

    /// Goes back to the saved files. The result holds the requests that show
    /// the saved colours on every saved device whose output changed, and the
    /// number of devices that were changed live but have no saved colours to
    /// go back to (nothing is sent to those; they keep their current colours
    /// until the next boot).
    pub fn revert(&mut self) -> Revert {
        let before: Vec<DeviceState> = self.devices.clone();
        let drivers_before = self.config.effective_disabled_drivers();
        let endpoints_before = self.config.endpoints.clone();
        self.rebuild(
            self.detected.clone(),
            self.saved_config.clone(),
            self.saved_gui.clone(),
        );

        let mut changed = Vec::new();
        let mut unsaved = 0;
        for (now, old) in self.devices.iter().zip(&before) {
            if now.is_configured() {
                if now.output() != old.output() || now.zone_sizes() != old.zone_sizes() {
                    changed.push(now.id().to_string());
                }
            } else if old.is_configured() {
                unsaved += 1;
            }
        }

        Revert {
            requests: self.requests_for(&changed),
            unsaved,
            detect_again: self.config.effective_disabled_drivers() != drivers_before
                || self.config.endpoints != endpoints_before,
        }
    }

    /// Merges an imported configuration (for example from an OpenRGB
    /// profile) and returns the requests that show it on detected devices.
    pub fn import(&mut self, imported: &Config) -> Vec<ApplyRequest> {
        let mut config = self.to_config();
        let mut gui = self.to_gui_state();

        for entry in &imported.devices {
            config.set_device(entry.clone());
        }
        forget_extras(&mut gui, &imported.devices);

        self.rebuild(self.detected.clone(), config, gui);

        let ids: Vec<String> = imported
            .devices
            .iter()
            .map(|entry| entry.id.clone())
            .collect();
        self.requests_for(&ids)
    }

    /// Makes a BootRGB profile the edited configuration: devices take their
    /// entries, the driver selection and endpoints from it; devices the
    /// profile does not set lose their entries and keep what they show. The
    /// result holds the requests that show the profile and whether the
    /// devices have to be detected again. Nothing is saved.
    pub fn load_profile(&mut self, profile: &Config) -> Revert {
        let before: Vec<DeviceState> = self.devices.clone();
        let drivers_before = self.config.effective_disabled_drivers();
        let endpoints_before = self.config.endpoints.clone();
        let mut gui = self.to_gui_state();
        forget_extras(&mut gui, &profile.devices);

        self.rebuild(self.detected.clone(), profile.clone(), gui);

        let mut shown = Vec::new();
        let mut unsaved = 0;
        for (now, old) in self.devices.iter().zip(&before) {
            if now.is_configured() {
                shown.push(now.id().to_string());
            } else if old.is_configured() {
                unsaved += 1;
            }
        }

        Revert {
            requests: self.requests_for(&shown),
            unsaved,
            detect_again: self.config.effective_disabled_drivers() != drivers_before
                || self.config.endpoints != endpoints_before,
        }
    }

    /// Changes one device; returns the request that shows the change.
    pub fn edit(
        &mut self,
        index: usize,
        change: impl FnOnce(&mut DeviceState),
    ) -> Option<ApplyRequest> {
        let device = self.devices.get_mut(index)?;
        let snapshot = |device: &DeviceState| {
            (
                device.output(),
                device.zone_sizes(),
                device.is_enabled(),
                device.is_configured(),
            )
        };
        let before = snapshot(device);
        change(device);
        let after = snapshot(device);

        if before == after {
            return None;
        }

        let request = device.apply_request();
        self.update_all_values();
        request
    }

    fn edit_included(&mut self, change: impl Fn(&mut DeviceState)) -> Vec<ApplyRequest> {
        let indices: Vec<usize> = self
            .devices
            .iter()
            .enumerate()
            .filter(|(_, device)| device.is_included() && device.is_enabled())
            .map(|(index, _)| index)
            .collect();

        indices
            .into_iter()
            .filter_map(|index| self.edit(index, &change))
            .collect()
    }

    pub fn set_all_color(&mut self, color: Rgb) -> Vec<ApplyRequest> {
        let requests = self.edit_included(|device| {
            device.set_all(color);
            device.set_on(true);
        });
        self.all_color = color;
        self.all_on = true;
        requests
    }

    pub fn set_all_brightness(&mut self, percent: u8) -> Vec<ApplyRequest> {
        let requests = self.edit_included(|device| device.set_brightness(percent));
        self.all_brightness = percent.min(FULL_BRIGHTNESS);
        requests
    }

    pub fn set_all_on(&mut self, on: bool) -> Vec<ApplyRequest> {
        let requests = self.edit_included(|device| device.set_on(on));
        self.all_on = on;
        requests
    }

    /// Sets the wanted value of an option of device `index`; returns the
    /// device id when it changed (the change then still has to be sent to
    /// the device).
    pub fn set_option(&mut self, index: usize, key: &str, value: &str) -> Option<String> {
        let device = self.devices.get_mut(index)?;
        let before = device.option_value(key).map(str::to_string);
        let was_configured = device.is_configured();

        if !device.set_option_value(key, value) {
            return None;
        }

        let id = device.id().to_string();

        if !self
            .pending_options
            .iter()
            .any(|pending| pending.id == id && pending.key == key)
        {
            self.pending_options.push(PendingOption {
                id: id.clone(),
                key: key.to_string(),
                before,
                was_configured,
            });
        }

        Some(id)
    }

    /// The device answered an option change; a refused change goes back to
    /// the wanted value from before it.
    pub fn option_result(&mut self, id: &str, key: &str, accepted: bool) {
        let Some(position) = self
            .pending_options
            .iter()
            .position(|pending| pending.id == id && pending.key == key)
        else {
            return;
        };

        let pending = self.pending_options.remove(position);

        if accepted {
            return;
        }

        if let Some(device) = self.devices.iter_mut().find(|device| device.id() == id) {
            device.restore_option(key, pending.before.as_deref(), pending.was_configured);
        }
    }

    /// Resizes the zones of device `index` whose LED count the hardware
    /// reported; returns the request that shows the device again (also when
    /// no size changed, since the query may leave the LEDs dark).
    pub fn apply_led_counts(
        &mut self,
        index: usize,
        counts: &[Option<usize>],
    ) -> Option<ApplyRequest> {
        let changed = self.edit(index, |device| {
            for (zone, count) in counts.iter().enumerate() {
                if let Some(leds) = *count {
                    device.resize_zone(zone, leds);
                }
            }
        });

        changed.or_else(|| self.devices.get(index)?.apply_request())
    }

    pub fn set_included(&mut self, index: usize, included: bool) {
        if let Some(device) = self.devices.get_mut(index) {
            device.set_included(included);
        }

        self.update_all_values();
    }

    /// The "All devices" controls follow the included devices when they
    /// agree, and keep their last value otherwise.
    fn update_all_values(&mut self) {
        let included: Vec<&DeviceState> = self
            .devices
            .iter()
            .filter(|device| device.is_included() && device.is_enabled())
            .collect();

        let Some(first) = included.first() else {
            return;
        };

        if let Some(color) = first.uniform_color() {
            if included
                .iter()
                .all(|device| device.uniform_color() == Some(color))
            {
                self.all_color = color;
            }
        }

        if included
            .iter()
            .all(|device| device.brightness() == first.brightness())
        {
            self.all_brightness = first.brightness();
        }

        self.all_on = included.iter().any(|device| device.is_on());
    }
}

/// Drops the GUI extras (brightness, base colours) of the devices that new
/// `entries` set, keeping their "All devices" membership.
fn forget_extras(gui: &mut GuiState, entries: &[DeviceConfig]) {
    for entry in entries {
        let include = gui
            .device(&entry.id)
            .is_none_or(|extra| extra.include_in_all);
        gui.remove_device(&entry.id);

        if !include {
            gui.set_device(DeviceExtra {
                id: entry.id.clone(),
                brightness: FULL_BRIGHTNESS,
                on: true,
                include_in_all: false,
                base: Vec::new(),
            });
        }
    }
}

/// `/dev/i2c-0 (SMBus PIIX4 …), address 0x71, controller X` becomes
/// `/dev/i2c-0, address 0x71`: no parenthesised parts, at most two
/// comma-separated parts.
pub fn short_location(location: &str) -> String {
    let mut plain = String::with_capacity(location.len());
    let mut depth = 0usize;

    for character in location.chars() {
        match character {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            _ if depth == 0 => plain.push(character),
            _ => {}
        }
    }

    plain
        .split(',')
        .map(|part| part.split_whitespace().collect::<Vec<&str>>().join(" "))
        .filter(|part| !part.is_empty())
        .take(2)
        .collect::<Vec<String>>()
        .join(", ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use bootrgb_core::{DeviceKind, ZoneInfo};

    const RED: Rgb = Rgb::new(255, 0, 0);
    const GREEN: Rgb = Rgb::new(0, 255, 0);
    const BLUE: Rgb = Rgb::new(0, 0, 255);

    fn dram(address: u8) -> DeviceInfo {
        DeviceInfo {
            id: format!("smbus:bus:0x{address:02x}"),
            name: "DRAM".into(),
            vendor: "G.Skill".into(),
            kind: DeviceKind::Dram,
            location: format!("/dev/i2c-0 (bus), address 0x{address:02x}"),
            driver: "ene".into(),
            zones: vec![ZoneInfo::fixed("DRAM", 4)],
        }
    }

    fn board() -> DeviceInfo {
        DeviceInfo {
            id: "hid:048d:5711:usb-1".into(),
            name: "Board".into(),
            vendor: "Gigabyte".into(),
            kind: DeviceKind::Motherboard,
            location: "/dev/hidraw12".into(),
            driver: "gigabyte_fusion2_usb".into(),
            zones: vec![
                ZoneInfo::fixed("Logo", 1),
                ZoneInfo::resizable("ARGB 1", 2, 0, 10),
            ],
        }
    }

    #[test]
    fn scaling_and_expansion() {
        assert_eq!(scale(Rgb::new(255, 100, 1), 50), Rgb::new(128, 50, 1));
        assert_eq!(scale(RED, 0), Rgb::BLACK);
        assert_eq!(scale(RED, 200), RED);
        assert_eq!(expand(&[RED, GREEN], 3, BLUE), vec![RED, GREEN, GREEN]);
        assert_eq!(expand(&[], 2, BLUE), vec![BLUE, BLUE]);
        assert_eq!(compress(&[RED, RED]), vec![RED]);
        assert_eq!(compress(&[RED, GREEN]), vec![RED, GREEN]);
        assert_eq!(compress(&[RED, GREEN, GREEN]), vec![RED, GREEN]);
        assert_eq!(compress(&[RED, RED, GREEN]), vec![RED, RED, GREEN]);
        assert!(compress(&[]).is_empty());
    }

    #[test]
    fn device_edits() {
        let mut device = DeviceState::new(board());
        assert!(!device.is_configured());
        assert_eq!(device.output().len(), 3);

        device.set_zone(1, GREEN);
        assert!(device.is_configured());
        assert_eq!(device.base(), &[DEFAULT_COLOR, GREEN, GREEN]);
        assert_eq!(device.zone_uniform_color(1), Some(GREEN));
        assert_eq!(device.uniform_color(), None);

        device.set_led(0, RED);
        device.set_brightness(50);
        assert_eq!(device.output()[0], Rgb::new(128, 0, 0));

        device.set_on(false);
        assert_eq!(device.output(), vec![Rgb::BLACK; 3]);

        let request = device.apply_request().unwrap();
        assert_eq!(request.zone_sizes, vec![1, 2]);
        assert_eq!(request.colors, vec![Rgb::BLACK; 3]);

        device.set_enabled(false);
        assert!(device.apply_request().is_none());
        assert!(!device.to_device_config().enabled);
    }

    #[test]
    fn resizing_keeps_other_zones() {
        let mut device = DeviceState::new(board());
        device.set_led(0, RED);
        device.set_zone(1, GREEN);

        assert!(device.resize_zone(1, 4));
        assert_eq!(device.base(), &[RED, GREEN, GREEN, GREEN, GREEN]);
        assert_eq!(device.zone_sizes(), vec![1, 4]);

        assert!(device.resize_zone(1, 1));
        assert_eq!(device.base(), &[RED, GREEN]);
        assert!(!device.resize_zone(1, 1));
        assert!(!device.resize_zone(0, 5), "fixed zones do not resize");
        assert!(device.resize_zone(1, 99));
        assert_eq!(device.info.zones[1].led_count, 10, "clamped to the maximum");

        assert!(device.resize_zone(1, 0));
        assert!(device.resize_zone(1, 2));
        assert_eq!(
            device.zone_base(1),
            &[RED, RED],
            "empty zone takes a known colour"
        );
    }

    #[test]
    fn restore_prefers_matching_extras() {
        let mut device = DeviceState::new(board());
        device.set_all(BLUE);
        device.set_brightness(40);
        device.resize_zone(1, 5);

        let entry = device.to_device_config();
        let extra = device.to_extra().unwrap();
        assert_eq!(entry.colors, vec![scale(BLUE, 40)]);
        assert_eq!(entry.zone_sizes, vec![1, 5]);

        let restored = DeviceState::restore(board(), Some(&entry), Some(&extra));
        assert_eq!(restored, device);

        // A hand-edited configuration wins over stale extras.
        let mut edited = entry.clone();
        edited.colors = vec![RED];
        let restored = DeviceState::restore(board(), Some(&edited), Some(&extra));
        assert_eq!(restored.brightness(), FULL_BRIGHTNESS);
        assert_eq!(restored.base(), &[RED; 6]);
        assert_eq!(restored.info.zones[1].led_count, 5);

        // Off is restored from the extras as well.
        device.set_on(false);
        let restored = DeviceState::restore(
            board(),
            Some(&device.to_device_config()),
            device.to_extra().as_ref(),
        );
        assert!(!restored.is_on());
        assert_eq!(restored.base()[0], BLUE);
    }

    #[test]
    fn model_tracks_changes_and_saves() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![dram(0x71), dram(0x73), board()]);
        assert!(!model.is_dirty());
        assert!(model.to_config().devices.is_empty());

        let request = model.edit(0, |device| device.set_all(RED)).unwrap();
        assert_eq!(request.colors, vec![RED; 4]);
        assert!(request.zone_sizes.is_empty());
        assert!(model.is_dirty());
        assert!(model.edit(0, |device| device.set_all(RED)).is_none());

        let config = model.to_config();
        assert_eq!(config.devices.len(), 1);
        assert_eq!(config.devices[0].colors, vec![RED]);

        model.mark_saved(config.clone(), model.to_gui_state());
        assert!(!model.is_dirty());

        // Re-detection keeps unsaved edits.
        model.edit(1, |device| device.set_all(GREEN));
        model.set_devices(vec![dram(0x71), dram(0x73)]);
        assert_eq!(model.device(1).unwrap().base()[0], GREEN);
        assert!(model.is_dirty());

        // Devices that disappear keep their entries.
        model.set_devices(vec![dram(0x73)]);
        assert!(model.to_config().device("smbus:bus:0x71").is_some());
    }

    #[test]
    fn revert_restores_saved_colours() {
        let mut saved = Config::default();
        saved.set_device(DeviceConfig::new("smbus:bus:0x71", "DRAM", vec![BLUE]));

        let mut model = Model::new(saved, GuiState::default());
        model.set_devices(vec![dram(0x71), dram(0x73)]);
        assert_eq!(model.device(0).unwrap().base(), &[BLUE; 4]);
        assert!(model.device(0).unwrap().is_configured());

        model.edit(0, |device| device.set_brightness(10));
        model.edit(1, |device| device.set_all(RED));
        assert!(model.is_dirty());

        let revert = model.revert();
        assert_eq!(
            revert.requests.len(),
            1,
            "unsaved devices have no colours to go back to"
        );
        assert_eq!(revert.requests[0].colors, vec![BLUE; 4]);
        assert_eq!(revert.unsaved, 1, "the never-saved device is reported");
        assert!(!revert.detect_again);
        assert!(!model.is_dirty());
        assert!(!model.device(1).unwrap().is_configured());
    }

    #[test]
    fn loading_is_not_a_change() {
        let mut saved = Config::default();
        let mut entry = DeviceConfig::new("hid:048d:5711:usb-1", "Board", vec![RED, GREEN]);
        entry.zone_sizes = vec![1, 6];
        saved.set_device(entry);

        let mut model = Model::new(saved, GuiState::default());
        model.set_devices(vec![board()]);
        assert!(!model.is_dirty(), "no GUI state file yet");
        assert_eq!(model.device(0).unwrap().info.led_count(), 7);

        model.set_included(0, false);
        assert!(model.is_dirty(), "membership is saved in the GUI state");
        model.set_included(0, true);
        assert!(!model.is_dirty());

        model.edit(0, |device| {
            device.resize_zone(1, 3);
        });
        let (config, gui) = (model.to_config(), model.to_gui_state());
        model.mark_saved(config, gui);
        assert!(!model.is_dirty());
        model.set_devices(vec![board()]);
        assert!(!model.is_dirty(), "re-detection after saving");
    }

    #[test]
    fn first_change_is_always_sent() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![dram(0x71)]);

        // The hardware colour is unknown, so even the default colour goes out.
        let request = model.edit(0, |device| device.set_all(DEFAULT_COLOR));
        assert_eq!(request.unwrap().colors, vec![DEFAULT_COLOR; 4]);
    }

    #[test]
    fn all_devices_page() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![dram(0x71), dram(0x73), board()]);

        model.set_included(2, false);
        model.edit(1, |device| device.set_enabled(false));

        let requests = model.set_all_color(GREEN);
        assert_eq!(requests.len(), 1, "excluded and uncontrolled devices stay");
        assert_eq!(requests[0].id, "smbus:bus:0x71");
        assert_eq!(model.all_color(), GREEN);

        let requests = model.set_all_brightness(50);
        assert_eq!(requests[0].colors[0], scale(GREEN, 50));
        assert_eq!(model.all_brightness(), 50);

        let requests = model.set_all_on(false);
        assert_eq!(requests[0].colors, vec![Rgb::BLACK; 4]);
        assert!(!model.all_on());

        // The exclusion is remembered even for an unconfigured device.
        let gui = model.to_gui_state();
        assert!(!gui.device("hid:048d:5711:usb-1").unwrap().include_in_all);
        assert!(model.to_config().device("hid:048d:5711:usb-1").is_none());
    }

    #[test]
    fn import_merges_and_applies() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![dram(0x71), board()]);
        model.edit(1, |device| device.set_brightness(30));

        let mut imported = Config::default();
        imported.set_device(DeviceConfig::new("smbus:bus:0x71", "DRAM", vec![RED]));
        imported.set_device(DeviceConfig::new("smbus:bus:0x99", "Gone", vec![GREEN]));

        let requests = model.import(&imported);
        assert_eq!(requests.len(), 1);
        assert_eq!(requests[0].colors, vec![RED; 4]);

        let config = model.to_config();
        assert_eq!(config.devices.len(), 3);
        assert_eq!(model.device(1).unwrap().brightness(), 30);
    }

    #[test]
    fn drivers() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_driver_enabled("ene", false);
        model.set_driver_enabled("ene", false);
        let mut expected: Vec<&str> = bootrgb_core::drivers::DEFAULT_DISABLED.to_vec();
        expected.push("ene");
        assert_eq!(model.disabled_drivers(), expected);
        assert!(!model.is_driver_enabled("wooting"));
        assert!(model.is_dirty());
        model.set_driver_enabled("ene", true);
        assert!(model.is_driver_enabled("ene"));
        assert!(!model.is_dirty());
    }

    const NETWORK_CONFIG: &str = r#"{
        "version": 1,
        "devices": [],
        "future_section": {"keep": [1, 2]},
        "endpoints": {
            "nanoleaf": [{"ip": "10.0.0.5", "port": 16021, "auth_token": "secret"}],
            "serial_led_strip": [{"path": "/dev/ttyUSB0", "leds": 30}]
        },
        "settings": {"qmk": {"devices": []}}
    }"#;

    #[test]
    fn endpoints_edit_and_save() {
        let config = Config::parse(NETWORK_CONFIG).unwrap();
        let mut model = Model::new(config.clone(), GuiState::default());
        assert!(!model.is_dirty());

        assert_eq!(model.add_endpoint("lifx", 56700), Some(0));
        assert!(model.set_endpoint_host("lifx", 0, "10.0.0.9"));
        assert!(!model.set_endpoint_host("lifx", 0, "10.0.0.9"), "no change");
        assert!(model.set_endpoint_port("nanoleaf", 0, 16022));
        assert!(model.set_endpoint_host("nanoleaf", 0, "lamp.lan"));
        assert!(
            !model.set_endpoint_host("nanoleaf", 5, "x"),
            "no such entry"
        );
        assert!(model.is_dirty());

        // What the worker writes, read back the way the next start reads it.
        let saved = Config::parse(&model.to_config().to_json()).unwrap();
        assert_eq!(saved.extra, config.extra, "unknown sections survive");
        assert_eq!(saved.settings, config.settings);
        assert_eq!(
            saved.endpoints("serial_led_strip"),
            config.endpoints("serial_led_strip")
        );

        let nanoleaf = endpoints::endpoints(&saved, "nanoleaf");
        assert_eq!(nanoleaf[0].host(), "lamp.lan");
        assert_eq!(nanoleaf[0].port(), Some(16022));
        assert_eq!(
            nanoleaf[0]
                .value()
                .get("auth_token")
                .and_then(|v| v.as_str()),
            Some("secret")
        );
        let lifx = endpoints::endpoints(&saved, "lifx");
        assert_eq!((lifx[0].host(), lifx[0].port()), ("10.0.0.9", Some(56700)));

        // Detection sees the unsaved endpoints.
        assert_eq!(model.detect_config().endpoints("lifx").len(), 1);

        model.mark_saved(saved.clone(), model.to_gui_state());
        assert!(!model.is_dirty());
    }

    #[test]
    fn endpoints_that_are_not_lists_stay() {
        let mut config = Config::default();
        let odd = bootrgb_core::json::Value::String("by hand".into());
        config.endpoints.push(("govee".into(), odd.clone()));
        let mut model = Model::new(config, GuiState::default());

        assert_eq!(model.add_endpoint("govee", 4003), None);
        assert!(model.endpoints("govee").is_empty());
        assert_eq!(
            model.to_config().endpoints,
            vec![("govee".to_string(), odd)]
        );
    }

    #[test]
    fn endpoints_revert_and_empty_lists() {
        let config = Config::parse(NETWORK_CONFIG).unwrap();
        let mut model = Model::new(config.clone(), GuiState::default());

        // Adding and removing again is not a change.
        assert_eq!(model.add_endpoint("yeelight", 55443), Some(0));
        assert!(model.is_dirty());
        assert!(model.remove_endpoint("yeelight", 0));
        assert!(!model.remove_endpoint("yeelight", 0));
        assert!(!model.is_dirty());

        // Removing the last saved entry keeps an empty list.
        assert!(model.remove_endpoint("nanoleaf", 0));
        assert!(model.endpoints("nanoleaf").is_empty());
        assert!(model
            .to_config()
            .endpoints
            .iter()
            .any(|(name, _)| name == "nanoleaf"));

        let revert = model.revert();
        assert!(revert.detect_again);
        assert_eq!(model.endpoints("nanoleaf").len(), 1);
        assert!(!model.is_dirty());
        assert!(!model.revert().detect_again);
    }

    #[test]
    fn locations() {
        assert_eq!(
            short_location(
                "/dev/i2c-0 (SMBus PIIX4 adapter port 0 at 0b00), address 0x71, controller X"
            ),
            "/dev/i2c-0, address 0x71"
        );
        assert_eq!(short_location("/dev/hidraw7"), "/dev/hidraw7");
        assert_eq!(short_location(""), "");
    }

    #[test]
    fn request_config() {
        let request = ApplyRequest {
            id: "a".into(),
            name: "A".into(),
            zone_sizes: vec![3],
            colors: vec![RED; 3],
        };
        let config = request.to_config();
        assert_eq!(config.devices[0].zone_sizes, vec![3]);
        assert!(config.devices[0].enabled);
    }

    fn gpu() -> DeviceInfo {
        DeviceInfo {
            id: "i2c-pci:10de:2b85:19da:1761:0x4b".into(),
            name: "GPU".into(),
            vendor: "ZOTAC".into(),
            kind: DeviceKind::Gpu,
            location: "/dev/i2c-5".into(),
            driver: "zotac_blackwell".into(),
            zones: vec![ZoneInfo::fixed("Logo", 1)],
        }
    }

    #[test]
    fn an_option_alone_keeps_the_colours_out_of_the_entry() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![gpu()]);

        assert_eq!(
            model.set_option(0, "lighting_source", "card"),
            Some(gpu().id)
        );
        assert_eq!(model.set_option(0, "lighting_source", "card"), None);

        let device = model.device(0).unwrap();
        assert!(device.is_configured());
        assert!(!device.has_colors());
        assert!(device.apply_request().is_none());
        assert!(model.is_dirty());

        let config = model.to_config();
        assert_eq!(config.devices.len(), 1);
        assert!(config.devices[0].colors.is_empty());
        assert_eq!(config.devices[0].option("lighting_source"), Some("card"));

        // Loaded again from the saved file
        let mut saved = Model::new(config, GuiState::default());
        saved.set_devices(vec![gpu()]);
        let device = saved.device(0).unwrap();
        assert_eq!(device.option_value("lighting_source"), Some("card"));
        assert!(!device.has_colors());
        assert!(!saved.is_dirty());
    }

    #[test]
    fn a_refused_option_goes_back() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![gpu()]);

        let id = model.set_option(0, "lighting_source", "card").unwrap();
        model.option_result(&id, "lighting_source", false);
        let device = model.device(0).unwrap();
        assert_eq!(device.option_value("lighting_source"), None);
        assert!(!device.is_configured());
        assert!(!model.is_dirty());

        let id = model
            .set_option(0, "lighting_source", "motherboard")
            .unwrap();
        model.option_result(&id, "lighting_source", true);
        assert_eq!(
            model.device(0).unwrap().option_value("lighting_source"),
            Some("motherboard")
        );

        // A second refusal goes back to the accepted value
        let id = model.set_option(0, "lighting_source", "card").unwrap();
        model.option_result(&id, "lighting_source", false);
        assert_eq!(
            model.device(0).unwrap().option_value("lighting_source"),
            Some("motherboard")
        );
        assert!(model.device(0).unwrap().is_configured());
    }

    #[test]
    fn detected_led_counts_resize_the_zones() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![board()]);
        model.edit(0, |device| device.set_all(RED));

        // ARGB 1 reported 7 LEDs, the fixed logo nothing
        let request = model.apply_led_counts(0, &[None, Some(7)]).unwrap();
        assert_eq!(request.zone_sizes, vec![1, 7]);
        assert_eq!(request.colors.len(), 8);
        assert_eq!(model.to_config().devices[0].zone_sizes, vec![1, 7]);

        // Clamped to the zone's range; unchanged sizes still show the device
        let request = model.apply_led_counts(0, &[None, Some(500)]).unwrap();
        assert_eq!(request.zone_sizes, vec![1, 10]);
        assert!(model.apply_led_counts(0, &[None, Some(10)]).is_some());
        assert!(model.apply_led_counts(0, &[None, None]).is_some());
    }

    #[test]
    fn loading_a_profile_replaces_the_configuration() {
        let mut saved = Config::default();
        saved
            .devices
            .push(DeviceConfig::new(dram(0x71).id, "DRAM", vec![RED]));
        let mut board_entry = DeviceConfig::new(board().id, "Board", vec![GREEN]);
        // As the window writes it: the sizes of all zones of a resizable device
        board_entry.zone_sizes = vec![1, 2];
        saved.devices.push(board_entry);
        let mut model = Model::new(saved.clone(), GuiState::default());
        model.set_devices(vec![dram(0x71), board()]);

        // The profile sets only the board, blue, and switches a driver off
        let mut profile = Config::default();
        profile
            .devices
            .push(DeviceConfig::new(board().id, "Board", vec![BLUE]));
        profile.set_driver_enabled("ene", false);

        let revert = model.load_profile(&profile);
        assert_eq!(revert.requests.len(), 1);
        assert_eq!(revert.requests[0].id, board().id);
        assert!(revert.requests[0].colors.iter().all(|&color| color == BLUE));
        assert_eq!(revert.unsaved, 1);
        assert!(revert.detect_again);

        let config = model.to_config();
        assert_eq!(config.devices.len(), 1);
        assert_eq!(config.devices[0].colors, vec![BLUE]);
        assert!(config.is_driver_disabled("ene"));
        assert!(model.is_dirty());

        // Loading the saved configuration again is clean
        let revert = model.load_profile(&saved);
        assert_eq!(revert.requests.len(), 2);
        assert!(!model.is_dirty());
    }

    #[test]
    fn colour_edits_keep_the_options() {
        let mut model = Model::new(Config::default(), GuiState::default());
        model.set_devices(vec![gpu()]);
        model.set_option(0, "lighting_source", "card");

        let request = model.edit(0, |device| device.set_all(RED)).unwrap();
        assert_eq!(request.colors, vec![RED]);

        let entry = model.to_config().devices[0].clone();
        assert_eq!(entry.colors, vec![RED]);
        assert_eq!(entry.option("lighting_source"), Some("card"));
    }
}
