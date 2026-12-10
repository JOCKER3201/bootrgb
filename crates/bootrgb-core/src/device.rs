// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The device model shared by all drivers, the CLI and the GUI.

use std::fmt;

use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};

/// A 24-bit colour.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const BLACK: Rgb = Rgb { r: 0, g: 0, b: 0 };
    pub const WHITE: Rgb = Rgb {
        r: 255,
        g: 255,
        b: 255,
    };

    pub const fn new(r: u8, g: u8, b: u8) -> Rgb {
        Rgb { r, g, b }
    }

    /// Parses `RRGGBB` or `#RRGGBB` (case-insensitive).
    pub fn parse(text: &str) -> Option<Rgb> {
        let hex = text.strip_prefix('#').unwrap_or(text);

        if hex.len() != 6 || !hex.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            return None;
        }

        let value = u32::from_str_radix(hex, 16).ok()?;
        Some(Rgb::from_u32(value))
    }

    /// `0xRRGGBB`.
    pub const fn from_u32(value: u32) -> Rgb {
        Rgb {
            r: (value >> 16) as u8,
            g: (value >> 8) as u8,
            b: value as u8,
        }
    }

    /// `0xRRGGBB`.
    pub const fn to_u32(self) -> u32 {
        ((self.r as u32) << 16) | ((self.g as u32) << 8) | self.b as u32
    }

    /// Lower-case `rrggbb`, the form used in configuration files.
    pub fn to_hex(self) -> String {
        format!("{:02x}{:02x}{:02x}", self.r, self.g, self.b)
    }
}

impl fmt::Display for Rgb {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "#{:02x}{:02x}{:02x}", self.r, self.g, self.b)
    }
}

/// What kind of hardware a device is; used for grouping and icons.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DeviceKind {
    Dram,
    Motherboard,
    Gpu,
    Keyboard,
    Mouse,
    Headset,
    Cooler,
    LedStrip,
    Mousemat,
    Gamepad,
    Monitor,
    /// Lamps and light bulbs, mostly network devices.
    Light,
    Storage,
    Other,
}

impl DeviceKind {
    pub const ALL: [DeviceKind; 14] = [
        DeviceKind::Dram,
        DeviceKind::Motherboard,
        DeviceKind::Gpu,
        DeviceKind::Keyboard,
        DeviceKind::Mouse,
        DeviceKind::Headset,
        DeviceKind::Cooler,
        DeviceKind::LedStrip,
        DeviceKind::Mousemat,
        DeviceKind::Gamepad,
        DeviceKind::Monitor,
        DeviceKind::Light,
        DeviceKind::Storage,
        DeviceKind::Other,
    ];

    /// Stable lower-case identifier (`dram`, `motherboard`, ...).
    pub fn as_str(self) -> &'static str {
        match self {
            DeviceKind::Dram => "dram",
            DeviceKind::Motherboard => "motherboard",
            DeviceKind::Gpu => "gpu",
            DeviceKind::Keyboard => "keyboard",
            DeviceKind::Mouse => "mouse",
            DeviceKind::Headset => "headset",
            DeviceKind::Cooler => "cooler",
            DeviceKind::LedStrip => "led-strip",
            DeviceKind::Mousemat => "mousemat",
            DeviceKind::Gamepad => "gamepad",
            DeviceKind::Monitor => "monitor",
            DeviceKind::Light => "light",
            DeviceKind::Storage => "storage",
            DeviceKind::Other => "other",
        }
    }

    /// Human-readable name for user interfaces.
    pub fn label(self) -> &'static str {
        match self {
            DeviceKind::Dram => "Memory",
            DeviceKind::Motherboard => "Motherboard",
            DeviceKind::Gpu => "Graphics card",
            DeviceKind::Keyboard => "Keyboard",
            DeviceKind::Mouse => "Mouse",
            DeviceKind::Headset => "Headset",
            DeviceKind::Cooler => "Cooler",
            DeviceKind::LedStrip => "LED strip",
            DeviceKind::Mousemat => "Mousemat",
            DeviceKind::Gamepad => "Gamepad",
            DeviceKind::Monitor => "Monitor",
            DeviceKind::Light => "Light",
            DeviceKind::Storage => "Storage",
            DeviceKind::Other => "Other",
        }
    }
}

impl fmt::Display for DeviceKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// A group of LEDs that belong together (a DIMM, a header, a mouse logo).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZoneInfo {
    pub name: String,
    /// Current number of LEDs.
    pub led_count: usize,
    /// `Some((min, max))` when the LED count can be changed (addressable
    /// headers), `None` when it is fixed.
    pub resizable: Option<(usize, usize)>,
}

impl ZoneInfo {
    /// A zone with a fixed number of LEDs.
    pub fn fixed(name: impl Into<String>, led_count: usize) -> ZoneInfo {
        ZoneInfo {
            name: name.into(),
            led_count,
            resizable: None,
        }
    }

    /// A zone whose LED count can be set between `min` and `max`.
    pub fn resizable(
        name: impl Into<String>,
        led_count: usize,
        min: usize,
        max: usize,
    ) -> ZoneInfo {
        ZoneInfo {
            name: name.into(),
            led_count,
            resizable: Some((min, max)),
        }
    }
}

/// Everything the front ends need to know about a detected device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceInfo {
    /// Stable across boots; the configuration key. See ARCHITECTURE.md for
    /// the id schemes (`smbus:`, `i2c-pci:`, `hid:`, `usb:`, `serial:`,
    /// `net:`, `superio:`, ...).
    pub id: String,
    /// Product name shown to the user.
    pub name: String,
    pub vendor: String,
    pub kind: DeviceKind,
    /// Where the device sits (`/dev/i2c-0, address 0x71`, `/dev/hidraw7`).
    /// Informational only, may change between boots.
    pub location: String,
    /// Name of the driver that found the device ([`crate::Driver::name`]).
    pub driver: String,
    pub zones: Vec<ZoneInfo>,
}

impl DeviceInfo {
    /// Total number of LEDs over all zones.
    pub fn led_count(&self) -> usize {
        self.zones.iter().map(|zone| zone.led_count).sum()
    }

    /// Index of the first LED of `zone` in the concatenated colour list.
    pub fn zone_offset(&self, zone: usize) -> usize {
        self.zones
            .iter()
            .take(zone)
            .map(|zone| zone.led_count)
            .sum()
    }
}

/// One value a [`DeviceOption`] can take.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OptionChoice {
    /// Stored in the configuration (`card`).
    pub value: String,
    /// Shown to the user.
    pub label: String,
}

impl OptionChoice {
    pub fn new(value: impl Into<String>, label: impl Into<String>) -> OptionChoice {
        OptionChoice {
            value: value.into(),
            label: label.into(),
        }
    }
}

/// A device setting that is not a colour, for example where a graphics
/// card takes its lighting from. Front ends show it as a choice; the
/// configuration keeps the wanted value per device (`options`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceOption {
    /// Configuration key (`lighting_source`).
    pub key: String,
    /// Shown to the user.
    pub label: String,
    /// One sentence for user interfaces.
    pub description: String,
    pub choices: Vec<OptionChoice>,
    /// The value the device reported, `None` when it could not be read.
    pub current: Option<String>,
}

impl DeviceOption {
    /// The choice with configuration value `value`.
    pub fn choice(&self, value: &str) -> Option<&OptionChoice> {
        self.choices.iter().find(|choice| choice.value == value)
    }
}

/// A detected device that can take colours.
pub trait Device: Send {
    fn info(&self) -> &DeviceInfo;

    /// Shows `colors` in the device's direct/static mode: one colour per
    /// LED, zones concatenated in order. Callers pass exactly
    /// `info().led_count()` colours ([`crate::config::apply`] guarantees
    /// that). Must not save anything to the device's flash.
    ///
    /// Contract: afterwards the device shows exactly these colours, as on a
    /// freshly detected device. A hardware effect that [`Device::set_mode`]
    /// or [`Device::set_zone_mode`] started (on the whole device or on any
    /// zone) ends; front ends rely on this to switch from an effect back to
    /// plain colours and to switch the lighting off with black. A driver
    /// that has to leave a mode for this sends what OpenRGB sends to enter
    /// its direct/static mode, and only that.
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error>;

    /// Changes the LED count of a resizable zone and updates `info()`.
    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let _ = (zone, leds);
        Err(Error::unsupported(format!(
            "{}: zones cannot be resized",
            self.info().name
        )))
    }

    /// Optional names of the LEDs of `zone` (for example `Key: Escape`), one
    /// per LED in colour order, for front ends that label single LEDs.
    /// `None` when the driver has no names for that zone.
    fn led_names(&self, zone: usize) -> Option<Vec<String>> {
        let _ = zone;
        None
    }

    /// Settings besides colours, with the values the device reported. Empty
    /// for most devices.
    fn options(&self) -> Vec<DeviceOption> {
        Vec::new()
    }

    /// Writes `value` (one of the option's choices) for option `key` to the
    /// device; `options()` reports the new value afterwards.
    fn set_option(&mut self, key: &str, value: &str) -> Result<(), Error> {
        let _ = value;
        Err(Error::unsupported(format!(
            "{} has no option `{key}`",
            self.info().name
        )))
    }

    /// `Some(reason)` while the LEDs follow another controller (for example
    /// a motherboard header), so colours sent now would not show;
    /// [`crate::config::apply`] then sends none.
    fn external_control(&self) -> Option<String> {
        None
    }

    /// Whether [`Device::detect_led_counts`] can ask this device.
    fn can_detect_led_counts(&self) -> bool {
        false
    }

    /// Asks the hardware how many LEDs hang on each resizable zone, for
    /// example ARGB Gen2 devices that report their length. One entry per
    /// zone: `Some(count)` when the hardware reported LEDs there, `None`
    /// when it could not tell (fixed zones, plain ARGB devices, nothing
    /// connected). `info()` is not changed; callers resize the zones and
    /// send the colours again, since the query may leave the LEDs dark.
    fn detect_led_counts(&mut self) -> Result<Vec<Option<usize>>, Error> {
        Err(Error::unsupported(format!(
            "{} cannot report its LED counts",
            self.info().name
        )))
    }

    /// The lighting modes the firmware runs by itself, ported from the
    /// OpenRGB controller with the same names, order, values, flags and
    /// ranges (see ARCHITECTURE.md, "Lighting modes"). Empty when the
    /// driver has none; the device then only shows colours through
    /// [`Device::set_colors`]. Never touches the hardware: built from
    /// tables and from what detection already read.
    fn modes(&self) -> Vec<ModeInfo> {
        Vec::new()
    }

    /// Runs mode `index` of [`Device::modes`] on the whole device with
    /// `settings`, which [`ModeInfo::settings`] has checked against that
    /// mode. `colors` holds one colour per LED, zones concatenated as for
    /// [`Device::set_colors`]; modes whose colour mode is
    /// [`crate::mode::ColorMode::PerLed`] show them, others ignore them. Sends what
    /// OpenRGB's `DeviceUpdateMode` (plus `DeviceUpdateLEDs` for per-LED
    /// colours) sends, never a save-to-flash command. When the configuration
    /// sets no mode colours, the callers in this crate take
    /// `settings.colors` from the configured colours
    /// ([`ModeInfo::seed_choice`]), not from OpenRGB's black. The mode keeps running until the next
    /// `set_mode` or [`Device::set_colors`] call; while a mode is
    /// configured, front ends send colour changes through this method,
    /// because [`Device::set_colors`] ends the mode (see its contract).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let _ = (index, settings, colors);
        Err(Error::unsupported(format!(
            "{} has no lighting modes",
            self.info().name
        )))
    }

    /// Modes zone `zone` can run on its own (OpenRGB's zone-specific
    /// modes); empty for most devices. A zone mode overrides the device
    /// mode for that zone unless the device mode has
    /// [`crate::mode::ModeFlags::REQUIRES_ENTIRE_DEVICE`].
    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        let _ = zone;
        Vec::new()
    }

    /// Runs mode `index` of [`Device::zone_modes`] on zone `zone` (OpenRGB's
    /// `DeviceUpdateZoneMode`); `colors` holds that zone's per-LED colours.
    /// Callers run the device mode first, then the zone modes. Like a
    /// device mode, a zone mode ends with the next [`Device::set_colors`]
    /// call.
    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let _ = (index, settings, colors);
        Err(Error::unsupported(format!(
            "{}: zone {zone} has no lighting modes of its own",
            self.info().name
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgb_parsing() {
        assert_eq!(Rgb::parse("#A1b2C3"), Some(Rgb::new(0xa1, 0xb2, 0xc3)));
        assert_eq!(Rgb::parse("a1b2c3").unwrap().to_hex(), "a1b2c3");
        assert_eq!(Rgb::parse("a1b2c"), None);
        assert_eq!(Rgb::parse("a1b2cg"), None);
        assert_eq!(Rgb::from_u32(0x123456).to_u32(), 0x123456);
    }

    #[test]
    fn zone_offsets() {
        let info = DeviceInfo {
            id: "test:1".into(),
            name: "Test".into(),
            vendor: "Test".into(),
            kind: DeviceKind::Other,
            location: String::new(),
            driver: "test".into(),
            zones: vec![ZoneInfo::fixed("a", 3), ZoneInfo::resizable("b", 5, 0, 60)],
        };

        assert_eq!(info.led_count(), 8);
        assert_eq!(info.zone_offset(0), 0);
        assert_eq!(info.zone_offset(1), 3);
        assert_eq!(info.zone_offset(2), 8);
    }
}
