// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lighting modes: effects a device's firmware runs by itself (static,
//! breathing, spectrum cycle, ...), ported from OpenRGB's `mode` class with
//! the same names, flags and value ranges.
//!
//! Drivers describe their modes with [`ModeInfo`] (see
//! [`crate::Device::modes`]); the configuration names one with a
//! [`ModeChoice`]; [`ModeInfo::settings`] turns a choice into checked
//! [`ModeSettings`] for [`crate::Device::set_mode`]. ARCHITECTURE.md has the
//! porting rules.

use std::fmt;
use std::ops::{BitOr, BitOrAssign};

use crate::device::Rgb;

/// What a mode offers: the bits of OpenRGB's `MODE_FLAG_*`, same values.
///
/// OpenRGB's `MODE_FLAG_MANUAL_SAVE` (bit 8) has no counterpart: BootRGB
/// never saves a mode to a device's flash.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct ModeFlags(u32);

impl ModeFlags {
    pub const NONE: ModeFlags = ModeFlags(0);
    /// `MODE_FLAG_HAS_SPEED`.
    pub const SPEED: ModeFlags = ModeFlags(1 << 0);
    /// `MODE_FLAG_HAS_DIRECTION_LR`: left and right.
    pub const DIRECTION_LR: ModeFlags = ModeFlags(1 << 1);
    /// `MODE_FLAG_HAS_DIRECTION_UD`: up and down.
    pub const DIRECTION_UD: ModeFlags = ModeFlags(1 << 2);
    /// `MODE_FLAG_HAS_DIRECTION_HV`: horizontal and vertical.
    pub const DIRECTION_HV: ModeFlags = ModeFlags(1 << 3);
    /// `MODE_FLAG_HAS_BRIGHTNESS`.
    pub const BRIGHTNESS: ModeFlags = ModeFlags(1 << 4);
    /// `MODE_FLAG_HAS_PER_LED_COLOR`.
    pub const PER_LED_COLOR: ModeFlags = ModeFlags(1 << 5);
    /// `MODE_FLAG_HAS_MODE_SPECIFIC_COLOR`.
    pub const MODE_SPECIFIC_COLOR: ModeFlags = ModeFlags(1 << 6);
    /// `MODE_FLAG_HAS_RANDOM_COLOR`.
    pub const RANDOM_COLOR: ModeFlags = ModeFlags(1 << 7);
    /// `MODE_FLAG_AUTOMATIC_SAVE`: the firmware stores the mode in its own
    /// flash or EEPROM on every change.
    pub const AUTOMATIC_SAVE: ModeFlags = ModeFlags(1 << 9);
    /// `MODE_FLAG_REQUIRES_ENTIRE_DEVICE`: the mode always covers the
    /// whole device; zone modes do not apply while it runs.
    pub const REQUIRES_ENTIRE_DEVICE: ModeFlags = ModeFlags(1 << 10);
    /// `MODE_FLAG_HAS_DIRECTION_DIAG`: the four diagonals.
    pub const DIRECTION_DIAG: ModeFlags = ModeFlags(1 << 11);

    /// The raw bits, equal to OpenRGB's.
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// `self | other` for constant contexts.
    pub const fn union(self, other: ModeFlags) -> ModeFlags {
        ModeFlags(self.0 | other.0)
    }

    /// Whether every bit of `other` is set.
    pub const fn contains(self, other: ModeFlags) -> bool {
        self.0 & other.0 == other.0
    }

    /// Whether any bit of `other` is set.
    pub const fn intersects(self, other: ModeFlags) -> bool {
        self.0 & other.0 != 0
    }
}

impl BitOr for ModeFlags {
    type Output = ModeFlags;

    fn bitor(self, other: ModeFlags) -> ModeFlags {
        self.union(other)
    }
}

impl BitOrAssign for ModeFlags {
    fn bitor_assign(&mut self, other: ModeFlags) {
        *self = self.union(other);
    }
}

/// Where a mode takes its colours from (OpenRGB `MODE_COLORS_*`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ColorMode {
    /// `MODE_COLORS_NONE`: the effect brings its own colours (Off,
    /// Spectrum Cycle, Rainbow Wave).
    #[default]
    None,
    /// `MODE_COLORS_PER_LED`: every LED shows its own colour from the
    /// device's colour list.
    PerLed,
    /// `MODE_COLORS_MODE_SPECIFIC`: the effect uses
    /// [`ModeSettings::colors`].
    ModeSpecific,
    /// `MODE_COLORS_RANDOM`: the device picks the colours.
    Random,
}

impl ColorMode {
    pub const ALL: [ColorMode; 4] = [
        ColorMode::None,
        ColorMode::PerLed,
        ColorMode::ModeSpecific,
        ColorMode::Random,
    ];

    /// Stable identifier used in configuration files.
    pub fn as_str(self) -> &'static str {
        match self {
            ColorMode::None => "none",
            ColorMode::PerLed => "per-led",
            ColorMode::ModeSpecific => "mode-specific",
            ColorMode::Random => "random",
        }
    }

    pub fn parse(text: &str) -> Option<ColorMode> {
        ColorMode::ALL
            .into_iter()
            .find(|mode| mode.as_str().eq_ignore_ascii_case(text.trim()))
    }

    /// Human-readable name for user interfaces.
    pub fn label(self) -> &'static str {
        match self {
            ColorMode::None => "No colours",
            ColorMode::PerLed => "Per-LED colours",
            ColorMode::ModeSpecific => "Effect colours",
            ColorMode::Random => "Random colours",
        }
    }

    /// OpenRGB's `MODE_COLORS_*` number.
    pub const fn openrgb_value(self) -> u32 {
        self as u32
    }

    /// The flag a mode needs to offer this colour mode.
    fn flag(self) -> ModeFlags {
        match self {
            ColorMode::None => ModeFlags::NONE,
            ColorMode::PerLed => ModeFlags::PER_LED_COLOR,
            ColorMode::ModeSpecific => ModeFlags::MODE_SPECIFIC_COLOR,
            ColorMode::Random => ModeFlags::RANDOM_COLOR,
        }
    }
}

impl fmt::Display for ColorMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Which way a moving effect runs (OpenRGB `MODE_DIRECTION_*`, same
/// order and values).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Direction {
    #[default]
    Left,
    Right,
    Up,
    Down,
    Horizontal,
    Vertical,
    UpLeft,
    UpRight,
    DownLeft,
    DownRight,
}

impl Direction {
    pub const ALL: [Direction; 10] = [
        Direction::Left,
        Direction::Right,
        Direction::Up,
        Direction::Down,
        Direction::Horizontal,
        Direction::Vertical,
        Direction::UpLeft,
        Direction::UpRight,
        Direction::DownLeft,
        Direction::DownRight,
    ];

    /// Stable identifier used in configuration files.
    pub fn as_str(self) -> &'static str {
        match self {
            Direction::Left => "left",
            Direction::Right => "right",
            Direction::Up => "up",
            Direction::Down => "down",
            Direction::Horizontal => "horizontal",
            Direction::Vertical => "vertical",
            Direction::UpLeft => "up-left",
            Direction::UpRight => "up-right",
            Direction::DownLeft => "down-left",
            Direction::DownRight => "down-right",
        }
    }

    pub fn parse(text: &str) -> Option<Direction> {
        Direction::ALL
            .into_iter()
            .find(|direction| direction.as_str().eq_ignore_ascii_case(text.trim()))
    }

    /// Human-readable name for user interfaces.
    pub fn label(self) -> &'static str {
        match self {
            Direction::Left => "Left",
            Direction::Right => "Right",
            Direction::Up => "Up",
            Direction::Down => "Down",
            Direction::Horizontal => "Horizontal",
            Direction::Vertical => "Vertical",
            Direction::UpLeft => "Up left",
            Direction::UpRight => "Up right",
            Direction::DownLeft => "Down left",
            Direction::DownRight => "Down right",
        }
    }

    /// OpenRGB's `MODE_DIRECTION_*` number.
    pub const fn openrgb_value(self) -> u32 {
        self as u32
    }

    pub fn from_openrgb_value(value: u32) -> Option<Direction> {
        Direction::ALL.get(usize::try_from(value).ok()?).copied()
    }

    /// The flag a mode needs to offer this direction.
    fn flag(self) -> ModeFlags {
        match self {
            Direction::Left | Direction::Right => ModeFlags::DIRECTION_LR,
            Direction::Up | Direction::Down => ModeFlags::DIRECTION_UD,
            Direction::Horizontal | Direction::Vertical => ModeFlags::DIRECTION_HV,
            Direction::UpLeft | Direction::UpRight | Direction::DownLeft | Direction::DownRight => {
                ModeFlags::DIRECTION_DIAG
            }
        }
    }
}

impl fmt::Display for Direction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// The parameters of a running mode (the settings half of OpenRGB's
/// `mode`). What drivers receive has been checked by
/// [`ModeInfo::settings`]: speed and brightness inside the mode's ranges, a
/// direction and colour mode the mode offers, and between `colors_min` and
/// `colors_max` colours when the mode has its own colours.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ModeSettings {
    pub speed: u32,
    pub brightness: u32,
    pub direction: Direction,
    pub color_mode: ColorMode,
    /// The mode's own colours ([`ColorMode::ModeSpecific`]).
    pub colors: Vec<Rgb>,
}

/// One lighting mode of a device or zone (the description half of
/// OpenRGB's `mode`, plus its initial settings).
///
/// Build it like the OpenRGB constructor does:
///
/// ```
/// use bootrgb_core::mode::{Direction, ModeFlags, ModeInfo};
/// use bootrgb_core::Rgb;
///
/// let breathing = ModeInfo::new("Breathing", 0x02)
///     .with_speed(0x04, 0x00, 0x02)
///     .with_per_led_colors()
///     .with_random_colors();
/// let wave = ModeInfo::new("Rainbow Wave", 0x05)
///     .with_speed(0x04, 0x00, 0x02)
///     .with_directions(ModeFlags::DIRECTION_LR, Direction::Right);
/// let flashing = ModeInfo::new("Flashing", 0x03)
///     .with_mode_colors(1, 2, &[Rgb::new(255, 0, 0)])
///     .with_flags(ModeFlags::AUTOMATIC_SAVE);
/// assert!(breathing.has_speed() && !wave.has_brightness());
/// assert_eq!(flashing.defaults.colors.len(), 1);
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModeInfo {
    /// OpenRGB's mode name, verbatim ("Static", "Breathing", "Spectrum
    /// Cycle", "Direct", "Off"). The configuration key; unique among the
    /// modes of a device (or of a zone).
    pub name: String,
    /// The protocol's mode number (OpenRGB `value`), for the driver.
    pub value: u32,
    pub flags: ModeFlags,
    /// OpenRGB's `speed_min` (slowest) and `speed_max` (fastest). Many
    /// protocols count delays, so `speed_min > speed_max` is common.
    pub speed_min: u32,
    pub speed_max: u32,
    /// OpenRGB's `brightness_min` (dimmest) and `brightness_max`.
    pub brightness_min: u32,
    pub brightness_max: u32,
    /// Fewest and most colours for [`ColorMode::ModeSpecific`].
    pub colors_min: usize,
    pub colors_max: usize,
    /// The settings the mode starts with (OpenRGB's initial `speed`,
    /// `brightness`, `direction`, `color_mode` and `colors`).
    pub defaults: ModeSettings,
}

impl ModeInfo {
    /// A mode without parameters or colours, like "Off" or "Spectrum
    /// Cycle"; the `with_*` methods add what OpenRGB's mode has.
    pub fn new(name: impl Into<String>, value: u32) -> ModeInfo {
        ModeInfo {
            name: name.into(),
            value,
            flags: ModeFlags::NONE,
            speed_min: 0,
            speed_max: 0,
            brightness_min: 0,
            brightness_max: 0,
            colors_min: 0,
            colors_max: 0,
            defaults: ModeSettings::default(),
        }
    }

    /// Adds `flags` (for example [`ModeFlags::AUTOMATIC_SAVE`] or
    /// [`ModeFlags::REQUIRES_ENTIRE_DEVICE`]).
    pub fn with_flags(mut self, flags: ModeFlags) -> ModeInfo {
        self.flags |= flags;
        self
    }

    /// A speed parameter: OpenRGB's `speed_min`, `speed_max` and initial
    /// `speed`.
    pub fn with_speed(mut self, min: u32, max: u32, default: u32) -> ModeInfo {
        self.flags |= ModeFlags::SPEED;
        self.speed_min = min;
        self.speed_max = max;
        self.defaults.speed = default;
        self
    }

    /// A brightness parameter: OpenRGB's `brightness_min`,
    /// `brightness_max` and initial `brightness`.
    pub fn with_brightness(mut self, min: u32, max: u32, default: u32) -> ModeInfo {
        self.flags |= ModeFlags::BRIGHTNESS;
        self.brightness_min = min;
        self.brightness_max = max;
        self.defaults.brightness = default;
        self
    }

    /// Directions: one or more of the `DIRECTION_*` flags and the initial
    /// direction.
    pub fn with_directions(mut self, flags: ModeFlags, default: Direction) -> ModeInfo {
        self.flags |= flags;
        self.defaults.direction = default;
        self
    }

    /// Per-LED colours (`MODE_FLAG_HAS_PER_LED_COLOR`). The first colour
    /// option added becomes the initial colour mode;
    /// [`ModeInfo::with_color_mode`] overrides that.
    pub fn with_per_led_colors(self) -> ModeInfo {
        self.with_color_option(ColorMode::PerLed)
    }

    /// Colours of the mode's own (`MODE_FLAG_HAS_MODE_SPECIFIC_COLOR`):
    /// OpenRGB's `colors_min`, `colors_max` and initial `colors`.
    pub fn with_mode_colors(mut self, min: usize, max: usize, defaults: &[Rgb]) -> ModeInfo {
        self.colors_min = min;
        self.colors_max = max;
        self.defaults.colors = defaults.to_vec();
        self.with_color_option(ColorMode::ModeSpecific)
    }

    /// Random colours (`MODE_FLAG_HAS_RANDOM_COLOR`).
    pub fn with_random_colors(self) -> ModeInfo {
        self.with_color_option(ColorMode::Random)
    }

    /// Sets the initial colour mode (OpenRGB's initial `color_mode`).
    pub fn with_color_mode(mut self, color_mode: ColorMode) -> ModeInfo {
        self.defaults.color_mode = color_mode;
        self
    }

    fn with_color_option(mut self, color_mode: ColorMode) -> ModeInfo {
        self.flags |= color_mode.flag();
        if self.defaults.color_mode == ColorMode::None {
            self.defaults.color_mode = color_mode;
        }
        self
    }

    pub fn has(&self, flags: ModeFlags) -> bool {
        self.flags.contains(flags)
    }

    pub fn has_speed(&self) -> bool {
        self.has(ModeFlags::SPEED)
    }

    pub fn has_brightness(&self) -> bool {
        self.has(ModeFlags::BRIGHTNESS)
    }

    /// Whether the mode has colours of its own to choose.
    pub fn has_mode_colors(&self) -> bool {
        self.has(ModeFlags::MODE_SPECIFIC_COLOR)
    }

    /// Whether the firmware stores the mode in flash on every change.
    pub fn saves_automatically(&self) -> bool {
        self.has(ModeFlags::AUTOMATIC_SAVE)
    }

    /// Whether the mode always covers the whole device.
    pub fn requires_entire_device(&self) -> bool {
        self.has(ModeFlags::REQUIRES_ENTIRE_DEVICE)
    }

    /// The colour modes the mode offers; only [`ColorMode::None`] when it
    /// offers none.
    pub fn color_modes(&self) -> Vec<ColorMode> {
        let offered: Vec<ColorMode> = ColorMode::ALL
            .into_iter()
            .filter(|mode| *mode != ColorMode::None && self.flags.contains(mode.flag()))
            .collect();

        if offered.is_empty() {
            vec![ColorMode::None]
        } else {
            offered
        }
    }

    /// The directions the mode offers, in OpenRGB order.
    pub fn directions(&self) -> Vec<Direction> {
        Direction::ALL
            .into_iter()
            .filter(|direction| self.flags.contains(direction.flag()))
            .collect()
    }

    /// Checked settings for this mode: `choice`'s values where it sets
    /// them, clamped into the mode's ranges; the mode's initial settings
    /// for everything else and for what the mode does not offer. The
    /// choice's name is not looked at.
    pub fn settings(&self, choice: &ModeChoice) -> ModeSettings {
        let defaults = &self.defaults;

        let speed = match choice.speed {
            Some(speed) if self.has_speed() => clamp_between(speed, self.speed_min, self.speed_max),
            _ => defaults.speed,
        };
        let brightness = match choice.brightness {
            Some(brightness) if self.has_brightness() => {
                clamp_between(brightness, self.brightness_min, self.brightness_max)
            }
            _ => defaults.brightness,
        };
        let direction = choice
            .direction
            .filter(|direction| self.flags.contains(direction.flag()))
            .unwrap_or(defaults.direction);
        let color_mode = choice
            .color_mode
            .filter(|mode| self.color_modes().contains(mode))
            .unwrap_or(defaults.color_mode);

        let colors = if self.has_mode_colors() {
            let mut colors = choice
                .colors
                .clone()
                .unwrap_or_else(|| defaults.colors.clone());
            if self.colors_max > 0 {
                colors.truncate(self.colors_max);
            }
            while colors.len() < self.colors_min {
                let fill = defaults
                    .colors
                    .get(colors.len())
                    .or(colors.last())
                    .copied()
                    .unwrap_or(Rgb::WHITE);
                colors.push(fill);
            }
            colors
        } else {
            defaults.colors.clone()
        };

        ModeSettings {
            speed,
            brightness,
            direction,
            color_mode,
            colors,
        }
    }

    /// `choice` with its mode colours written out when it sets none and the
    /// mode has colours of its own. Many OpenRGB modes start with black
    /// mode colours (`colors.resize(n)`), so a choice without colours would
    /// turn the LEDs dark; the colours come from `configured` instead: the
    /// entry's per-LED colours (for a zone mode, that zone's part of them)
    /// in order, each once, at most `colors_max` of them (one when the mode
    /// gives no upper limit) and repeated up to `colors_min`. Without
    /// configured colours the mode's initial colours are used, or white
    /// when they are all black. Other choices are returned unchanged.
    ///
    /// ```
    /// use bootrgb_core::mode::{ModeChoice, ModeInfo};
    /// use bootrgb_core::Rgb;
    ///
    /// let red = Rgb::new(255, 0, 0);
    /// let flashing = ModeInfo::new("Flashing", 3).with_mode_colors(1, 2, &[Rgb::BLACK]);
    /// let seeded = flashing.seed_choice(&ModeChoice::new("Flashing"), &[red, red, red]);
    /// assert_eq!(seeded.colors, Some(vec![red]));
    /// let white = flashing.seed_choice(&ModeChoice::new("Flashing"), &[]);
    /// assert_eq!(white.colors, Some(vec![Rgb::WHITE]));
    /// ```
    pub fn seed_choice(&self, choice: &ModeChoice, configured: &[Rgb]) -> ModeChoice {
        let mut seeded = choice.clone();

        if self.has_mode_colors() && choice.colors.is_none() {
            seeded.colors = Some(self.seed_colors(configured));
        }

        seeded
    }

    fn seed_colors(&self, configured: &[Rgb]) -> Vec<Rgb> {
        let most = if self.colors_max > 0 {
            self.colors_max
        } else {
            self.colors_min.max(1)
        };
        let mut colors: Vec<Rgb> = Vec::new();

        for &color in configured {
            if colors.len() >= most {
                break;
            }
            if !colors.contains(&color) {
                colors.push(color);
            }
        }

        if colors.is_empty() {
            let defaults = &self.defaults.colors;
            colors = if defaults.iter().any(|&color| color != Rgb::BLACK) {
                defaults.clone()
            } else {
                vec![Rgb::WHITE; defaults.len()]
            };
        }

        while colors.len() < self.colors_min {
            colors.push(colors.last().copied().unwrap_or(Rgb::WHITE));
        }

        colors
    }
}

impl ModeInfo {
    /// Why `choice` does not fit this mode, for front ends that reject what
    /// [`ModeInfo::settings`] would quietly clamp or ignore: a parameter
    /// the mode does not have, speed or brightness outside its range, a
    /// direction or colour mode it does not offer, and a number of mode
    /// colours outside `colors_min..=colors_max`. One message per problem;
    /// empty when the choice fits. The choice's name is not looked at.
    ///
    /// ```
    /// use bootrgb_core::mode::{ModeChoice, ModeInfo};
    ///
    /// let breathing = ModeInfo::new("Breathing", 2).with_speed(4, 0, 2);
    /// let fast = ModeChoice { speed: Some(0), ..ModeChoice::new("Breathing") };
    /// assert!(breathing.check_choice(&fast).is_empty());
    /// let bright = ModeChoice { brightness: Some(50), ..ModeChoice::new("Breathing") };
    /// assert_eq!(breathing.check_choice(&bright).len(), 1);
    /// ```
    pub fn check_choice(&self, choice: &ModeChoice) -> Vec<String> {
        let name = &self.name;
        let mut problems = Vec::new();

        match choice.speed {
            Some(_) if !self.has_speed() => problems.push(format!("`{name}` has no speed")),
            Some(speed) if clamp_between(speed, self.speed_min, self.speed_max) != speed => {
                problems.push(format!(
                    "speed {speed} is outside {} (slow) to {} (fast)",
                    self.speed_min, self.speed_max
                ))
            }
            _ => {}
        }

        match choice.brightness {
            Some(_) if !self.has_brightness() => {
                problems.push(format!("`{name}` has no brightness"))
            }
            Some(brightness)
                if clamp_between(brightness, self.brightness_min, self.brightness_max)
                    != brightness =>
            {
                problems.push(format!(
                    "brightness {brightness} is outside {} to {}",
                    self.brightness_min, self.brightness_max
                ))
            }
            _ => {}
        }

        if let Some(direction) = choice.direction {
            let offered = self.directions();
            if offered.is_empty() {
                problems.push(format!("`{name}` has no direction"));
            } else if !offered.contains(&direction) {
                let names: Vec<&str> = offered.iter().map(|known| known.as_str()).collect();
                problems.push(format!(
                    "`{name}` cannot run `{direction}` (directions: {})",
                    names.join(", ")
                ));
            }
        }

        if let Some(color_mode) = choice.color_mode {
            let offered = self.color_modes();
            if !offered.contains(&color_mode) {
                let names: Vec<&str> = offered.iter().map(|known| known.as_str()).collect();
                problems.push(format!(
                    "`{name}` has no `{color_mode}` colours (colour modes: {})",
                    names.join(", ")
                ));
            }
        }

        if let Some(colors) = &choice.colors {
            let count = colors.len();
            if !self.has_mode_colors() {
                problems.push(format!("`{name}` has no colours of its own"));
            } else if count < self.colors_min || (self.colors_max > 0 && count > self.colors_max) {
                let range = if self.colors_max > 0 {
                    format!("{} to {}", self.colors_min, self.colors_max)
                } else {
                    format!("at least {}", self.colors_min)
                };
                problems.push(format!("`{name}` takes {range} colours, not {count}"));
            }
        }

        problems
    }
}

/// `value` limited to the range between `a` and `b`, in either order.
fn clamp_between(value: u32, a: u32, b: u32) -> u32 {
    value.clamp(a.min(b), a.max(b))
}

/// A mode as the configuration names it: the mode's name and the
/// parameters the user set; unset ones take the mode's initial settings
/// (see [`ModeInfo::settings`]).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ModeChoice {
    /// [`ModeInfo::name`].
    pub name: String,
    pub speed: Option<u32>,
    pub brightness: Option<u32>,
    pub direction: Option<Direction>,
    pub color_mode: Option<ColorMode>,
    pub colors: Option<Vec<Rgb>>,
}

impl ModeChoice {
    /// Mode `name` with its initial settings.
    pub fn new(name: impl Into<String>) -> ModeChoice {
        ModeChoice {
            name: name.into(),
            ..ModeChoice::default()
        }
    }

    /// The choice that reproduces `settings` for `mode`, with every
    /// parameter the mode offers written out.
    pub fn from_settings(mode: &ModeInfo, settings: &ModeSettings) -> ModeChoice {
        ModeChoice {
            name: mode.name.clone(),
            speed: mode.has_speed().then_some(settings.speed),
            brightness: mode.has_brightness().then_some(settings.brightness),
            direction: (!mode.directions().is_empty()).then_some(settings.direction),
            color_mode: Some(settings.color_mode),
            colors: mode.has_mode_colors().then(|| settings.colors.clone()),
        }
    }
}

/// Index of the mode called `name` in `modes`: an exact match first, then
/// one that differs only in ASCII case.
pub fn find_mode(modes: &[ModeInfo], name: &str) -> Option<usize> {
    modes.iter().position(|mode| mode.name == name).or_else(|| {
        modes
            .iter()
            .position(|mode| mode.name.eq_ignore_ascii_case(name.trim()))
    })
}

/// Problems in a mode list, for driver unit tests: empty or duplicate
/// names (ignoring ASCII case), initial speed or brightness outside the
/// range, an initial colour mode the mode does not offer, and initial mode
/// colours outside `colors_min..=colors_max`. One message per problem;
/// empty when the list is consistent.
///
/// ```
/// use bootrgb_core::mode::{check_modes, ModeInfo};
///
/// let modes = [ModeInfo::new("Off", 0), ModeInfo::new("Static", 1).with_per_led_colors()];
/// assert!(check_modes(&modes).is_empty());
/// ```
pub fn check_modes(modes: &[ModeInfo]) -> Vec<String> {
    let mut problems = Vec::new();

    for (index, mode) in modes.iter().enumerate() {
        let name = &mode.name;
        let defaults = &mode.defaults;

        if name.trim().is_empty() || name.trim() != name {
            problems.push(format!("mode {index}: name `{name}` is empty or padded"));
        }
        if modes[..index]
            .iter()
            .any(|earlier| earlier.name.eq_ignore_ascii_case(name))
        {
            problems.push(format!("`{name}`: the name is used twice"));
        }
        if mode.has_speed()
            && clamp_between(defaults.speed, mode.speed_min, mode.speed_max) != defaults.speed
        {
            problems.push(format!(
                "`{name}`: initial speed {} is outside {}..{}",
                defaults.speed, mode.speed_min, mode.speed_max
            ));
        }
        if mode.has_brightness()
            && clamp_between(
                defaults.brightness,
                mode.brightness_min,
                mode.brightness_max,
            ) != defaults.brightness
        {
            problems.push(format!(
                "`{name}`: initial brightness {} is outside {}..{}",
                defaults.brightness, mode.brightness_min, mode.brightness_max
            ));
        }
        if !mode.color_modes().contains(&defaults.color_mode) {
            problems.push(format!(
                "`{name}`: initial colour mode `{}` is not offered",
                defaults.color_mode
            ));
        }
        if mode.has_mode_colors() {
            let count = defaults.colors.len();
            if mode.colors_max > 0 && mode.colors_min > mode.colors_max {
                problems.push(format!(
                    "`{name}`: colors_min {} is above colors_max {}",
                    mode.colors_min, mode.colors_max
                ));
            } else if count < mode.colors_min || (mode.colors_max > 0 && count > mode.colors_max) {
                problems.push(format!(
                    "`{name}`: {count} initial colours, expected {}..{}",
                    mode.colors_min, mode.colors_max
                ));
            }
        }
    }

    problems
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_list_checks() {
        let good = [
            ModeInfo::new("Off", 0),
            ModeInfo::new("Static", 1).with_per_led_colors(),
            ModeInfo::new("Flashing", 2).with_mode_colors(1, 2, &[Rgb::WHITE]),
        ];
        assert_eq!(check_modes(&good), Vec::<String>::new());

        let bad = [
            ModeInfo::new("Static", 1),
            ModeInfo::new("static", 2),
            ModeInfo::new(" Wave", 3).with_speed(0, 4, 9),
            ModeInfo::new("Dim", 4).with_brightness(0, 100, 101),
            ModeInfo::new("Colour", 5)
                .with_per_led_colors()
                .with_color_mode(ColorMode::Random),
            ModeInfo::new("Few", 6).with_mode_colors(2, 4, &[Rgb::WHITE]),
        ];
        let problems = check_modes(&bad);
        assert_eq!(problems.len(), 6, "{problems:#?}");
        assert!(problems[0].contains("used twice"));
    }

    fn breathing() -> ModeInfo {
        ModeInfo::new("Breathing", 2)
            .with_speed(4, 0, 2)
            .with_brightness(0, 100, 100)
            .with_per_led_colors()
            .with_random_colors()
    }

    #[test]
    fn flags_match_openrgb_bits() {
        assert_eq!(ModeFlags::SPEED.bits(), 1);
        assert_eq!(ModeFlags::BRIGHTNESS.bits(), 1 << 4);
        assert_eq!(ModeFlags::RANDOM_COLOR.bits(), 1 << 7);
        assert_eq!(ModeFlags::AUTOMATIC_SAVE.bits(), 1 << 9);
        assert_eq!(ModeFlags::DIRECTION_DIAG.bits(), 1 << 11);
        let both = ModeFlags::SPEED | ModeFlags::BRIGHTNESS;
        assert!(both.contains(ModeFlags::SPEED) && !both.contains(ModeFlags::RANDOM_COLOR));
        assert!(both.intersects(ModeFlags::SPEED.union(ModeFlags::RANDOM_COLOR)));
        assert_eq!(Direction::DownRight.openrgb_value(), 9);
        assert_eq!(
            Direction::from_openrgb_value(4),
            Some(Direction::Horizontal)
        );
        assert_eq!(Direction::from_openrgb_value(10), None);
        assert_eq!(ColorMode::Random.openrgb_value(), 3);
    }

    #[test]
    fn names_round_trip() {
        for mode in ColorMode::ALL {
            assert_eq!(ColorMode::parse(mode.as_str()), Some(mode));
        }
        for direction in Direction::ALL {
            assert_eq!(Direction::parse(direction.as_str()), Some(direction));
        }
        assert_eq!(Direction::parse(" Up-Left "), Some(Direction::UpLeft));
        assert_eq!(ColorMode::parse("rainbow"), None);
    }

    #[test]
    fn builder_sets_flags_and_defaults() {
        let mode = breathing();
        assert!(mode.has_speed() && mode.has_brightness() && !mode.has_mode_colors());
        assert_eq!(mode.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(mode.color_modes(), [ColorMode::PerLed, ColorMode::Random]);
        assert!(mode.directions().is_empty());

        let off = ModeInfo::new("Off", 0);
        assert_eq!(off.color_modes(), [ColorMode::None]);
        assert_eq!(off.defaults.color_mode, ColorMode::None);

        let random_first = ModeInfo::new("Flash", 3)
            .with_random_colors()
            .with_mode_colors(1, 2, &[Rgb::WHITE])
            .with_color_mode(ColorMode::ModeSpecific);
        assert_eq!(random_first.defaults.color_mode, ColorMode::ModeSpecific);

        let wave = ModeInfo::new("Wave", 5).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
            Direction::Right,
        );
        assert_eq!(
            wave.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
    }

    #[test]
    fn settings_clamp_and_fall_back() {
        let mode = breathing();

        let defaults = mode.settings(&ModeChoice::new("Breathing"));
        assert_eq!(defaults, mode.defaults);

        // Reversed speed range (slowest 4, fastest 0) and brightness limits.
        let choice = ModeChoice {
            speed: Some(9),
            brightness: Some(250),
            direction: Some(Direction::Up),
            color_mode: Some(ColorMode::ModeSpecific),
            colors: Some(vec![Rgb::BLACK]),
            ..ModeChoice::new("Breathing")
        };
        let settings = mode.settings(&choice);
        assert_eq!(settings.speed, 4);
        assert_eq!(settings.brightness, 100);
        assert_eq!(settings.direction, Direction::Left);
        assert_eq!(settings.color_mode, ColorMode::PerLed);
        assert!(settings.colors.is_empty());

        let random = mode.settings(&ModeChoice {
            color_mode: Some(ColorMode::Random),
            speed: Some(1),
            ..ModeChoice::new("Breathing")
        });
        assert_eq!((random.color_mode, random.speed), (ColorMode::Random, 1));

        // A mode without speed keeps its initial value.
        let off = ModeInfo::new("Off", 0);
        let settings = off.settings(&ModeChoice {
            speed: Some(3),
            ..ModeChoice::new("Off")
        });
        assert_eq!(settings.speed, 0);
    }

    #[test]
    fn mode_colors_are_padded_and_cut() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);
        let mode = ModeInfo::new("Flashing", 3).with_mode_colors(2, 3, &[red, blue]);

        let none = mode.settings(&ModeChoice {
            colors: Some(Vec::new()),
            ..ModeChoice::new("Flashing")
        });
        assert_eq!(none.colors, [red, blue]);

        let one = mode.settings(&ModeChoice {
            colors: Some(vec![Rgb::WHITE]),
            ..ModeChoice::new("Flashing")
        });
        assert_eq!(one.colors, [Rgb::WHITE, blue]);

        let many = mode.settings(&ModeChoice {
            colors: Some(vec![Rgb::BLACK; 5]),
            ..ModeChoice::new("Flashing")
        });
        assert_eq!(many.colors, [Rgb::BLACK; 3]);

        // colors_max 0 means "no upper limit was given".
        let open = ModeInfo::new("Custom", 4).with_mode_colors(0, 0, &[]);
        let kept = open.settings(&ModeChoice {
            colors: Some(vec![red; 4]),
            ..ModeChoice::new("Custom")
        });
        assert_eq!(kept.colors.len(), 4);
    }

    #[test]
    fn mode_colours_are_seeded_from_the_configured_colours() {
        let red = Rgb::new(255, 0, 0);
        let green = Rgb::new(0, 255, 0);
        let blue = Rgb::new(0, 0, 255);
        let choice = ModeChoice::new("Static");

        // Fusion 2 USB "Static": one mode colour, black by default.
        let one = ModeInfo::new("Static", 1).with_mode_colors(1, 1, &[Rgb::BLACK]);
        assert_eq!(
            one.seed_choice(&choice, &[green, red, red]).colors,
            Some(vec![green])
        );
        assert_eq!(one.seed_choice(&choice, &[]).colors, Some(vec![Rgb::WHITE]));

        // Each colour once, in order, up to colors_max; padded to colors_min.
        let few = ModeInfo::new("Flash", 2).with_mode_colors(2, 3, &[Rgb::BLACK, Rgb::BLACK]);
        assert_eq!(
            few.seed_choice(&choice, &[red, red, green, red, blue, green])
                .colors,
            Some(vec![red, green, blue])
        );
        assert_eq!(
            few.seed_choice(&choice, &[blue, blue]).colors,
            Some(vec![blue, blue])
        );
        assert_eq!(
            few.seed_choice(&choice, &[]).colors,
            Some(vec![Rgb::WHITE; 2])
        );

        // Initial colours that are not all black are kept.
        let coloured = ModeInfo::new("Wave", 3).with_mode_colors(1, 2, &[blue, Rgb::BLACK]);
        assert_eq!(
            coloured.seed_choice(&choice, &[]).colors,
            Some(vec![blue, Rgb::BLACK])
        );

        // No upper limit from the driver: one colour.
        let open = ModeInfo::new("Custom", 4).with_mode_colors(0, 0, &[]);
        assert_eq!(
            open.seed_choice(&choice, &[red, green]).colors,
            Some(vec![red])
        );
        assert_eq!(open.seed_choice(&choice, &[]).colors, Some(Vec::new()));

        // Colours the choice sets, and modes without colours of their own,
        // stay as they are.
        let set = ModeChoice {
            colors: Some(vec![blue]),
            ..ModeChoice::new("Static")
        };
        assert_eq!(one.seed_choice(&set, &[red]), set);
        let per_led = ModeInfo::new("Static", 1).with_per_led_colors();
        assert_eq!(per_led.seed_choice(&choice, &[red]), choice);
    }

    #[test]
    fn choices_are_checked_strictly() {
        let mode = breathing();
        assert!(mode
            .check_choice(&ModeChoice {
                speed: Some(4),
                brightness: Some(0),
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::new("Breathing")
            })
            .is_empty());

        let wrong = ModeChoice {
            speed: Some(5),
            brightness: Some(101),
            direction: Some(Direction::Up),
            color_mode: Some(ColorMode::ModeSpecific),
            colors: Some(vec![Rgb::WHITE]),
            ..ModeChoice::new("Breathing")
        };
        assert_eq!(mode.check_choice(&wrong).len(), 5);

        let off = ModeInfo::new("Off", 0);
        let problems = off.check_choice(&ModeChoice {
            speed: Some(0),
            brightness: Some(0),
            color_mode: Some(ColorMode::None),
            ..ModeChoice::new("Off")
        });
        assert_eq!(problems.len(), 2, "{problems:?}");

        let flashing = ModeInfo::new("Flashing", 3)
            .with_mode_colors(1, 2, &[Rgb::WHITE])
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
        let colors = |count| ModeChoice {
            colors: Some(vec![Rgb::BLACK; count]),
            ..ModeChoice::new("Flashing")
        };
        assert!(flashing.check_choice(&colors(2)).is_empty());
        assert_eq!(flashing.check_choice(&colors(0)).len(), 1);
        assert_eq!(flashing.check_choice(&colors(3)).len(), 1);
        let up = ModeChoice {
            direction: Some(Direction::Up),
            ..ModeChoice::new("Flashing")
        };
        assert!(flashing.check_choice(&up)[0].contains("left, right"));
    }

    #[test]
    fn choices_round_trip_and_lookup() {
        let modes = vec![ModeInfo::new("Off", 0), breathing()];
        assert_eq!(find_mode(&modes, "Breathing"), Some(1));
        assert_eq!(find_mode(&modes, "breathing "), Some(1));
        assert_eq!(find_mode(&modes, "Rainbow"), None);

        let mode = &modes[1];
        let settings = ModeSettings {
            speed: 1,
            brightness: 40,
            color_mode: ColorMode::Random,
            ..mode.defaults.clone()
        };
        let choice = ModeChoice::from_settings(mode, &settings);
        assert_eq!(choice.direction, None);
        assert_eq!(choice.colors, None);
        assert_eq!(mode.settings(&choice), settings);
    }
}
