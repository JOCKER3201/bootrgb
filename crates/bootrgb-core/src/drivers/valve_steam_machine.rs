// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Valve Steam Machine front LED bar, through the kernel's `leds-valve`
//! driver (sysfs, `/sys/class/leds/valve-leds[N]`).
//!
//! Ported from OpenRGB 1.1 `Controllers/ValveSteamMachineController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ValveSteamMachineControllerDetect_Linux`, `ValveSteamMachineController_Linux`
//! and `RGBController_ValveSteamMachine_Windows_Linux`.
//!
//! The Windows variant (`ValveSteamMachineController_Windows`, the PawnIO
//! `LedsValve` module plus a DMI check) is skipped: it cannot work on Linux.
//!
//! Matching, as OpenRGB's `REGISTER_DETECTOR`: every entry of
//! `/sys/class/leds` whose name contains `valve-leds` is one LED. They are
//! ordered by the number in brackets, highest first (the bar runs from LED
//! 16 on the left to LED 0 on the right), and form one fixed zone "Steam
//! Machine LEDs". The device id is `sysfs:valve-leds`.
//!
//! Detection only lists the directory and reads the first LED's
//! `effect_index` (the list of hardware effects); it writes nothing.
//!
//! Writing colours (`set_colors`): OpenRGB's "Direct" mode, which is the
//! driver's `manual` effect.
//! 1. `enabled` is set to 1 when it reads 0 (OpenRGB's non-"Disabled"
//!    modes do the same);
//! 2. when the LEDs have an `effect_index` containing `manual`, that effect
//!    is selected through the first LED's `effect` file, unless it is
//!    already active;
//! 3. each LED's `multi_intensity` gets `<red> <green> <blue>` (decimal).
//!
//! Brightness, delay, the breath/patrol settings and the `*_startup`
//! attributes (the colour the bar shows at power-on) are left alone, with
//! one exception: when `set_mode` of the same instance wrote another
//! `brightness_scale` than the one read at detection, the next `set_colors`
//! writes the detected value back (when it could be read), so the colours
//! are not left dimmed by an effect.
//!
//! Lighting modes. `modes()` is OpenRGB's list: "Disabled" first (the
//! `enabled` flag set to 0), then one mode per entry of `effect_index`, in
//! that order, with the name capitalised (`manual` is "Direct"). `off` has
//! no parameters, `rainbow` and `demo` have random colours, every other
//! effect per-LED colours; all have brightness (`brightness_scale`, 0 to
//! 255) and `breath`, `patrol`, `rainbow` and `demo` a speed (`delay`, 20
//! slowest to 0 fastest). The initial speed and brightness are the values
//! `delay` and `brightness_scale` held at detection (hexadecimal, like
//! OpenRGB reads them; a read, not a write), limited to the mode's range.
//! `set_mode` is `DeviceUpdateMode`: "Disabled" writes `enabled` = 0; any
//! other mode writes `enabled` = 1 when it reads 0 (an unreadable file is
//! left alone, as in `set_colors`), the effect, `brightness_scale` and `delay` (a mode without brightness or
//! speed writes the value read at detection, as OpenRGB does), and then,
//! for the colour mode `PerLed`, `multi_intensity` of every LED. Files that
//! do not exist are skipped. "Direct" takes this path as well (it is the
//! `manual` effect) so that its brightness applies. Nothing in the
//! `*_startup` attributes is written.
//!
//! The sysfs files are root-owned. OpenRGB ships the udev rule
//! `SUBSYSTEM=="leds", KERNEL=="valve-leds[0-9]*", TAG+="uaccess"` for
//! desktop users; the boot service runs as root and needs nothing.

use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "valve_steam_machine";
const DEVICE_ID: &str = "sysfs:valve-leds";
const DEVICE_NAME: &str = "Valve Steam Machine";
const LEDS_CLASS_DIR: &str = "/sys/class/leds";
const NAME_MARKER: &str = "valve-leds";
const ZONE_NAME: &str = "Steam Machine LEDs";
const MANUAL_EFFECT: &str = "manual";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ValveSteamMachine)]
}

/// OpenRGB `GetLEDNumber`: the digits between the last `[` and `]`, or 0.
fn led_number(name: &str) -> i64 {
    let (Some(start), Some(end)) = (name.rfind('['), name.rfind(']')) else {
        return 0;
    };

    if end <= start {
        return 0;
    }

    let digits = &name[start + 1..end];

    if digits.is_empty() || !digits.bytes().all(|byte| byte.is_ascii_digit()) {
        return 0;
    }

    digits.parse().unwrap_or(0)
}

/// OpenRGB `DetectValveLEDs`: names containing `valve-leds`, highest
/// bracket number first (ties by name, so the order is deterministic).
fn ordered_led_names(mut names: Vec<String>) -> Vec<String> {
    names.retain(|name| name.contains(NAME_MARKER));
    names.sort_by(|a, b| led_number(b).cmp(&led_number(a)).then_with(|| a.cmp(b)));
    names
}

/// The LED directories under `class_dir`, in bar order.
fn find_leds(class_dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = fs::read_dir(class_dir) else {
        return Vec::new();
    };
    let names = entries
        .filter_map(Result::ok)
        .filter_map(|entry| entry.file_name().into_string().ok())
        .collect();

    ordered_led_names(names)
        .into_iter()
        .map(|name| class_dir.join(name))
        .collect()
}

/// The whitespace-separated names of `effect_index`, without duplicates.
fn parse_effects(text: &str) -> Vec<String> {
    let mut effects: Vec<String> = Vec::new();

    for token in text.split_whitespace() {
        if !effects.iter().any(|effect| effect == token) {
            effects.push(token.to_string());
        }
    }

    effects
}

/// The attribute files of the LEDs; a trait so tests can fake sysfs.
trait Attributes: Send {
    /// The file's text, `None` when it cannot be read.
    fn read(&mut self, path: &Path) -> Option<String>;
    fn write(&mut self, path: &Path, value: &str) -> io::Result<()>;
}

struct Sysfs;

impl Attributes for Sysfs {
    fn read(&mut self, path: &Path) -> Option<String> {
        fs::read_to_string(path).ok()
    }

    fn write(&mut self, path: &Path, value: &str) -> io::Result<()> {
        // An existing attribute: no create, no truncation games
        let mut file = OpenOptions::new().write(true).open(path)?;
        file.write_all(value.as_bytes())
    }
}

/// `<r> <g> <b>` in decimal, the `multi_intensity` format.
fn multi_intensity(color: Rgb) -> String {
    format!("{} {} {}", color.r, color.g, color.b)
}

struct SteamMachine<A: Attributes> {
    info: DeviceInfo,
    files: A,
    leds: Vec<PathBuf>,
    /// The `effect_index` lists the `manual` effect.
    has_manual: bool,
    /// The effects of `effect_index`, mode `index + 1`.
    effects: Vec<String>,
    /// `delay` and `brightness_scale` as read at construction.
    delay: u32,
    brightness: u32,
    /// `brightness_scale` could be read at construction, so `brightness` is
    /// what the bar had.
    brightness_read: bool,
    /// `set_mode` wrote a `brightness_scale` other than `brightness`.
    brightness_changed: bool,
}

/// A hexadecimal sysfs number (OpenRGB reads them with `std::hex`).
fn parse_hex(text: &str) -> Option<u32> {
    u32::from_str_radix(text.trim().trim_start_matches("0x"), 16).ok()
}

/// OpenRGB's mode name for an `effect_index` entry: `manual` is "Direct",
/// anything else gets an upper-case first letter.
fn effect_mode_name(effect: &str) -> String {
    if effect == MANUAL_EFFECT {
        return "Direct".to_string();
    }

    let mut chars = effect.chars();

    match chars.next() {
        Some(first) => first.to_ascii_uppercase().to_string() + chars.as_str(),
        None => String::new(),
    }
}

/// The mode OpenRGB builds for `effect` (value = its index).
fn effect_mode(index: usize, effect: &str, delay: u32, brightness: u32) -> ModeInfo {
    let mode = ModeInfo::new(effect_mode_name(effect), index as u32);

    if effect == "off" {
        return mode;
    }

    let mut mode = mode.with_brightness(0, 0xFF, brightness.min(0xFF));

    if effect == "rainbow" || effect == "demo" {
        mode = mode.with_random_colors();
    } else {
        mode = mode.with_per_led_colors();
    }

    if matches!(effect, "breath" | "patrol" | "rainbow" | "demo") {
        mode = mode.with_speed(20, 0, delay.min(20));
    }

    mode
}

impl<A: Attributes> SteamMachine<A> {
    fn new(files: A, leds: Vec<PathBuf>, effects: &[String]) -> SteamMachine<A> {
        let location = leds
            .first()
            .map(|path| format!("{}/", path.display()))
            .unwrap_or_default();

        let mut machine = SteamMachine {
            info: DeviceInfo {
                id: DEVICE_ID.to_string(),
                name: DEVICE_NAME.to_string(),
                vendor: "Valve".to_string(),
                kind: DeviceKind::LedStrip,
                location,
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed(ZONE_NAME, leds.len())],
            },
            files,
            leds,
            has_manual: effects.iter().any(|effect| effect == MANUAL_EFFECT),
            effects: effects.to_vec(),
            delay: 0,
            brightness: 0,
            brightness_read: false,
            brightness_changed: false,
        };

        // What OpenRGB's `GetDelay` and `GetBrightness` read
        if let Some(first) = machine.leds.first().cloned() {
            let delay = machine.files.read(&first.join("delay"));
            let brightness = machine.files.read(&first.join("brightness_scale"));
            machine.delay = delay.as_deref().and_then(parse_hex).unwrap_or(0);
            machine.brightness = brightness.as_deref().and_then(parse_hex).unwrap_or(0);
            machine.brightness_read = brightness.as_deref().and_then(parse_hex).is_some();
        }

        machine
    }

    fn write(&mut self, path: PathBuf, value: &str) -> Result<(), Error> {
        self.files
            .write(&path, value)
            .map_err(|err| Error::io(path.display().to_string(), err))
    }

    /// Like [`write`](Self::write), but an attribute the kernel driver does
    /// not have is skipped (OpenRGB writes to a stream that is not open).
    fn write_if_present(&mut self, path: PathBuf, value: &str) -> Result<(), Error> {
        match self.files.write(&path, value) {
            Err(err) if err.kind() == io::ErrorKind::NotFound => Ok(()),
            result => result.map_err(|err| Error::io(path.display().to_string(), err)),
        }
    }
}

impl<A: Attributes> Device for SteamMachine<A> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.leds.len() {
            return Err(Error::config(format!(
                "{DEVICE_NAME} takes {} colours, got {}",
                self.leds.len(),
                colors.len()
            )));
        }

        let Some(first) = self.leds.first().cloned() else {
            return Ok(());
        };

        // The LEDs may have been turned off ("Disabled" in OpenRGB)
        let enabled = self
            .files
            .read(&first.join("enabled"))
            .and_then(|text| u32::from_str_radix(text.trim(), 16).ok());

        if enabled == Some(0) {
            self.write(first.join("enabled"), "1")?;
        }

        if self.has_manual {
            let active = self.files.read(&first.join("effect"));
            let active = active.as_deref().and_then(|text| text.lines().next());

            if active.map(str::trim) != Some(MANUAL_EFFECT) {
                self.write(first.join("effect"), MANUAL_EFFECT)?;
            }
        }

        // A mode of this instance may have dimmed the bar; the colours show
        // at the brightness the bar had at detection
        if self.brightness_changed && self.brightness_read {
            self.write_if_present(first.join("brightness_scale"), &self.brightness.to_string())?;
            self.brightness_changed = false;
        }

        for (led, &color) in self.leds.clone().into_iter().zip(colors) {
            self.write(led.join("multi_intensity"), &multi_intensity(color))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let mut modes = vec![ModeInfo::new("Disabled", 0)];
        modes.extend(
            self.effects
                .iter()
                .enumerate()
                .map(|(index, effect)| effect_mode(index, effect, self.delay, self.brightness)),
        );
        modes
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("{DEVICE_NAME} has no mode {index}")))?;
        let Some(first) = self.leds.first().cloned() else {
            return Ok(());
        };

        if index == 0 {
            return self.write_if_present(first.join("enabled"), "0");
        }

        if settings.color_mode == ColorMode::PerLed && colors.len() != self.leds.len() {
            return Err(Error::config(format!(
                "{DEVICE_NAME} takes {} colours, got {}",
                self.leds.len(),
                colors.len()
            )));
        }

        // `GetEnabled`: an unreadable file counts as disabled, but the
        // write is only possible where the attribute exists
        let enabled = self
            .files
            .read(&first.join("enabled"))
            .and_then(|text| parse_hex(&text));

        if enabled == Some(0) {
            self.write(first.join("enabled"), "1")?;
        }

        // The brightness and speed of a mode without them are what
        // detection read, like the initial values of OpenRGB's modes
        let brightness = if mode.has_brightness() {
            settings.brightness
        } else {
            self.brightness
        };
        let delay = if mode.has_speed() {
            settings.speed
        } else {
            self.delay
        };

        let effect = self.effects[index - 1].clone();
        self.write(first.join("effect"), &effect)?;
        self.write_if_present(first.join("brightness_scale"), &brightness.to_string())?;
        self.brightness_changed = brightness != self.brightness;
        self.write_if_present(first.join("delay"), &delay.to_string())?;

        if settings.color_mode == ColorMode::PerLed {
            for (led, &color) in self.leds.clone().into_iter().zip(colors) {
                self.write(led.join("multi_intensity"), &multi_intensity(color))?;
            }
        }

        Ok(())
    }
}

struct ValveSteamMachine;

impl Driver for ValveSteamMachine {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let leds = find_leds(Path::new(LEDS_CLASS_DIR));

        if leds.is_empty() || !ctx.claim(DEVICE_ID) {
            return Vec::new();
        }

        let mut files = Sysfs;
        let effects = files
            .read(&leds[0].join("effect_index"))
            .map(|text| parse_effects(&text))
            .unwrap_or_default();

        ctx.log(format!(
            "{} LEDs, effects: {}",
            leds.len(),
            if effects.is_empty() {
                "none".to_string()
            } else {
                effects.join(", ")
            }
        ));

        vec![Box::new(SteamMachine::new(files, leds, &effects))]
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import(controller)
    }
}

/// Maps the OpenRGB "Valve Steam Machine" controller. Its "Disabled" mode
/// switches the LEDs off, which here is black.
fn import(controller: &OpenRgbController) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != "Valve" {
        return None;
    }

    let mut colors = controller.effective_colors();

    if controller.active_mode_name() == Some("Disabled") {
        colors = vec![Rgb::BLACK; colors.len()];
    }

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(DEVICE_ID, DEVICE_NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeChoice, ModeFlags};
    use crate::openrgb::OpenRgbMode;
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    /// Fake sysfs: attribute values plus the order of the writes.
    #[derive(Clone, Default)]
    struct FakeFiles {
        values: Arc<Mutex<HashMap<PathBuf, String>>>,
        writes: Arc<Mutex<Vec<(PathBuf, String)>>>,
    }

    impl FakeFiles {
        fn set(&self, path: &str, value: &str) {
            self.values
                .lock()
                .unwrap()
                .insert(PathBuf::from(path), value.to_string());
        }

        fn writes(&self) -> Vec<(String, String)> {
            self.writes
                .lock()
                .unwrap()
                .iter()
                .map(|(path, value)| (path.display().to_string(), value.clone()))
                .collect()
        }
    }

    impl Attributes for FakeFiles {
        fn read(&mut self, path: &Path) -> Option<String> {
            self.values.lock().unwrap().get(path).cloned()
        }

        fn write(&mut self, path: &Path, value: &str) -> io::Result<()> {
            self.writes
                .lock()
                .unwrap()
                .push((path.to_path_buf(), value.to_string()));
            self.values
                .lock()
                .unwrap()
                .insert(path.to_path_buf(), value.to_string());
            Ok(())
        }
    }

    fn leds(count: usize) -> Vec<PathBuf> {
        (0..count)
            .rev()
            .map(|index| PathBuf::from(format!("/sys/class/leds/valve-leds[{index}]")))
            .collect()
    }

    #[test]
    fn led_numbers() {
        assert_eq!(led_number("valve-leds[2]"), 2);
        assert_eq!(led_number("valve-leds[10]"), 10);
        assert_eq!(led_number("valve-leds"), 0);
        assert_eq!(led_number("valve-leds[]"), 0);
        assert_eq!(led_number("valve-leds[x1]"), 0);
        assert_eq!(led_number("valve-leds]1["), 0);
    }

    #[test]
    fn leds_run_from_highest_to_lowest_and_unrelated_ones_are_ignored() {
        let names = [
            "valve-leds[2]",
            "input4::capslock",
            "valve-leds[10]",
            "valve-leds[0]",
            "enp6s0-0::lan",
        ]
        .map(String::from)
        .to_vec();

        assert_eq!(
            ordered_led_names(names),
            ["valve-leds[10]", "valve-leds[2]", "valve-leds[0]"]
        );
    }

    #[test]
    fn parses_effect_index() {
        assert_eq!(
            parse_effects("off manual breath\npatrol manual rainbow demo\n"),
            ["off", "manual", "breath", "patrol", "rainbow", "demo"]
        );
        assert!(parse_effects("\n").is_empty());
    }

    #[test]
    fn selects_manual_enables_and_writes_every_led() {
        let files = FakeFiles::default();
        let bar = leds(3);
        files.set("/sys/class/leds/valve-leds[2]/enabled", "0\n");
        files.set("/sys/class/leds/valve-leds[2]/effect", "breath\n");
        let effects = parse_effects("off manual breath");
        let mut device = SteamMachine::new(files.clone(), bar, &effects);

        assert_eq!(
            device.info().zones,
            [ZoneInfo::fixed("Steam Machine LEDs", 3)]
        );
        assert_eq!(device.info().location, "/sys/class/leds/valve-leds[2]/");

        device
            .set_colors(&[Rgb::new(255, 0, 0), Rgb::new(0, 128, 0), Rgb::new(1, 2, 3)])
            .unwrap();

        let base = "/sys/class/leds/valve-leds";
        assert_eq!(
            files.writes(),
            [
                (format!("{base}[2]/enabled"), "1".to_string()),
                (format!("{base}[2]/effect"), "manual".to_string()),
                (format!("{base}[2]/multi_intensity"), "255 0 0".to_string()),
                (format!("{base}[1]/multi_intensity"), "0 128 0".to_string()),
                (format!("{base}[0]/multi_intensity"), "1 2 3".to_string()),
            ]
        );
    }

    #[test]
    fn leaves_an_active_manual_effect_and_missing_files_alone() {
        let files = FakeFiles::default();
        files.set("/sys/class/leds/valve-leds[0]/enabled", "1\n");
        files.set("/sys/class/leds/valve-leds[0]/effect", "manual\n");
        let mut device = SteamMachine::new(files.clone(), leds(1), &["manual".to_string()]);
        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(files.writes().len(), 1);

        // No effect_index: only the colours are written
        let files = FakeFiles::default();
        let mut device = SteamMachine::new(files.clone(), leds(1), &[]);
        device.set_colors(&[Rgb::BLACK]).unwrap();
        assert_eq!(
            files.writes(),
            [(
                "/sys/class/leds/valve-leds[0]/multi_intensity".to_string(),
                "0 0 0".to_string()
            )]
        );

        assert!(device.set_colors(&[]).is_err());
    }

    fn effects_of(text: &str) -> Vec<String> {
        parse_effects(text)
    }

    #[test]
    fn mode_names_and_flags_follow_openrgb() {
        let files = FakeFiles::default();
        files.set("/sys/class/leds/valve-leds[0]/delay", "a\n");
        files.set("/sys/class/leds/valve-leds[0]/brightness_scale", "80\n");
        let device = SteamMachine::new(
            files,
            leds(1),
            &effects_of("off manual breath patrol rainbow demo"),
        );
        let modes = device.modes();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            ["Disabled", "Off", "Direct", "Breath", "Patrol", "Rainbow", "Demo"]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 0, 1, 2, 3, 4, 5]
        );

        // Disabled and Off: no parameters
        for mode in &modes[..2] {
            assert_eq!(mode.flags, ModeFlags::NONE);
            assert_eq!(mode.defaults.color_mode, ColorMode::None);
        }

        // Direct: brightness and per-LED colours, no speed
        let direct = &modes[2];
        assert!(direct.has_brightness() && !direct.has_speed());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(direct.defaults.brightness, 0x80);
        assert_eq!((direct.brightness_min, direct.brightness_max), (0, 255));

        // Breath: speed 20 (slowest) to 0 (fastest), initial = delay
        let breath = &modes[3];
        assert!(breath.has_speed() && breath.has_brightness());
        assert_eq!((breath.speed_min, breath.speed_max), (20, 0));
        assert_eq!(breath.defaults.speed, 10);
        assert_eq!(breath.color_modes(), [ColorMode::PerLed]);

        // Rainbow and Demo: random colours
        for mode in &modes[5..] {
            assert!(mode.has_speed() && mode.has_brightness());
            assert_eq!(mode.color_modes(), [ColorMode::Random]);
            assert_eq!(mode.defaults.color_mode, ColorMode::Random);
        }

        // Unreadable files and an empty effect list
        let bare = SteamMachine::new(FakeFiles::default(), leds(1), &[]);
        assert_eq!(bare.modes().len(), 1);
        assert_eq!(bare.modes()[0].name, "Disabled");
        assert!(check_modes(&bare.modes()).is_empty());
    }

    #[test]
    fn effect_mode_writes_enabled_effect_brightness_delay_and_colours() {
        let files = FakeFiles::default();
        let base = "/sys/class/leds/valve-leds";
        files.set(&format!("{base}[1]/enabled"), "0\n");
        files.set(&format!("{base}[1]/delay"), "5\n");
        files.set(&format!("{base}[1]/brightness_scale"), "ff\n");
        let mut device =
            SteamMachine::new(files.clone(), leds(2), &effects_of("off manual breath"));
        let modes = device.modes();
        let breath = modes[3].clone();
        assert_eq!(breath.name, "Breath");
        let mut settings = breath.settings(&ModeChoice::new("Breath"));
        settings.speed = 12;
        settings.brightness = 100;

        device
            .set_mode(3, &settings, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)])
            .unwrap();

        assert_eq!(
            files.writes(),
            [
                (format!("{base}[1]/enabled"), "1".to_string()),
                (format!("{base}[1]/effect"), "breath".to_string()),
                (format!("{base}[1]/brightness_scale"), "100".to_string()),
                (format!("{base}[1]/delay"), "12".to_string()),
                (format!("{base}[1]/multi_intensity"), "1 2 3".to_string()),
                (format!("{base}[0]/multi_intensity"), "4 5 6".to_string()),
            ]
        );
    }

    #[test]
    fn modes_without_speed_or_colours_write_the_detected_values() {
        let files = FakeFiles::default();
        let base = "/sys/class/leds/valve-leds[0]";
        files.set(&format!("{base}/enabled"), "1\n");
        files.set(&format!("{base}/delay"), "14\n");
        files.set(&format!("{base}/brightness_scale"), "40\n");
        let mut device =
            SteamMachine::new(files.clone(), leds(1), &effects_of("off manual rainbow"));
        let modes = device.modes();

        // Off: no brightness, no speed, no colours; Direct: brightness
        let off = modes[1].settings(&ModeChoice::new("Off"));
        device.set_mode(1, &off, &[Rgb::WHITE]).unwrap();
        assert_eq!(
            files.writes(),
            [
                (format!("{base}/effect"), "off".to_string()),
                (format!("{base}/brightness_scale"), "64".to_string()),
                (format!("{base}/delay"), "20".to_string()),
            ]
        );

        // Rainbow: random colours, nothing per LED
        let writes = files.writes().len();
        let mut rainbow = modes[3].settings(&ModeChoice::new("Rainbow"));
        rainbow.speed = 3;
        device.set_mode(3, &rainbow, &[Rgb::WHITE]).unwrap();
        let all = files.writes();
        assert_eq!(
            all[writes..],
            [
                (format!("{base}/effect"), "rainbow".to_string()),
                (format!("{base}/brightness_scale"), "64".to_string()),
                (format!("{base}/delay"), "3".to_string()),
            ]
        );

        // Direct writes the colours too
        let writes = files.writes().len();
        let mut direct = modes[2].settings(&ModeChoice::new("Direct"));
        direct.brightness = 255;
        device.set_mode(2, &direct, &[Rgb::new(9, 8, 7)]).unwrap();
        let all = files.writes();
        assert_eq!(
            all[writes..],
            [
                (format!("{base}/effect"), "manual".to_string()),
                (format!("{base}/brightness_scale"), "255".to_string()),
                (format!("{base}/delay"), "20".to_string()),
                (format!("{base}/multi_intensity"), "9 8 7".to_string()),
            ]
        );
    }

    #[test]
    fn set_colors_after_mode_selects_manual_at_the_detected_brightness() {
        let base = "/sys/class/leds/valve-leds";
        let build = || {
            let files = FakeFiles::default();
            files.set(&format!("{base}[1]/enabled"), "1\n");
            files.set(&format!("{base}[1]/effect"), "manual\n");
            files.set(&format!("{base}[1]/delay"), "5\n");
            files.set(&format!("{base}[1]/brightness_scale"), "ff\n");
            let device = SteamMachine::new(
                files.clone(),
                leds(2),
                &effects_of("off manual breath rainbow"),
            );
            (device, files)
        };
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let value = |files: &FakeFiles, name: &str| {
            files
                .values
                .lock()
                .unwrap()
                .get(&PathBuf::from(format!("{base}[1]/{name}")))
                .cloned()
                .unwrap()
        };

        // A fresh instance on a bar that is disabled and runs an effect
        let (mut fresh, fresh_files) = build();
        fresh_files.set(&format!("{base}[1]/enabled"), "0\n");
        fresh_files.set(&format!("{base}[1]/effect"), "breath\n");
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_files.writes();
        assert_eq!(expected.len(), 2 + 2);

        let (mut device, files) = build();
        let modes = device.modes();

        for (index, mode) in modes.iter().enumerate() {
            let mut settings = mode.settings(&ModeChoice::new(&mode.name));
            settings.brightness = 16;
            device.set_mode(index, &settings, &colors).unwrap();
            let before = files.writes().len();

            device.set_colors(&colors).unwrap();
            let sent = files.writes()[before..].to_vec();

            // Enabled, the manual effect and the colours, as on a fresh
            // instance; a dimmed bar also gets its detected brightness back
            assert_eq!(value(&files, "enabled").trim(), "1", "{}", mode.name);
            assert_eq!(value(&files, "effect").trim(), "manual", "{}", mode.name);
            assert_eq!(sent[sent.len() - 2..], expected[expected.len() - 2..]);
            let dimmed = mode.has_brightness();
            let restored = sent.iter().any(|(path, value)| {
                path.ends_with("/valve-leds[1]/brightness_scale") && value == "255"
            });
            assert_eq!(restored, dimmed, "{}", mode.name);
            assert_ne!(value(&files, "brightness_scale"), "16", "{}", mode.name);
        }
    }

    #[test]
    fn disabled_mode_only_clears_enabled() {
        let files = FakeFiles::default();
        let mut device = SteamMachine::new(files.clone(), leds(3), &effects_of("manual"));
        let settings = ModeSettings::default();
        device.set_mode(0, &settings, &[Rgb::WHITE; 3]).unwrap();
        assert_eq!(
            files.writes(),
            [(
                "/sys/class/leds/valve-leds[2]/enabled".to_string(),
                "0".to_string()
            )]
        );

        assert!(device.set_mode(2, &settings, &[Rgb::WHITE; 3]).is_err());
        assert!(device
            .set_mode(
                1,
                &ModeSettings {
                    color_mode: ColorMode::PerLed,
                    ..ModeSettings::default()
                },
                &[Rgb::WHITE]
            )
            .is_err());
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let controller = OpenRgbController {
            name: "Valve Steam Machine".into(),
            vendor: "Valve".into(),
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Disabled".into(),
                    colors: Vec::new(),
                },
                OpenRgbMode {
                    name: "Direct".into(),
                    colors: Vec::new(),
                },
            ],
            colors: vec![Rgb::new(1, 2, 3); 17],
            ..OpenRgbController::default()
        };

        let config = import(&controller).unwrap();
        assert_eq!(config.id, "sysfs:valve-leds");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3); 17]);

        let disabled = OpenRgbController {
            active_mode: Some(0),
            ..controller.clone()
        };
        assert_eq!(import(&disabled).unwrap().colors, vec![Rgb::BLACK; 17]);

        let other = OpenRgbController {
            name: "Something else".into(),
            ..controller
        };
        assert!(import(&other).is_none());
    }
}
