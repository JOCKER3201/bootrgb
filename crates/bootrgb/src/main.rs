// SPDX-License-Identifier: GPL-2.0-or-later
//
//! bootrgb: sets the colours of RGB devices early during boot.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

use bootrgb_core::config::{self, Config, DeviceConfig};
use bootrgb_core::mode::{find_mode, ColorMode, Direction, ModeChoice, ModeInfo, ModeSettings};
use bootrgb_core::{
    detect_configured, detect_configured_each, drivers, openrgb, profiles, Device, DeviceInfo, Rgb,
};

const DEFAULT_WAIT_SECS: u64 = 10;
const DEFAULT_SYNC_UID: u32 = 1000;

const USAGE: &str = "\
Usage: bootrgb [options] <command>

Sets the colours of RGB memory, motherboards, graphics cards and
peripherals, early during boot.

Commands:
  apply                   Detect the devices and set the configured colours
  list                    Detect the devices and show what was found
  import-openrgb PROFILE  Build a configuration from an OpenRGB profile
  set-option ID KEY VALUE Change a device option right away, for example
                          `lighting_source card` (list shows the options);
                          the boot configuration stays as it is
  modes ID                Show a device's lighting modes and their
                          parameters
  set-mode ID NAME [mode options]
                          Run lighting mode NAME on a device right away
                          (modes shows the names); the boot configuration
                          stays as it is
  set-mode ID --clear [--zone N]
                          Show the device's configured colours (or, with
                          --zone, the device mode on that zone) again
  detect-leds ID          Ask a device how many LEDs hang on its headers
                          (ARGB Gen2 devices only), then show its
                          configured colours again; the configuration
                          stays as it is
  profile list            List BootRGB's own profiles
  profile save NAME       Save the current configuration as profile NAME
  profile load NAME       Make profile NAME the current configuration and
                          show it now
  profile delete NAME     Delete profile NAME
  sync                    Copy the user's configuration to the boot
                          configuration (run as root, see below)

Options:
  -c, --config FILE       apply: configuration file
                          (default: /etc/bootrgb/config.json)
  -o, --output FILE       import-openrgb, sync: write FILE (atomically);
                          import-openrgb prints to standard output without it
  -w, --wait SECONDS      apply: wait up to SECONDS for the configured
                          devices' buses to appear (default: 10)
  -n, --dry-run           Write nothing that changes device state: no
                          address remapping, no options, no modes and no
                          colours
  -f, --force             apply, list, modes, set-option, set-mode: run
                          even while OpenRGB is running
                          (both talk to the same devices without a common
                          lock, so their register writes can mix); without
                          it a dry run then skips the I2C/SMBus and Super
                          I/O devices and a real run is refused.
                          set-mode: also write a mode the firmware saves to
                          its flash on every change; apply: also send the
                          configured modes the firmware keeps itself (left
                          alone by default, so a boot does not rewrite them)
  -v, --verbose           Print detection messages; list: mode details
  -h, --help              Show this help
  -V, --version           Show the version

Mode options (set-mode only; unset parameters take the mode's defaults):
  --zone N                Set a zone mode of zone N (its number from 0, or
                          its name) instead of the device mode
  --speed N               Speed within the mode's range (see modes)
  --brightness N          Brightness within the mode's range
  --direction D           left, right, up, down, horizontal, vertical,
                          up-left, up-right, down-left or down-right
  --color-mode M          none, per-led, mode-specific or random
  --colors RRGGBB[,...]   The mode's own colours (mode-specific; default:
                          the device's configured colours, each once)
  --clear                 Drop the mode instead of setting one

Profiles live in ~/.config/bootrgb/profiles/<name>.json and belong to
BootRGB alone; the current configuration is ~/.config/bootrgb/config.json.

sync reads /etc/default/bootrgb (BOOTRGB_USER, default: the user with UID
1000). It copies that user's ~/.config/bootrgb/config.json to
/etc/bootrgb/config.json; when the user has none, the boot configuration
stays as it is. OpenRGB profiles are only read by import-openrgb and the
window's Import, never on their own.
";

macro_rules! note {
    ($($arg:tt)*) => {
        eprintln!("bootrgb: {}", format!($($arg)*))
    };
}

enum Command {
    Apply,
    List,
    Import(PathBuf),
    SetOption {
        id: String,
        key: String,
        value: String,
    },
    DetectLeds(String),
    Modes(String),
    SetMode {
        id: String,
        /// `None` with `--clear`.
        name: Option<String>,
        args: ModeArgs,
    },
    Profile(ProfileCommand),
    Sync,
}

enum ProfileCommand {
    List,
    Save(String),
    Load(String),
    Delete(String),
}

/// The options of `set-mode`.
#[derive(Debug, Default, PartialEq)]
struct ModeArgs {
    /// Zone number or name.
    zone: Option<String>,
    speed: Option<u32>,
    brightness: Option<u32>,
    direction: Option<Direction>,
    color_mode: Option<ColorMode>,
    colors: Option<Vec<Rgb>>,
    clear: bool,
}

impl ModeArgs {
    /// Whether any mode parameter (not `--zone` or `--clear`) is set.
    fn has_parameters(&self) -> bool {
        self.speed.is_some()
            || self.brightness.is_some()
            || self.direction.is_some()
            || self.color_mode.is_some()
            || self.colors.is_some()
    }
}

fn parse_colors(text: &str) -> Result<Vec<Rgb>, String> {
    text.split(',')
        .map(|part| {
            Rgb::parse(part.trim()).ok_or_else(|| format!("`{part}` is not an RRGGBB colour"))
        })
        .collect()
}

struct Options {
    command: Command,
    config: Option<PathBuf>,
    output: Option<PathBuf>,
    wait: Duration,
    dry_run: bool,
    force: bool,
    verbose: bool,
}

enum Parsed {
    Run(Options),
    Exit,
}

fn parse_args(args: Vec<String>) -> Result<Parsed, String> {
    let mut command: Option<Command> = None;
    let mut config = None;
    let mut output = None;
    let mut wait = Duration::from_secs(DEFAULT_WAIT_SECS);
    let mut dry_run = false;
    let mut force = false;
    let mut verbose = false;
    let mut mode_args = ModeArgs::default();
    let mut mode_args_given = false;
    let mut iter = args.into_iter().peekable();

    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print!("{USAGE}");
                return Ok(Parsed::Exit);
            }
            "-V" | "--version" => {
                println!("bootrgb {}", env!("CARGO_PKG_VERSION"));
                return Ok(Parsed::Exit);
            }
            "-n" | "--dry-run" => dry_run = true,
            "-f" | "--force" => force = true,
            "-v" | "--verbose" => verbose = true,
            "-c" | "--config" => {
                config = Some(PathBuf::from(iter.next().ok_or("--config needs a file")?))
            }
            "-o" | "--output" => {
                output = Some(PathBuf::from(iter.next().ok_or("--output needs a file")?))
            }
            "-w" | "--wait" => {
                let seconds = iter.next().ok_or("--wait needs a number of seconds")?;
                let seconds: u64 = seconds
                    .parse()
                    .map_err(|_| format!("`{seconds}` is not a number of seconds"))?;
                wait = Duration::from_secs(seconds);
            }
            "--zone" | "--speed" | "--brightness" | "--direction" | "--color-mode" | "--colors" => {
                let flag = arg.as_str();
                let value = iter.next().ok_or(format!("{flag} needs a value"))?;
                let number = || {
                    value
                        .parse::<u32>()
                        .map_err(|_| format!("{flag}: `{value}` is not a whole number"))
                };
                match flag {
                    "--zone" => mode_args.zone = Some(value.clone()),
                    "--speed" => mode_args.speed = Some(number()?),
                    "--brightness" => mode_args.brightness = Some(number()?),
                    "--direction" => {
                        mode_args.direction = Some(Direction::parse(&value).ok_or_else(|| {
                            let names: Vec<&str> =
                                Direction::ALL.iter().map(|known| known.as_str()).collect();
                            format!("unknown direction `{value}` (use {})", names.join(", "))
                        })?)
                    }
                    "--color-mode" => {
                        mode_args.color_mode = Some(ColorMode::parse(&value).ok_or_else(|| {
                            let names: Vec<&str> =
                                ColorMode::ALL.iter().map(|known| known.as_str()).collect();
                            format!("unknown colour mode `{value}` (use {})", names.join(", "))
                        })?)
                    }
                    _ => mode_args.colors = Some(parse_colors(&value)?),
                }
                mode_args_given = true;
            }
            "--clear" => {
                mode_args.clear = true;
                mode_args_given = true;
            }
            "apply" if command.is_none() => command = Some(Command::Apply),
            "list" if command.is_none() => command = Some(Command::List),
            "sync" if command.is_none() => command = Some(Command::Sync),
            "import-openrgb" if command.is_none() => {
                let file = iter
                    .next()
                    .ok_or("import-openrgb needs an OpenRGB profile file")?;
                command = Some(Command::Import(PathBuf::from(file)));
            }
            "profile" if command.is_none() => {
                let action = iter
                    .next()
                    .ok_or("profile needs list, save, load or delete")?;
                let mut name = || {
                    iter.next()
                        .ok_or(format!("profile {action} needs a profile name"))
                };
                command = Some(Command::Profile(match action.as_str() {
                    "list" => ProfileCommand::List,
                    "save" => ProfileCommand::Save(name()?),
                    "load" => ProfileCommand::Load(name()?),
                    "delete" => ProfileCommand::Delete(name()?),
                    other => return Err(format!("unknown profile command `{other}`")),
                }));
            }
            "detect-leds" if command.is_none() => {
                let id = iter.next().ok_or("detect-leds needs a device id")?;
                command = Some(Command::DetectLeds(id));
            }
            "modes" if command.is_none() => {
                let id = iter.next().ok_or("modes needs a device id")?;
                command = Some(Command::Modes(id));
            }
            "set-mode" if command.is_none() => {
                let id = iter
                    .next()
                    .ok_or("set-mode needs a device id and a mode name (or --clear)")?;
                let name = iter.next_if(|next| !next.starts_with('-'));
                command = Some(Command::SetMode {
                    id,
                    name,
                    args: ModeArgs::default(),
                });
            }
            "set-option" if command.is_none() => {
                let mut next = || {
                    iter.next()
                        .ok_or("set-option needs a device id, an option and a value")
                };
                command = Some(Command::SetOption {
                    id: next()?,
                    key: next()?,
                    value: next()?,
                });
            }
            other => return Err(format!("unexpected argument `{other}`")),
        }
    }

    let mut command = command.ok_or("no command given")?;

    match &mut command {
        Command::SetMode { name, args, .. } => {
            match (name.is_some(), mode_args.clear) {
                (false, false) => return Err("set-mode needs a mode name or --clear".into()),
                (true, true) => {
                    return Err("set-mode takes a mode name or --clear, not both".into())
                }
                (false, true) if mode_args.has_parameters() => {
                    return Err("--clear takes no mode parameters besides --zone".into())
                }
                _ => {}
            }
            *args = mode_args;
        }
        _ if mode_args_given => {
            return Err(
                "--zone, --speed, --brightness, --direction, --color-mode, --colors \
                 and --clear only go with set-mode"
                    .into(),
            )
        }
        _ => {}
    }

    Ok(Parsed::Run(Options {
        command,
        config,
        output,
        wait,
        dry_run,
        force,
        verbose,
    }))
}

/// True when a process named `openrgb` (the kernel's 15-byte `comm`) runs.
fn openrgb_running() -> bool {
    let Ok(entries) = fs::read_dir("/proc") else {
        return false;
    };

    entries
        .flatten()
        .filter(|entry| {
            entry
                .file_name()
                .to_str()
                .is_some_and(|name| name.bytes().all(|byte| byte.is_ascii_digit()))
        })
        .filter_map(|entry| fs::read_to_string(entry.path().join("comm")).ok())
        .any(|comm| comm.trim().to_ascii_lowercase().starts_with("openrgb"))
}

/// Why the shared buses are left out of a dry run while OpenRGB runs.
const OPENRGB_RUNNING: &str = "OpenRGB is running";

/// Guards against OpenRGB, which takes no lock on the buses, so a register
/// pointer set by one program can receive the data of the other; even the
/// identification reads of a dry run set register pointers. While OpenRGB
/// runs, a real run is refused and a dry run leaves out the I2C/SMBus and
/// Super I/O buses (`Ok(Some(reason))`); `--force` overrides both.
fn check_openrgb(options: &Options) -> Result<Option<&'static str>, String> {
    if options.force || !openrgb_running() {
        return Ok(None);
    }

    if options.dry_run {
        note!(
            "OpenRGB is running: I2C/SMBus and Super I/O devices are not probed \
             (quit OpenRGB or pass --force to include them)"
        );
        return Ok(Some(OPENRGB_RUNNING));
    }

    Err(
        "OpenRGB is running and uses the same devices; quit it first, \
         use --dry-run, or pass --force"
            .to_string(),
    )
}

fn print_messages(messages: &[String], verbose: bool) {
    if verbose {
        for message in messages {
            note!("{message}");
        }
    }
}

fn apply(options: &Options) -> Result<(), String> {
    let path = options
        .config
        .clone()
        .unwrap_or_else(config::system_config_path);

    // The boot service is enabled when the package is installed, before
    // anyone has saved colours: no boot configuration is not an error.
    if options.config.is_none() && !path.exists() {
        note!("{} does not exist yet, nothing to do", path.display());
        return Ok(());
    }

    let config = Config::load(&path).map_err(|err| err.to_string())?;

    if !config.devices.iter().any(|device| device.enabled) {
        note!("{} enables no devices, nothing to do", path.display());
        return Ok(());
    }

    for id in config::wait_for_devices(&config, options.wait) {
        note!(
            "{id}: its bus did not appear within {}s",
            options.wait.as_secs()
        );
    }

    let exclude = check_openrgb(options)?;

    if options.dry_run {
        let force = options.force;
        let (devices, messages) = detect_configured(true, &config, exclude);
        print_messages(&messages, options.verbose);

        for entry in config.devices.iter().filter(|entry| entry.enabled) {
            match devices.iter().find(|device| device.info().id == entry.id) {
                Some(device) => {
                    let options = device.options();
                    let mut option_changes = false;

                    for (key, value) in &entry.options {
                        match options.iter().find(|option| option.key == *key) {
                            Some(option) if option.current.as_deref() == Some(value) => {}
                            Some(option) => {
                                option_changes = true;
                                note!(
                                    "dry run: {} would get {key} = {value} (now {})",
                                    entry.id,
                                    option.current.as_deref().unwrap_or("unknown")
                                );
                            }
                            None => note!("dry run: {} has no option `{key}`", entry.id),
                        }
                    }

                    let saved = config::saved_modes(&**device, entry);

                    match device.external_control() {
                        Some(reason) if !option_changes => {
                            note!("dry run: {} gets nothing: {reason}", entry.id)
                        }
                        _ if !saved.is_empty() && !force => note!(
                            "dry run: {} would get nothing: the firmware keeps {} itself \
                             (--force sends it again)",
                            entry.id,
                            saved.join(", ")
                        ),
                        _ => {
                            let colors = entry.colors_for(device.info().led_count());
                            if entry.mode.is_none() && !colors.is_empty() {
                                note!("dry run: {} would get {}", entry.id, hex_list(&colors));
                            }
                            for line in planned_modes(&**device, entry) {
                                note!("dry run: {line}");
                            }
                        }
                    }
                }
                None => note!("dry run: {} not found", entry.id),
            }
        }
        return Ok(());
    }

    // Colours go out as soon as each driver has found its devices, so the
    // DRAM, board and graphics card (detected first) are set even when a
    // later, slow or network driver hangs or the service times out.
    let mut report = config::ApplyReport::default();
    let (devices, messages) = detect_configured_each(false, &config, exclude, |found| {
        let part = config::apply_found(&config, found, options.force);

        for change in &part.options_set {
            note!("{change}");
        }
        for id in &part.applied {
            let prefix = format!("{id}: mode = ");
            if !part.modes_set.iter().any(|line| line.starts_with(&prefix)) {
                note!("{id}: colours set");
            }
        }
        for line in &part.modes_set {
            note!("{line}");
        }
        for (target, reason) in &part.modes_skipped {
            note!("{target}: {reason}");
        }
        for (id, reason) in &part.skipped {
            note!("{id}: nothing sent: {reason}");
        }
        for (id, warning) in &part.warnings {
            note!("{id}: warning: {warning}");
        }
        for (id, err) in &part.failed {
            note!("{id}: {err}");
        }

        report.applied.extend(part.applied);
        report.failed.extend(part.failed);
        report.options_set.extend(part.options_set);
        report.skipped.extend(part.skipped);
        report.modes_set.extend(part.modes_set);
        report.modes_skipped.extend(part.modes_skipped);
        report.warnings.extend(part.warnings);
    });
    print_messages(&messages, options.verbose);

    report.missing = config
        .devices
        .iter()
        .filter(|entry| entry.enabled)
        .filter(|entry| !devices.iter().any(|device| device.info().id == entry.id))
        .map(|entry| entry.id.clone())
        .collect();

    for id in &report.missing {
        note!("{id}: not found");
    }

    if report.is_success() {
        Ok(())
    } else {
        Err(format!(
            "{} device(s) not set",
            report.missing.len() + report.failed.len()
        ))
    }
}

fn list(options: &Options) -> Result<(), String> {
    let exclude = check_openrgb(options)?;
    // Endpoints and driver settings come from the configuration if there is
    // one; every driver runs except the default-disabled ones the
    // configuration does not switch on.
    let path = options
        .config
        .clone()
        .unwrap_or_else(config::system_config_path);
    let mut config = if path.is_file() {
        Config::load(&path).map_err(|err| err.to_string())?
    } else {
        Config::default()
    };
    config.disabled_drivers.clear();
    let (devices, messages) = detect_configured(options.dry_run, &config, exclude);
    print_messages(&messages, options.verbose);

    for device in &devices {
        let info = device.info();
        let zones: Vec<String> = info
            .zones
            .iter()
            .map(|zone| {
                let leds = match zone.led_count {
                    1 => "1 LED".to_string(),
                    n => format!("{n} LEDs"),
                };
                match zone.resizable {
                    Some((min, max)) => format!("{} ({leds}, {min}-{max})", zone.name),
                    None => format!("{} ({leds})", zone.name),
                }
            })
            .collect();

        println!("{}", info.id);
        println!("    name:     {}", info.name);
        println!("    vendor:   {}", info.vendor);
        println!("    kind:     {}", info.kind);
        println!("    driver:   {}", info.driver);
        println!("    location: {}", info.location);
        println!("    zones:    {}", zones.join(", "));

        for option in device.options() {
            let values: Vec<&str> = option
                .choices
                .iter()
                .map(|choice| choice.value.as_str())
                .collect();
            println!(
                "    option:   {} = {} ({})",
                option.key,
                option.current.as_deref().unwrap_or("unknown"),
                values.join(" | ")
            );
        }

        let modes = device.modes();
        if !modes.is_empty() {
            println!("    modes:    {}", mode_names(&modes));
            if options.verbose {
                print_modes(&modes, "              ");
            }
        }
        for (zone, info) in info.zones.iter().enumerate() {
            let modes = device.zone_modes(zone);
            if !modes.is_empty() {
                println!(
                    "    zone {zone} ({}) modes: {}",
                    info.name,
                    mode_names(&modes)
                );
                if options.verbose {
                    print_modes(&modes, "              ");
                }
            }
        }

        if let Some(reason) = device.external_control() {
            println!("    note:     no colours are sent: {reason}");
        }

        if device.can_detect_led_counts() {
            println!("    leds:     ARGB Gen2 LED counts can be read (bootrgb detect-leds ID)");
        }
    }

    if devices.is_empty() {
        note!("no devices found");
    }

    Ok(())
}

/// `set-option`: detects the devices like `list` and changes one option of
/// one device; the configuration files are not touched.
fn set_option(options: &Options, id: &str, key: &str, value: &str) -> Result<(), String> {
    let exclude = check_openrgb(options)?;
    let path = options
        .config
        .clone()
        .unwrap_or_else(config::system_config_path);
    let mut config = if path.is_file() {
        Config::load(&path).map_err(|err| err.to_string())?
    } else {
        Config::default()
    };
    config.disabled_drivers.clear();
    let (mut devices, messages) = detect_configured(options.dry_run, &config, exclude);
    print_messages(&messages, options.verbose);

    let device = devices
        .iter_mut()
        .find(|device| device.info().id == id)
        .ok_or_else(|| format!("{id}: not found (`bootrgb list` shows the device ids)"))?;

    if options.dry_run {
        let option = device
            .options()
            .into_iter()
            .find(|option| option.key == key)
            .ok_or_else(|| format!("{id} has no option `{key}`"))?;

        if option.choice(value).is_none() {
            return Err(format!("`{value}` is not a value of option `{key}`"));
        }

        note!(
            "dry run: {id} would get {key} = {value} (now {})",
            option.current.as_deref().unwrap_or("unknown")
        );
        return Ok(());
    }

    match config::apply_option(&mut **device, key, value) {
        Ok(true) => note!("{id}: {key} = {value}"),
        Ok(false) => note!("{id}: {key} already is {value}, nothing written"),
        Err(err) => return Err(err.to_string()),
    }

    note!(
        "the boot configuration is unchanged; to keep this at boot, choose it in \
         BootRGB's window or put it under \"options\" in the device's entry"
    );
    Ok(())
}

/// The configuration `list`, `modes` and the commands that change one
/// device detect with: the given or boot configuration (for endpoints and
/// driver settings), with every driver enabled.
fn detection_config(options: &Options) -> Result<Config, String> {
    let path = options
        .config
        .clone()
        .unwrap_or_else(config::system_config_path);
    let mut config = if path.is_file() {
        Config::load(&path).map_err(|err| err.to_string())?
    } else {
        Config::default()
    };
    config.disabled_drivers.clear();
    Ok(config)
}

fn mode_names(modes: &[ModeInfo]) -> String {
    modes
        .iter()
        .map(|mode| mode.name.as_str())
        .collect::<Vec<_>>()
        .join(", ")
}

fn hex_list(colors: &[Rgb]) -> String {
    colors
        .iter()
        .map(|color| color.to_hex())
        .collect::<Vec<_>>()
        .join(",")
}

/// The parameters of `mode`, one line each.
fn describe_mode(mode: &ModeInfo) -> Vec<String> {
    let defaults = &mode.defaults;
    let mut lines = Vec::new();

    if mode.has_speed() {
        lines.push(format!(
            "speed:       {} (slow) to {} (fast), default {}",
            mode.speed_min, mode.speed_max, defaults.speed
        ));
    }
    if mode.has_brightness() {
        lines.push(format!(
            "brightness:  {} to {}, default {}",
            mode.brightness_min, mode.brightness_max, defaults.brightness
        ));
    }
    let directions = mode.directions();
    if !directions.is_empty() {
        let names: Vec<&str> = directions.iter().map(|known| known.as_str()).collect();
        lines.push(format!(
            "directions:  {}, default {}",
            names.join(", "),
            defaults.direction
        ));
    }
    let color_modes = mode.color_modes();
    if color_modes != [ColorMode::None] {
        let names: Vec<&str> = color_modes.iter().map(|known| known.as_str()).collect();
        lines.push(format!(
            "colours:     {}, default {}",
            names.join(", "),
            defaults.color_mode
        ));
    }
    if mode.has_mode_colors() {
        let count = if mode.colors_max == 0 {
            format!("at least {}", mode.colors_min)
        } else if mode.colors_min == mode.colors_max {
            mode.colors_min.to_string()
        } else {
            format!("{} to {}", mode.colors_min, mode.colors_max)
        };
        let initial = if defaults.colors.is_empty() {
            "none".to_string()
        } else {
            hex_list(&defaults.colors)
        };
        lines.push(format!("mode colours: {count}, default {initial}"));
    }
    if mode.requires_entire_device() {
        lines.push("covers the whole device: zone modes do not apply while it runs".into());
    }
    if mode.saves_automatically() {
        lines.push(
            "warning: the firmware saves this mode to its flash on every change; \
             set-mode needs --force"
                .into(),
        );
    }

    lines
}

fn print_modes(modes: &[ModeInfo], indent: &str) {
    for mode in modes {
        println!("{indent}{}", mode.name);
        for line in describe_mode(mode) {
            println!("{indent}    {line}");
        }
    }
}

/// `settings` of `mode` in a few words, for dry runs.
fn describe_settings(mode: &ModeInfo, settings: &ModeSettings) -> String {
    let mut parts = Vec::new();

    if mode.has_speed() {
        parts.push(format!("speed {}", settings.speed));
    }
    if mode.has_brightness() {
        parts.push(format!("brightness {}", settings.brightness));
    }
    if !mode.directions().is_empty() {
        parts.push(format!("direction {}", settings.direction));
    }
    match settings.color_mode {
        ColorMode::None => {}
        ColorMode::ModeSpecific => parts.push(format!("colours {}", hex_list(&settings.colors))),
        other => parts.push(format!("{other} colours")),
    }

    if parts.is_empty() {
        mode.name.clone()
    } else {
        format!("{} ({})", mode.name, parts.join(", "))
    }
}

/// The part of the per-LED `colors` that belongs to zone `zone`; empty when
/// there are no colours.
fn zone_colors(info: &DeviceInfo, colors: &[Rgb], zone: usize) -> Vec<Rgb> {
    let start = info.zone_offset(zone);
    let count = info.zones.get(zone).map_or(0, |zone| zone.led_count);
    colors.get(start..start + count).unwrap_or(&[]).to_vec()
}

/// What [`config::apply_modes`] would do with `entry`'s modes, one line per
/// mode, then its warnings ([`config::mode_warnings`]), without writing
/// anything.
fn planned_modes(device: &dyn Device, entry: &DeviceConfig) -> Vec<String> {
    let id = &entry.id;
    let info = device.info();
    let colors = entry.colors_for(info.led_count());
    let mut lines = Vec::new();
    let mut whole_device = None;

    if let Some(choice) = &entry.mode {
        let modes = device.modes();
        match find_mode(&modes, &choice.name) {
            Some(index) => {
                let mode = &modes[index];
                let choice = mode.seed_choice(choice, &colors);
                lines.push(format!(
                    "{id} would run mode {}",
                    describe_settings(mode, &mode.settings(&choice))
                ));
                if mode.requires_entire_device() {
                    whole_device = Some(mode.name.clone());
                }
            }
            None => lines.push(format!(
                "{id} has no mode `{}` and would get its colours instead",
                choice.name
            )),
        }
    }

    for (zone, choice) in entry.zone_modes.iter().enumerate() {
        let Some(choice) = choice else {
            continue;
        };
        let modes = device.zone_modes(zone);
        lines.push(match (&whole_device, find_mode(&modes, &choice.name)) {
            (Some(mode), _) => format!(
                "{id} zone {zone} would not get `{}`: `{mode}` covers the whole device",
                choice.name
            ),
            (None, Some(index)) => {
                let mode = &modes[index];
                let choice = mode.seed_choice(choice, &zone_colors(info, &colors, zone));
                format!(
                    "{id} zone {zone} would run mode {}",
                    describe_settings(mode, &mode.settings(&choice))
                )
            }
            (None, None) => format!("{id} zone {zone} has no mode `{}`", choice.name),
        });
    }

    for warning in config::mode_warnings(device, entry) {
        lines.push(format!("{id}: warning: {warning}"));
    }

    lines
}

/// The zone `text` names (its number or, ignoring ASCII case, its name).
fn find_zone(info: &DeviceInfo, text: &str) -> Result<usize, String> {
    let zone = match text.parse::<usize>() {
        Ok(zone) => Some(zone).filter(|&zone| zone < info.zones.len()),
        Err(_) => info
            .zones
            .iter()
            .position(|zone| zone.name.eq_ignore_ascii_case(text.trim())),
    };

    zone.ok_or_else(|| {
        let zones: Vec<String> = info
            .zones
            .iter()
            .enumerate()
            .map(|(index, zone)| format!("{index} ({})", zone.name))
            .collect();
        format!(
            "{}: no zone `{text}` (zones: {})",
            info.id,
            zones.join(", ")
        )
    })
}

/// `modes`: detects the devices like `list` and prints one device's modes
/// and zone modes.
fn modes(options: &Options, id: &str) -> Result<(), String> {
    let exclude = check_openrgb(options)?;
    let config = detection_config(options)?;
    // A pure query: detection without address remapping or other writes
    let (devices, messages) = detect_configured(true, &config, exclude);
    print_messages(&messages, options.verbose);

    let device = devices
        .iter()
        .find(|device| device.info().id == id)
        .ok_or_else(|| format!("{id}: not found (`bootrgb list` shows the device ids)"))?;
    let info = device.info();
    println!("{} ({})", info.id, info.name);

    let modes = device.modes();
    if modes.is_empty() {
        println!("no lighting modes: the device shows colours only");
    } else {
        println!("modes:");
        print_modes(&modes, "  ");
    }

    for (zone, zone_info) in info.zones.iter().enumerate() {
        let modes = device.zone_modes(zone);
        if !modes.is_empty() {
            println!("zone {zone} ({}) modes:", zone_info.name);
            print_modes(&modes, "  ");
        }
    }

    Ok(())
}

/// `set-mode`: detects the devices like `list`, checks the mode and its
/// parameters against the device and runs it together with the device's
/// configured colours and other modes; the configuration files are not
/// touched.
fn set_mode(
    options: &Options,
    id: &str,
    name: Option<&str>,
    args: &ModeArgs,
) -> Result<(), String> {
    let exclude = check_openrgb(options)?;
    let config = detection_config(options)?;
    let (mut devices, messages) = detect_configured(options.dry_run, &config, exclude);
    print_messages(&messages, options.verbose);

    let device = devices
        .iter_mut()
        .find(|device| device.info().id == id)
        .ok_or_else(|| format!("{id}: not found (`bootrgb list` shows the device ids)"))?;
    let zone = args
        .zone
        .as_deref()
        .map(|text| find_zone(device.info(), text))
        .transpose()?;
    let target = match zone {
        Some(zone) => format!("{id} zone {zone}"),
        None => id.to_string(),
    };
    let modes = match zone {
        Some(zone) => device.zone_modes(zone),
        None => device.modes(),
    };

    // The device's configured entry, with this mode set or dropped.
    let mut entry = config
        .device(id)
        .cloned()
        .unwrap_or_else(|| DeviceConfig::new(id, device.info().name.clone(), Vec::new()));

    let choice = match name {
        None => None,
        Some(name) => {
            if modes.is_empty() {
                return Err(format!("{target} has no lighting modes of its own"));
            }
            let index = find_mode(&modes, name).ok_or_else(|| {
                format!(
                    "{target}: unknown mode `{name}`; modes: {}",
                    mode_names(&modes)
                )
            })?;
            let mode = &modes[index];
            let choice = ModeChoice {
                name: mode.name.clone(),
                speed: args.speed,
                brightness: args.brightness,
                direction: args.direction,
                color_mode: args.color_mode,
                colors: args.colors.clone(),
            };
            let problems = mode.check_choice(&choice);
            if !problems.is_empty() {
                return Err(format!("{target}: {}", problems.join("; ")));
            }
            // Mode colours default to the configured ones, written out so
            // that the preview and the JSON to keep show them.
            let configured = entry.colors_for(device.info().led_count());
            let configured = match zone {
                Some(zone) => zone_colors(device.info(), &configured, zone),
                None => configured,
            };
            Some(mode.seed_choice(&choice, &configured))
        }
    };

    // The configured mode's unknown members belong to that mode, not to the
    // one set here (the GUI drops them on Select too)
    match zone {
        Some(zone) => {
            entry.mode_extras.set_zone(zone, Vec::new());
            entry.set_zone_mode(zone, choice.clone());
        }
        None => {
            entry.mode_extras.mode.clear();
            entry.mode = choice.clone();
        }
    }

    if let Some(reason) = device.external_control() {
        return Err(format!(
            "{id}: its LEDs follow another controller ({reason}); change its option first"
        ));
    }

    let saving = config::saved_modes(&**device, &entry);
    let saving_refused = (!saving.is_empty() && !options.force).then(|| {
        format!(
            "{id}: the firmware saves {} to its flash on every change; pass --force to \
             write it anyway",
            saving.join(", ")
        )
    });

    if options.dry_run {
        if let Some(refusal) = &saving_refused {
            note!("dry run: {refusal}");
        }
        let mut lines = planned_modes(&**device, &entry);
        if entry.mode.is_none() {
            let colors = entry.colors_for(device.info().led_count());
            lines.insert(
                0,
                if colors.is_empty() {
                    format!("{id} would get no colours (none configured)")
                } else {
                    format!("{id} would get {}", hex_list(&colors))
                },
            );
        }
        for line in lines {
            note!("dry run: {line}");
        }
        return Ok(());
    }

    if let Some(refusal) = saving_refused {
        return Err(refusal);
    }

    let report = config::apply_modes(&mut **device, &entry);

    if !report.sent && report.errors.is_empty() {
        note!(
            "{id}: no colours configured, nothing sent; a hardware effect that runs keeps \
             running"
        );
    }
    if let Some(mode) = &report.mode {
        note!("{id}: mode = {mode}");
    } else if report.sent && entry.mode.is_none() {
        note!("{id}: colours set");
    }
    for (zone, mode) in &report.zone_modes {
        note!("{id} zone {zone}: mode = {mode}");
    }
    for (zone, reason) in &report.skipped {
        note!("{id} zone {zone}: {reason}");
    }
    for warning in &report.warnings {
        note!("{id}: warning: {warning}");
    }
    if let Some(first) = report.errors.first() {
        for err in &report.errors[1..] {
            note!("{err}");
        }
        return Err(first.to_string());
    }

    let key = if zone.is_some() { "zone_modes" } else { "mode" };
    match &choice {
        Some(choice) => note!(
            "the boot configuration is unchanged; to keep this at boot, choose it in \
             BootRGB's window or put {} under \"{key}\" in the device's entry",
            config::mode_json(choice)
        ),
        None => note!(
            "the boot configuration is unchanged; to keep this at boot, choose it in \
             BootRGB's window or remove the device's \"{key}\" entry"
        ),
    }
    Ok(())
}

/// `detect-leds`: asks one device for the LED counts of its resizable
/// zones, then sends it its configured colours again (the query may leave
/// the LEDs dark). The configuration files are not touched.
fn detect_leds(options: &Options, id: &str) -> Result<(), String> {
    if options.dry_run {
        return Err("detect-leds talks to the device and has no dry run".to_string());
    }

    let exclude = check_openrgb(options)?;
    let path = options
        .config
        .clone()
        .unwrap_or_else(config::system_config_path);
    let mut config = if path.is_file() {
        Config::load(&path).map_err(|err| err.to_string())?
    } else {
        Config::default()
    };
    config.disabled_drivers.clear();
    let (mut devices, messages) = detect_configured(false, &config, exclude);
    print_messages(&messages, options.verbose);

    let index = devices
        .iter()
        .position(|device| device.info().id == id)
        .ok_or_else(|| format!("{id}: not found (`bootrgb list` shows the device ids)"))?;
    let result = devices[index].detect_led_counts();

    // Light the device again whatever the query did
    let entry = Config {
        devices: config
            .devices
            .iter()
            .filter(|entry| entry.id == id)
            .cloned()
            .collect(),
        ..Config::default()
    };
    let report = config::apply(&entry, &mut devices[index..=index]);
    for (failed, err) in &report.failed {
        note!("{failed}: {err}");
    }

    let counts = result.map_err(|err| err.to_string())?;
    let info = devices[index].info();

    for (zone, count) in info.zones.iter().zip(&counts) {
        if zone.resizable.is_none() {
            continue;
        }

        match count {
            Some(leds) => println!("{}: {leds} LEDs", zone.name),
            None => println!(
                "{}: no answer (plain ARGB devices cannot report their length)",
                zone.name
            ),
        }
    }

    note!(
        "the configured zone sizes are unchanged; the Detect button in BootRGB's \
         window stores them, or put them under \"zone_sizes\""
    );
    Ok(())
}

/// `profile ...`: BootRGB's own profiles next to the user's configuration.
fn profile(options: &Options, command: &ProfileCommand) -> Result<(), String> {
    let active =
        config::user_config_path().ok_or("neither XDG_CONFIG_HOME nor HOME is set".to_string())?;
    let dir = profiles::profiles_dir(&active);

    match command {
        ProfileCommand::List => {
            let names = profiles::list(&dir);

            if names.is_empty() {
                note!("no profiles in {}", dir.display());
            }
            for name in names {
                println!("{name}");
            }
        }
        ProfileCommand::Save(name) => {
            let config = Config::load(&active).map_err(|err| err.to_string())?;
            profiles::save(&dir, name, &config).map_err(|err| err.to_string())?;
            note!("saved {} as profile `{name}`", active.display());
        }
        ProfileCommand::Load(name) => {
            let config = profiles::load(&dir, name).map_err(|err| err.to_string())?;
            config.save(&active).map_err(|err| err.to_string())?;
            note!("profile `{name}` is now {}", active.display());

            let show = Options {
                command: Command::Apply,
                config: Some(active),
                output: None,
                wait: options.wait,
                dry_run: options.dry_run,
                force: options.force,
                verbose: options.verbose,
            };
            apply(&show)
                .map_err(|err| format!("profile `{name}` is active but not shown: {err}"))?;
            note!("the boot service takes it at the next `bootrgb sync` (shutdown or boot)");
        }
        ProfileCommand::Delete(name) => {
            profiles::delete(&dir, name).map_err(|err| err.to_string())?;
            note!("deleted profile `{name}`");
        }
    }

    Ok(())
}

fn import_profile(profile: &Path) -> Result<Config, String> {
    let text = fs::read_to_string(profile)
        .map_err(|err| format!("cannot read {}: {err}", profile.display()))?;
    let result = openrgb::import(&text, &drivers::all())
        .map_err(|err| format!("{}: {err}", profile.display()))?;

    for skipped in &result.skipped {
        note!("not imported (no driver for it): {skipped}");
    }

    if result.config.devices.is_empty() {
        return Err(format!(
            "{}: no supported devices in the profile",
            profile.display()
        ));
    }

    Ok(result.config)
}

fn import(options: &Options, profile: &Path) -> Result<(), String> {
    let config = import_profile(profile)?;

    match &options.output {
        Some(path) => {
            config.save(path).map_err(|err| err.to_string())?;
            note!("wrote {}", path.display());
        }
        None => print!("{}", config.to_json()),
    }

    Ok(())
}

/// Reads `KEY=value` lines of a shell-style settings file.
fn read_settings(path: &Path) -> HashMap<String, String> {
    let Ok(text) = fs::read_to_string(path) else {
        return HashMap::new();
    };

    text.lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .filter_map(|line| {
            let line = line.strip_prefix("export ").unwrap_or(line);
            let (key, value) = line.split_once('=')?;
            let value = value.trim();
            let value = value
                .strip_prefix('"')
                .and_then(|v| v.strip_suffix('"'))
                .or_else(|| value.strip_prefix('\'').and_then(|v| v.strip_suffix('\'')))
                .unwrap_or(value);
            Some((key.trim().to_string(), value.to_string()))
        })
        .collect()
}

/// `(name, home)` of a user from /etc/passwd, by name or by UID.
fn find_user(name: Option<&str>, uid: u32) -> Option<(String, PathBuf)> {
    let passwd = fs::read_to_string("/etc/passwd").ok()?;

    passwd.lines().find_map(|line| {
        let fields: Vec<&str> = line.split(':').collect();
        if fields.len() < 7 {
            return None;
        }

        let matches = match name {
            Some(name) => fields[0] == name,
            None => fields[2].parse::<u32>().ok() == Some(uid),
        };

        matches.then(|| (fields[0].to_string(), PathBuf::from(fields[5])))
    })
}

fn sync(options: &Options) -> Result<(), String> {
    let settings = read_settings(Path::new(config::SYNC_SETTINGS_PATH));
    let wanted_user = settings.get("BOOTRGB_USER").filter(|user| !user.is_empty());
    let target = options
        .output
        .clone()
        .unwrap_or_else(config::system_config_path);

    let Some((user, home)) = find_user(wanted_user.map(String::as_str), DEFAULT_SYNC_UID) else {
        match wanted_user {
            Some(user) => note!("user `{user}` not found, keeping {}", target.display()),
            None => note!(
                "no user with UID {DEFAULT_SYNC_UID}, keeping {}",
                target.display()
            ),
        }
        return Ok(());
    };

    let user_config = config::user_config_path_in(&home);

    if !user_config.is_file() {
        note!(
            "{} does not exist, keeping {}",
            user_config.display(),
            target.display()
        );
        return Ok(());
    }

    // Copy the whole file, so sections this version does not know survive;
    // parse it only to refuse a broken one.
    let text = fs::read_to_string(&user_config)
        .map_err(|err| format!("cannot read {}: {err}", user_config.display()))?;
    Config::parse(&text).map_err(|err| format!("{}: {err}", user_config.display()))?;
    note!("copying {} ({user})", user_config.display());

    config::write_atomically(&target, &text).map_err(|err| err.to_string())?;
    note!("wrote {}", target.display());
    Ok(())
}

fn main() -> ExitCode {
    let options = match parse_args(std::env::args().skip(1).collect()) {
        Ok(Parsed::Run(options)) => options,
        Ok(Parsed::Exit) => return ExitCode::SUCCESS,
        Err(err) => {
            note!("{err}");
            eprint!("\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    let result = match &options.command {
        Command::Apply => apply(&options),
        Command::List => list(&options),
        Command::Import(profile) => import(&options, profile),
        Command::SetOption { id, key, value } => set_option(&options, id, key, value),
        Command::DetectLeds(id) => detect_leds(&options, id),
        Command::Modes(id) => modes(&options, id),
        Command::SetMode { id, name, args } => set_mode(&options, id, name.as_deref(), args),
        Command::Profile(command) => profile(&options, command),
        Command::Sync => sync(&options),
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            note!("{err}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_commands_and_options() {
        let args = |list: &[&str]| {
            list.iter()
                .map(|arg| arg.to_string())
                .collect::<Vec<String>>()
        };

        let Ok(Parsed::Run(options)) =
            parse_args(args(&["-c", "x.json", "apply", "-w", "3", "-n"]))
        else {
            panic!("apply not parsed");
        };
        assert!(matches!(options.command, Command::Apply));
        assert_eq!(options.config, Some(PathBuf::from("x.json")));
        assert_eq!(options.wait, Duration::from_secs(3));
        assert!(options.dry_run);

        let Ok(Parsed::Run(options)) =
            parse_args(args(&["import-openrgb", "p.json", "-o", "out.json"]))
        else {
            panic!("import not parsed");
        };
        assert!(
            matches!(options.command, Command::Import(ref path) if path == Path::new("p.json"))
        );
        assert_eq!(options.output, Some(PathBuf::from("out.json")));

        assert!(parse_args(args(&[])).is_err());
        assert!(parse_args(args(&["apply", "list"])).is_err());
        assert!(parse_args(args(&["apply", "-w", "soon"])).is_err());
        assert!(parse_args(args(&["import-openrgb"])).is_err());

        let Ok(Parsed::Run(options)) = parse_args(args(&[
            "set-option",
            "i2c-pci:10de:2b85:19da:1761:0x4b",
            "lighting_source",
            "card",
            "-n",
        ])) else {
            panic!("set-option not parsed");
        };
        assert!(matches!(
            options.command,
            Command::SetOption { ref id, ref key, ref value }
                if id == "i2c-pci:10de:2b85:19da:1761:0x4b"
                    && key == "lighting_source"
                    && value == "card"
        ));
        assert!(options.dry_run);
        assert!(parse_args(args(&["set-option", "id", "lighting_source"])).is_err());

        let Ok(Parsed::Run(options)) = parse_args(args(&["detect-leds", "hid:048d:5711:x"])) else {
            panic!("detect-leds not parsed");
        };
        assert!(matches!(options.command, Command::DetectLeds(ref id) if id == "hid:048d:5711:x"));
        assert!(parse_args(args(&["detect-leds"])).is_err());

        let Ok(Parsed::Run(options)) = parse_args(args(&["profile", "save", "Night 2"])) else {
            panic!("profile save not parsed");
        };
        assert!(matches!(
            options.command,
            Command::Profile(ProfileCommand::Save(ref name)) if name == "Night 2"
        ));
        assert!(matches!(
            parse_args(args(&["profile", "list"])),
            Ok(Parsed::Run(Options {
                command: Command::Profile(ProfileCommand::List),
                ..
            }))
        ));
        assert!(parse_args(args(&["profile"])).is_err());
        assert!(parse_args(args(&["profile", "load"])).is_err());
        assert!(parse_args(args(&["profile", "rename", "x"])).is_err());
    }

    fn run(list: &[&str]) -> Result<Options, String> {
        match parse_args(list.iter().map(|arg| arg.to_string()).collect())? {
            Parsed::Run(options) => Ok(options),
            Parsed::Exit => Err("exited".into()),
        }
    }

    #[test]
    fn parses_mode_commands() {
        let options = run(&["-n", "modes", "hid:048d:5711:x"]).unwrap();
        assert!(matches!(options.command, Command::Modes(ref id) if id == "hid:048d:5711:x"));
        assert!(options.dry_run);
        assert!(run(&["modes"]).is_err());

        let options = run(&[
            "set-mode",
            "smbus:x:0x71",
            "Spectrum Cycle",
            "--speed",
            "3",
            "--brightness",
            "80",
            "--direction",
            "Left",
            "--color-mode",
            "mode-specific",
            "--colors",
            "ff0000,#00FF00",
            "--zone",
            "1",
            "-n",
        ])
        .unwrap();
        let Command::SetMode { id, name, args } = options.command else {
            panic!("set-mode not parsed");
        };
        assert_eq!(id, "smbus:x:0x71");
        assert_eq!(name.as_deref(), Some("Spectrum Cycle"));
        assert_eq!(
            args,
            ModeArgs {
                zone: Some("1".into()),
                speed: Some(3),
                brightness: Some(80),
                direction: Some(Direction::Left),
                color_mode: Some(ColorMode::ModeSpecific),
                colors: Some(vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]),
                clear: false,
            }
        );
        assert!(options.dry_run);

        let options = run(&["-f", "set-mode", "id", "--clear", "--zone", "header"]).unwrap();
        let Command::SetMode { name, args, .. } = options.command else {
            panic!("set-mode --clear not parsed");
        };
        assert_eq!(name, None);
        assert!(args.clear && args.zone.as_deref() == Some("header"));
        assert!(options.force);

        for bad in [
            &["set-mode"][..],
            &["set-mode", "id"],
            &["set-mode", "id", "-n"],
            &["set-mode", "id", "Static", "--clear"],
            &["set-mode", "id", "--clear", "--speed", "1"],
            &["set-mode", "id", "Static", "--speed", "fast"],
            &["set-mode", "id", "Static", "--speed"],
            &["set-mode", "id", "Static", "--direction", "inwards"],
            &["set-mode", "id", "Static", "--color-mode", "rainbow"],
            &["set-mode", "id", "Static", "--colors", "ff0000,red"],
            &["set-mode", "id", "Static", "Breathing"],
            &["list", "--speed", "1"],
            &["apply", "--clear"],
        ] {
            assert!(run(bad).is_err(), "accepted {bad:?}");
        }
    }

    #[test]
    fn finds_zones_by_number_or_name() {
        let info = DeviceInfo {
            id: "dev".into(),
            name: "Dev".into(),
            vendor: String::new(),
            kind: bootrgb_core::DeviceKind::Motherboard,
            location: String::new(),
            driver: "test".into(),
            zones: vec![
                bootrgb_core::ZoneInfo::fixed("Logo", 1),
                bootrgb_core::ZoneInfo::fixed("D_LED1 Bottom", 3),
            ],
        };
        assert_eq!(find_zone(&info, "1"), Ok(1));
        assert_eq!(find_zone(&info, "d_led1 bottom"), Ok(1));
        assert_eq!(find_zone(&info, "logo"), Ok(0));
        let err = find_zone(&info, "2").unwrap_err();
        assert!(err.contains("0 (Logo), 1 (D_LED1 Bottom)"), "{err}");
        assert!(find_zone(&info, "fan").is_err());
    }

    #[test]
    fn describes_modes() {
        let mode = ModeInfo::new("Flashing", 3)
            .with_speed(4, 0, 2)
            .with_brightness(0, 100, 100)
            .with_directions(bootrgb_core::ModeFlags::DIRECTION_LR, Direction::Right)
            .with_mode_colors(1, 2, &[Rgb::new(255, 0, 0)])
            .with_random_colors()
            .with_flags(bootrgb_core::ModeFlags::AUTOMATIC_SAVE);
        let lines = describe_mode(&mode);
        assert_eq!(
            lines,
            [
                "speed:       4 (slow) to 0 (fast), default 2",
                "brightness:  0 to 100, default 100",
                "directions:  left, right, default right",
                "colours:     mode-specific, random, default mode-specific",
                "mode colours: 1 to 2, default ff0000",
                "warning: the firmware saves this mode to its flash on every change; \
                 set-mode needs --force",
            ]
        );
        assert!(describe_mode(&ModeInfo::new("Off", 0)).is_empty());
        assert_eq!(
            describe_settings(&mode, &mode.defaults),
            "Flashing (speed 2, brightness 100, direction right, colours ff0000)"
        );
    }

    /// A board with a black-by-default "Static" mode (like Fusion 2 USB),
    /// the same as a zone mode on its strip.
    struct Board(DeviceInfo);

    impl Device for Board {
        fn info(&self) -> &DeviceInfo {
            &self.0
        }

        fn set_colors(&mut self, _: &[Rgb]) -> Result<(), bootrgb_core::Error> {
            unreachable!("planning writes nothing")
        }

        fn modes(&self) -> Vec<ModeInfo> {
            vec![
                ModeInfo::new("Direct", 0).with_per_led_colors(),
                ModeInfo::new("Static", 1)
                    .with_speed(9, 0, 4)
                    .with_mode_colors(1, 1, &[Rgb::BLACK]),
            ]
        }

        fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
            if zone == 1 {
                self.modes()
            } else {
                Vec::new()
            }
        }
    }

    fn board() -> Board {
        Board(DeviceInfo {
            id: "hid:board".into(),
            name: "Board".into(),
            vendor: String::new(),
            kind: bootrgb_core::DeviceKind::Motherboard,
            location: String::new(),
            driver: "test".into(),
            zones: vec![
                bootrgb_core::ZoneInfo::fixed("Logo", 1),
                bootrgb_core::ZoneInfo::fixed("Strip", 2),
            ],
        })
    }

    #[test]
    fn plans_show_seeded_colours_and_warnings() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);
        let board = board();
        assert_eq!(zone_colors(&board.0, &[red, blue, blue], 1), [blue, blue]);
        assert!(zone_colors(&board.0, &[], 1).is_empty());

        let text = r#"{"version": 1, "devices": [{"id": "hid:board",
            "colors": ["ff0000", "0000ff"],
            "mode": {"name": "Static", "speed": 12, "glow": true},
            "zone_modes": [null, {"name": "Static"}]}]}"#;
        let config = Config::parse(text).unwrap();
        assert_eq!(
            planned_modes(&board, &config.devices[0]),
            [
                "hid:board would run mode Static (speed 9, colours ff0000)",
                "hid:board zone 1 would run mode Static (speed 4, colours 0000ff)",
                "hid:board: warning: mode: speed 12 is outside 9 (slow) to 0 (fast)",
                "hid:board: warning: mode: unknown key `glow` (ignored, kept in the file)",
            ]
        );

        // Without configured colours the mode's black becomes white
        let mut entry = config.devices[0].clone();
        entry.colors.clear();
        entry.zone_modes.clear();
        assert_eq!(
            planned_modes(&board, &entry)[0],
            "hid:board would run mode Static (speed 9, colours ffffff)"
        );
    }

    #[test]
    fn reads_settings_files() {
        let path =
            std::env::temp_dir().join(format!("bootrgb-settings-test-{}", std::process::id()));
        fs::write(
            &path,
            "# comment\nBOOTRGB_USER=\"alice\"\nexport BOOTRGB_OPENRGB_PROFILE='night'\n\nEMPTY=\n",
        )
        .unwrap();

        let settings = read_settings(&path);
        fs::remove_file(&path).unwrap();

        assert_eq!(
            settings.get("BOOTRGB_USER").map(String::as_str),
            Some("alice")
        );
        assert_eq!(
            settings.get("BOOTRGB_OPENRGB_PROFILE").map(String::as_str),
            Some("night")
        );
        assert_eq!(settings.get("EMPTY").map(String::as_str), Some(""));
        assert!(read_settings(Path::new("/nonexistent/bootrgb")).is_empty());
    }
}
