//! bootrgb: sets the colours of RGB devices early during boot.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

use bootrgb_core::config::{self, Config};
use bootrgb_core::{detect_configured, detect_configured_each, drivers, openrgb, profiles};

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
                          address remapping, no options and no colours
  -f, --force             apply, list, set-option: run even while OpenRGB
                          is running
                          (both talk to the same devices without a common
                          lock, so their register writes can mix); without
                          it a dry run then skips the I2C/SMBus and Super
                          I/O devices and a real run is refused
  -v, --verbose           Print detection messages
  -h, --help              Show this help
  -V, --version           Show the version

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
    Profile(ProfileCommand),
    Sync,
}

enum ProfileCommand {
    List,
    Save(String),
    Load(String),
    Delete(String),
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
    let mut iter = args.into_iter();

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

    Ok(Parsed::Run(Options {
        command: command.ok_or("no command given")?,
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

                    match device.external_control() {
                        Some(reason) if !option_changes => {
                            note!("dry run: {} gets no colours: {reason}", entry.id)
                        }
                        _ => {
                            let colors: Vec<String> = entry
                                .colors_for(device.info().led_count())
                                .iter()
                                .map(|color| color.to_hex())
                                .collect();
                            note!("dry run: {} would get {}", entry.id, colors.join(" "));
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
        let part = config::apply_found(&config, found);

        for change in &part.options_set {
            note!("{change}");
        }
        for id in &part.applied {
            note!("{id}: colours set");
        }
        for (id, reason) in &part.skipped {
            note!("{id}: no colours sent: {reason}");
        }
        for (id, err) in &part.failed {
            note!("{id}: {err}");
        }

        report.applied.extend(part.applied);
        report.failed.extend(part.failed);
        report.options_set.extend(part.options_set);
        report.skipped.extend(part.skipped);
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
