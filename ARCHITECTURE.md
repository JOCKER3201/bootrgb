# bootrgb architecture and driver contract

bootrgb sets the colours of RGB hardware early during boot (dinit service,
before any desktop) and offers a GTK 4 / libadwaita front end that is simpler
than OpenRGB. Device protocols are ported from OpenRGB release 1.1
(GPL-2.0-or-later); bootrgb is GPL-2.0-or-later as well, except these
files, which are derived from GPL-2.0-only OpenRGB files and are
GPL-2.0-only themselves:

- `drivers/gigabyte_fusion2_usb/layouts.rs` (`GigabyteFusion2USB_Devices.cpp`)
- `drivers/hid_lamp_array.rs` (`HIDLampArrayController`, plus two hidapi
  utility functions under hidapi's BSD-3-Clause option)
- `drivers/lian_li/uni_hub_hid.rs` (`LianLiUniHubSLController`)
- `drivers/mountain_keyboard/everest60.rs` and
  `drivers/mountain_keyboard/modes.rs` (`Mountain60KeyboardController`,
  `RGBController_Mountain60Keyboard`)

`drivers/qmk/hsv.rs` is MIT (a port of OpenRGB's `qt/hsv.cpp` by Martin
Mitas, notice kept). So `bootrgb-core` is
`GPL-2.0-or-later AND GPL-2.0-only AND BSD-3-Clause AND MIT`, and the
binaries are distributable under GPL-2.0 only. Every source file carries an SPDX
header; `NOTICE` lists the OpenRGB files each module is ported from and
their authors. Do not port further GPL-2.0-only OpenRGB files without
noting them here and in the file's SPDX header.

## Workspace

| Crate | Kind | Dependencies |
|---|---|---|
| `crates/bootrgb-core` | library `bootrgb_core` | **none** (std only) |
| `crates/bootrgb` | binary `bootrgb` (CLI, boot service) | `bootrgb-core` only |
| `crates/bootrgb-gtk` | binary `bootrgb-gtk` (GUI) | `bootrgb-core`, gtk4, libadwaita |

All three crates are workspace members with one `Cargo.lock`.
`default-members` lists only `bootrgb-core` and `bootrgb`, so a plain
`cargo build` at the root never needs GTK; build the GUI with
`cargo build --release -p bootrgb-gtk` or everything with `--workspace`.
The release profile (full LTO, unwinding panics so that one panicking
driver is skipped instead of ending `bootrgb apply`) applies to all crates.

Build and test with `PATH=/usr/bin cargo test --workspace --offline`
(rustfmt style, no warnings, `cargo clippy --workspace --all-targets`
clean). On this Chimera machine `rustfmt` and `clippy` only exist in the
rustup toolchain (`~/.cargo/bin`), and that clippy cannot link proc-macro
crates (gtk) because `-lgcc_s` is missing: lint with a separate target
directory and `RUSTFLAGS="-L <dir>"`, where `<dir>` holds a symlink
`libgcc_s.so -> /usr/lib/libunwind.so`.

## Core modules (`crates/bootrgb-core/src`)

| Module | Purpose |
|---|---|
| `device` | `Rgb`, `DeviceKind`, `ZoneInfo`, `DeviceInfo`, trait `Device` |
| `detect` | trait `Driver`, `DetectContext`, `detect()` |
| `drivers` | the registry (`all()`, `enabled()`, `names()`) and one module per driver |
| `smbus` | i2c-dev access (`Bus`, `SharedBus`, `lock()`), adapter enumeration (`AdapterInfo`, `Adapter`) |
| `hid` | hidraw enumeration (`HidDeviceInfo`, `parse_usages`) and I/O (`HidDevice`) |
| `spd` | DIMM SPD data (`SpdSlot`, JEDEC ids, memory types) |
| `dmi` | `DmiInfo { board_vendor, board_name, product_name }` |
| `pci` | shared PCI ids, `is_dram_smbus`, `is_mobo_smbus` |
| `id` | device id schemes (`id::smbus`, `id::i2c_pci`, `id::parse`) |
| `config` | JSON configuration, `apply()`, `wait_for_devices()`, paths |
| `openrgb` | OpenRGB profile parsing and import |
| `json` | dependency-free JSON parser and writer |
| `error` | `Error` |
| `sysfs` | sysfs attribute helpers |
| `usb` | raw USB through usbfs: sysfs enumeration (`UsbDeviceInfo`), `UsbDevice` with control, bulk and interrupt transfers, interface claiming, kernel-driver detach (rebound on drop) |
| `serial` | USB serial discovery through sysfs (`UsbSerialPort`, `find_usb_serial_ports`) and `SerialPort` (raw 8N1 termios, `HUPCL` cleared, bounded writes, `read_timeout`) |
| `scsi` | SCSI generic (`/dev/sgN`) enumeration and `SG_IO` writes |
| `nvme` | NVMe admin command pass-through |

### Device model

```rust
pub struct Rgb { pub r: u8, pub g: u8, pub b: u8 }
impl Rgb {
    pub const BLACK: Rgb; pub const WHITE: Rgb;
    pub const fn new(r: u8, g: u8, b: u8) -> Rgb;
    pub fn parse(text: &str) -> Option<Rgb>;          // "rrggbb" or "#rrggbb"
    pub const fn from_u32(value: u32) -> Rgb;         // 0xRRGGBB
    pub const fn to_u32(self) -> u32;
    pub fn to_hex(self) -> String;                    // "rrggbb"
}

pub enum DeviceKind { Dram, Motherboard, Gpu, Keyboard, Mouse, Headset, Cooler, LedStrip, Mousemat, Gamepad, Monitor, Light, Storage, Other }
impl DeviceKind { pub const ALL: [DeviceKind; 9]; pub fn as_str(self) -> &'static str; pub fn label(self) -> &'static str }

pub struct ZoneInfo { pub name: String, pub led_count: usize, pub resizable: Option<(usize, usize)> }
impl ZoneInfo { pub fn fixed(name, led_count) -> ZoneInfo; pub fn resizable(name, led_count, min, max) -> ZoneInfo }

pub struct DeviceInfo {
    pub id: String, pub name: String, pub vendor: String, pub kind: DeviceKind,
    pub location: String, pub driver: String, pub zones: Vec<ZoneInfo>,
}
impl DeviceInfo { pub fn led_count(&self) -> usize; pub fn zone_offset(&self, zone: usize) -> usize }

pub trait Device: Send {
    fn info(&self) -> &DeviceInfo;
    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error>;
    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> { Err(Unsupported) }
    fn led_names(&self, zone: usize) -> Option<Vec<String>> { None }   // per-LED names (keys), colour order
    fn options(&self) -> Vec<DeviceOption> { Vec::new() }              // settings besides colours, with current values
    fn set_option(&mut self, key: &str, value: &str) -> Result<(), Error> { Err(Unsupported) }
    fn external_control(&self) -> Option<String> { None }              // Some(reason): LEDs follow another controller
    fn can_detect_led_counts(&self) -> bool { false }
    fn detect_led_counts(&mut self) -> Result<Vec<Option<usize>>, Error> { Err(Unsupported) }  // per zone
    fn modes(&self) -> Vec<ModeInfo> { Vec::new() }                    // hardware effects, OpenRGB order
    fn set_mode(&mut self, index: usize, settings: &ModeSettings, colors: &[Rgb]) -> Result<(), Error> { Err(Unsupported) }
    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> { Vec::new() }  // OpenRGB zone-specific modes
    fn set_zone_mode(&mut self, zone: usize, index: usize, settings: &ModeSettings, colors: &[Rgb]) -> Result<(), Error> { Err(Unsupported) }
}

pub struct DeviceOption {          // e.g. zotac_blackwell's `lighting_source`
    pub key: String, pub label: String, pub description: String,
    pub choices: Vec<OptionChoice>,   // OptionChoice { value, label }
    pub current: Option<String>,      // what the device reported; None = unknown
}
```

Rules for devices:

- `set_colors` gets one colour per LED, zones concatenated in `zones` order.
  `config::apply` always passes exactly `info().led_count()` colours; a GUI
  must do the same. Show the colours in the device's direct/static mode.
  **Never** save to flash/EEPROM, never send "save", "persist", "commit to
  profile", reset or firmware commands, not even when OpenRGB does on "Save
  to device".
- Devices hold what they need to talk to the hardware: a `SharedBus` clone
  and the address, or an open `HidDevice`. Lock a `SharedBus` (with
  `smbus::lock(&bus)`) for a whole multi-transaction sequence, e.g. ENE's
  "set register pointer, write data", so sequences of different devices on
  one adapter cannot interleave.
  The guard also takes an advisory `flock` on the open `/dev/i2c-N` (waiting
  up to 3 s, then going ahead without it), so the boot service, the CLI and
  the GUI serialise their sequences across processes. OpenRGB takes no lock,
  so `bootrgb apply` and `bootrgb list` without `--dry-run` refuse to run
  while a process named `openrgb` is alive unless `--force` is given; dry
  runs and the GUI then skip the I2C/SMBus and Super I/O devices (the GUI
  shows a banner).
- `options` describes settings that are not colours; `current` is what the
  device reported (read during detection, which is a read even in a dry
  run). `set_option` writes one (a value from `choices`) and updates
  `current`, re-reading the device where it can. `config::apply_option`
  validates key and value and writes only when `current` differs; `apply`
  runs it for every entry option before the colours.
- `external_control` returns `Some(reason)` while the LEDs follow another
  controller (zotac_blackwell with `lighting_source = motherboard`);
  `config::apply` then reports the device as `skipped` and sends no
  colours, and the GUI greys out its colour controls.
- `detect_led_counts` asks the hardware how many LEDs hang on each zone
  (gigabyte_fusion2_usb: the ARGB Gen2 scan of OpenRGB) and returns one
  entry per zone, `None` where nothing reported a count. It must not change
  `info()`; front ends resize the zones and send the colours again, as the
  query may leave the LEDs dark. Only run on a user's request, never during
  detection or at boot.
- `resize_zone` changes a resizable zone (addressable headers) and must
  update `info().zones[zone].led_count`. It may write the new size to the
  controller only if that is not a flash write.
- `name` is the product name shown to users (e.g. `G.Skill DDR5 DRAM`,
  `X870 AORUS ELITE WIFI7`); `vendor` the brand; `location` free text with
  the bus/node (may change between boots); `driver` = `Driver::name()`.

### Lighting modes (`mode`)

Hardware effects (Static, Breathing, Spectrum Cycle, Rainbow Wave, ...)
run in the device's firmware, so they keep running after `bootrgb apply`
exits. They are OpenRGB's modes, ported per controller with the same
names, order, values, flags and ranges.

```rust
pub struct ModeFlags(u32);   // OpenRGB MODE_FLAG_* bits: SPEED, DIRECTION_LR/UD/HV/DIAG, BRIGHTNESS,
                             // PER_LED_COLOR, MODE_SPECIFIC_COLOR, RANDOM_COLOR, AUTOMATIC_SAVE,
                             // REQUIRES_ENTIRE_DEVICE (no MANUAL_SAVE: bootrgb never saves to flash)
pub enum ColorMode { None, PerLed, ModeSpecific, Random }              // MODE_COLORS_*
pub enum Direction { Left, Right, Up, Down, Horizontal, Vertical, UpLeft, UpRight, DownLeft, DownRight }
pub struct ModeSettings { pub speed: u32, pub brightness: u32, pub direction: Direction,
                          pub color_mode: ColorMode, pub colors: Vec<Rgb> }
pub struct ModeInfo { pub name: String, pub value: u32, pub flags: ModeFlags,
                      pub speed_min: u32, pub speed_max: u32, pub brightness_min: u32, pub brightness_max: u32,
                      pub colors_min: usize, pub colors_max: usize, pub defaults: ModeSettings }
impl ModeInfo {
    pub fn new(name, value) -> ModeInfo;                                // no flags, ColorMode::None
    pub fn with_speed(self, min, max, default) -> ModeInfo;             // OpenRGB speed_min/speed_max/speed
    pub fn with_brightness(self, min, max, default) -> ModeInfo;
    pub fn with_directions(self, ModeFlags::DIRECTION_*, default: Direction) -> ModeInfo;
    pub fn with_per_led_colors(self) -> ModeInfo;                       // first colour option = initial colour mode
    pub fn with_mode_colors(self, min, max, defaults: &[Rgb]) -> ModeInfo;
    pub fn with_random_colors(self) -> ModeInfo;
    pub fn with_color_mode(self, ColorMode) -> ModeInfo;                // OpenRGB's initial color_mode
    pub fn with_flags(self, ModeFlags) -> ModeInfo;                     // AUTOMATIC_SAVE, REQUIRES_ENTIRE_DEVICE
    pub fn settings(&self, choice: &ModeChoice) -> ModeSettings;        // checked, clamped, defaults filled in
    pub fn check_choice(&self, choice: &ModeChoice) -> Vec<String>;      // what settings() would clamp or ignore
    pub fn seed_choice(&self, choice: &ModeChoice, configured: &[Rgb]) -> ModeChoice; // mode colours from the entry
}
pub struct ModeChoice { pub name: String, pub speed: Option<u32>, pub brightness: Option<u32>,
                        pub direction: Option<Direction>, pub color_mode: Option<ColorMode>,
                        pub colors: Option<Vec<Rgb>> }                  // what the configuration stores
pub fn find_mode(modes: &[ModeInfo], name: &str) -> Option<usize>;     // exact, then ASCII case-insensitive
pub fn check_modes(modes: &[ModeInfo]) -> Vec<String>;                  // consistency problems, for driver tests

// config
pub struct ModeExtras { pub mode: Vec<(String, Value)>, pub zones: Vec<Vec<(String, Value)>> } // unknown members, kept
pub fn apply_modes(device: &mut dyn Device, entry: &DeviceConfig) -> ModesReport; // sent, mode, zone_modes, skipped, errors, warnings
pub fn mode_warnings(device: &dyn Device, entry: &DeviceConfig) -> Vec<String>;   // check_choice + unknown members, no I/O
pub fn resize_zones(device: &mut dyn Device, sizes: &[usize]) -> Result<(), Error>; // a driver panic becomes an error (boot and GUI)
pub fn saved_modes(device: &dyn Device, entry: &DeviceConfig) -> Vec<String>;     // configured AUTOMATIC_SAVE modes
pub fn read_modes(object: &Value, owner: &str) -> Result<(Option<ModeChoice>, Vec<Option<ModeChoice>>, ModeExtras), Error>;
pub fn write_modes(members: &mut Vec<(String, Value)>, mode: Option<&ModeChoice>, zone_modes: &[Option<ModeChoice>], extras: &ModeExtras);
```

Contract:

- `modes()` lists the device's modes exactly as the OpenRGB
  `RGBController_<X>` constructor pushes them: same `name` strings, same
  order, the protocol value in `value`, the same flags, ranges and initial
  settings (OpenRGB's `speed`, `brightness`, `direction`, `color_mode`,
  `colors`). Keep OpenRGB's "Direct", "Static" and "Off" entries. When
  OpenRGB builds the list conditionally (per model, firmware version or
  detected feature), decide from data the device already holds from
  detection. `modes()` never does I/O and returns the same list for the
  lifetime of the device. One documented exception: on ASRock Polychrome
  v1 (`asrock_smbus`), a successful "ARGB Header Config" mode (and
  `resize_zone`) updates the addressable header zone's `led_count` and
  rebuilds the mode list, so that mode's default speed is the new header
  size.
- `set_mode(index, settings, colors)` ports `DeviceUpdateMode()` for
  `modes()[index]`. `settings` are already checked: speed and brightness
  within the ranges (either order), a direction and colour mode the mode
  offers, and `colors_min..=colors_max` mode colours. `colors` holds the
  per-LED colours (zones concatenated, `info().led_count()` of them); send
  them as OpenRGB's `DeviceUpdateLEDs()` would when the colour mode is
  `PerLed`, ignore them otherwise. For "Direct" do what `set_colors` does.
  Leave the device in the new mode until the next `set_mode` or
  `set_colors` call.
- `set_colors(colors)` is binding: afterwards the device shows exactly
  these colours, the same as on a freshly detected device, and any hardware
  effect that `set_mode` or `set_zone_mode` started (on the device or on
  any zone) has ended. Where OpenRGB has to switch the controller to its
  direct/static mode for that, send what OpenRGB sends for it, and only
  that. Front ends rely on this: the GUI's "Off" sends black through
  `set_colors` to end an effect, and choosing plain colours after an effect
  goes through `set_colors` too. This holds in-process and across
  processes: a freshly detected instance's first `set_colors` sends the
  colour path's mode switch in every driver, so an effect left running by
  an earlier `bootrgb set-mode` ends with the next `bootrgb apply` or GUI
  colour change, without extra boot-path writes.
- Per-process state of the colour path (a "direct mode selected",
  "brightness sent", "prepared" or "first write" flag) is updated by
  `set_mode`/`set_zone_mode` before their first write, so a failed or
  half-done mode write cannot leave it stale (cleared in Thermaltake
  Poseidon Z, ASUS Aura Core GA15DH and laptops, AMD Wraith Prism and
  Winbond; Gigabyte Fusion2 USB sets its slot-2 `entire_device_effect`
  flag before the slot-2 write). It stays set after a mode that does not itself send
  the preparation the next `set_colors` would send on a freshly opened
  device (steelseries `Session::first` after Rival 5 Rainbow or Apex M750
  Onboard). A cache may skip the mode switch only while the last mode
  write equals what the colour path sends (EVision V1 Custom block, Roccat
  Burst Pro Air Direct report, Corsair Lighting Node, Realtek bridge, Valve
  Steam Machine, Kraken V4, Robobloq and Mad Catz Cyborg brightness).
- Tests: every module whose devices have a non-direct mode has a test
  whose name contains `colors_after_mode` (and `colors_after_zone_mode` for
  zone modes) that compares what `set_colors` sends after a mode with what
  a fresh instance sends. Devices that own a real `/dev/i2c-*` bus or
  hidraw node and have no mock seam (ENE DRAM, ZOTAC, EVGA, Galax, Palit,
  Gigabyte GPU/SMBus, ASUS Aura GPU, Lian Li hubs, the HID devices in
  `asus_legacy_usb`, `evga_usb` and similar) are tested through the write
  and packet builders that `set_mode` and `set_colors` are made of.
- Where OpenRGB's Direct path has no mode switch, bootrgb sends none
  either, and whether the firmware ends a running effect is unverified on
  hardware: Razer addressable controller (`razer_argb` channel frames) and
  Kraken V4 (custom-frame report); ASUS Aura USB mice with a native direct
  mode (Chakram X), TUF keyboards other than the Claymore, the mousemat,
  headset stand and Spatha; Corsair DRAM protocol 4 and newer (direct
  packets 0x31/0x32 over a stored effect); `jginyue_usb_v2` CDC serial
  frames (a HID Static download would be stored, so none is sent); Roccat
  Sense Aimo (direct report 0x03 over a stored mode report; use the Static
  mode through `set_mode` to be sure); Clevo ITE 829x (OpenRGB defines
  `StopAnimation829x`, `CC 00 03`, but never sends it); Cooler Master MM711
  (`41 80` + `51 A8` only, OpenRGB's `0xB0` apply is commented out); Govee
  Razer mode after a per-LED frame (`SendRazerDisable` is never sent);
  Edifier Halo pixel display; EVGA Z15/Z20 keyboards; Robobloq
  `SET_SYNC_SCREEN`; Logitech zone devices on a cluster without a Static
  effect (not the G502 HERO). The HyperX Alloy Elite keeps its Static, Wave
  and Breathing effects in onboard profile 1 (`AUTOMATIC_SAVE`): its direct
  frames (packet 0x16) show over the stored effect until the keyboard falls
  back to the profile a few seconds after the last frame, and bootrgb never
  rewrites the profile from `set_colors` or at boot.
- Differences from OpenRGB that come from this contract (details in each
  module header): after a `set_mode` that changed the brightness, the next
  `set_colors` writes it back (Realtek bridge control header, Valve Steam
  Machine `brightness_scale`, Kraken V4 brightness 255, Corsair Lighting
  Node brightness 100, Robobloq brightness 255 (`0x87`), Mad Catz Cyborg
  `A6 00 64`, ASUS Aura Core laptop `5D BA C5 C4 03` + `5D BC 00`); EVision
  V1 re-sends its Custom block after another Custom setting or an effect;
  Nanoleaf starts external control again after an effect; the Roccat Burst
  Pro Air re-sends its Direct report after a Direct with another speed or
  brightness; Gigabyte Fusion2 SMBus colours start from zeroed slots
  instead of the last effect's timer and option bytes; the Holtek A070's
  first `set_colors` (and the first after another mode) sends the Static
  mode report with SAVE byte 0 (`07 0B 00 01 ...`; OpenRGB's mode report
  carries SAVE 1, so whether the mouse acts on it is unverified); MSI GPU v1
  "Off" writes mode register 0x22 = 0x01 (OpenRGB's v1 Off writes nothing);
  the Logitech G522 (0x0620 headset) "Off" sends the black `set_colors`
  frame (OpenRGB's Off only claims host mode and leaves the earcups lit);
  Gigabyte Fusion2 USB records `entire_device_effect` before the slot-2
  effect write, so a failed write is still torn down by the next colours
  (OpenRGB ignores write errors); Keychron (QMK) effects without a
  brightness ("Digital Rain") set the RGB matrix brightness to 255 instead
  of OpenRGB's 0, because the colour path writes no brightness and would
  otherwise stay dark. The Cooler Master RGB controller
  (0x004F) sends OpenRGB's apply `50 55` (`SendApply()`, opcode
  `UNKNOWN_50`) only in `set_mode`; `set_colors` (the boot path) leaves it
  out, as it always has (`41 80`, `51 30`, `51 A8`, `51 28 00 00 04`, `51 30`,
  `51 2C`, `41 00`). The same bytes are the "save profile" command of the
  vendor's mouse, MM711 and keyboard protocols, so whether the controller
  persists the mode on `50 55`, and whether the colours end an effect
  without it, are unverified on hardware. Until that is known, all six of
  its modes carry `AUTOMATIC_SAVE`: boot leaves a configured mode alone,
  `set-mode` needs `--force` and the GUI throttles it.
- `zone_modes(zone)` and `set_zone_mode(zone, index, settings, colors)` port
  OpenRGB's zone-specific modes (`zones[i].modes`, `DeviceUpdateZoneMode`),
  which only a few controllers have (Gigabyte RGB Fusion 2 USB, Corsair
  Lighting Node, NZXT Hue 2 and Hue+, Cooler Master ARGB, Cryorig H7 Quad
  Lumi, Zalman Z-Sync). `colors` there are that zone's per-LED colours.
  `config::apply` runs the device mode first and then each configured zone
  mode, skipping zone modes while the device mode has
  `REQUIRES_ENTIRE_DEVICE` (reported in `ModesReport::skipped`). A choice
  without `colors` for a mode with mode-specific colours gets them from the
  entry (`ModeInfo::seed_choice`): the entry's per-LED colours (a zone
  mode: that zone's part) in order, each once, up to `colors_max` (one when
  the mode gives no upper limit), repeated up to `colors_min`; without
  configured colours the mode's initial colours, or white when those are all
  black (OpenRGB's `colors.resize(n)` default). `set-mode` and the GUI
  write the seeded colours into the choice they show and store. Parameters
  that `ModeInfo::check_choice` rejects are clamped or ignored as before and
  reported as warnings (`ModesReport::warnings`, `ApplyReport::warnings`,
  printed by `bootrgb apply` and `apply -n`, shown by the GUI next to apply
  errors), together with members of a `mode` object or `zone_modes` entry
  this version does not know; those are kept in `DeviceConfig::mode_extras`
  and written back on save, like unknown top-level keys.
  The boot path (`config::apply_found` with `resend_saved = false`,
  `bootrgb apply` without `--force`) leaves an
  entry alone whose configured device or zone mode has `AUTOMATIC_SAVE`
  (`config::saved_modes`): the firmware already keeps that mode, and
  sending it again would rewrite flash or an onboard profile at every
  boot. It is reported in `ApplyReport::modes_skipped`.
- **Never** port `DeviceSaveMode()`, `SaveMode()`, "save to device/flash/
  profile/onboard memory" commands or anything behind
  `MODE_FLAG_MANUAL_SAVE`. Where OpenRGB marks a mode
  `MODE_FLAG_AUTOMATIC_SAVE` (the firmware itself stores every change), keep
  the flag: front ends warn and hold back live writes for such modes.
- No new writes during detection. Modes that OpenRGB cannot set on Linux
  (Windows-only paths) are left out and said so in the module header.
- Unit tests: `assert!(check_modes(&modes).is_empty())` for every mode list
  a driver can build (per model or firmware variant, and every zone list).
  For at least the first mode with each parameter kind (speed,
  brightness, direction, mode colours, random colours, per-LED colours),
  compare the bytes `set_mode` sends through the driver's mock transport
  with what the OpenRGB code path sends.

Porting example (ENE-style register protocol):

```rust
fn modes(&self) -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", 0xFF).with_per_led_colors(),
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Static", MODE_STATIC).with_per_led_colors(),
        ModeInfo::new("Breathing", MODE_BREATHING)
            .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
            .with_per_led_colors()
            .with_random_colors(),
        ModeInfo::new("Spectrum Cycle", MODE_SPECTRUM_CYCLE)
            .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
    ]
}

fn set_mode(&mut self, index: usize, settings: &ModeSettings, colors: &[Rgb]) -> Result<(), Error> {
    let mode = self.modes().get(index).cloned().ok_or_else(|| Error::unsupported("no such mode"))?;
    if mode.name == "Direct" {
        return self.set_colors(colors);
    }
    let random = settings.color_mode == ColorMode::Random;
    let mut bus = smbus::lock(&self.bus);
    write_register(&mut bus, self.address, REG_MODE, mode.value as u8)?;
    write_register(&mut bus, self.address, REG_SPEED, settings.speed as u8)?;
    write_register(&mut bus, self.address, REG_DIRECTION, (settings.direction == Direction::Left) as u8)?;
    write_register(&mut bus, self.address, REG_RANDOM, random as u8)?;
    if settings.color_mode == ColorMode::PerLed {
        write_effect_colors(&mut bus, self.address, colors)?;
    }
    write_register(&mut bus, self.address, REG_APPLY, APPLY_VALUE) // APPLY, never SAVE
}
```

### Device ids (`id` module)

Ids are the configuration keys and must be stable across boots and
independent of enumeration order (no `/dev/i2c-N`, no `hidrawN`):

| Scheme | Built with | Example |
|---|---|---|
| `smbus:<adapter name>:0x<addr>` | `id::smbus(&adapter.info, addr)` | `smbus:SMBus PIIX4 adapter port 0 at 0b00:0x71` |
| `i2c-pci:<ven>:<dev>:<subven>:<subdev>:0x<addr>` | `id::i2c_pci(&adapter.info, addr)` | `i2c-pci:10de:2b85:19da:1761:0x4b` |
| `hid:<vid>:<pid>:<serial or port path>` | `HidDeviceInfo::stable_id()` | `hid:046d:c08b:A1B2C3D4E5F6`, `hid:048d:5711:usb-0000:0d:00.0-6` |
| `usb:<vid>:<pid>:<serial or port path>` | `UsbDeviceInfo::stable_id()`, `id::usb()` | `usb:0cf2:7750:usb-0000:0d:00.0-6.2` |
| `serial:<vid>:<pid>:<serial or bus id>` | `UsbSerialPort::stable_id()`, `id::serial()` | `serial:1209:2201:1-2.3` |
| `net:<driver>:<address>` | `id::net()` | `net:govee:192.168.1.50` |
| `superio:0x<port>` | `id::superio()` | `superio:0x2e` |

Use `smbus:` for chipset/board SMBus devices (DRAM, motherboard SMBus
controllers) and `i2c-pci:` for devices matched by PCI ids (graphics cards).

Some ported drivers still build driver-specific ids that `id::parse`
returns as `Other` (so `wait_for_devices` treats them as present at once):

| Prefix | Drivers | Example |
|---|---|---|
| `lifx:<ip>` | `lifx` | `lifx:192.168.1.60` |
| `nanoleaf:<serial or ip:port>` | `nanoleaf` | `nanoleaf:S19124C8036` |
| `hue:<unique id>` or `hue:<bridge ip>:<light>` | `philips_hue` | `hue:00:17:88:01:02:03:04:05-0b` |
| `e131:<destination>:<start universe>:<start channel>` | `e131` | `e131:10.0.0.2:5:1` |
| `ddp:<ip>:<port>` | `ddp` | `ddp:192.168.1.70:4048` |
| `dmx:<serial port>` | `dmx` | `dmx:/dev/ttyUSB0` |
| `fanbus:<serial port>:0x<addr>` | `fanbus` | `fanbus:/dev/ttyUSB0:0x01` |
| `sysfs:<name>`, `sysfs-led:<led>`, `platform:<name>` | `asus_tuf_laptop`, `valve_steam_machine`, `linux_led`, `asus_faustus` | `sysfs:asus-nb-wmi:kbd_backlight` |
| `scsi:<wwid>`, `nvme:<serial>` | `ene_storage`, `seagate_firecuda` | `nvme:S6B0NG0R123456` |
| `debug:<kind>:<n>` | `debug_devices` | `debug:device:0` |

`DetectContext::claim` keys are not device ids: drivers also claim
`tty:<port>` and `arctic:<path>` so that two serial drivers do not open the
same port.
If one driver finds two devices that would share an id, it appends `#2`,
`#3`, ... in detection order. `detect()` drops any later device whose id is
already taken and logs it.

### Drivers and detection

```rust
pub trait Driver: Sync {
    fn name(&self) -> &'static str;
    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>>;
    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> { None }
}

impl DetectContext {
    pub fn new(dry_run: bool) -> DetectContext;                        // enumerates the system
    pub fn with_parts(adapters: Vec<Adapter>, hid: Vec<HidDeviceInfo>, dmi: DmiInfo, dry_run: bool) -> DetectContext;
    pub fn adapters(&self) -> &[Adapter];                              // opened I2C adapters
    pub fn unopened_adapters(&self) -> &[(AdapterInfo, String)];
    pub fn hid_devices(&self) -> &[HidDeviceInfo];
    pub fn dmi(&self) -> &DmiInfo;
    pub fn set_config(&mut self, config: &Config);                    // endpoints and settings of the loaded file
    pub fn endpoints(&self, driver: &str) -> &[Value];                 // `endpoints.<driver>`, empty if none
    pub fn settings(&self, driver: &str) -> Option<&Value>;            // `settings.<driver>`
    pub fn is_claimed(&self, resource: &str) -> bool;
    pub fn hid_device_claimed(&self, node: &HidDeviceInfo) -> bool;    // any hidraw node of the same USB device claimed
    pub fn spd(&mut self, adapter_index: usize) -> &[SpdSlot];        // cached per adapter
    pub fn claim(&mut self, resource: impl Into<String>) -> bool;      // false = already claimed
    pub fn log(&mut self, message: impl AsRef<str>);                   // prefixed "<driver>: "
    pub fn messages(&self) -> &[String];
    pub dry_run: bool,
}

pub fn detect::detect(ctx: &mut DetectContext, drivers: &[Box<dyn Driver>]) -> Vec<Box<dyn Device>>;
pub fn drivers::all() -> Vec<Box<dyn Driver>>;                        // detection order
pub fn drivers::enabled(disabled: &[String]) -> Vec<Box<dyn Driver>>;
pub fn drivers::names() -> Vec<&'static str>;
pub fn detect::detect_each(ctx, drivers, found: impl FnMut(&mut [Box<dyn Device>])) -> Vec<Box<dyn Device>>; // per-driver callback, panics isolated
pub fn bootrgb_core::detect_configured(dry_run: bool, config: &Config, exclude_shared_buses: Option<&str>) -> (Vec<Box<dyn Device>>, Vec<String>);
pub fn bootrgb_core::detect_configured_each(dry_run, config, exclude_shared_buses, found) -> (Vec<Box<dyn Device>>, Vec<String>);
impl DetectContext { pub fn exclude_shared_buses(&mut self, reason: &str); pub fn shared_buses_excluded(&self) -> bool; }
pub fn config::apply_found(config: &Config, devices: &mut [Box<dyn Device>]) -> ApplyReport; // no `missing`
pub const drivers::PERSISTENT_WRITE_DRIVERS: &[&str];                 // devices that store every write
```

`Driver::name()` is unique, `snake_case`, normally the module name (a
module exporting several drivers uses `<module>_<variant>`). Users disable
drivers by this name.

Detection rules:

- Match exactly what OpenRGB matches: the same buses (`IF_DRAM_SMBUS`,
  `IF_MOBO_SMBUS`, PCI vendor/device/subsystem ids, `port_id`), the same
  addresses, the same HID vendor/product/interface/usage page/usage, the
  same SPD JEDEC ids and memory types, the same DMI board names.
- Stay read-only up to positive identification wherever OpenRGB allows it.
  Where OpenRGB's detection itself writes (ENE remapping from 0x77, a HID
  "get firmware version" request, ...), keep exactly its conditions, never
  widen them, document them in the module header, and skip state-changing
  writes when `ctx.dry_run` is set (register-pointer writes needed to read
  identification registers are fine).
- Call `ctx.claim()` before creating a device (`"i2c-<N>:0x<addr>"` for
  SMBus, the hidraw path for HID) and skip the device when it returns false.
- Clone `ctx.adapters()` (cheap: `Arc`s) before iterating if you need
  `ctx.spd()` or `ctx.log()` inside the loop.
- Report problems with `ctx.log()`, never print, never panic on hardware
  errors. Return what was found.
- The OpenRGB GUI may run at the same time and talk to the same devices;
  open hidraw nodes shared (plain `open`), keep transactions short.

### Safety enforced in the core (do not work around it)

- `Bus` selects addresses with `I2C_SLAVE`, never `I2C_SLAVE_FORCE`, so
  addresses owned by kernel drivers report `EBUSY`.
- On DIMM buses (`AdapterInfo::is_dram_smbus()`), `Bus` refuses 0x50-0x57
  (SPD hubs) and 0x48-0x4F (DDR5 PMICs). `DetectContext::spd(index)` opens
  0x48-0x4F (`Bus::set_pmic_protection(false)`) only when the SPD data of
  that adapter is non-empty and shows nothing newer than DDR4; ASUS Aura
  boards at 0x4E/0x4F need that. SPD data only comes from the `spd` module.
- On all other buses, `Bus` refuses data writes (send byte, byte/word/block
  writes, `i2c_write`) to 0x50-0x57 when that address or 0x50 holds an EDID
  EEPROM (read-only check: 512 bytes read sequentially, header searched at
  any rotation, cached per address) or has a bound kernel client. GPU
  adapters include the display DDC buses and many monitor EEPROMs are not
  write-protected.
- `DetectContext::exclude_shared_buses` (used while OpenRGB runs by the
  CLI's dry runs and the GUI) drops all I2C adapters; Super I/O drivers
  must return nothing when `shared_buses_excluded()` is true.
- Raw `I2C_RDWR` transfers (`Bus::i2c_read`, `Bus::i2c_write`) are refused
  for addresses with a bound kernel driver.
- `spd` reads the kernel's `spd5118`/`ee1004` sysfs `eeprom` files first.
  Only when no kernel I2C client exists for any of 0x50-0x57 on the bus and
  it is not a dry run, it falls back to OpenRGB's DDR4 page-select reads.
  Raw DDR5 MR11 writes are never done.

### SMBus (`smbus`)

```rust
pub struct AdapterInfo {
    pub number: u32, pub name: String, pub dev_path: PathBuf,
    pub pci_vendor: u16, pub pci_device: u16,
    pub pci_subsystem_vendor: u16, pub pci_subsystem_device: u16,
    pub port_id: u16,                 // OpenRGB port_id (PIIX4 / NVIDIA / AMDGPU port)
}
impl AdapterInfo {
    pub fn is_dram_smbus(&self) -> bool; pub fn is_mobo_smbus(&self) -> bool;
    pub fn matches_pci(&self, vendor: u16, device: u16, subsystem_vendor: u16, subsystem_device: u16) -> bool;
    pub fn pci_ids(&self) -> String; pub fn open(&self) -> io::Result<Bus>;
}
pub struct Adapter { pub info: AdapterInfo, pub bus: SharedBus }
pub type SharedBus = Arc<Mutex<Bus>>;
pub fn lock(bus: &SharedBus) -> BusGuard<'_>; // mutex + flock on /dev/i2c-N
pub fn enumerate_adapters() -> Vec<AdapterInfo>;

impl Bus {   // all return io::Result
    pub fn open(path: &Path, protect_dimms: bool) -> io::Result<Bus>;
    pub fn functionality(&mut self) -> io::Result<c_ulong>;
    pub fn write_quick(&mut self, address: u8, read: bool);
    pub fn read_byte(&mut self, address: u8) -> io::Result<u8>;
    pub fn write_byte(&mut self, address: u8, value: u8);
    pub fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8>;
    pub fn write_byte_data(&mut self, address: u8, command: u8, value: u8);
    pub fn read_word_data(&mut self, address: u8, command: u8) -> io::Result<u16>;
    pub fn write_word_data(&mut self, address: u8, command: u8, value: u16);
    pub fn read_block_data(&mut self, address: u8, command: u8) -> io::Result<Vec<u8>>;
    pub fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]);
    pub fn read_i2c_block_data(&mut self, address: u8, command: u8, length: usize) -> io::Result<Vec<u8>>;
    pub fn write_i2c_block_data(&mut self, address: u8, command: u8, bytes: &[u8]);
    pub fn i2c_read(&mut self, address: u8, buffer: &mut [u8]);   // OpenRGB i2c_read_block
    pub fn i2c_write(&mut self, address: u8, bytes: &[u8]);       // OpenRGB i2c_write_block
    pub fn kernel_driver_bound(&self, address: u8) -> bool;
}
```

Enumeration follows OpenRGB `i2c_smbus_linux.cpp`: `i2c-N` entries of
`/sys/bus/i2c/devices`, skipping `DPMST` and adapters without a PCI
ancestor; PCI ids come from the nearest ancestor with `vendor`/`device`.
OpenRGB's word/byte semantics map 1:1 (`i2c_smbus_write_word_data` ->
`write_word_data`, the low byte goes out first).

### HID (`hid`)

```rust
pub struct HidUsage { pub page: u16, pub usage: u16 }
pub struct HidDeviceInfo {
    pub path: PathBuf, pub sysfs_path: PathBuf, pub bus_type: u16,
    pub vendor_id: u16, pub product_id: u16, pub interface_number: Option<u8>,
    pub serial: String, pub name: String, pub manufacturer: String, pub product: String,
    pub physical_path: String, pub usages: Vec<HidUsage>,
}
impl HidDeviceInfo {
    pub fn matches(&self, vendor_id: u16, product_id: u16) -> bool;
    pub fn has_usage(&self, page: u16, usage: u16) -> bool;
    pub fn has_usage_page(&self, page: u16) -> bool;
    pub fn has_serial(&self) -> bool; pub fn port_path(&self) -> &str;
    pub fn stable_id(&self) -> String; pub fn location(&self) -> String;
    pub fn open(&self) -> io::Result<HidDevice>;
}
pub fn enumerate() -> Vec<HidDeviceInfo>;
pub fn parse_usages(descriptor: &[u8]) -> Vec<HidUsage>;

impl HidDevice {
    pub fn open(path: &Path) -> io::Result<HidDevice>;
    pub fn write(&mut self, data: &[u8]) -> io::Result<usize>;                 // data[0] = report id
    pub fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>; // 0 = timeout
    pub fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;  // data[0] = report id
    pub fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize>; // buffer[0] = report id
    pub fn get_input_report(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}
```

There is one `HidDeviceInfo` per hidraw node; `usages` lists every usage
pair hidapi would report for it (hidapi creates one `hid_device_info` per
pair). OpenRGB's `REGISTER_HID_DETECTOR_IPU(vid, pid, interface, page,
usage)` therefore becomes `info.matches(vid, pid) && info.interface_number
== Some(interface) && info.has_usage(page, usage)`; `_PU` drops the
interface check, `_I` drops the usage check. Bluetooth/I2C HID devices have
`interface_number == None`.

### SPD and DMI

```rust
pub struct SpdSlot {
    pub address: u8, pub memory_type: u8, pub jedec_id: u16, pub part_number: String,
    pub manufacturer_data: Vec<u8>, pub source: SpdSource,
}
impl SpdSlot { pub fn is_ddr4(&self) -> bool; pub fn is_ddr5(&self) -> bool; pub fn manufacturer_byte(&self, index: usize) -> u8 }
pub fn spd::read_slots(adapter: &AdapterInfo, bus: &SharedBus, allow_raw: bool) -> Vec<SpdSlot>;
pub fn spd::jedec_vendor_name(jedec_id: u16) -> Option<&'static str>;
pub fn spd::memory_type_name(memory_type: u8) -> &'static str;
// constants: spd::JEDEC_* (OpenRGB JedecIdentifier), spd::SPD_DDR4_SDRAM, spd::SPD_DDR5_SDRAM, ...
pub struct DmiInfo { pub board_vendor: String, pub board_name: String, pub product_name: String }
```

`jedec_id` uses OpenRGB's encoding, so `spd::JEDEC_GSKILL == 0x044C` etc.
OpenRGB's `REGISTER_I2C_DRAM_DETECTOR(name, fn, jedec, type)` becomes: for
each adapter index with `is_dram_smbus()`, take `ctx.spd(index)`; OpenRGB
uses the memory type of the last occupied slot for the bus
(`DetectionManager.cpp`, `dram_type` is overwritten by every valid slot), so
require `slots.last().memory_type == type` and pass the slots with a
matching `jedec_id` to the detection code. On a real bus all slots have the
same type.

### Configuration (`config`)

File format, schema version 1 (unknown top-level keys are kept on load and written back on save):

```json
{
  "version": 1,
  "devices": [
    { "id": "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x71", "name": "G.Skill DDR5 DRAM",
      "enabled": true, "colors": ["00ff00"], "zone_sizes": [] },
    { "id": "i2c-pci:10de:2b85:19da:1761:0x4b", "name": "ZOTAC GAMING GeForce RTX 5090 SOLID OC",
      "enabled": true, "colors": ["ff0000"], "zone_sizes": [], "options": { "lighting_source": "card" },
      "mode": { "name": "Breathing", "speed": 2, "color_mode": "per-led" } },
    { "id": "hid:048d:5711:usb-0000:0d:00.0-6", "name": "X870 AORUS ELITE WIFI7",
      "enabled": true, "colors": ["0000ff"], "zone_sizes": [],
      "mode": { "name": "Color Cycle", "speed": 1 },
      "zone_modes": [null, { "name": "Static", "colors": ["ffffff"] }] }
  ],
  "disabled_drivers": ["wooting"],
  "enabled_drivers": [],
  "endpoints": { "nanoleaf": [{ "ip": "192.168.1.50", "port": 16021, "auth_token": "..." }] },
  "settings": { "qmk": { "devices": [] } }
}
```

- `colors`: one colour per LED, zones concatenated; fewer colours than LEDs
  repeat the last one, extra ones are ignored; empty = leave the device as
  it is.
- `zone_sizes`: empty, or one LED count per zone; entries for zones that
  cannot be resized are ignored.
- `options`: left out when empty; wanted values of the device's
  `DeviceOption`s (strings). An unknown key or value is reported as a
  failure of that device, but its colours are still sent.
- `mode`: left out when unset; `{"name", "speed", "brightness",
  "direction", "color_mode", "colors"}` with everything but `name`
  optional (`ModeChoice`). `config::apply_modes` looks the name up with
  `find_mode` in `Device::modes()`, turns the choice into settings with
  `ModeInfo::settings` (clamped, defaults filled in) and calls `set_mode`
  with the per-LED `colors` (white for every LED when `colors` is empty).
  An unknown name is a failure of that device (`unknown mode `X`; modes:
  A, B, ...`) and the colours go out through `set_colors` instead. Without
  `mode`, `set_colors` exactly as before (nothing when `colors` is empty).
- `zone_modes`: left out when empty; one entry per zone, `null` for zones
  that follow the device. Run after the device mode with that zone's slice
  of the per-LED colours, unless the device mode has
  `REQUIRES_ENTIRE_DEVICE` (reported in `modes_skipped`). An unknown name
  or zone is a failure; the other zones still run.
- `disabled_drivers`: `Driver::name()`s that are not run. A missing key
  means `drivers::DEFAULT_DISABLED` (`wooting`, `corsair_commander_core`, `corsair_icue_link`, `arctic` and `skydimo_serial`; see README.md); new
  configurations list them explicitly.
- `enabled_drivers`: default-disabled drivers the user switched on. A
  driver is off when it is in `disabled_drivers`, or in `DEFAULT_DISABLED`
  and not in `enabled_drivers` (so older files with `[]` keep Wooting off).
- `endpoints`: per driver name, a list of devices the driver cannot
  discover (network lamps, serial LED strips); read with
  `DetectContext::endpoints(name)`. Known gap: the stage-2 network and
  serial drivers still read their own older shapes (see README.md); only
  `elgato_keylight` and `nanoleaf` use `endpoints.<driver>`. A malformed
  `endpoints` or `settings` section is kept verbatim in `extra` instead of
  failing the whole file.
- `settings`: per driver name, one free-form value; read with
  `DetectContext::settings(name)`.
- `bootrgb sync` copies the user file byte for byte (after checking that
  it parses), so sections of newer versions survive.

```rust
pub struct DeviceConfig { pub id: String, pub name: String, pub enabled: bool, pub colors: Vec<Rgb>, pub zone_sizes: Vec<usize>,
                          pub options: Vec<(String, String)>, pub mode: Option<ModeChoice>, pub zone_modes: Vec<Option<ModeChoice>> }
impl DeviceConfig { pub fn new(id, name, colors: Vec<Rgb>) -> DeviceConfig; pub fn colors_for(&self, led_count: usize) -> Vec<Rgb>;
                    pub fn zone_mode(&self, zone) -> Option<&ModeChoice>; pub fn set_zone_mode(&mut self, zone, Option<ModeChoice>) }
pub struct Config { pub devices: Vec<DeviceConfig>, pub disabled_drivers, pub enabled_drivers: Vec<String>, pub endpoints, pub settings, pub extra: Vec<(String, Value)> }
impl Config {
    pub fn parse(text: &str) -> Result<Config, Error>; pub fn to_json(&self) -> String; pub fn to_value(&self) -> Value;
    pub fn load(path: &Path) -> Result<Config, Error>;
    pub fn save(&self, path: &Path) -> Result<(), Error>;           // atomic, creates the directory
    pub fn device(&self, id: &str) -> Option<&DeviceConfig>; pub fn device_mut(&mut self, id: &str) -> Option<&mut DeviceConfig>;
    pub fn set_device(&mut self, device: DeviceConfig); pub fn is_driver_disabled(&self, name: &str) -> bool;
    pub fn set_driver_enabled(&mut self, name: &str, enabled: bool); pub fn effective_disabled_drivers(&self) -> Vec<String>;
    pub fn endpoints(&self, driver: &str) -> &[Value]; pub fn settings(&self, driver: &str) -> Option<&Value>;
}
pub fn config::apply(config: &Config, devices: &mut [Box<dyn Device>]) -> ApplyReport;  // resize zones, options, then apply_modes
pub struct ApplyReport { pub applied, pub disabled, pub missing, pub unconfigured: Vec<String>, pub failed: Vec<(String, Error)>,
                         pub options_set: Vec<String>, pub skipped: Vec<(String, String)>,
                         pub modes_set: Vec<String>,                  // "<id>: mode = Breathing", "<id> zone 1: mode = Static"
                         pub modes_skipped: Vec<(String, String)> }   // ("<id> zone 1", reason): whole-device mode
pub fn config::apply_modes(device: &mut dyn Device, entry: &DeviceConfig) -> ModesReport;  // one device: mode or colours, then zone modes
pub struct ModesReport { pub sent: bool, pub mode: Option<String>, pub zone_modes: Vec<(usize, String)>,
                         pub skipped: Vec<(usize, String)>, pub errors: Vec<Error> }
pub fn config::mode_json(choice: &ModeChoice) -> String;  // compact JSON as stored under "mode"
impl ModeInfo { pub fn check_choice(&self, choice: &ModeChoice) -> Vec<String> }  // strict check for front ends (no clamping)
pub fn config::wait_for_devices(config: &Config, timeout: Duration) -> Vec<String>;  // ids still missing
pub fn config::system_config_path() -> PathBuf;          // /etc/bootrgb/config.json (boot)
pub fn config::user_config_path() -> Option<PathBuf>;    // $XDG_CONFIG_HOME/bootrgb/config.json or ~/.config/... (GUI)
pub fn config::user_config_path_in(home: &Path) -> PathBuf;
pub fn config::write_atomically(path: &Path, text: &str) -> Result<(), Error>;
```

The GUI edits the user configuration; `bootrgb sync` (dinit service
`bootrgb-sync`, at boot and at shutdown, as root) copies it to
`/etc/bootrgb/config.json`, which `bootrgb apply` reads at the next boot.

### OpenRGB import (`openrgb`)

```rust
pub struct OpenRgbController {
    pub name, vendor, description, version, serial, location: String, pub device_type: i64,
    pub active_mode: Option<usize>, pub modes: Vec<OpenRgbMode>, pub zones: Vec<OpenRgbZone>, pub colors: Vec<Rgb>,
}
impl OpenRgbController {
    pub fn active_mode_name(&self) -> Option<&str>;
    pub fn effective_colors(&self) -> Vec<Rgb>;            // black when the active mode is "Off"
    pub fn i2c_location(&self) -> Option<(String, u8)>;    // "I2C: <adapter> (/dev/i2c-N), address 0xNN"
    pub fn hid_path(&self) -> Option<&str>;                // "HID: /dev/hidrawN"
    pub fn zone_sizes(&self) -> Vec<usize>;
}
pub fn openrgb::parse_profile(text: &str) -> Result<Vec<OpenRgbController>, Error>;
pub fn openrgb::import(profile: &str, drivers: &[Box<dyn Driver>]) -> Result<Import, Error>;
pub struct Import { pub config: Config, pub skipped: Vec<String> }
```

A driver adds its mapping in its own `Driver::import_openrgb`: recognise the
controller by OpenRGB's controller name (and location), build the same id
`detect()` would build, use `effective_colors()` and, for resizable zones,
`zone_sizes()`. A HID mapping resolves `hid_path()` on the running system
(`hid::enumerate()`, then `stable_id()`), since hidraw numbers can change.
Return `None` when the device cannot be resolved.

### Errors

```rust
pub enum Error { Io { context: String, source: io::Error }, Unsupported(String), Protocol(String), Config(String), NotFound(String) }
impl Error { pub fn io(context, source) -> Error; pub fn unsupported(msg) -> Error; pub fn protocol(msg) -> Error; pub fn config(msg) -> Error }
impl From<io::Error> for Error
```

## Driver modules (binding layout)

`crates/bootrgb-core/src/drivers/mod.rs` declares every module and the
detection order; it is shared and must not be edited by driver authors. Each
author changes **only** `drivers/<name>.rs` (and may add a
`drivers/<name>/` directory with submodules declared from that file).
Every module exports `pub fn drivers() -> Vec<Box<dyn Driver>>`.

All 13 modules are implemented. "Hardware" says whether detection has run
against a real device (`bootrgb list --dry-run`); colour writes of the new
drivers have not been run on hardware yet.

| Order | Module | Kind | Detection-time writes (not in a dry run unless noted) | Hardware | OpenRGB source |
|---|---|---|---|---|---|
| 1 | `ene` | DRAM | remap from 0x77 (ENE signature required); every register read is a register-pointer word write (command 0x00) plus a byte read (0x81): Micron check 0x1030 (16), version 0x1000 (16), LED count (config byte 2, or 3 on AUMA0-E6K5-0107 and newer), and on AUDA0-E6K5-0101 the 8 channel bytes 0x1C13-0x1C1A for the Mode 14 (Double Fade) check (OpenRGB reads the whole table 0x1C00-0x1C3F; a failed read means no Mode 14) | detected, colours tested (ramrgb) | `ENESMBusController` |
| 2 | `corsair_dram` | DRAM | selector writes 0x61/0x21 to read the id, also in a dry run | no device | `CorsairDRAMController` |
| 3 | `crucial` | DRAM | remap from 0x27 (full Crucial signature required) | no device | `CrucialController` |
| 4 | `gigabyte_fusion2_dram` | DRAM | quick write + 0xE1=1 at 0x67 (dry run: quick write only, not identified) | no device | `GigabyteRGBFusion2DRAMController` |
| 5 | `corsair_vengeance` | DRAM (SPD) | quick write probe at 0x58-0x5F/0x18-0x1F | no device | `CorsairVengeanceController` |
| 6 | `hyperx_dram` | DRAM (SPD) | none | no device | `HyperXDRAMController` |
| 7 | `kingston_fury` | DRAM (SPD) | begin/end 0x08=0x53/0x44 (dry run: DDR5 by SPD only, DDR4 skipped) | no device | `KingstonFuryDRAMController` |
| 8 | `patriot_viper` | DRAM (SPD) | quick write probe at 0x77 | no device | `PatriotViperController` |
| 9 | `patriot_viper_steel` | DRAM (SPD) | quick write probe at 0x77 | no device | `PatriotViperSteelController` |
| 10 | `tforce_xtreem` | DRAM (SPD) | remap from 0x77, quick-write probes | no device | `TForceXtreemController` |
| 11 | `zotac_blackwell` | GPU (I2C, PCI ids) | none; the 5090 SOLID OC phantom adapter is skipped | detected | `ZotacBlackwellGPUController` |
| 12 | `gigabyte_fusion2_usb` | motherboard (HID) | `CC 60` info query, also in a dry run | detected | `GigabyteRGBFusion2USBController` |
| 13 | `logitech_hidpp20` | mouse etc. (HID++) | none (feature queries only) | detected | `LogitechHIDPP20Controller` (OpenRGB 1.1 drives the G502 HERO with `LogitechLightspeedController`, see below) |

OpenRGB 1.1 registers the G502 HERO (046d:c08b) and the other
`WIRED_PIDS_LEFT_TO_HIDPP20` devices with `DetectLogitechWired` (the legacy
`LogitechLightspeedController` / `RGBController_LogitechLightspeed`) and the
unified `DetectLogitechHIDPP20` detectors last; bootrgb drives them with
the unified HID++ 2.0 controller (`RGBController_LogitechHIDPP20`) for
colours and modes. Its detection only reads.

Each module header documents its exact detection conditions, write
sequences and deviations from OpenRGB. One driver carries a large data
table in a submodule: `gigabyte_fusion2_usb/layouts.rs` (549 board layouts,
generated from OpenRGB, GPL-2.0-only, see the top of this file).

The order mirrors OpenRGB: plain SMBus detectors (ENE first, because its
remapping moves modules off 0x77), Super I/O (DMI-gated), SPD-matched DRAM,
PCI-matched I2C devices, HID and USB devices (`logitech` before
`logitech_hidpp20`, `asus_aura_core_laptop` before `asus_aura_core`), other
local devices (sysfs, serial, usbfs, SCSI/NVMe), network devices, and last
the generic `hid_lamp_array`, which skips every USB device a vendor driver
already claimed (`DetectContext::hid_device_claimed`), so the X870 IT5711
is not listed twice.

Stage 2 added 186 driver modules (199 modules registering 268 drivers, see
`drivers/mod.rs`); the table above lists only the stage-1 drivers. The full
list of families, generated from `drivers::all()` in detection order, is in
`README.md` ("Supported hardware"). `wooting`, `corsair_commander_core`, `corsair_icue_link`, `arctic` and `skydimo_serial` exist but are disabled by
default (`drivers::DEFAULT_DISABLED`). The generic `hid_lamp_array` driver
gives its devices the id `<hid id>#lamparray`, so an entry made for a
vendor driver is never applied through LampArray.

Detection-time traffic of stage-2 drivers worth knowing (all reads unless
noted; the lighting-modes review added no detection-time write to any
driver):

- `qmk`: the QMK OpenRGB protocol revision 9 sends one read-only
  `GET_ENABLED_MODES` (`GET_IS_MODE_ENABLED`) request per mode of OpenRGB's
  revision 9 list (42 requests, plus one version, one device info and one
  LED info request per LED), because `modes()` may not do I/O; OpenRGB 1.1
  sends the same. Revisions B to E send one `GET_ENABLED_MODES` request.
- `msi_gpu_v1`: one read of register 0x22 instead of the constructor's
  mode, speed, brightness and colour reads; nothing is written.
- `jginyue_usb_v2`: two read-only HID requests (`01 0F` status, then
  `01 11 <header>` per header); the serial port is opened only by the
  first `set_colors`.
- `gigabyte_fusion2_smbus`: one SMBus quick write to 0x68.
- `robobloq_light_strip`: device info request `0x82` only.
- `holtek_a070`: none (its Static mode report is sent by `set_colors`, not
  by detection).

Detection runs at boot, so it must stay fast on machines where most
families are absent. `detect()` logs every driver that takes 100 ms or
more (`<driver>: detection took N ms`, shown by `bootrgb list -v`).
On one test machine a full `list --dry-run` takes about 3.9 s, of which
about 2.8 s is `logitech_hidpp20_wireless` probing a G522 Centurion dongle
whose headset does not answer through the bridge (the first sub-device
request uses `POLICY_FIRST_CONTACT`, ~2 s, instead of OpenRGB's
`POLICY_RELIABLE`, ~6 s); without the dongle it is about 1.1 s.

## The ENE driver as a reference

`drivers/ene.rs` shows the expected shape: protocol helpers as free
functions over `&mut Bus`, a private `Driver` struct, a private `Device`
struct holding a `SharedBus` clone, `detect()` that locks the bus for each
register sequence, claims `i2c-<N>:0x<addr>`, reads SPD for the vendor name,
logs through `ctx.log()`, and `import_openrgb()` for the "ENE DRAM"
controllers. Its module header documents where it deviates from OpenRGB
(all deviations are stricter):

- remapping writes through 0x77 only when 0x77 carries the ENE signature
  (OpenRGB only checks that 0x77 answers);
- modules are only moved to 0x70-0x76 and only 0x70-0x77 is scanned
  (OpenRGB continues with 0x4F, 0x66, 0x67, 0x39-0x3D for more modules);
- no remapping in a dry run;
- unknown controller versions are skipped.

## GUI (`crates/bootrgb-gtk`)

gtk4 0.11 (`v4_24`) and libadwaita 0.9 (`v1_10`), app id
`org.bootrgb.BootRGB`, `#![forbid(unsafe_code)]`.

| Module | Purpose |
|---|---|
| `model` | GUI-independent state: per-device base colours, brightness, on/off, modes, "All devices" membership, dirty tracking, conversion to `DeviceConfig` (unit tested). Off keeps the modes: the device gets black through `set_colors` (which ends them), On sends them again. The boot entry of an Off device is black without modes, as before modes existed; its modes go to `gtk-state.json`. An entry with modes but no colours is sent without colours, so the modes run with white LEDs as in `bootrgb apply` |
| `gui_state` | `~/.config/bootrgb/gtk-state.json`: the GUI-only extras (brightness, on/off, base colours, and the `mode`/`zone_modes` of an Off device in the configuration's format); `config.json` always holds the final colours |
| `worker` | the `bootrgb-devices` thread that owns all `Device`s and does every hardware and file access; requests (colours, device mode, zone modes) are coalesced per device (about 100 ms; 2 s for `PERSISTENT_WRITE_DRIVERS` and for modes in `config::saved_modes`). Each request becomes a `DeviceConfig` and goes through `config::resize_zones` and `config::apply_modes`, the same code as `bootrgb apply`: errors become `ApplyFailed`, warnings come with `Applied` |
| `processes` | detects a running `openrgb` process for the warning banner, and a running `bootrgb apply` (the boot service) |
| `strings` | every user-visible string |
| `ui/effect` | the Effect group: the device's and its zones' modes, with only the controls (speed, brightness, direction, colour mode, mode colours) the chosen mode offers, and the `AUTOMATIC_SAVE` warning. Mode colours start from the device's colours (`ModeInfo::seed_choice`) and are stored explicitly; while the device is Off the group shows its kept modes insensitive |
| `ui/` | window, sidebar (`AdwSidebar`), device and "All devices" pages, widgets. The window subscribes to logind's `PrepareForSleep` on the system bus; after waking it waits at least 2 s and until no `bootrgb apply` runs (at most 40 s), then detects again, because USB devices come back with new device nodes |

The UI thread talks to the worker through `std::sync::mpsc` (requests) and
`async-channel` (events). The GUI detects with `dry_run = false`, like
`bootrgb apply`, and writes colours only when the user changes something.
Data files (desktop entry, AppStream metadata, icon) are in
`crates/bootrgb-gtk/data` and installed by `install.sh`.

## CLI and services

- `bootrgb apply [-c FILE] [-w SECONDS] [-n] [-f]`: waits (default 10 s)
  for the buses/hidraw nodes of the enabled devices, detects with the
  configured `disabled_drivers`, applies. Entries with an `AUTOMATIC_SAVE`
  mode are left alone unless `--force`. Default file `/etc/bootrgb/config.json`.
- `bootrgb list [-n] [-v]`: id, name, vendor, kind, driver, location,
  zones, options, `modes:` (names) and one `zone N (name) modes:` line per
  zone with zone modes; `-v` adds each mode's parameters.
- `bootrgb modes ID [-n]`: every mode of one device with speed range (slow
  to fast), brightness range, directions, colour modes, mode-colour count
  and initial values, `REQUIRES_ENTIRE_DEVICE` and a warning for
  `AUTOMATIC_SAVE`; then the zone modes.
- `bootrgb set-mode ID NAME [--zone N] [--speed N] [--brightness N]
  [--direction D] [--color-mode M] [--colors RRGGBB[,RRGGBB...]] [-n] [-f]`
  and `bootrgb set-mode ID --clear [--zone N]`: like `set-option` (detects
  with every driver, refused while OpenRGB runs unless `--force`, `-n`
  prints what would be sent, never edits a configuration file). The mode
  and its parameters are checked strictly against the detected device
  (`ModeInfo::check_choice`). The device's configured entry (from `-c` or
  `/etc/bootrgb/config.json`) with this mode set (or dropped with
  `--clear`) goes through `config::apply_modes`, so the configured colours
  and other zone modes come along. Refused while the LEDs follow another
  controller, and for `AUTOMATIC_SAVE` modes without `--force`. Prints the
  JSON (`config::mode_json`) to keep the mode. `--zone` takes the zone's
  number or name.
- `bootrgb import-openrgb PROFILE [-o FILE]`.
- `bootrgb sync [-o FILE]`: copies the user's `config.json` (settings from
  `/etc/default/bootrgb`: `BOOTRGB_USER`, default the UID 1000 user); never
  imports OpenRGB profiles.
- `bootrgb profile list|save NAME|load NAME|delete NAME`: the `profiles`
  module (`~/.config/bootrgb/profiles/<name>.json`, names 1-64 characters
  without slashes, control characters, surrounding spaces or a leading
  dot); `load` writes `config.json` and applies it.
- dinit: `bootrgb` (scripted `bootrgb apply`, `depends-on:
  early-devices.target`, `waits-for: early-modules.target`) and
  `bootrgb-sync` (`bootrgb sync` as command and stop-command, `depends-on:
  local.target`).
- elogind: `elogind/system-sleep/bootrgb`, installed to
  `/usr/lib/elogind/system-sleep/`. Devices lose their colours while the
  machine sleeps, so on `post` (after suspend or hibernation) it runs
  `dinitctl restart --no-wait --ignore-unstarted bootrgb`: the boot
  service applies the boot configuration again, without holding up
  resume, and stays off when it is not enabled.
