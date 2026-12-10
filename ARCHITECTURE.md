# bootrgb architecture and driver contract

bootrgb sets the colours of RGB hardware early during boot (dinit service,
before any desktop) and offers a GTK 4 / libadwaita front end that is simpler
than OpenRGB. Device protocols are ported from OpenRGB release 1.1
(GPL-2.0-or-later); bootrgb is GPL-2.0-or-later as well, except
`drivers/gigabyte_fusion2_usb/layouts.rs`, which is derived from OpenRGB's
GPL-2.0-only `GigabyteFusion2USB_Devices.cpp` (so `bootrgb-core` is
`GPL-2.0-or-later AND GPL-2.0-only`, and the binaries are distributable
under GPL-2.0 only). Do not port further GPL-2.0-only OpenRGB files without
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
      "enabled": true, "colors": ["ff0000"], "zone_sizes": [], "options": { "lighting_source": "card" } }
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
- `disabled_drivers`: `Driver::name()`s that are not run. A missing key
  means `drivers::DEFAULT_DISABLED` (`wooting`, `corsair_commander_core`, `corsair_icue_link`, `arctic` and `skydimo_serial`; see README.md); new
  configurations list them explicitly.
- `enabled_drivers`: default-disabled drivers the user switched on. A
  driver is off when it is in `disabled_drivers`, or in `DEFAULT_DISABLED`
  and not in `enabled_drivers` (so 0.2.0 files with `[]` keep Wooting off).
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
pub struct DeviceConfig { pub id: String, pub name: String, pub enabled: bool, pub colors: Vec<Rgb>, pub zone_sizes: Vec<usize> }
impl DeviceConfig { pub fn new(id, name, colors: Vec<Rgb>) -> DeviceConfig; pub fn colors_for(&self, led_count: usize) -> Vec<Rgb> }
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
pub fn config::apply(config: &Config, devices: &mut [Box<dyn Device>]) -> ApplyReport;  // resize zones, then colours
pub struct ApplyReport { pub applied, pub disabled, pub missing, pub unconfigured: Vec<String>, pub failed: Vec<(String, Error)> }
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
| 1 | `ene` | DRAM | remap from 0x77 (ENE signature required) | detected, colours tested (ramrgb) | `ENESMBusController` |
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
| 13 | `logitech_hidpp20` | mouse etc. (HID++) | none (feature queries only) | detected | `LogitechHIDPP20Controller` |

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

Detection runs at boot, so it must stay fast on machines where most
families are absent. `detect()` logs every driver that takes 100 ms or
more (`<driver>: detection took N ms`, shown by `bootrgb list -v`).
On the owner's machine a full `list --dry-run` takes about 3.9 s, of which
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
| `model` | GUI-independent state: per-device base colours, brightness, on/off, "All devices" membership, dirty tracking, conversion to `DeviceConfig` (unit tested) |
| `gui_state` | `~/.config/bootrgb/gtk-state.json`: the GUI-only extras (brightness, on/off, base colours); `config.json` always holds the final colours |
| `worker` | the `bootrgb-devices` thread that owns all `Device`s and does every hardware and file access; requests are coalesced per device (about 100 ms) |
| `processes` | detects a running `openrgb` process for the warning banner |
| `strings` | every user-visible string |
| `ui/` | window, sidebar (`AdwSidebar`), device and "All devices" pages, widgets |

The UI thread talks to the worker through `std::sync::mpsc` (requests) and
`async-channel` (events). The GUI detects with `dry_run = false`, like
`bootrgb apply`, and writes colours only when the user changes something.
Data files (desktop entry, AppStream metadata, icon) are in
`crates/bootrgb-gtk/data` and installed by `install.sh`.

## CLI and services

- `bootrgb apply [-c FILE] [-w SECONDS] [-n]`: waits (default 10 s) for the
  buses/hidraw nodes of the enabled devices, detects with the configured
  `disabled_drivers`, applies. Default file `/etc/bootrgb/config.json`.
- `bootrgb list [-n] [-v]`: id, name, vendor, kind, driver, location,
  zones.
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
