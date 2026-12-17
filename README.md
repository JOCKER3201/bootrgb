# bootrgb

Sets the colours of RGB memory, motherboards, graphics cards and peripherals
early during boot, long before a desktop session or OpenRGB starts, and
comes with a GTK 4 / libadwaita front end that is simpler than OpenRGB.

The boot-time part (`bootrgb`) is a small Rust program without dependencies.
Device protocols are ported from OpenRGB
(https://gitlab.com/CalcProgrammer1/OpenRGB); see `ARCHITECTURE.md` for the
design and the list of drivers.

## Supported hardware

Every driver is a port of the OpenRGB 1.1 controller of the same family.
The driver names are what `disabled_drivers`, `enabled_drivers` and the
GUI's driver list use; one module can register several drivers. The tables
below are generated from the registry (`drivers::all()`), in detection
order, with the first paragraph of each module's documentation.

Besides the static colour per LED (OpenRGB's Direct or Static mode), every
driver offers the hardware lighting modes (effects such as Breathing,
Spectrum Cycle or Wave) that its OpenRGB 1.1 controller has, with OpenRGB's
names and parameters (see "Lighting modes" below). These drivers exist but are disabled by
default (`drivers::DEFAULT_DISABLED`): `wooting`, `corsair_commander_core`, `corsair_icue_link`, `arctic` and `skydimo_serial` (Wootility
drives the same Wooting interface; the Corsair hubs also run fans and pumps and stay in
software mode after detection; the two serial drivers probe every CH340
USB serial port, which resets Arduinos and 3D printers). Switch one on with
`"enabled_drivers": ["<name>"]` or in the GUI. Only the G.Skill DDR5 DRAM
(`ene`), the X870 AORUS ELITE WIFI7 board (`gigabyte_fusion2_usb`), the
RTX 5090 SOLID OC (`zotac_blackwell`) and the G502 HERO (`logitech_hidpp20`)
have been detected on real hardware so far; every other family is ported
from the OpenRGB source and covered by unit tests only.

199 driver modules register 268 drivers, listed in detection order.

### SMBus devices

| Module | Drivers | Devices |
|---|---|---|
| `ene` | `ene` | ENE SMBus RGB controllers on DRAM modules (G.Skill Trident Z5 RGB, T-Force Delta, Geil, ...). |
| `ene_smbus` | `ene_smbus_motherboard`, `ene_smbus_gpu` | ENE (ASUS Aura) SMBus RGB controllers on motherboards and graphics cards, plus the register layer the storage variants (ROG Arion, XPG Spectrix S40G, see `ene_storage`) share. |
| `asrock_smbus` | `asrock_smbus` | ASRock motherboard RGB controllers on the chipset SMBus: "ASR RGB" (firmware 1.x), Polychrome v1 (firmware 2.x) and Polychrome v2 (firmware 3.x). |
| `evga_acx30` | `evga_acx30` | EVGA ACX 30 motherboard LED controller (SMBus, address 0x28); port of OpenRGB's `EVGASMBusController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `corsair_dram` | `corsair_dram` | Corsair DRAM RGB controllers (Vengeance RGB Pro / Pro SL / RS, Dominator Platinum / Titanium, Vengeance DDR5, Shugo) over SMBus. |
| `crucial` | `crucial` | Crucial Ballistix RGB DRAM over SMBus. |
| `gigabyte_fusion2_dram` | `gigabyte_fusion2_dram` | Gigabyte Aorus RGB Fusion 2 DRAM over SMBus. |
| `gigabyte_fusion2_smbus` | `gigabyte_fusion2_smbus` | Gigabyte Aorus RGB Fusion 2 motherboards with an SMBus lighting controller (the pre-IT5711 boards: B450/X470/X399/X299/Z370/B360 AORUS generation). |
| `gigabyte_fusion_smbus` | `gigabyte_fusion_smbus` | Gigabyte motherboards with the first-generation RGB Fusion controller on the chipset SMBus ("Gigabyte RGB Fusion SMBus" in OpenRGB). |

### Super I/O chips

| Module | Drivers | Devices |
|---|---|---|
| `msi_rgb` | `msi_rgb` | MSI "MSI-RGB" motherboards: the single RGB header driven by the Nuvoton NCT6795/NCT6797 Super-IO chip. |
| `gigabyte_superio` | `gigabyte_superio` | Gigabyte "Ambient LED" on ITE IT8620/IT8688 Super I/O chips, the boards whose single RGB header is not driven by RGB Fusion over SMBus or USB. |

### SPD-matched DRAM

| Module | Drivers | Devices |
|---|---|---|
| `corsair_vengeance` | `corsair_vengeance` | Corsair Vengeance RGB, the original single-zone DDR4 modules, over SMBus. |
| `hyperx_dram` | `hyperx_dram` | HyperX Fury / Predator RGB DDR4 modules (Kingston-made, SPD-matched) over SMBus; port of OpenRGB's `HyperXDRAMController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `kingston_fury` | `kingston_fury` | Kingston Fury Beast / Renegade RGB DDR4 and DDR5 modules (SPD-matched) over SMBus; port of OpenRGB's `KingstonFuryDRAMController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `patriot_viper` | `patriot_viper` | Patriot Viper RGB DDR4 modules over SMBus, plus the code shared with the Viper Steel driver (`patriot_viper_steel`). |
| `patriot_viper_steel` | `patriot_viper_steel` | Patriot Viper Steel RGB DDR4 modules over SMBus. |
| `tforce_xtreem` | `tforce_xtreem` | TeamGroup T-Force Xtreem ARGB DDR4 modules over SMBus (an ENE-derived controller with 15 LEDs per module). |

### PCI-matched I2C devices

| Module | Drivers | Devices |
|---|---|---|
| `sapphire_nitro_glow` | `sapphire_nitro_glow_v1`, `sapphire_nitro_glow_v3` | Sapphire Radeon Nitro+, Pure and Toxic graphics cards with the "Nitro Glow" lighting controller (versions 1 and 3), lit through the AMD GPU I2C buses. |
| `evga_turing_gpu` | `evga_turing_gpu` | EVGA GeForce RTX 20 series ("Turing", RGB v2) graphics cards, lit through the NVIDIA I2C adapters. |
| `colorful_turing_gpu` | `colorful_turing_gpu` | Colorful iGame GeForce RTX 2070 SUPER Advanced OC-V graphics cards (RGB controller on the NVIDIA I2C adapter, address 0x50); port of OpenRGB's `ColorfulTuringGPUController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `asrock_gpu` | `asrock_gpu` | ASRock Radeon RX 7000/9000 series graphics cards, lit through the AMD GPU I2C adapters. |
| `zotac_blackwell` | `zotac_blackwell` | ZOTAC GAMING GeForce RTX 50 series graphics cards, lit through the NVIDIA I2C adapters. |
| `msi_gpu` | `msi_gpu_v1`, `msi_gpu_v2` | MSI graphics cards (GeForce GTX 10/16, RTX 20/30/40/50 and Radeon RX 5000/6000/7000 Gaming, Trio, Suprim, Vanguard, ...) lit through the GPU's I2C adapter. |
| `powercolor_gpu` | `powercolor_gpu` | PowerColor Red Devil graphics cards (AMD Radeon RX 5700 to RX 9070 XT), lit through the amdgpu I2C adapters. |
| `zotac_turing_gpu` | `zotac_turing_gpu` | ZOTAC GAMING GeForce RTX 20 series (Turing) graphics cards, lit through the NVIDIA I2C adapters. |
| `evga_ampere_gpu` | `evga_ampere_gpu` | EVGA GeForce RTX 30 series ("Ampere", EVGA "v3" RGB controller) graphics cards over the NVIDIA I2C adapters; port of OpenRGB's `EVGAAmpereGPUController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `gigabyte_fusion2_gpu` | `gigabyte_fusion2_gpu` | Gigabyte / AORUS graphics cards with the RGB Fusion 2 controller (NVIDIA GeForce RTX 20 to 50 series and AMD Radeon RX 6000 to 9000 series) over the GPU's I2C adapters; port of OpenRGB's `GigabyteRGBFusion2GPUController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `gigabyte_fusion2_blackwell_gpu` | `gigabyte_fusion2_blackwell_gpu` | Gigabyte RGB Fusion 2 "Blackwell" graphics cards (GeForce RTX 50 and Radeon RX 9000 series), lit through the GPU's I2C adapter. |
| `palit_gpu` | `palit_gpu_v1`, `palit_gpu_v2` | Palit, Gainward, PNY XLR8 and NVIDIA reference graphics cards with Palit's RGB controllers, lit through the NVIDIA I2C adapters. |
| `galax_gpu` | `galax_gpu` | GALAX and KFA2 GeForce RTX graphics cards, lit through the NVIDIA I2C adapters. |
| `zotac_v2_gpu` | `zotac_v2_gpu` | ZOTAC GAMING GeForce RTX 30 and 40 series graphics cards ("ZOTAC V2" controller), lit through the NVIDIA I2C adapters. |
| `pny_epic_x_gpu` | `pny_epic_x_gpu` | PNY GeForce RTX 50 series "ARGB Epic-X" graphics cards, lit through the NVIDIA I2C adapters. |
| `asus_aura_gpu` | `asus_aura_gpu` | ASUS ROG STRIX / AREZ STRIX / TUF graphics cards with the Aura GPU controller (GeForce GTX 10 to RTX 20 series, one TUF RTX 3060 Ti and Radeon RX 400 to RX 5700 XT cards). |
| `gigabyte_fusion_gpu` | `gigabyte_fusion_gpu` | Gigabyte graphics cards with the RGB Fusion GPU controller (GeForce GTX 10 series to RTX 40 series), lit through the NVIDIA I2C adapters. |
| `evga_gp102` | `evga_gp102` | EVGA GeForce GTX 10 series (GP102/GP104) graphics cards with the EVGA LED controller, lit through the NVIDIA I2C adapters. |
| `manli_gpu` | `manli_gpu` | MANLI GeForce RTX 4090 Gallardo, lit through the NVIDIA I2C adapter. |
| `pny_lovelace_gpu` | `pny_lovelace_gpu` | PNY GeForce RTX 40 series (XLR8 VERTO and UPRISING) graphics cards, lit through the NVIDIA I2C adapters. |
| `evga_pascal` | `evga_pascal` | EVGA GeForce GTX 10 series (Pascal) cards with the "RGB v1" controller, lit through the NVIDIA I2C adapters. |
| `colorful_gpu` | `colorful_gpu` | Colorful iGame GeForce RTX graphics cards (RTX 30, 40 and 50 series), lit through the NVIDIA I2C adapters. |

### NVIDIA graphics cards through NVAPI

| Module | Drivers | Devices |
|---|---|---|
| `nvidia_illumination` | `nvidia_illumination` | NVIDIA "Illumination" graphics cards (Founders Edition and a few partner models), driven through NVAPI. |

### HID and USB devices

| Module | Drivers | Devices |
|---|---|---|
| `alienware_keyboard` | `alienware_keyboard` | Alienware AW410K and AW510K keyboards (USB, Alienware/Primax vendor id 0x04F2): per-key direct lighting. |
| `gigabyte_fusion2_usb` | `gigabyte_fusion2_usb` | Gigabyte RGB Fusion 2 USB motherboard lighting (ITE IT8297, IT5702, IT5711, IT82950 and the GC-USB card) over hidraw. |
| `cherry_keyboard` | `cherry_keyboard` | Cherry keyboards with per-key RGB (MX BOARD, G80-3000N, MV BOARD, ...) over USB HID. |
| `logitech` | `logitech_g213`, `logitech_g815`, `logitech_g915`, `logitech_glightsync`, `logitech_g203l`, `logitech_g600`, `logitech_g933`, `logitech_x56`, `logitech_lightspeed`, `logitech_hidpp20_wireless` | Logitech devices outside `logitech_hidpp20`, ported from OpenRGB 1.1 `Controllers/LogitechController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `logitech_hidpp20` | `logitech_hidpp20` | Logitech HID++ 2.0 devices with the zone lighting features 0x8070 (ColorLedEffects) and 0x8071 (RGBEffects), wired over USB: G502 HERO and the other wired Lightspeed/HERO mice, zone-lit keyboards, speakers. |
| `razer` | `razer`, `razer_argb`, `razer_kraken`, `razer_kraken_v3`, `razer_kraken_v4`, `razer_hanbo` | Razer Chroma devices: keyboards, laptops, mice, keypads, mouse mats, headsets, speakers, docks, the Chroma Addressable RGB Controller, the Kraken headset families and the Hanbo Chroma AIO cooler. |
| `cooler_master` | `cooler_master_keyboard_v1`, `cooler_master_keyboard_v2`, `cooler_master_argb`, `cooler_master_argb_gen2_a1`, `cooler_master_rgb`, `cooler_master_small_argb`, `cooler_master_mouse`, `cooler_master_mm711`, `cooler_master_mm712`, `cooler_master_mp750`, `cooler_master_gpu`, `cooler_master_monitor`, `cooler_master_gd160` | Cooler Master USB lighting over hidraw: ARGB and RGB LED controllers (ARGB, ARGB Gen 2 A1 / A1 V2 / A1 Mini, Small ARGB, RGB), MasterMouse mice (MM530, MM711, MM712, MM720, MM730), MP750 mouse pads, AMD Radeon RX 6000 reference cards with Cooler Master lighting, the GM27-FQS and GM34-CWQ ARGB monitors, the GD160 desk and the MasterKeys / SK / CK / MK keyboards. |
| `asus_aura_usb` | `asus_aura_usb_mainboard`, `asus_aura_usb_keyboard`, `asus_aura_usb_tuf_keyboard`, `asus_aura_usb_mouse`, `asus_aura_usb_mouse_gen1`, `asus_aura_usb_mousemat`, `asus_aura_usb_monitor`, `asus_aura_usb_headset_stand`, `asus_aura_usb_cooler`, `asus_aura_usb_ally` | ASUS Aura USB devices (vendor id 0x0B05): motherboard and AURA Terminal controllers, ROG Strix LC / Ryuo / Ryujin coolers, keyboards, mice, mousemats, monitors, headset stands and the ROG Ally. |
| `lian_li` | `lian_li_uni_hub`, `lian_li_universal_screen`, `lian_li_uni_hub_sl`, `lian_li_uni_hub_al`, `lian_li_uni_hub_sl_v2`, `lian_li_uni_hub_sl_infinity`, `lian_li_strimer_l_connect`, `lian_li_ga2_trinity` | Lian Li fan hubs, cable strips, the Galahad II Trinity AIO and the Universal Screen. |
| `steelseries` | `steelseries` | SteelSeries mice, headsets, mousemats and keyboards over hidraw. |
| `roccat` | `roccat` | Roccat (and Turtle Beach branded Roccat) mice, keyboards, mouse mats and headsets over USB HID. |
| `lenovo` | `lenovo_legion`, `lenovo_legion_gen7_8`, `lenovo_4zone`, `lenovo_k500`, `lenovo_k510`, `lenovo_m300` | Lenovo lighting: the Legion laptop keyboards with the ITE 0x048D controller (Y740 up to Legion 7 Gen 10), the 4-zone Legion 5 / IdeaPad keyboards, and the Legion K500 and K510 keyboards and the M300 mouse. |
| `msi_motherboard` | `msi_motherboard` | MSI Mystic Light motherboards (USB HID), the 112-, 162-, 185- and 761-byte controller generations. |
| `sinowealth` | `sinowealth` | Sinowealth-based mice and keyboards (USB vendor id 0x258A): Glorious Model O / D (wired and wireless), Everest GT-100, ZET Fury Pro, Genesis Xenon 200, Genesis Thor 300 and the 0x010C keyboards (AULA F75 / F87 Pro / F99, Kreo Swarm, LEOBOG Hi75C Pro, Redragon K686 Eisa Pro). |
| `hyperx_keyboard` | `hyperx_keyboard` | HyperX (Kingston and HP) keyboards over hidraw: Alloy Elite, Alloy Elite 2, Alloy FPS RGB, Alloy Origins, Alloy Origins 60/65, Alloy Origins Core, Eve 1800 and Origins 2 65. |
| `corsair_peripheral` | `corsair_peripheral`, `corsair_peripheral_k55_pro_xt`, `corsair_peripheral_k65_mini` | Corsair USB peripherals of the older "CUE" protocol generation: the K55/K65/K68/K70/K95/Strafe RGB keyboards, the Glaive, Harpoon, Ironclaw, M65, Nightsword, Scimitar and Sabre mice, the MM800 RGB Polaris mousemat and the ST100 RGB headset stand, plus the K55 RGB PRO XT and K65 Mini keyboards, which speak their own protocols. |
| `corsair_peripheral_v2` | `corsair_peripheral_v2` | Corsair peripherals that speak the "V2" protocol over USB: K55, K57, K60, K70, K95 and K100 keyboards, Dark Core, Harpoon, Ironclaw, Katar, M55, M65, M75 and Scimitar mice (wired, and behind Slipstream receivers) and the MM700 mousemats. |
| `asus_aura_core` | `asus_aura_core_laptop`, `asus_aura_core` | ASUS Aura Core USB lighting: the ROG laptop keyboards and the GA15DH desktop, all vendor id 0x0B05, over hidraw feature reports. |
| `mountain_keyboard` | `mountain_keyboard` | Mountain Everest keyboards (HID). |
| `evision_keyboard` | `evision_keyboard` | EVision "V1" RGB keyboards (Redragon, Glorious, Ajazz, Tecware and many other brands built on the Sonix 0C45 and EVision 320F controllers) over hidraw. |
| `evision_v2_keyboard` | `evision_v2_keyboard` | EVision "V2" RGB keyboards over hidraw: the BYGG CSB-ICL01 (`320F:5041`) and the Endorfy Omnis (`3299:0012`). |
| `evga_usb` | `evga_usb_keyboard`, `evga_usb_mouse`, `evga_usb_x12` | EVGA USB peripherals over hidraw: the Z15 and Z20 keyboards, the X20 mouse (wired and through its USB receiver) and the X12 mouse. |
| `royuan_keyboard` | `royuan_keyboard` | ROYUAN-based keyboards (USB vendor id 0x3151): Akko 3068B Plus, Skyloong GK68HE Pro, Epomaker TH80 Pro (cable and dongle) and Attack Shark K86. |
| `hyperx_mouse` | `hyperx_mouse` | HyperX Pulsefire mice (Surge, FPS Pro, Core, Dart, Raid, Haste) over hidraw. |
| `jginyue_usb_v2` | `jginyue_usb_v2` | JGINYUE motherboards with the "Internal USB Controller V2": up to eight ARGB headers (two strip headers, five fan headers) driven over USB. |
| `fnatic_streak` | `fnatic_streak` | Fnatic Streak, miniStreak and Streak65 keyboards over hidraw. |
| `corsair_lighting_node` | `corsair_lighting_node` | Corsair Lighting Node family: Lighting Node Core and Pro, Commander Pro, LS100 Lighting Kit, LT100, 1000D Obsidian and SPEC OMEGA RGB (USB HID, vendor id 0x1B1C), with two RGB headers (LED strips, HD/SP/ML fans) per device. |
| `asus_legacy_usb` | `asus_legacy_usb_cerberus`, `asus_legacy_usb_sagaris`, `asus_legacy_usb_strix_claw` | ASUS legacy USB RGB devices: the Cerberus Mech keyboard, the Sagaris GK1100 keyboard and the ROG Strix Claw mouse. |
| `lightsalt` | `lightsalt` | Light&Salt keyboards and keypads (0483:5750, USB interface 1, usage page 1 usage 0). |
| `msi_monitor` | `msi_monitor` | MSI gaming monitors with the "MSI Gaming Controller" USB interface (rear LEDs of the MAG, MPG and Optix families). |
| `wooting` | `wooting` | Wooting analog keyboards (One, Two, Two LE/HE, 60HE family, 80HE, UwU RGB) over hidraw: legacy V1 firmware, V2 firmware and V2.12+ ("V3") firmware. |
| `cougar` | `cougar_keyboard`, `cougar_revenger_st` | Cougar lighting: the 700K EVO keyboard and the Revenger ST mouse, both over hidraw. |
| `realtek_bridge` | `realtek_bridge` | Realtek USB-to-SSD bridge controllers (RTL9220, RTL9201, RTL9210) with an addressable LED strip, driven through the bridge's HID-to-SCSI interface. |
| `nzxt_hue2` | `nzxt_hue2` | NZXT Hue 2 family: Hue 2, Hue 2 Ambient, Smart Device V2, RGB Controller, RGB & Fan Controller (2 and 6 channel variants), NZXT motherboard controllers and the Kraken X3 / 2024 Elite pump heads. |
| `asrock_polychrome_usb` | `asrock_polychrome_usb` | ASRock Polychrome USB motherboard controllers (vendor 0x26CE): the RGB controller on Polychrome boards and the ASRock Deskmini addressable LED strip controller. |
| `alienware` | `alienware` | Dell G Series / Alienware laptop LED controllers (USB 187c:0550 and 187c:0551). |
| `realtek_argb` | `realtek_argb` | Realtek USB ARGB controllers (RTL9209 "HID to SCSI" bridge, USB `0BDA:9209`) that drive up to five addressable RGB groups, found on several vendors' ARGB hubs and cases. |
| `zalman_zsync` | `zalman_zsync` | Zalman Z Sync LED hub (USB `1C57:7ED0`): eight addressable RGB channels, protocol of the Corsair Lighting Node Pro with eight channels. |
| `thermaltake_riing` | `thermaltake_riing`, `thermaltake_riing_quad`, `thermaltake_riing_trio` | Thermaltake Riing fan controllers: the original Riing hub (PIDs 0x1FA5-0x1FB5), the Riing Quad (0x2260-0x2270, 0x232B) and the Riing Trio (0x2135-0x213F, 0x2141-0x2145). Vendor id 0x264A. |
| `winbond_gaming_keyboard` | `winbond_gaming_keyboard` | Winbond gaming keyboards (USB 0416:B23C): the Pulsar PCMK barebones, the KT108/KT87 boards sold under many names, and the Hator Rockfall and Skyfall. |
| `clevo_keyboard` | `clevo_keyboard_ite8291`, `clevo_keyboard_ite829x` | Clevo laptop per-key RGB keyboards on ITE 8291 (048d:600b) and ITE 829x (048d:8910) controllers, over hidraw. |
| `keychron_keyboard` | `keychron_keyboard` | Keychron K3 V2 optical RGB keyboard (USB id 05ac:024f, as OpenRGB registers it) over hidraw. |
| `gaizhonggai` | `gaizhonggai` | GaiZhongGai open-hardware keyboards, key pads, a dial, a "Cololight" style light board and WS2812 RGB hubs (USB vendor id 0x3061). |
| `creative` | `creative` | Creative Sound BlasterX G6 (USB DAC / sound card with a lit logo). |
| `drgb` | `drgb` | DRGB LED controllers (DeepRGB, Airgoo, NEEDMAX, JPU, YICO): USB boxes that drive up to 36 addressable LED channels. |
| `das_keyboard` | `das_keyboard` | Das Keyboard Q4 RGB, Q5 RGB and Q5S RGB (Metadot). |
| `robobloq_light_strip` | `robobloq_light_strip` | Robobloq monitor light strips (USB 1A86:FE07), the strip that sits on the back of a monitor and sync-lights its surroundings. |
| `srgbmods` | `srgbmods_pico`, `srgbmods_led_controller_v1` | SRGBmods addressable LED controllers: the Raspberry Pi Pico LED Controller (2 channels, up to 512 LEDs each) and the LED Controller v1 (1 channel, up to 800 LEDs). |
| `gigabyte_aorus_laptop` | `gigabyte_aorus_laptop` | Gigabyte AORUS laptop keyboards and backlights (USB 0414:7a3f, 7a42, 7a43, 7a44; AORUS 17X and 15BKF) over hidraw. |
| `msi_keyboard` | `msi_keyboard_1565`, `msi_keyboard_mystic_light_64` | MSI Mystic Light keyboards over hidraw: the MS-1565 keyboard (four lighting zones) and the 64-byte "Mystic Light 64" keyboards MS-1562, MS-1563 and MS-1564 (one lighting zone, for example the GL66 laptop). |
| `zet_keyboard` | `zet_keyboard` | ZET Blade Optical keyboard (USB 2ea8:2125) over hidraw. |
| `amd_wraith_prism` | `amd_wraith_prism` | AMD Wraith Prism cooler (USB 2516:0051, the RGB-controlling USB cable). |
| `thrustmaster_sol` | `thrustmaster_sol` | Thrustmaster Sol-R, Sol F16 and Sol F18 joysticks (USB 044F). |
| `a4tech` | `a4tech_b820r`, `a4tech_mouse` | A4Tech Bloody peripherals: the B820R keyboard and the W60 Pro, W70 Max, W90 Max and W90 Pro mice and the MP 50RS mouse mat. |
| `gamesir` | `gamesir` | GameSir Nova 2 Lite game controllers (wired and wireless dongle). |
| `corsair_commander_core` | `corsair_commander_core` | Corsair Commander Core, Core 2-6 and Core XT (iCUE LINK-less fan and AIO pump controllers, USB HID). |
| `patriot_viper_mouse` | `patriot_viper_mouse` | Patriot Viper V550 mouse (USB, Sonix based). |
| `gigabyte_castor3` | `gigabyte_castor3` | Gigabyte AORUS WATERFORCE X II 360 AIO coolers (Castor3 USB HID controller, VID 0x0414 PID 0x7A5E): the LED ring on the pump head, which the fans' lighting follows. |
| `gigabyte_aorus_pc_case` | `gigabyte_aorus_pc_case` | Gigabyte AORUS PC cases with a Holtek lighting controller (AORUS C300 GLASS, VID 0x1044 PID 0x7A30): one RGB zone for the whole case. |
| `nollie` | `nollie` | Nollie addressable RGB controllers (32/16/8/1 channel and 28 series, also with the OS2 firmware and the OS2_1 composite devices), including the Prism8. |
| `alienware_monitor` | `alienware_monitor_aw3225qf`, `alienware_monitor_aw3423dwf` | Alienware monitors with a lit logo, number and power button (AW3225QF and AW3423DWF) over hidraw. |
| `jginyue_internal_usb` | `jginyue_internal_usb` | JGINYUE motherboards with the internal USB ARGB controller (two addressable RGB headers) over hidraw. |
| `luxafor` | `luxafor` | Luxafor Flag USB notification light over hidraw. |
| `msi_vigor` | `msi_vigor` | MSI Vigor GK30 keyboard (USB id 0DB0:0B30), six lighting zones with a seven-colour palette. |
| `viewsonic` | `viewsonic_qg`, `viewsonic_qc` | ViewSonic Elite gaming monitors with RGB lighting: XG270QG, XG271QG and XG270QC. |
| `vsg_mintaka` | `vsg_mintaka` | VSG Mintaka keyboard (USB id 05AC:0256, ISO Spanish layout, 62 keys). |
| `nzxt_hue1` | `nzxt_hue1` | NZXT Hue 1 (Smart Device V1, USB 1E71:1714) over hidraw: Hue+ LED strips (10 LEDs each) or Aer RGB fans (8 LEDs each) on its single channel. |
| `witmod_keyboard` | `witmod_keyboard` | Witmod platform keyboards (GK8110 87-key and GK8120 104-key boards, resold as Dark Project KD87A/KD104A, Red Square Keyrox TKL Classic and others) over hidraw. |
| `aoc_keyboard` | `aoc_keyboard` | AOC GK500 keyboards (104 keys, per-key RGB) over hidraw. |
| `msi_optix` | `msi_optix` | MSI Optix MAG274QRF monitor back-side lighting (12 LEDs) over hidraw. |
| `red_square_keyrox` | `red_square_keyrox` | Red Square Keyrox TKL keyboards (87 keys, per-key RGB) over hidraw. |
| `valkyrie_keyboard` | `valkyrie_keyboard` | Valkyrie VK99 and VK99 Pro keyboards (per-key RGB) over hidraw. |
| `corsair_icue_link` | `corsair_icue_link` | Corsair iCUE LINK System Hub (USB 0x1B1C:0x0C3F) and the iCUE LINK devices on its chain: fans, AIO coolers, pump caps, and so on. |
| `edifier_halo` | `edifier_halo` | Edifier Halo PixelBar speaker (USB, vendor id 0x2D99, product id 0xA106): the ambient light bar and the pixel display colour. |
| `msi_laptop` | `msi_laptop` | MSI laptop SteelSeries RGB devices: per-key keyboard (KLC), lightbar and logo (ALC) of the Raider A18 HX, Raider 18 HX AI and Raider GE68HX. |
| `nzxt_kraken` | `nzxt_kraken` | NZXT Kraken X2 series (X42/X52/X62/X72, vendor id 0x1E71, product id 0x170E) and Kraken M2 (0x1715) AIO coolers: the logo and the 8-LED ring. |
| `cryorig_h7_quad_lumi` | `cryorig_h7_quad_lumi` | CRYORIG H7 Quad Lumi CPU cooler (NZXT vendor id 0x1E71, product 0x1712). |
| `sony_gamepad` | `sony_gamepad` | Sony DualShock 4 and DualSense (and DualSense Edge) gamepads: the light bar and, on the DualSense, the five player LEDs. |
| `trust` | `trust` | Trust GXT 114 and GXT 180 gaming mice. |
| `corsair_hydro_platinum` | `corsair_hydro_platinum` | Corsair Hydro Platinum, Pro XT and Elite AIO coolers over hidraw: the CPU block ring and, on the models that have one, the RGB fan header. |
| `gigabyte_aorus_cpu_cooler` | `gigabyte_aorus_cpu_cooler` | Gigabyte AORUS ATC800 CPU cooler (fan ring and top cap) over hidraw. |
| `holtek` | `holtek_a070`, `holtek_a1fa` | Holtek-based RGB peripherals: the A070 "USB Gaming Mouse" and the A1FA mousemat, both over hidraw feature reports. |
| `thermaltake_poseidon_zrgb` | `thermaltake_poseidon_zrgb` | Thermaltake Poseidon Z RGB keyboard over hidraw feature reports. |
| `ducky_keyboard` | `ducky_keyboard` | Ducky RGB keyboards (Shine 7 / One 2 RGB and One 2 RGB TKL) over HID. |
| `oks_keyboard` | `oks_keyboard` | OKS Optical Axis RGB keyboards over HID. |
| `hp_omen_30l` | `hp_omen_30l` | HP Omen 30L desktop lighting (USB HID 103c:84fd). |
| `corsair_hydro_pro` | `corsair_hydro_pro` | Corsair Hydro PRO RGB liquid coolers (Asetek, USB 1b1c: H100i PRO RGB 0c15, H115i PRO RGB 0c13, H150i PRO RGB 0c12): the pump head's RGB LED. |
| `acer_nitro_hid` | `acer_nitro_hid` | Acer Nitro laptop keyboard backlight and extra LED (ENEK embedded controller, USB HID 0cf2:5130). |
| `turtle_beach_kp7` | `turtle_beach_kp7` | Turtle Beach Command Series KP7 keypad (USB HID 10f5:503a, interface 4). |
| `mnt_reform` | `mnt_reform` | MNT Reform and MNT Pocket Reform keyboards (per-key RGB over a raw HID output report). |
| `xpg_summoner` | `xpg_summoner` | XPG Summoner gaming keyboard (per-key RGB over hidraw). |
| `lg_monitor` | `lg_monitor` | LG UltraGear monitors with a rear LED ring (48 LEDs), over hidraw. |
| `hyte_mousemat` | `hyte_mousemat` | HYTE CNVS mousemat (50 LEDs), over its USB CDC ACM serial port. |
| `hyperx_quadcast2` | `hyperx_quadcast2` | HyperX QuadCast 2 S microphone over hidraw. |
| `intel_arc_a770le` | `intel_arc_a770le` | Intel Arc A770 Limited Edition lighting (a Cooler Master controller on the card's USB header) over hidraw. |
| `aoc_mouse` | `aoc_mouse` | AOC GM500 gaming mouse (logo and scroll wheel) over hidraw. |
| `hyperx_microphone` | `hyperx_microphone` | HyperX QuadCast S and DuoCast microphones (top and bottom ring). |
| `hyte_keyboard` | `hyte_keyboard` | HYTE Keeb TKL keyboard (keys and space bar underglow) over hidraw. |
| `ionico` | `ionico` | PCSpecialist Ionico-II-17 laptop lighting (four-zone keyboard and the 22-LED front light bar, both ITE controllers) over hidraw. |
| `obins_annepro2` | `obins_annepro2` | Obins Lab Anne Pro 2 keyboard over hidraw. |
| `areson_mouse` | `areson_mouse` | Areson-chip mice (USB 25A7:xxxx): ZET GAMING Edge Air Pro and Edge Air Elit, each wired and wireless, and the Redragon M914 NIX, wired and wireless. |
| `clevo_lightbar` | `clevo_lightbar` | Clevo laptop lightbar (ITE 8291 rev 0.03, USB 048D:7001) over hidraw. |
| `instant_mouse` | `instant_mouse` | Mice with the Instant Microelectronics RGB chip (USB 30FA:xxxx): Advanced GTA 250, Anko KM43243952 and KM43277483, Ant Esports GM600. |
| `redragon_mouse` | `redragon_mouse` | Redragon mice with the 16-byte feature report protocol (USB 04D9:xxxx): M711 Cobra, M715 Dagger, M716 Inquisitor, M908 Impact, M602 Griffin, M808 Storm, M801 Sniper, M810 Taipan, M987 Reaping, M921 Azzinoth and M711-FPS-1 Cobra FPS. |
| `aoc_mousemat` | `aoc_mousemat` | AOC AGON AMM700 RGB mousemat. |
| `dark_project` | `dark_project` | Dark Project KD3B V2 keyboard (full size, ANSI layout, 87 LEDs). |
| `ek_loop_connect` | `ek_loop_connect` | EK-Loop Connect (EK Water Blocks) addressable RGB controller. |
| `sayo_device` | `sayo_device` | SayoDevice E1 knob (underglow LED). |
| `wushi_l50` | `wushi_l50` | Wushi L50 / JSAUX RGB docking station. |
| `dream_cheeky` | `dream_cheeky` | Dream Cheeky Webmail Notifier (USB HID), one RGB LED; port of OpenRGB's `DreamCheekyController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `laview_technology` | `laview_technology` | Laview Technology mice, sold as Glorious (Model I, wired); port of OpenRGB's `LaviewTechnologyController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `lenovo_motherboard` | `lenovo_motherboard` | Lenovo (Legion) motherboard RGB over USB HID with two LEDs, the CPU fan zone and the rear fan zone; port of OpenRGB's `LenovoMotherboardController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `skydimo_hid` | `skydimo_hid` | Skydimo SK0902 7x7 LED matrix (USB HID), a headset stand; port of OpenRGB's `SkydimoHIDController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `gigabyte_aorus_mouse` | `gigabyte_aorus_mouse` | Gigabyte Aorus M2 mouse (Holtek controller, USB feature reports). |
| `hyperx_mousemat` | `hyperx_mousemat` | HyperX RGB mouse mats: Fury Ultra, Pulsefire Mat and Pulsefire Mat RGB Mouse Pad XL (USB, feature reports). |
| `lego_dimensions_toypad` | `lego_dimensions_toypad` | LEGO Dimensions Toypad base (Logic3, USB), three lit pads. |
| `skyloong_gk104pro` | `skyloong_gk104pro` | Skyloong GK104 Pro keyboard (USB, full-size ANSI, per-key lighting). |
| `tecknet` | `tecknet` | Tecknet M008 gaming mouse (logo LED), USB 04D9:FC05. |
| `n5312a` | `n5312a` | N5312A optical mouse chip (ANT Esports KM540, Marvo M115 and other mice with this chip), USB 4E53:5406. |
| `nzxt_mouse` | `nzxt_mouse` | NZXT Lift mouse, USB 1E71:2100. |
| `thingm_blink` | `thingm_blink` | ThingM blink(1) mk2 USB LED, 27B8:01ED. |
| `asus_monitor` | `asus_monitor` | ASUS ROG monitors with Aura lighting and the ROG Aura Monitor Light Bar, driven over their USB HID lighting collection. |
| `elgato_stream_deck` | `elgato_stream_deck` | Elgato Stream Deck MK.2 (15 LCD keys), used as a 15-LED colour pad. |
| `lexip_mouse` | `lexip_mouse` | Lexip Np93 ALPHA gaming mouse. |
| `madcatz_cyborg` | `madcatz_cyborg` | MadCatz (Saitek) Cyborg Gaming Light, a USB ambient light. |
| `msi_3zone` | `msi_3zone` | MSI 3-zone laptop keyboards (SteelSeries based, USB 1770:FF00). |
| `nvidia_esa` | `nvidia_esa` | NVIDIA ESA (Enthusiast System Architecture) USB lighting, as built into the Dell XPS 730x case. |
| `qmk` | `qmk` | QMK keyboards over the QMK raw HID interface (usage page 0xFF60, usage 0x61): the QMK OpenRGB protocol, VialRGB and Keychron's RGB extension. |

### Other local devices (sysfs, serial, raw USB, storage)

| Module | Drivers | Devices |
|---|---|---|
| `asus_faustus` | `asus_faustus` | ASUS TUF laptop keyboard backlight through the out-of-tree `faustus` kernel driver (sysfs attributes under `/sys/devices/platform/faustus/kbbl`). |
| `asus_tuf_laptop` | `asus_tuf_laptop` | ASUS TUF laptop keyboard backlight through the kernel's `asus-nb-wmi` LED class device (`asus::kbd_backlight`). |
| `valve_steam_machine` | `valve_steam_machine` | Valve Steam Machine front LED bar, through the kernel's `leds-valve` driver (sysfs, `/sys/class/leds/valve-leds[N]`). |
| `linux_led` | `linux_led` | Linux sysfs LEDs (`/sys/class/leds`): RGB LEDs of phones, boards and laptops, either three single-colour LEDs or one multicolour LED. |
| `ene_storage` | `ene_rog_arion`, `ene_xpg_spectrix_s40g` | ENE RGB controllers in storage devices: the ASUS ROG Strix Arion enclosure (SCSI pass-through) and the XPG Spectrix S40G NVMe drive (NVMe admin pass-through). Ported from OpenRGB's `ROGArionDetect.cpp`, `XPGSpectrixS40GDetect_Linux.cpp` and the matching `ENESMBusInterface_*` classes (release 1.1, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). The register layer and the colour writes are those of `ene_smbus`. |
| `nzxt_hue_plus` | `nzxt_hue_plus` | NZXT Hue+ (USB CDC serial, VID 0x04D8 PID 0x00DF): two addressable RGB channels of up to 40 LEDs each. |
| `skydimo_serial` | `skydimo_serial` | Skydimo serial LED devices (monitor, TV and desk backlight strips with a CH340 USB serial bridge). |
| `dygma_raise` | `dygma_raise` | Dygma Raise split keyboard over its USB serial port (Focus protocol); port of OpenRGB's `DygmaRaiseController` (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). |
| `hyte_nexus` | `hyte_nexus` | HYTE Nexus devices (THICC Q60 liquid cooler, Nexus Portal NP50) over their USB CDC-ACM serial port. |
| `arctic` | `arctic` | Arctic 4-channel RGB controller (USB serial bridge, 4 single-colour LED strip channels). |
| `seagate_firecuda` | `seagate_firecuda` | Seagate FireCuda HDD lighting (the LED strip of the drive) over SCSI generic. |
| `philips_ambx` | `philips_ambx` | Philips amBX gaming lights (two lights and a three-part wall washer) over raw USB. |
| `corsair_hydro2` | `corsair_hydro2` | Corsair H100i v2 AIO cooler (pump head LED) over raw USB. |
| `blinkytape` | `blinkytape` | BlinkyTape USB LED strips (Blinkinlabs), USB 1D50:605E, driven over the USB serial port. |
| `fanbus` | `fanbus` | FanBus fan controllers on a serial port. |
| `serial_led_strip` | `serial_led_strip` | Serial, UDP and I2C LED strips (Arduino and similar controllers) that speak the Keyboard Visualizer, Adalight, TPM2 or "basic I2C" protocol. |
| `dmx` | `dmx` | DMX512 fixtures driven through an OpenDMX-style USB serial interface (FTDI and compatible adapters that expose one DMX universe as a serial port). |

### Network and virtual devices

| Module | Drivers | Devices |
|---|---|---|
| `kasa_smart` | `kasa_smart` | TP-Link Kasa Smart colour bulbs and light strips (KL1xx, KL4xx, ...), controlled over the local network. |
| `philips_hue` | `philips_hue` | Philips Hue lights through the bridge's REST API (API v1 over HTTP). |
| `govee` | `govee` | Govee Wi-Fi lighting devices, driven through Govee's LAN API (UDP, JSON). |
| `lifx` | `lifx` | LIFX bulbs, light strips and beams over the LAN protocol (UDP 56700). |
| `philips_wiz` | `philips_wiz` | Philips Wiz smart bulbs, controlled over the local network (UDP). |
| `nanoleaf` | `nanoleaf` | Nanoleaf light panels (Light Panels/Aurora NL22, Canvas NL29, Shapes NL42, Lines NL59, 4D Screen Mirror NL69) over the local network. |
| `ddp` | `ddp` | DDP (Distributed Display Protocol) LED controllers over UDP, for example WLED, xLights or Falcon controllers. |
| `elgato_keylight` | `elgato_keylight` | Elgato Key Light over the network. |
| `e131` | `e131` | E1.31 (sACN, ANSI streaming ACN) LED controllers and strips, sent as UDP datagrams. |
| `yeelight` | `yeelight` | Yeelight Wi-Fi colour bulbs and strips over the LAN control protocol (JSON over TCP port 55443). |
| `elgato_lightstrip` | `elgato_lightstrip` | Elgato Light Strip, controlled over its HTTP API on the network. |
| `espurna` | `espurna` | Espurna firmware RGB lights (ESP8266 bulbs and controllers) over their HTTP API. |
| `debug_devices` | `debug_devices` | Virtual debug devices for development and tests of front ends. They talk to no hardware: colours are kept in memory only. |

### Generic HID LampArray (last)

| Module | Drivers | Devices |
|---|---|---|
| `hid_lamp_array` | `hid_lamp_array` | HID LampArray devices (HID Usage Page 0x59, "Lighting and Illumination"), the standard lighting interface of keyboards, mice and other peripherals; port of OpenRGB's `HIDLampArrayController` (GPL-2.0-only; OpenRGB takes the report descriptor walk from hidapi, whose notice applies to that part, https://gitlab.com/CalcProgrammer1/OpenRGB). |

## Usage

```
bootrgb list [-n] [-v]           show the detected devices and their ids
bootrgb apply [-c FILE] [-n]     set the colours from /etc/bootrgb/config.json
bootrgb import-openrgb PROFILE.json [-o FILE]
                                 build a configuration from an OpenRGB profile
bootrgb set-option ID KEY VALUE [-n]
                                 change a device option right away
bootrgb modes ID                 show a device's lighting modes (hardware
                                 effects) and their parameters
bootrgb set-mode ID NAME [--zone N] [--speed N] [--brightness N]
        [--direction D] [--color-mode M] [--colors RRGGBB[,RRGGBB...]] [-n]
                                 run a lighting mode right away
bootrgb set-mode ID --clear [--zone N] [-n]
                                 back to the configured colours (or, with
                                 --zone, to the device mode on that zone)
bootrgb detect-leds ID           ask a device for the LED counts of its
                                 headers (ARGB Gen2), print them and show
                                 the configured colours again
bootrgb sync [-o FILE]           copy the user's configuration to
                                 /etc/bootrgb/config.json (as root)
```

`-n` (dry run) writes nothing that changes device state: no address
remapping, no options, no modes and no colours. `-v` prints detection
messages and, for `list`, the parameters of every mode. See
`config.example.json` for the configuration format and `bootrgb --help` for
all options.

## Configuration

- `/etc/bootrgb/config.json`: read by `bootrgb apply` during boot.
- `~/.config/bootrgb/config.json` (or `$XDG_CONFIG_HOME/bootrgb/`): edited
  by the GUI.
- Keys (see `config.example.json` and `ARCHITECTURE.md`):
  - `devices`: per device id (as `bootrgb list` shows it) `enabled`,
    `colors` (one hex colour per LED, the last one repeats),
    `zone_sizes` (LED counts of resizable zones), `options` (wanted
    values of device settings, see below), `mode` and `zone_modes`
    (lighting modes, see below).
  - `disabled_drivers`: drivers that are not run. A missing key means
    the default-disabled list above.
  - `enabled_drivers`: default-disabled drivers that are switched on.
  - `endpoints`: per driver, the devices it cannot discover by itself
    (network lamps, serial LED strips), e.g.
    `"endpoints": {"elgato_keylight": [{"ip": "192.168.1.50"}]}`. Known
    gap: so far only `elgato_keylight` and `nanoleaf` read this key; the
    other network and serial drivers still read the configuration shape
    documented at the top of their module (`network.<driver>`, top-level
    `ddp`/`lifx`/`e131_devices`, `philips_hue.json`, ...). The GUI's
    "Network devices" page therefore only offers `elgato_keylight`.
  - `settings`: one free-form value per driver.
  - Unknown top-level keys are kept when the file is saved. A malformed
    `endpoints` or `settings` section does not stop the other devices: it
    is kept verbatim and the drivers see nothing.
  - The GUI moves a configuration it cannot read to
    `config.json.broken-<unix time>` before starting with an empty one.
- Device options: `bootrgb list` prints them as `option: KEY = VALUE
  (choices)`. `apply` writes a configured option only when the device
  reports another value, and sends no colours to a device whose LEDs follow
  another controller. `set-option` changes an option at once without
  touching the configuration files; the GUI's "Device settings" rows change
  it at once and keep it in the configuration.
  - ZOTAC RTX 50 (`zotac_blackwell`): `lighting_source` = `card` (the card's
    own effects) or `motherboard` (the motherboard's ARGB header through the
    card's sync cable, ZOTAC SPECTRA LINK), the switch that otherwise needs
    ZOTAC's FireStorm on Windows. Example:
    `bootrgb set-option i2c-pci:10de:2b85:19da:1761:0x4b lighting_source card`.
- Lighting modes: devices whose OpenRGB controller has hardware effects
  (Static, Breathing, Spectrum Cycle, Rainbow Wave, ...) list them under
  `modes:` in `bootrgb list`; `bootrgb modes ID` shows each mode's speed
  range (slow to fast), brightness range, directions, colour modes and
  mode colours, and the modes of single zones where the device has them.
  The names are OpenRGB's. A device entry picks one with `mode`; every
  parameter is optional and falls back to the mode's default; values out of
  range are clamped and parameters the mode does not have are ignored, and
  both are reported as warnings by `bootrgb apply`, `bootrgb apply -n` and
  the GUI, as are keys of a `mode` object this version does not know (they
  stay in the file). `config.example.json` has an entry with `mode` and one
  with `zone_modes`:

  ```json
  { "id": "hid:048d:5711:usb-0000:0d:00.0-6", "name": "X870 AORUS ELITE WIFI7",
    "enabled": true, "colors": ["0000ff"], "zone_sizes": [],
    "mode": { "name": "Breathing", "speed": 2, "brightness": 100,
              "color_mode": "per-led" },
    "zone_modes": [null, null, null, { "name": "Static", "colors": ["ffffff"] }] }
  ```

  (On this board zones 0 to 2 are ARGB headers with 0 LEDs until
  `zone_sizes` gives them some; zone 3 is the fixed Chipset Accent LED.)

  `direction` is one of `left`, `right`, `up`, `down`, `horizontal`,
  `vertical`, `up-left`, `up-right`, `down-left`, `down-right`;
  `color_mode` one of `none`, `per-led` (the entry's `colors`, one per
  LED), `mode-specific` (the mode's own `colors`) or `random`. A mode with
  colours of its own whose `colors` are left out takes the entry's
  `colors` (each once, as many as the mode takes; for a zone mode that
  zone's colours), or white when the entry has none, instead of OpenRGB's
  black defaults; `set-mode` writes them into the JSON it prints.
  `zone_modes` has one entry per zone, `null` for zones that follow the
  device. `apply` runs the device mode first, then the zone modes (unless
  the device mode always covers the whole device); a mode name the device
  does not have is reported as a failure and the device shows its colours
  instead. Without `mode` the colours are shown as before.
  `bootrgb set-mode` runs a mode at once, checks every parameter against the
  device (no clamping) and prints the JSON to keep it, without touching the
  configuration files, like `set-option`. Modes the firmware itself saves
  to flash on every change are marked in `bootrgb modes`; `set-mode` writes
  them only with `--force`. BootRGB never sends a save-to-flash command.
  At boot, `bootrgb apply` leaves an entry whose configured mode the
  firmware keeps itself alone (nothing is sent, so the stored mode stays
  and its flash is not rewritten at every start) and says so;
  `bootrgb apply --force` sends it again.
  Plain colours end an effect: an entry without `mode`, `set-mode --clear`
  and the GUI's colours and its Off switch put the device back into the
  mode its colours need (as OpenRGB's Direct does), also when an earlier
  `set-mode` left the effect running. After an effect that lowered the
  brightness, a few devices get the brightness of fresh colours back
  (Realtek bridge, Valve Steam Machine, Razer Kraken V4, Corsair Lighting
  Node, Robobloq, Mad Catz Cyborg, ASUS Aura Core laptops), which OpenRGB
  does not do. Where OpenRGB has no such switch, the firmware decides: the
  HyperX Alloy Elite returns to its stored effect a few seconds after the
  last colours, and on devices such as the Roccat Sense Aimo the sure way
  back to colours is the Static mode (`ARCHITECTURE.md`, "Lighting modes",
  lists them). The Logitech G522's "Off" makes the earcups black (OpenRGB's
  leaves them lit), and the MSI GPU v1 "Off" writes the mode register
  (OpenRGB's writes nothing).
  Example:
  `bootrgb set-mode hid:048d:5711:usb-0000:0d:00.0-6 "Color Cycle" --speed 3`.
- LED counts of ARGB headers: plain (Gen1) ARGB fans and strips cannot
  report how many LEDs they have, so their count is set by hand (the
  zone's "LED count"). Gigabyte RGB Fusion 2 USB boards whose controller
  supports it (`bootrgb list` prints a `leds:` line) can ask Gigabyte ARGB
  Gen2 devices: the GUI's "Detect LED counts" button sets and keeps the
  reported counts, `bootrgb detect-leds ID` only prints them. The query
  takes about 0.7 s per header and is never run at boot.
- The GUI's first start (no user file yet) begins with
  `/etc/bootrgb/config.json`, so its first save keeps every device and zone
  size the boot service uses.
- `bootrgb sync` copies the user's file to `/etc/bootrgb/config.json`; when
  the user has none, `/etc/bootrgb/config.json` stays as it is. Settings in
  `/etc/default/bootrgb` (see `bootrgb.default`).
- Profiles: BootRGB keeps its own named profiles in
  `~/.config/bootrgb/profiles/<name>.json` (the `config.json` format),
  independent of OpenRGB. The window's "Profiles" dialog and
  `bootrgb profile list|save|load|delete` manage them; loading one makes it
  the current configuration. OpenRGB profiles are read only when you import
  one on purpose (`bootrgb import-openrgb`, the window's Import).

## Requirements

- SMBus devices (DRAM): the SMBus adapter must be bound. On many AMD boards
  (Gigabyte in particular) `i2c_piix4` only binds with the kernel parameter
  `acpi_enforce_resources=lax`. `i2c-dev` must be loaded.
- Access: root during boot; for `list` and the GUI as a user, the device
  nodes must be accessible (`udev/60-bootrgb.rules`).

The Chimera package (cports `user/bootrgb`) sets all of this up when it is
installed, with no command to run afterwards:

- `bootrgb`: `/usr/lib/udev/rules.d/60-bootrgb.rules` (device access for
  the user's session, OpenRGB's device list without `/dev/port`) and
  `/usr/lib/modules-load.d/bootrgb.conf` (`i2c-dev`). Its trigger loads
  `i2c-dev` and re-applies the udev rules to the existing device nodes at
  once.
- `bootrgb-dinit`: the `bootrgb` and `bootrgb-sync` services, enabled.
  Without `/etc/bootrgb/config.json` the boot service does nothing.
- `bootrgb-grub` (installed with `bootrgb` when GRUB is installed):
  `/etc/default/grub.d/bootrgb.cfg`, which adds `acpi_enforce_resources=lax`
  to the kernel command line unless it is already there; its trigger
  regenerates `/boot/grub/grub.cfg`. It takes effect at the next boot.
  Removing the package leaves the parameter in `grub.cfg` until GRUB's
  configuration is regenerated again (`update-grub`).

## Boot services (dinit)

- `bootrgb`: runs `bootrgb apply` right after udev has set up the devices
  (`early-devices.target`, waits for `early-modules.target`).
- `bootrgb-sync`: runs `bootrgb sync` at boot and at shutdown, so changes
  reach the next boot.

Devices lose their colours while the machine sleeps. An elogind sleep hook
(`/usr/lib/elogind/system-sleep/bootrgb`) restarts the `bootrgb` service
after waking from suspend or hibernation, so the colours of the boot
configuration come back; `doas dinitctl restart bootrgb` does the same by
hand. An open GUI detects the devices again once that has run.

Do not run another program that talks to the same SMBus at the same time
during boot (for example an OpenRGB boot service): interleaved register
accesses can write to the wrong register. While a process named `openrgb`
runs, `bootrgb apply` and `bootrgb list` refuse to run, their `--dry-run`
forms and the GUI leave the I2C/SMBus and Super I/O devices out, and
`--force` overrides this.

`bootrgb apply` sets the colours of each driver's devices as soon as that
driver is done, in detection order (DRAM and other SMBus devices first,
network lamps last), and a driver that panics is skipped.

## Safety

- I2C addresses are selected without `I2C_SLAVE_FORCE`, so addresses held
  by kernel drivers (DDR5 SPD hubs) are never touched; on DIMM buses
  0x50-0x57 is refused outright, 0x48-0x4F (DDR5 PMICs) unless the SPD data
  shows only DDR4 or older memory, and SPD data is read through the kernel's
  `spd5118`/`ee1004` drivers.
- On other buses (graphics cards include the monitors' DDC buses), data
  writes to 0x50-0x57 are refused when that address or 0x50 answers like an
  EDID EEPROM; the check only reads.
- The Gigabyte Super I/O driver reads the chip id before any key sequence
  and never enters or leaves the configuration mode of the ITE chips the
  Linux it87 driver marks as unsafe (0x8733, 0x8695, 0x8790).
- The GUI sends colours to devices that store every write in flash
  (`drivers::PERSISTENT_WRITE_DRIVERS`), and modes the firmware saves on
  every change (OpenRGB `MODE_FLAG_AUTOMATIC_SAVE`), at most every 2 s, and
  warns about such modes.
- No save, flash, EEPROM or onboard-profile command of OpenRGB
  (`DeviceSaveMode()`, `MODE_FLAG_MANUAL_SAVE`) is ever sent. Some
  firmware stores a mode by itself whenever it is set (OpenRGB
  `MODE_FLAG_AUTOMATIC_SAVE`, for example every ZOTAC Blackwell mode, and
  the Roccat, Corsair keyboard and HyperX Alloy Elite modes, which rewrite
  the onboard profile): `bootrgb modes` marks these, `set-mode` sends them
  only with `--force`, and the boot service does not send them again.
- ENE modules are only remapped from 0x77 when the device there carries the
  ENE register signature.

## GUI

`bootrgb-gtk` (GTK 4 / libadwaita) detects the devices, changes their
colours live and saves the user configuration
(`~/.config/bootrgb/config.json`, plus GUI-only state in `gtk-state.json`).
Each device has an on/off switch, one colour, a brightness slider, an
Effect group (the device's hardware lighting modes, with only the speed,
brightness, direction and colour controls the chosen mode offers, and the
modes of single zones) and, under Zones, per-zone and per-LED colours and
the LED count of addressable headers. Switching a device off makes it
black and pauses its effect, which runs again when the device is switched
on (also after a restart of the window); the boot configuration of a
device saved while off holds black, so it stays off at boot. An effect's
own colours start from the device's colours. Warnings about effect settings
show up like errors. "All devices" sets every included device at once. The menu offers
detecting again, importing an OpenRGB profile and switching drivers off.
Saved colours reach the boot configuration through `bootrgb sync`.

Running the GUI and OpenRGB at the same time makes both programs write to
the same devices; the GUI shows a warning while an `openrgb` process runs.

## Building and installing

```
cargo build --release                    # bootrgb only, no dependencies
cargo build --release -p bootrgb-gtk     # the GUI (gtk4 >= 4.24, libadwaita >= 1.10)
./install.sh --prefix=/usr/local
```

`cargo build --workspace` builds both. Run `./install.sh` without arguments
for help; it installs the files, the udev rules and the module list, but
enables nothing and does not touch GRUB (see its help text).

## License

GNU General Public License version 2 (`LICENSE`). Most files are
GPL-2.0-or-later, like the OpenRGB code the device protocols are based on.
Five files are ported from GPL-2.0-only OpenRGB files and are GPL-2.0-only:
`gigabyte_fusion2_usb/layouts.rs`, `hid_lamp_array.rs`,
`lian_li/uni_hub_hid.rs`, `mountain_keyboard/everest60.rs` and
`mountain_keyboard/modes.rs` (all under `crates/bootrgb-core/src/drivers/`).
Binaries that contain them (`bootrgb` and `bootrgb-gtk`) can therefore only
be distributed under GPL-2.0. Two small parts keep their permissive
licences: two hidapi utility functions in `hid_lamp_array.rs`
(BSD-3-Clause) and the RGB to HSV conversion in `qmk/hsv.rs` (MIT, by
Martin Mitas). Every source file carries an SPDX header.

bootrgb is a port of [OpenRGB](https://gitlab.com/CalcProgrammer1/OpenRGB)
1.1 by Adam Honse and the OpenRGB contributors. `NOTICE` lists, for every
bootrgb module, the OpenRGB files it is ported from and their authors, and
the hidapi notice for two utility functions in `hid_lamp_array.rs`.
