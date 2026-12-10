// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The driver registry. Every driver module exports
//! `pub fn drivers() -> Vec<Box<dyn Driver>>`; [`all`] runs them in the
//! order OpenRGB detects device classes: SMBus devices (ENE remapping comes
//! first), Super I/O, SPD-matched DRAM, PCI-matched I2C devices, HID and USB
//! devices, other local devices, network devices and finally the generic
//! HID LampArray driver.
//!
//! This file is shared: driver authors change only their own module (and
//! an optional `drivers/<name>/` directory), never this list.

use crate::detect::Driver;

/// What every driver module exports.
pub type DriverList = Vec<Box<dyn Driver>>;

// SMBus devices, OpenRGB REGISTER_I2C_DETECTOR (ENE remapping first)
pub mod asrock_smbus;
pub mod corsair_dram;
pub mod crucial;
pub mod ene;
pub mod ene_smbus;
pub mod evga_acx30;
pub mod gigabyte_fusion2_dram;
pub mod gigabyte_fusion2_smbus;
pub mod gigabyte_fusion_smbus;

// Super I/O chips; both check the DMI board before touching a port
pub mod gigabyte_superio;
pub mod msi_rgb;

// SPD-matched DRAM, OpenRGB REGISTER_I2C_DRAM_DETECTOR
pub mod corsair_vengeance;
pub mod hyperx_dram;
pub mod kingston_fury;
pub mod patriot_viper;
pub mod patriot_viper_steel;
pub mod tforce_xtreem;

// PCI-matched I2C devices, OpenRGB REGISTER_I2C_PCI_DETECTOR
pub mod asrock_gpu;
pub mod asus_aura_gpu;
pub mod colorful_gpu;
pub mod colorful_turing_gpu;
pub mod evga_ampere_gpu;
pub mod evga_gp102;
pub mod evga_pascal;
pub mod evga_turing_gpu;
pub mod galax_gpu;
pub mod gigabyte_fusion2_blackwell_gpu;
pub mod gigabyte_fusion2_gpu;
pub mod gigabyte_fusion_gpu;
pub mod manli_gpu;
pub mod msi_gpu;
pub mod palit_gpu;
pub mod pny_epic_x_gpu;
pub mod pny_lovelace_gpu;
pub mod powercolor_gpu;
pub mod sapphire_nitro_glow;
pub mod zotac_blackwell;
pub mod zotac_turing_gpu;
pub mod zotac_v2_gpu;

// NVIDIA graphics cards through NVAPI
pub mod nvidia_illumination;

// HID and USB devices, OpenRGB REGISTER_HID_DETECTOR* and libusb detectors.
// `logitech` must run before `logitech_hidpp20`, which claims every
// candidate node.
pub mod a4tech;
pub mod acer_nitro_hid;
pub mod alienware;
pub mod alienware_keyboard;
pub mod alienware_monitor;
pub mod amd_wraith_prism;
pub mod aoc_keyboard;
pub mod aoc_mouse;
pub mod aoc_mousemat;
pub mod areson_mouse;
pub mod asrock_polychrome_usb;
pub mod asus_aura_core;
pub mod asus_aura_usb;
pub mod asus_legacy_usb;
pub mod asus_monitor;
pub mod cherry_keyboard;
pub mod clevo_keyboard;
pub mod clevo_lightbar;
pub mod cooler_master;
pub mod corsair_commander_core;
pub mod corsair_hydro_platinum;
pub mod corsair_hydro_pro;
pub mod corsair_icue_link;
pub mod corsair_lighting_node;
pub mod corsair_peripheral;
pub mod corsair_peripheral_v2;
pub mod cougar;
pub mod creative;
pub mod cryorig_h7_quad_lumi;
pub mod dark_project;
pub mod das_keyboard;
pub mod dream_cheeky;
pub mod drgb;
pub mod ducky_keyboard;
pub mod edifier_halo;
pub mod ek_loop_connect;
pub mod elgato_stream_deck;
pub mod evga_usb;
pub mod evision_keyboard;
pub mod evision_v2_keyboard;
pub mod fnatic_streak;
pub mod gaizhonggai;
pub mod gamesir;
pub mod gigabyte_aorus_cpu_cooler;
pub mod gigabyte_aorus_laptop;
pub mod gigabyte_aorus_mouse;
pub mod gigabyte_aorus_pc_case;
pub mod gigabyte_castor3;
pub mod gigabyte_fusion2_usb;
pub mod holtek;
pub mod hp_omen_30l;
pub mod hyperx_keyboard;
pub mod hyperx_microphone;
pub mod hyperx_mouse;
pub mod hyperx_mousemat;
pub mod hyperx_quadcast2;
pub mod hyte_keyboard;
pub mod hyte_mousemat;
pub mod instant_mouse;
pub mod intel_arc_a770le;
pub mod ionico;
pub mod jginyue_internal_usb;
pub mod jginyue_usb_v2;
pub mod keychron_keyboard;
pub mod laview_technology;
pub mod lego_dimensions_toypad;
pub mod lenovo;
pub mod lenovo_motherboard;
pub mod lexip_mouse;
pub mod lg_monitor;
pub mod lian_li;
pub mod lightsalt;
pub mod logitech;
pub mod logitech_hidpp20;
pub mod luxafor;
pub mod madcatz_cyborg;
pub mod mnt_reform;
pub mod mountain_keyboard;
pub mod msi_3zone;
pub mod msi_keyboard;
pub mod msi_laptop;
pub mod msi_monitor;
pub mod msi_motherboard;
pub mod msi_optix;
pub mod msi_vigor;
pub mod n5312a;
pub mod nollie;
pub mod nvidia_esa;
pub mod nzxt_hue1;
pub mod nzxt_hue2;
pub mod nzxt_kraken;
pub mod nzxt_mouse;
pub mod obins_annepro2;
pub mod oks_keyboard;
pub mod patriot_viper_mouse;
pub mod qmk;
pub mod razer;
pub mod realtek_argb;
pub mod realtek_bridge;
pub mod red_square_keyrox;
pub mod redragon_mouse;
pub mod robobloq_light_strip;
pub mod roccat;
pub mod royuan_keyboard;
pub mod sayo_device;
pub mod sinowealth;
pub mod skydimo_hid;
pub mod skyloong_gk104pro;
pub mod sony_gamepad;
pub mod srgbmods;
pub mod steelseries;
pub mod tecknet;
pub mod thermaltake_poseidon_zrgb;
pub mod thermaltake_riing;
pub mod thingm_blink;
pub mod thrustmaster_sol;
pub mod trust;
pub mod turtle_beach_kp7;
pub mod valkyrie_keyboard;
pub mod viewsonic;
pub mod vsg_mintaka;
pub mod winbond_gaming_keyboard;
pub mod witmod_keyboard;
pub mod wooting;
pub mod wushi_l50;
pub mod xpg_summoner;
pub mod zalman_zsync;
pub mod zet_keyboard;

// sysfs, serial, raw USB and storage devices, OpenRGB REGISTER_DETECTOR
pub mod arctic;
pub mod asus_faustus;
pub mod asus_tuf_laptop;
pub mod blinkytape;
pub mod corsair_hydro2;
pub mod dmx;
pub mod dygma_raise;
pub mod ene_storage;
pub mod fanbus;
pub mod hyte_nexus;
pub mod linux_led;
pub mod nzxt_hue_plus;
pub mod philips_ambx;
pub mod seagate_firecuda;
pub mod serial_led_strip;
pub mod skydimo_serial;
pub mod valve_steam_machine;

// Network and virtual devices, configured by address (`endpoints`)
pub mod ddp;
pub mod debug_devices;
pub mod e131;
pub mod elgato_keylight;
pub mod elgato_lightstrip;
pub mod espurna;
pub mod govee;
pub mod kasa_smart;
pub mod lifx;
pub mod nanoleaf;
pub mod philips_hue;
pub mod philips_wiz;
pub mod yeelight;

// Generic HID LampArray, last: it skips USB devices that a vendor driver
// already claimed
pub mod hid_lamp_array;

// Support code shared by drivers (no `drivers()`)
pub mod usbfs_access;

/// Drivers that are off unless the configuration lists them in
/// `enabled_drivers`:
/// - `wooting`: Wooting's own software (Wootility) drives the same
///   interface.
/// - `corsair_commander_core`, `corsair_icue_link`: these hubs also run
///   fans and pumps, detection switches them to software mode and nothing
///   switches them back.
/// - `arctic`, `skydimo_serial`: they probe every CH340 USB serial port
///   (1A86:7523, also used by Arduinos, 3D printers and UPS units); opening
///   such a port resets many boards.
pub const DEFAULT_DISABLED: &[&str] = &[
    "wooting",
    "corsair_commander_core",
    "corsair_icue_link",
    "arctic",
    "skydimo_serial",
];

/// Drivers whose devices store every colour write in their own flash or
/// EEPROM (OpenRGB's "automatic save"). Front ends must not stream colour
/// changes to them; the GUI holds such writes back for a few seconds.
pub const PERSISTENT_WRITE_DRIVERS: &[&str] = &[
    "asrock_smbus",
    "evga_acx30",
    "corsair_dram",
    "corsair_vengeance",
    "zotac_blackwell",
    "zotac_v2_gpu",
    "powercolor_gpu",
    "manli_gpu",
    "keychron_keyboard",
    "sinowealth",
    "evision_v2_keyboard",
    "gigabyte_aorus_pc_case",
    "msi_vigor",
    "areson_mouse",
    "lenovo_k500",
    "redragon_mouse",
    "winbond_gaming_keyboard",
    "thermaltake_poseidon_zrgb",
    "lg_monitor",
    "laview_technology",
    "vsg_mintaka",
    "royuan_keyboard",
];

/// Every driver, in detection order.
pub fn all() -> Vec<Box<dyn Driver>> {
    let modules: [fn() -> DriverList; 199] = [
        ene::drivers,
        ene_smbus::drivers,
        asrock_smbus::drivers,
        evga_acx30::drivers,
        corsair_dram::drivers,
        crucial::drivers,
        gigabyte_fusion2_dram::drivers,
        gigabyte_fusion2_smbus::drivers,
        gigabyte_fusion_smbus::drivers,
        msi_rgb::drivers,
        gigabyte_superio::drivers,
        corsair_vengeance::drivers,
        hyperx_dram::drivers,
        kingston_fury::drivers,
        patriot_viper::drivers,
        patriot_viper_steel::drivers,
        tforce_xtreem::drivers,
        sapphire_nitro_glow::drivers,
        evga_turing_gpu::drivers,
        colorful_turing_gpu::drivers,
        asrock_gpu::drivers,
        zotac_blackwell::drivers,
        msi_gpu::drivers,
        powercolor_gpu::drivers,
        zotac_turing_gpu::drivers,
        evga_ampere_gpu::drivers,
        gigabyte_fusion2_gpu::drivers,
        gigabyte_fusion2_blackwell_gpu::drivers,
        palit_gpu::drivers,
        galax_gpu::drivers,
        zotac_v2_gpu::drivers,
        pny_epic_x_gpu::drivers,
        asus_aura_gpu::drivers,
        gigabyte_fusion_gpu::drivers,
        evga_gp102::drivers,
        manli_gpu::drivers,
        pny_lovelace_gpu::drivers,
        evga_pascal::drivers,
        colorful_gpu::drivers,
        nvidia_illumination::drivers,
        alienware_keyboard::drivers,
        gigabyte_fusion2_usb::drivers,
        cherry_keyboard::drivers,
        logitech::drivers,
        logitech_hidpp20::drivers,
        razer::drivers,
        cooler_master::drivers,
        asus_aura_usb::drivers,
        lian_li::drivers,
        steelseries::drivers,
        roccat::drivers,
        lenovo::drivers,
        msi_motherboard::drivers,
        sinowealth::drivers,
        hyperx_keyboard::drivers,
        corsair_peripheral::drivers,
        corsair_peripheral_v2::drivers,
        asus_aura_core::drivers,
        mountain_keyboard::drivers,
        evision_keyboard::drivers,
        evision_v2_keyboard::drivers,
        evga_usb::drivers,
        royuan_keyboard::drivers,
        hyperx_mouse::drivers,
        jginyue_usb_v2::drivers,
        fnatic_streak::drivers,
        corsair_lighting_node::drivers,
        asus_legacy_usb::drivers,
        lightsalt::drivers,
        msi_monitor::drivers,
        wooting::drivers,
        cougar::drivers,
        realtek_bridge::drivers,
        nzxt_hue2::drivers,
        asrock_polychrome_usb::drivers,
        alienware::drivers,
        realtek_argb::drivers,
        zalman_zsync::drivers,
        thermaltake_riing::drivers,
        winbond_gaming_keyboard::drivers,
        clevo_keyboard::drivers,
        keychron_keyboard::drivers,
        gaizhonggai::drivers,
        creative::drivers,
        drgb::drivers,
        das_keyboard::drivers,
        robobloq_light_strip::drivers,
        srgbmods::drivers,
        gigabyte_aorus_laptop::drivers,
        msi_keyboard::drivers,
        zet_keyboard::drivers,
        amd_wraith_prism::drivers,
        thrustmaster_sol::drivers,
        a4tech::drivers,
        gamesir::drivers,
        corsair_commander_core::drivers,
        patriot_viper_mouse::drivers,
        gigabyte_castor3::drivers,
        gigabyte_aorus_pc_case::drivers,
        nollie::drivers,
        alienware_monitor::drivers,
        jginyue_internal_usb::drivers,
        luxafor::drivers,
        msi_vigor::drivers,
        viewsonic::drivers,
        vsg_mintaka::drivers,
        nzxt_hue1::drivers,
        witmod_keyboard::drivers,
        aoc_keyboard::drivers,
        msi_optix::drivers,
        red_square_keyrox::drivers,
        valkyrie_keyboard::drivers,
        corsair_icue_link::drivers,
        edifier_halo::drivers,
        msi_laptop::drivers,
        nzxt_kraken::drivers,
        cryorig_h7_quad_lumi::drivers,
        sony_gamepad::drivers,
        trust::drivers,
        corsair_hydro_platinum::drivers,
        gigabyte_aorus_cpu_cooler::drivers,
        holtek::drivers,
        thermaltake_poseidon_zrgb::drivers,
        ducky_keyboard::drivers,
        oks_keyboard::drivers,
        hp_omen_30l::drivers,
        corsair_hydro_pro::drivers,
        acer_nitro_hid::drivers,
        turtle_beach_kp7::drivers,
        mnt_reform::drivers,
        xpg_summoner::drivers,
        lg_monitor::drivers,
        hyte_mousemat::drivers,
        hyperx_quadcast2::drivers,
        intel_arc_a770le::drivers,
        aoc_mouse::drivers,
        hyperx_microphone::drivers,
        hyte_keyboard::drivers,
        ionico::drivers,
        obins_annepro2::drivers,
        areson_mouse::drivers,
        clevo_lightbar::drivers,
        instant_mouse::drivers,
        redragon_mouse::drivers,
        aoc_mousemat::drivers,
        dark_project::drivers,
        ek_loop_connect::drivers,
        sayo_device::drivers,
        wushi_l50::drivers,
        dream_cheeky::drivers,
        laview_technology::drivers,
        lenovo_motherboard::drivers,
        skydimo_hid::drivers,
        gigabyte_aorus_mouse::drivers,
        hyperx_mousemat::drivers,
        lego_dimensions_toypad::drivers,
        skyloong_gk104pro::drivers,
        tecknet::drivers,
        n5312a::drivers,
        nzxt_mouse::drivers,
        thingm_blink::drivers,
        asus_monitor::drivers,
        elgato_stream_deck::drivers,
        lexip_mouse::drivers,
        madcatz_cyborg::drivers,
        msi_3zone::drivers,
        nvidia_esa::drivers,
        qmk::drivers,
        asus_faustus::drivers,
        asus_tuf_laptop::drivers,
        valve_steam_machine::drivers,
        linux_led::drivers,
        ene_storage::drivers,
        nzxt_hue_plus::drivers,
        skydimo_serial::drivers,
        dygma_raise::drivers,
        hyte_nexus::drivers,
        arctic::drivers,
        seagate_firecuda::drivers,
        philips_ambx::drivers,
        corsair_hydro2::drivers,
        blinkytape::drivers,
        fanbus::drivers,
        serial_led_strip::drivers,
        dmx::drivers,
        kasa_smart::drivers,
        philips_hue::drivers,
        govee::drivers,
        lifx::drivers,
        philips_wiz::drivers,
        nanoleaf::drivers,
        ddp::drivers,
        elgato_keylight::drivers,
        e131::drivers,
        yeelight::drivers,
        elgato_lightstrip::drivers,
        espurna::drivers,
        debug_devices::drivers,
        hid_lamp_array::drivers,
    ];

    modules.iter().flat_map(|drivers| drivers()).collect()
}

/// Every driver whose name is not in `disabled`, in detection order.
pub fn enabled(disabled: &[String]) -> Vec<Box<dyn Driver>> {
    all()
        .into_iter()
        .filter(|driver| !disabled.iter().any(|name| name == driver.name()))
        .collect()
}

/// The names of all drivers, in detection order (for front ends).
pub fn names() -> Vec<&'static str> {
    all().iter().map(|driver| driver.name()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn names_are_unique_and_well_formed() {
        let names = names();
        let unique: HashSet<&str> = names.iter().copied().collect();

        assert_eq!(
            unique.len(),
            names.len(),
            "duplicate driver names: {names:?}"
        );
        assert_eq!(names.first(), Some(&"ene"), "ENE remapping must run first");
        assert_eq!(
            names.last(),
            Some(&"hid_lamp_array"),
            "the generic LampArray driver must run last"
        );

        let position = |name: &str| names.iter().position(|known| *known == name).unwrap();
        assert!(position("logitech_hidpp20_wireless") < position("logitech_hidpp20"));
        assert!(position("asus_aura_core_laptop") < position("asus_aura_core"));

        for name in DEFAULT_DISABLED {
            assert!(
                names.contains(name),
                "unknown default-disabled driver {name}"
            );
        }

        for name in PERSISTENT_WRITE_DRIVERS {
            assert!(
                names.contains(name),
                "unknown persistent-write driver {name}"
            );
        }

        for name in names {
            assert!(
                !name.is_empty()
                    && name
                        .bytes()
                        .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_'),
                "driver name `{name}` is not snake_case"
            );
        }
    }

    #[test]
    fn filters_disabled_drivers() {
        let all_count = all().len();
        let without_ene = enabled(&["ene".to_string(), "no_such_driver".to_string()]);

        assert_eq!(without_ene.len(), all_count - 1);
        assert!(without_ene.iter().all(|driver| driver.name() != "ene"));
        assert_eq!(enabled(&[]).len(), all_count);
    }
}
