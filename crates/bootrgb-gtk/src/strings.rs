// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Every user-visible string of the GUI, kept in one place so that the
//! interface can be translated later.

use bootrgb_core::DeviceKind;

pub const APP_ID: &str = "org.bootrgb.BootRGB";
pub const APP_NAME: &str = "BootRGB";
pub const APP_COMMENTS: &str =
    "BootRGB sets the colours of memory, motherboards, graphics cards and \
     peripherals early during boot. Device protocols are ported from OpenRGB.";
pub const DEVELOPER: &str = "The bootrgb developers";

// Header bars and menu.
pub const SAVE: &str = "Save";
pub const SAVE_TOOLTIP: &str = "Save the colours for the next boot (Ctrl+S)";
pub const REVERT: &str = "Revert";
pub const REVERT_TOOLTIP: &str = "Go back to the saved colours";
pub const MAIN_MENU: &str = "Main menu";
pub const MENU_DETECT: &str = "Detect Again";
pub const MENU_IMPORT: &str = "Import from OpenRGB…";
pub const MENU_DRIVERS: &str = "Drivers";
pub const MENU_ABOUT: &str = "About BootRGB";

// Sidebar.
pub const ALL_DEVICES: &str = "All devices";
pub const ALL_DEVICES_SUBTITLE: &str = "One colour for everything";
pub const NETWORK_DEVICES: &str = "Network devices";
pub const NETWORK_DEVICES_SUBTITLE: &str = "Lamps BootRGB cannot find itself";
pub const SEARCH_DEVICES: &str = "Search devices";
pub const NO_MATCHES: &str = "No matching devices";

// Status pages.
pub const DETECTING: &str = "Looking for devices…";
pub const DETECTING_DESCRIPTION: &str = "This takes a few seconds.";
pub const NO_DEVICES: &str = "No devices found";
pub const NO_DEVICES_DESCRIPTION: &str =
    "BootRGB found no lighting it can control. Check the drivers and the device permissions.";

// Banners.
pub const PERMISSION_BANNER: &str =
    "Some devices cannot be opened. Install the OpenRGB udev rules (60-openrgb.rules) and log in again.";
pub const PERMISSION_DETAILS: &str = "Details";
pub const PERMISSION_DIALOG_HEADING: &str = "Devices without access";
pub const PERMISSION_DIALOG_BODY: &str = "Your user may not open these devices. The OpenRGB udev \
     rules give the logged-in user access to I2C buses and RGB USB devices; install them, reload \
     udev or reboot, then choose Detect Again.";
pub const OPENRGB_BANNER: &str =
    "OpenRGB is running, so memory, graphics card and motherboard chips were not probed. Close it and detect again.";

// Device page.
pub const LIGHTING: &str = "Lighting";
pub const LIGHTING_ON: &str = "On";
pub const LIGHTING_ON_SUBTITLE: &str = "Off turns every LED black and ends the effect";
pub const COLOUR: &str = "Colour";
pub const COLOUR_ALL_LEDS: &str = "Every LED of this device";
pub const COLOUR_MIXED: &str = "LEDs have different colours; pick one to set them all";
pub const BRIGHTNESS: &str = "Brightness";
pub const CONTROL: &str = "Control with BootRGB";
pub const CONTROL_SUBTITLE: &str = "When off, BootRGB leaves this device alone at boot";
pub const NOT_MANAGED: &str =
    "BootRGB does not set this device yet. Nothing is sent before your first change, which sets every LED you did not change to white.";
pub const DEVICE_SETTINGS: &str = "Device settings";
pub const MENU_PROFILES: &str = "Profiles…";
pub const PROFILES_TITLE: &str = "Profiles";
pub const PROFILES_DESCRIPTION: &str =
    "Saved sets of colours and settings, kept by BootRGB in ~/.config/bootrgb/profiles. They are independent of OpenRGB. Loading one changes the window; Save makes it the colours at boot.";
pub const PROFILE_SAVE_GROUP: &str = "Save the current settings";
pub const PROFILE_NAME: &str = "Profile name";
pub const PROFILE_SAVE: &str = "Save";
pub const PROFILE_LIST_GROUP: &str = "Saved profiles";
pub const PROFILE_NONE: &str = "No profiles yet";
pub const PROFILE_LOAD: &str = "Load";
pub const PROFILE_DELETE_TOOLTIP: &str = "Delete this profile";
pub const PROFILE_CANCEL: &str = "Cancel";
pub const PROFILE_REPLACE: &str = "Replace";
pub const PROFILE_DELETE: &str = "Delete";
pub const DETECT_LEDS: &str = "Detect LED counts";
pub const DETECT_LEDS_SUBTITLE: &str =
    "Asks ARGB Gen2 devices on the headers how many LEDs they have and sets the zones to that. Plain ARGB devices cannot answer.";
pub const DETECT: &str = "Detect";
pub const ZONES: &str = "Zones";
pub const ZONES_DESCRIPTION: &str = "Open a zone to change single LEDs";
pub const ZONE_COLOUR_TOOLTIP: &str = "Colour of the whole zone";
pub const LED_COUNT: &str = "Number of LEDs";
pub const LED_COUNT_SUBTITLE: &str = "How many LEDs are connected to this header";
pub const CHOOSE_LED_COLOUR: &str = "LED Colour";
pub const CHOOSE_COLOUR: &str = "Colour";

// Effects (hardware lighting modes).
pub const EFFECT_GROUP: &str = "Effect";
pub const EFFECT_GROUP_DESCRIPTION: &str =
    "Effects run in the device itself and keep running after BootRGB exits";
pub const EFFECT: &str = "Effect";
pub const EFFECT_COLOURS_DEFAULT: &str = "Colours (default)";
pub const EFFECT_COLOURS_DEFAULT_SUBTITLE: &str = "The colours below, without an effect";
pub const EFFECT_FOLLOW_DEVICE: &str = "Follow device";
pub const EFFECT_ZONE_SUBTITLE: &str = "An effect of this zone's own";
pub const EFFECT_SPEED: &str = "Speed";
pub const EFFECT_SLOW: &str = "Slow";
pub const EFFECT_FAST: &str = "Fast";
pub const EFFECT_BRIGHTNESS: &str = "Effect brightness";
pub const EFFECT_DIRECTION: &str = "Direction";
pub const EFFECT_COLOUR_MODE: &str = "Colours";
pub const EFFECT_COLOURS: &str = "Effect colours";
pub const EFFECT_ADD_COLOUR: &str = "Add a colour";
pub const EFFECT_REMOVE_COLOUR: &str = "Remove the last colour";
pub const EFFECT_CHOOSE_COLOUR: &str = "Effect Colour";
pub const EFFECT_AUTOMATIC_SAVE: &str =
    "The device stores this effect in its own memory; changes reach it at most every two seconds";
pub const EFFECT_ENTIRE_DEVICE: &str =
    "The device effect covers the whole device; zone effects do not apply";
pub const EFFECT_COLOURS_UNUSED: &str = "The effect does not use these colours";
pub const EFFECT_LIGHTING_OFF: &str =
    "The lighting is off; the effect is kept and runs again when it is switched on";

/// The effect row's subtitle when the configuration names an effect the
/// device does not have.
pub fn effect_unknown(name: &str) -> String {
    format!("\u{201c}{name}\u{201d} from the settings is not an effect of this device")
}

/// The subtitle of a zone's effect row.
pub fn zone_effect(effect: Option<&str>) -> String {
    match effect {
        Some(name) => name.to_string(),
        None => EFFECT_FOLLOW_DEVICE.to_string(),
    }
}

/// Tooltip of mode colour button `index` (from 0).
pub fn effect_colour_tooltip(index: usize) -> String {
    format!("Effect colour {}", index + 1)
}

// All devices page.
pub const ALL_DESCRIPTION: &str = "Change every included device at once";
pub const ALL_ON_SUBTITLE: &str = "Turn every included device on or off";
pub const ALL_COLOUR_SUBTITLE: &str = "Replaces the colours and effects of every included device";
pub const INCLUDED: &str = "Included devices";
pub const INCLUDED_DESCRIPTION: &str = "Only these devices follow the settings above";
pub const INCLUDED_NOT_CONTROLLED: &str = "Not controlled by BootRGB";

// Toasts.
pub const SAVED: &str = "Saved. Colours apply at the next boot";
pub const REVERTED: &str = "Back to the saved colours";
pub const REVERTED_UNSAVED: &str =
    "Back to the saved colours. Devices that were never saved keep their current colours until restart.";
pub const IMPORT_TITLE: &str = "Import an OpenRGB Profile";
pub const IMPORT_FILTER: &str = "OpenRGB profiles";

// Drivers dialog.
pub const DRIVERS_TITLE: &str = "Drivers";
pub const DRIVERS_DESCRIPTION: &str =
    "Turn off the drivers for hardware BootRGB should never touch. \
     Detection runs again when you close this window; save to keep the choice.";

// Network devices page.
pub const NETWORK_DESCRIPTION: &str =
    "Network lamps answer only at the addresses entered here. Save to use them at boot; \
     Detect Again shows them now. Other settings of an entry, such as access tokens, are kept.";
pub const NETWORK_ADD: &str = "Add Device";
pub const NETWORK_REMOVE: &str = "Remove";
pub const NETWORK_ADDRESS: &str = "Address";
pub const NETWORK_PORT: &str = "Port";
pub const NETWORK_INVALID_ADDRESS: &str = "Enter a host name or an IP address";
pub const NETWORK_READ_ONLY: &str = "An entry BootRGB cannot edit; it is kept as it is";
pub const NETWORK_NO_DRIVERS: &str = "No network drivers are available.";

pub fn network_group_description(default_port: u16, enabled: bool) -> String {
    if enabled {
        format!("Default port {default_port}")
    } else {
        format!("Default port {default_port}. The driver is turned off in Drivers.")
    }
}

// Close confirmation.
pub const CLOSE_HEADING: &str = "Save Changes?";
pub const CLOSE_BODY: &str =
    "The devices show colours that are not saved yet. Unsaved colours are lost at the next boot.";
pub const CANCEL: &str = "Cancel";
pub const DISCARD: &str = "Discard";
pub const CLOSE: &str = "Close";

pub fn save_failed(error: &str) -> String {
    format!("Could not save: {error}")
}

pub fn load_failed(error: &str) -> String {
    format!("Could not read the saved settings: {error}")
}

pub fn import_failed(error: &str) -> String {
    format!("Could not import the profile: {error}")
}

pub fn imported(devices: usize, skipped: usize) -> String {
    match skipped {
        0 => format!("Imported {devices} device(s)"),
        _ => format!("Imported {devices} device(s); {skipped} OpenRGB device(s) are not supported"),
    }
}

pub fn apply_failed(device: &str, error: &str) -> String {
    format!("{device}: {error}")
}

/// The toast when effect settings were clamped or ignored.
pub fn apply_warnings(device: &str, warnings: &[String]) -> String {
    format!("{device}: {}", warnings.join("; "))
}

/// The toast after an LED count query: per zone, `name: count` or
/// `name: no answer`.
pub fn leds_detected(device: &str, zones: &[(String, Option<usize>)]) -> String {
    if zones.iter().all(|(_, count)| count.is_none()) {
        return format!("{device}: no ARGB Gen2 device answered; set the LED counts by hand");
    }

    let parts: Vec<String> = zones
        .iter()
        .map(|(name, count)| match count {
            Some(leds) => format!("{name}: {}", led_count(*leds)),
            None => format!("{name}: no answer"),
        })
        .collect();
    format!("{device}: {}", parts.join(", "))
}

pub fn leds_detect_failed(device: &str, error: &str) -> String {
    format!("{device}: the LED counts could not be read: {error}")
}

pub fn profile_saved(name: &str) -> String {
    format!("Saved as profile \u{201c}{name}\u{201d}")
}

pub fn profile_loaded(name: &str) -> String {
    format!("Profile \u{201c}{name}\u{201d} loaded; Save to use it at boot")
}

pub fn profile_deleted(name: &str) -> String {
    format!("Profile \u{201c}{name}\u{201d} deleted")
}

pub fn profile_failed(name: &str, error: &str) -> String {
    format!("Profile \u{201c}{name}\u{201d}: {error}")
}

pub fn profile_replace_question(name: &str) -> String {
    format!("Replace profile \u{201c}{name}\u{201d}?")
}

pub fn profile_delete_question(name: &str) -> String {
    format!("Delete profile \u{201c}{name}\u{201d}?")
}

pub fn option_failed(device: &str, error: &str) -> String {
    format!("{device}: the setting was not changed: {error}")
}

/// Shown on a device page while another controller drives the LEDs.
pub fn external_control(reason: &str) -> String {
    format!("BootRGB sends no colours: {reason}.")
}

/// An option's description when the device reports another value than the
/// wanted one.
pub fn option_reported(description: &str, reported: &str) -> String {
    format!("{description}. The device reports: {reported}.")
}

pub fn led_count(count: usize) -> String {
    match count {
        1 => "1 LED".to_string(),
        _ => format!("{count} LEDs"),
    }
}

/// `name` is the driver's name for the LED (a key, for example), if any.
pub fn led_tooltip(index: usize, name: Option<&str>, hex: &str) -> String {
    match name {
        Some(name) => format!("{name} (LED {}): {hex}", index + 1),
        None => format!("LED {}: {hex}", index + 1),
    }
}

pub fn brightness_value(percent: u8) -> String {
    format!("{percent} %")
}

/// Sidebar section titles.
pub fn kind_section(kind: DeviceKind) -> &'static str {
    match kind {
        DeviceKind::Dram => "RAM",
        DeviceKind::Motherboard => "Motherboard",
        DeviceKind::Gpu => "Graphics card",
        DeviceKind::Keyboard => "Keyboard",
        DeviceKind::Mouse => "Mouse",
        DeviceKind::Headset => "Headset",
        DeviceKind::Cooler => "Cooling",
        DeviceKind::LedStrip => "LED strips",
        DeviceKind::Mousemat => "Mousemat",
        DeviceKind::Gamepad => "Gamepad",
        DeviceKind::Monitor => "Monitor",
        DeviceKind::Light => "Lights",
        DeviceKind::Storage => "Storage",
        DeviceKind::Other => "Other",
    }
}

/// Human-readable driver family names for the drivers dialog; unknown
/// driver names are made readable automatically.
pub fn driver_label(name: &str) -> String {
    let known = match name {
        "ene" => Some("ENE / ASUS Aura memory"),
        "corsair_dram" => Some("Corsair memory"),
        "corsair_vengeance" => Some("Corsair Vengeance memory"),
        "crucial" => Some("Crucial Ballistix memory"),
        "gigabyte_fusion2_dram" => Some("Gigabyte RGB Fusion 2 memory"),
        "hyperx_dram" => Some("HyperX memory"),
        "kingston_fury" => Some("Kingston Fury memory"),
        "patriot_viper" => Some("Patriot Viper memory"),
        "patriot_viper_steel" => Some("Patriot Viper Steel memory"),
        "tforce_xtreem" => Some("TeamGroup T-Force Xtreem memory"),
        "zotac_blackwell" => Some("ZOTAC RTX 50 graphics cards"),
        "gigabyte_fusion2_usb" => Some("Gigabyte RGB Fusion 2 motherboards"),
        "logitech_hidpp20" => Some("Logitech mice (HID++ 2.0)"),
        _ => None,
    };

    match known {
        Some(label) => label.to_string(),
        None => crate::catalog::readable_driver_name(name),
    }
}

pub fn driver_subtitle(name: &str) -> String {
    if bootrgb_core::drivers::DEFAULT_DISABLED.contains(&name) {
        format!("Driver “{name}”, off by default (use the vendor's own tool)")
    } else {
        format!("Driver “{name}”")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn driver_labels() {
        assert_eq!(driver_label("ene"), "ENE / ASUS Aura memory");
        assert_eq!(driver_label("new_thing-x"), "New Thing X");
        assert_eq!(driver_label("asus_aura_usb"), "ASUS Aura USB");
        assert_eq!(driver_label(""), "");
    }

    #[test]
    fn counts() {
        assert_eq!(led_count(1), "1 LED");
        assert_eq!(led_count(8), "8 LEDs");
        assert_eq!(imported(2, 0), "Imported 2 device(s)");
    }
}
