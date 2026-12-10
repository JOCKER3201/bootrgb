// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Readable names for the driver list: vendor groups and labels made from
//! the driver names, and the search used by the sidebar.

/// Driver name prefixes and the vendor they belong to. Longer prefixes come
/// before shorter ones that share a start.
const VENDORS: &[(&str, &str)] = &[
    ("a4tech", "A4Tech"),
    ("acer", "Acer"),
    ("alienware", "Alienware"),
    ("amd", "AMD"),
    ("aoc", "AOC"),
    ("arctic", "Arctic"),
    ("areson", "Areson"),
    ("asrock", "ASRock"),
    ("asus", "ASUS"),
    ("blinkytape", "BlinkyTape"),
    ("cherry", "Cherry"),
    ("clevo", "Clevo"),
    ("colorful", "Colorful"),
    ("cooler_master", "Cooler Master"),
    ("corsair", "Corsair"),
    ("cougar", "Cougar"),
    ("creative", "Creative"),
    ("crucial", "Crucial"),
    ("cryorig", "Cryorig"),
    ("dark_project", "Dark Project"),
    ("das_keyboard", "Das Keyboard"),
    ("dream_cheeky", "Dream Cheeky"),
    ("ducky", "Ducky"),
    ("dygma", "Dygma"),
    ("edifier", "Edifier"),
    ("ek_", "EK"),
    ("elgato", "Elgato"),
    ("evga", "EVGA"),
    ("fnatic", "Fnatic"),
    ("galax", "Galax"),
    ("gamesir", "GameSir"),
    ("gigabyte", "Gigabyte"),
    ("govee", "Govee"),
    ("hp_", "HP"),
    ("hyperx", "HyperX"),
    ("hyte", "HYTE"),
    ("intel", "Intel"),
    ("jginyue", "JGINYUE"),
    ("kasa", "TP-Link Kasa"),
    ("keychron", "Keychron"),
    ("kingston", "Kingston"),
    ("lego", "LEGO"),
    ("lenovo", "Lenovo"),
    ("lg_", "LG"),
    ("lian_li", "Lian Li"),
    ("lifx", "LIFX"),
    ("logitech", "Logitech"),
    ("madcatz", "Mad Catz"),
    ("manli", "Manli"),
    ("mnt_", "MNT"),
    ("mountain", "Mountain"),
    ("msi", "MSI"),
    ("nanoleaf", "Nanoleaf"),
    ("nvidia", "NVIDIA"),
    ("nzxt", "NZXT"),
    ("palit", "Palit"),
    ("patriot", "Patriot"),
    ("philips", "Philips"),
    ("pny", "PNY"),
    ("powercolor", "PowerColor"),
    ("razer", "Razer"),
    ("realtek", "Realtek"),
    ("red_square", "Red Square"),
    ("redragon", "Redragon"),
    ("roccat", "Roccat"),
    ("sapphire", "Sapphire"),
    ("seagate", "Seagate"),
    ("skydimo", "Skydimo"),
    ("skyloong", "Skyloong"),
    ("sony", "Sony"),
    ("steelseries", "SteelSeries"),
    ("tforce", "TeamGroup"),
    ("thermaltake", "Thermaltake"),
    ("thingm", "ThingM"),
    ("thrustmaster", "Thrustmaster"),
    ("trust", "Trust"),
    ("turtle_beach", "Turtle Beach"),
    ("valve", "Valve"),
    ("viewsonic", "ViewSonic"),
    ("wooting", "Wooting"),
    ("xpg", "XPG"),
    ("yeelight", "Yeelight"),
    ("zalman", "Zalman"),
    ("zotac", "ZOTAC"),
];

/// Drivers for open or chip-level protocols that many brands use.
const GENERIC: &[&str] = &[
    "ddp",
    "debug_devices",
    "dmx",
    "e131",
    "ene",
    "ene_smbus",
    "ene_storage",
    "espurna",
    "fanbus",
    "hid_lamp_array",
    "linux_led",
    "qmk",
    "serial_led_strip",
];

/// The group title of drivers without a vendor.
pub const GENERIC_GROUP: &str = "Generic and open protocols";

/// Words written in capitals in labels.
const ACRONYMS: &[&str] = &[
    "argb", "cpu", "ddp", "dmx", "dram", "drgb", "esa", "gp102", "gpu", "hid", "hp", "led", "lg",
    "pc", "rgb", "sdk", "smbus", "usb", "v1", "v2", "v3", "zrgb",
];

/// The vendor prefix and display name of a driver, if it has one.
fn vendor_of(name: &str) -> Option<(&'static str, &'static str)> {
    if GENERIC.contains(&name) {
        return None;
    }

    VENDORS
        .iter()
        .filter(|(prefix, _)| {
            name.strip_prefix(prefix).is_some_and(|rest| {
                rest.is_empty() || prefix.ends_with('_') || rest.starts_with('_')
            })
        })
        .max_by_key(|(prefix, _)| prefix.len())
        .copied()
}

/// The group a driver is listed under: its vendor, or the first word of
/// its name for vendors the table does not know, or [`GENERIC_GROUP`].
pub fn driver_vendor(name: &str) -> String {
    if GENERIC.contains(&name) {
        return GENERIC_GROUP.to_string();
    }

    match vendor_of(name) {
        Some((_, vendor)) => vendor.to_string(),
        None => {
            let first = name.split(['_', '-']).next().unwrap_or(name);
            capitalize(first)
        }
    }
}

fn capitalize(word: &str) -> String {
    let lower = word.to_ascii_lowercase();

    if ACRONYMS.contains(&lower.as_str()) {
        return lower.to_ascii_uppercase();
    }

    let mut characters = lower.chars();
    match characters.next() {
        Some(first) => first.to_uppercase().chain(characters).collect(),
        None => String::new(),
    }
}

/// A readable label made from a driver name: `asus_aura_usb` becomes
/// `ASUS Aura USB`.
pub fn readable_driver_name(name: &str) -> String {
    let (vendor, rest) = match vendor_of(name) {
        Some((prefix, vendor)) => (Some(vendor), &name[prefix.len()..]),
        None => (None, name),
    };

    vendor
        .map(str::to_string)
        .into_iter()
        .chain(
            rest.split(['_', '-'])
                .filter(|word| !word.is_empty())
                .map(capitalize),
        )
        .collect::<Vec<String>>()
        .join(" ")
}

/// Drivers grouped by [`driver_vendor`]: the generic group first, then the
/// vendors alphabetically; drivers keep their order within a group.
pub fn group_drivers<'a>(names: &[&'a str]) -> Vec<(String, Vec<&'a str>)> {
    let mut groups: Vec<(String, Vec<&'a str>)> = Vec::new();

    for &name in names {
        let vendor = driver_vendor(name);

        match groups.iter_mut().find(|(known, _)| *known == vendor) {
            Some((_, members)) => members.push(name),
            None => groups.push((vendor, vec![name])),
        }
    }

    groups.sort_by(|(a, _), (b, _)| {
        (a != GENERIC_GROUP, a.to_lowercase()).cmp(&(b != GENERIC_GROUP, b.to_lowercase()))
    });
    groups
}

/// Whether every word of `query` occurs in one of `fields`, ignoring case.
/// An empty query matches everything.
pub fn matches_query(query: &str, fields: &[&str]) -> bool {
    let fields: Vec<String> = fields.iter().map(|field| field.to_lowercase()).collect();

    query
        .split_whitespace()
        .map(str::to_lowercase)
        .all(|word| fields.iter().any(|field| field.contains(&word)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vendors() {
        assert_eq!(driver_vendor("asus_aura_usb"), "ASUS");
        assert_eq!(driver_vendor("cooler_master"), "Cooler Master");
        assert_eq!(driver_vendor("corsair_hydro_pro"), "Corsair");
        assert_eq!(driver_vendor("ene"), GENERIC_GROUP);
        assert_eq!(driver_vendor("hid_lamp_array"), GENERIC_GROUP);
        assert_eq!(driver_vendor("hp_omen_30l"), "HP");
        assert_eq!(driver_vendor("wooting"), "Wooting");
        assert_eq!(driver_vendor("someone_new"), "Someone");
        // A prefix only counts at a word boundary.
        assert_eq!(driver_vendor("trustworthy"), "Trustworthy");
    }

    #[test]
    fn labels() {
        assert_eq!(readable_driver_name("asus_aura_usb"), "ASUS Aura USB");
        assert_eq!(readable_driver_name("lian_li"), "Lian Li");
        assert_eq!(
            readable_driver_name("gigabyte_fusion2_dram"),
            "Gigabyte Fusion2 DRAM"
        );
        assert_eq!(readable_driver_name("serial_led_strip"), "Serial LED Strip");
        assert_eq!(readable_driver_name(""), "");
    }

    #[test]
    fn groups() {
        let groups = group_drivers(&["zotac_blackwell", "ene", "asus_aura_gpu", "asus_monitor"]);
        let titles: Vec<&str> = groups.iter().map(|(title, _)| title.as_str()).collect();
        assert_eq!(titles, [GENERIC_GROUP, "ASUS", "ZOTAC"]);
        assert_eq!(groups[1].1, ["asus_aura_gpu", "asus_monitor"]);
    }

    #[test]
    fn every_registered_driver_has_a_group() {
        let names = bootrgb_core::drivers::names();
        let groups = group_drivers(&names);
        let total: usize = groups.iter().map(|(_, members)| members.len()).sum();
        assert_eq!(total, names.len());
        assert!(groups.iter().all(|(title, _)| !title.is_empty()));
    }

    #[test]
    fn search() {
        assert!(matches_query("", &["anything"]));
        assert!(matches_query("  ", &[]));
        assert!(matches_query("g502", &["Logitech G502 HERO", "Mouse"]));
        assert!(matches_query(
            "logi MOUSE",
            &["Logitech G502 HERO", "Mouse"]
        ));
        assert!(!matches_query(
            "logi keyboard",
            &["Logitech G502 HERO", "Mouse"]
        ));
    }
}
