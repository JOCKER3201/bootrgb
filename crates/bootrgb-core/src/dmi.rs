// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Board identification from `/sys/class/dmi/id` (like OpenRGB's
//! `DMIInfo`), for motherboard drivers that match by board name.

use std::path::Path;

use crate::sysfs;

const DMI_DIR: &str = "/sys/class/dmi/id";

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DmiInfo {
    /// `board_vendor`, e.g. `Gigabyte Technology Co., Ltd.`
    pub board_vendor: String,
    /// `board_name`, e.g. `X870 AORUS ELITE WIFI7`
    pub board_name: String,
    /// `product_name`, e.g. `Raider GE78HX 13VH` (laptops are matched by
    /// it).
    pub product_name: String,
}

impl DmiInfo {
    /// Reads the board attributes; missing ones are left empty.
    pub fn read() -> DmiInfo {
        DmiInfo::read_from(Path::new(DMI_DIR))
    }

    pub fn read_from(dir: &Path) -> DmiInfo {
        DmiInfo {
            board_vendor: sysfs::read_string(dir.join("board_vendor")).unwrap_or_default(),
            board_name: sysfs::read_string(dir.join("board_name")).unwrap_or_default(),
            product_name: sysfs::read_string(dir.join("product_name")).unwrap_or_default(),
        }
    }
}
