// SPDX-License-Identifier: GPL-2.0-only
//
//! Board layouts of RGB Fusion 2 USB controllers.
//!
//! Generated from OpenRGB release 1.1
//! `Controllers/GigabyteRGBFusion2USBController/GigabyteFusion2USB_Devices.cpp`
//! (chrism, megadjc; GPL-2.0-only), which maps DMI board names to zone
//! layouts. Do not edit by hand; regenerate from that file instead.
//! 76 zones, 90 layouts, 549 list entries.

use super::{BoardLayout, ZoneDef};

static COMMON_D_LED_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 0,
    leds_max: 1024,
    name: "D_LED",
};
static COMMON_GC_USB_D_LED_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 0,
    leds_max: 1024,
    name: "D_LED",
};
static COMMON_D_LED1_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 0,
    leds_max: 1024,
    name: "D_LED1",
};
static COMMON_DLED1_DLED2_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 0,
    leds_max: 1024,
    name: "D_LED1/D_LED2",
};
static COMMON_ARGB_V2_1_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_1",
};
static ALT_ARGB_V2_1_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_1",
};
static COMMON_ARGB_V2_1_3_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_1/ARGB_V2_3",
};
static COMMON_D_LED2_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 0,
    leds_max: 1024,
    name: "D_LED2",
};
static COMMON_D_LED2_AUX_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 2,
    leds_max: 1024,
    name: "D_LED2 + Aux",
};
static COMMON_ARGB_V2_2_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_2",
};
static ALT_ARGB_V2_2_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_2",
};
static COMMON_ARGB_V2_3_1_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_3",
};
static COMMON_ARGB_V2_3_ZONE: ZoneDef = ZoneDef {
    idx: 7,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_3",
};
static COMMON_ARGB_V2_4_ZONE: ZoneDef = ZoneDef {
    idx: 8,
    leds_min: 0,
    leds_max: 256,
    name: "ARGB_V2_4",
};
static COMMON_LED1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 1",
};
static COMMON_LED2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 2",
};
static COMMON_LED3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 3",
};
static COMMON_LED4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 4",
};
static COMMON_LED5_ZONE: ZoneDef = ZoneDef {
    idx: 4,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 5",
};
static COMMON_LED6_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 6",
};
static COMMON_LED7_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 7",
};
static COMMON_LED8_ZONE: ZoneDef = ZoneDef {
    idx: 7,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 8",
};
static COMMON_LED9_ZONE: ZoneDef = ZoneDef {
    idx: 8,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 9",
};
static COMMON_LED10_ZONE: ZoneDef = ZoneDef {
    idx: 9,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 10",
};
static COMMON_LED11_ZONE: ZoneDef = ZoneDef {
    idx: 10,
    leds_min: 1,
    leds_max: 1,
    name: "Name for Led 11",
};
static COMMON_AMP_UP_LOGO_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "AMP UP Logo",
};
static COMMON_AOR_LOGO_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "Aorus Logo",
};
static COMMON_BRS_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side)",
};
static COMMON_BRS_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side)",
};
static COMMON_BRS_8_ZONE: ZoneDef = ZoneDef {
    idx: 7,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side)",
};
static COMMON_BRST_1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side, Top)",
};
static COMMON_BRST_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side, Top)",
};
static COMMON_BRSTM_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side, Top Middle)",
};
static COMMON_BRSTM_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side, Top Middle)",
};
static COMMON_BRSBM_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side, Bottom Middle)",
};
static COMMON_BRSB_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "Board Accent (Right Side, Bottom)",
};
static COMMON_CHIP_ACC_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "Chipset Accent",
};
static COMMON_CHIP_ACC_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "Chipset Accent",
};
static COMMON_CHIP_ACC_6_ZONE: ZoneDef = ZoneDef {
    idx: 5,
    leds_min: 7,
    leds_max: 7,
    name: "Chipset Accent",
};
static COMMON_CHIP_ACC_7_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 1,
    leds_max: 1,
    name: "Chipset Accent",
};
static COMMON_CHIP_ACC_11_ZONE: ZoneDef = ZoneDef {
    idx: 10,
    leds_min: 1,
    leds_max: 1,
    name: "Chipset Accent",
};
static COMMON_LED_C_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "LED_C",
};
static COMMON_LED_C1_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "LED_C1",
};
static COMMON_LED_C3_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "LED_C3",
};
static COMMON_LED_C_5_ZONE: ZoneDef = ZoneDef {
    idx: 4,
    leds_min: 1,
    leds_max: 1,
    name: "LED_C",
};
static COMMON_LED_C2_5_ZONE: ZoneDef = ZoneDef {
    idx: 4,
    leds_min: 1,
    leds_max: 1,
    name: "LED_C2",
};
static COMMON_LED_C1_C2_5_ZONE: ZoneDef = ZoneDef {
    idx: 4,
    leds_min: 1,
    leds_max: 1,
    name: "LED_C1/LED_C2",
};
static COMMON_LED_CPU_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "LED_CPU",
};
static COMMON_LED_CPU_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "LED_CPU",
};
static COMMON_LED_CPU_8_ZONE: ZoneDef = ZoneDef {
    idx: 7,
    leds_min: 1,
    leds_max: 1,
    name: "LED_CPU",
};
static COMMON_ESS_LOGO_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "ESS Logo",
};
static COMMON_GAME_ON_1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "Game On LED",
};
static COMMON_IO_COV_1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover",
};
static COMMON_IO_COV_7_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 6,
    leds_max: 6,
    name: "I/O Cover",
};
static COMMON_IO_COV_10_ZONE: ZoneDef = ZoneDef {
    idx: 9,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover",
};
static COMMON_IO_COV_BTM_1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover (Bottom)",
};
static COMMON_IO_COV_BTM_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover (Bottom)",
};
static COMMON_IO_COV_BTM_MID_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover (Bottom Middle)",
};
static COMMON_CHIP_IO_COV_TM_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover (Top Middle)",
};
static COMMON_IO_COV_TOP_1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover (Top)",
};
static COMMON_IO_COV_TOP_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "I/O Cover (Top)",
};
static COMMON_PCIE_ACC_1_ZONE: ZoneDef = ZoneDef {
    idx: 0,
    leds_min: 1,
    leds_max: 1,
    name: "PCI-E Accent",
};
static COMMON_PCIE_ACC_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "PCI-E Accent",
};
static COMMON_PCIE_ACC_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "PCI-E Accent",
};
static COMMON_RAM_ACCENT_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "RAM Accent",
};
static COMMON_RAM_ACCENT_11_ZONE: ZoneDef = ZoneDef {
    idx: 10,
    leds_min: 1,
    leds_max: 1,
    name: "RAM Accent",
};
static COMMON_RAM_COV_4_ZONE: ZoneDef = ZoneDef {
    idx: 3,
    leds_min: 1,
    leds_max: 1,
    name: "RAM Cover",
};
static COMMON_RAM_COV_7_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 3,
    leds_max: 3,
    name: "RAM Cover",
};
static COMMON_RAM_COV_8_ZONE: ZoneDef = ZoneDef {
    idx: 7,
    leds_min: 3,
    leds_max: 3,
    name: "RAM Cover",
};
static COMMON_SSD_COV_7_ZONE: ZoneDef = ZoneDef {
    idx: 6,
    leds_min: 6,
    leds_max: 6,
    name: "SSD Cover",
};
static COMMON_SSD_COV_8_ZONE: ZoneDef = ZoneDef {
    idx: 7,
    leds_min: 6,
    leds_max: 6,
    name: "SSD Cover",
};
static COMMON_TEAM_UP_LOGO_11_ZONE: ZoneDef = ZoneDef {
    idx: 10,
    leds_min: 1,
    leds_max: 1,
    name: "# Team Up, Fight On Logo",
};
static COMMON_WIFI_ANT_9_ZONE: ZoneDef = ZoneDef {
    idx: 8,
    leds_min: 2,
    leds_max: 2,
    name: "WIFI Antenna",
};
static COMMON_WIFI_ANT_11_ZONE: ZoneDef = ZoneDef {
    idx: 10,
    leds_min: 1,
    leds_max: 1,
    name: "WIFI Antenna",
};
static COMMON_XMP_LOGO_2_ZONE: ZoneDef = ZoneDef {
    idx: 1,
    leds_min: 1,
    leds_max: 1,
    name: "XMP Logo",
};
static COMMON_XTRM_LOGO_3_ZONE: ZoneDef = ZoneDef {
    idx: 2,
    leds_min: 1,
    leds_max: 1,
    name: "XTREME Logo",
};

static IT8297_DEVICE: [&ZoneDef; 8] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED1_ZONE,
    &COMMON_LED2_ZONE,
    &COMMON_LED3_ZONE,
    &COMMON_LED4_ZONE,
    &COMMON_LED5_ZONE,
    &COMMON_LED8_ZONE,
];
static IT8297_GEN_1_DEVICE: [&ZoneDef; 8] = [
    &COMMON_LED1_ZONE,
    &COMMON_LED2_ZONE,
    &COMMON_LED3_ZONE,
    &COMMON_LED4_ZONE,
    &COMMON_LED5_ZONE,
    &COMMON_LED6_ZONE,
    &COMMON_LED7_ZONE,
    &COMMON_LED8_ZONE,
];
static IT8950_DEVICE: [&ZoneDef; 2] = [&ALT_ARGB_V2_1_ZONE, &ALT_ARGB_V2_2_ZONE];
static IT5711_DEVICE: [&ZoneDef; 12] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_ARGB_V2_4_ZONE,
    &COMMON_LED1_ZONE,
    &COMMON_LED2_ZONE,
    &COMMON_LED3_ZONE,
    &COMMON_LED4_ZONE,
    &COMMON_LED5_ZONE,
    &COMMON_LED9_ZONE,
    &COMMON_LED10_ZONE,
    &COMMON_LED11_ZONE,
];
static IT5711_GEN_2_DEVICE: [&ZoneDef; 8] = [
    &COMMON_LED1_ZONE,
    &COMMON_LED2_ZONE,
    &COMMON_LED3_ZONE,
    &COMMON_LED4_ZONE,
    &COMMON_LED5_ZONE,
    &COMMON_LED9_ZONE,
    &COMMON_LED10_ZONE,
    &COMMON_LED11_ZONE,
];
static GC_USB_DEVICE: [&ZoneDef; 1] = [&COMMON_GC_USB_D_LED_ZONE];
static IT8950_1_DEVICE: [&ZoneDef; 2] = [&ALT_ARGB_V2_1_ZONE, &ALT_ARGB_V2_2_ZONE];
static IT8950_2_DEVICE: [&ZoneDef; 1] = [&ALT_ARGB_V2_1_ZONE];
static IT8297_1_DEVICE: [&ZoneDef; 3] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_LED_CPU_2_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT8297_2_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_BRS_3_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT8297_3_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_4_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT8297_5_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT8297_6_DEVICE: [&ZoneDef; 4] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_IO_COV_7_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_7_DEVICE: [&ZoneDef; 6] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_XMP_LOGO_2_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_AMP_UP_LOGO_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_8_DEVICE: [&ZoneDef; 6] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_RAM_ACCENT_2_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_9_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_CPU_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_10_DEVICE: [&ZoneDef; 5] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_IO_COV_7_ZONE,
    &COMMON_PCIE_ACC_3_ZONE,
    &COMMON_CHIP_ACC_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_11_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED_ZONE,
    &COMMON_BRST_1_ZONE,
    &COMMON_BRSTM_2_ZONE,
    &COMMON_BRSBM_3_ZONE,
    &COMMON_BRSB_4_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT8297_12_DEVICE: [&ZoneDef; 5] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_IO_COV_7_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
];
static IT8297_13_DEVICE: [&ZoneDef; 7] = [
    &COMMON_DLED1_DLED2_ZONE,
    &COMMON_XMP_LOGO_2_ZONE,
    &COMMON_XTRM_LOGO_3_ZONE,
    &COMMON_ESS_LOGO_4_ZONE,
    &COMMON_LED_C1_C2_5_ZONE,
    &COMMON_CHIP_ACC_7_ZONE,
    &COMMON_BRS_8_ZONE,
];
static IT8297_14_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_AUX_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT8297_15_DEVICE: [&ZoneDef; 3] = [
    &COMMON_AOR_LOGO_3_ZONE,
    &COMMON_CHIP_ACC_4_ZONE,
    &COMMON_BRS_8_ZONE,
];
static IT5702_1_DEVICE: [&ZoneDef; 2] = [&COMMON_ARGB_V2_1_ZONE, &COMMON_ARGB_V2_2_ZONE];
static IT5702_2_DEVICE: [&ZoneDef; 2] = [&COMMON_ARGB_V2_3_1_ZONE, &COMMON_LED_C_5_ZONE];
static IT5702_3_DEVICE: [&ZoneDef; 2] = [&COMMON_D_LED_ZONE, &COMMON_LED_C_5_ZONE];
static IT5702_4_DEVICE: [&ZoneDef; 2] = [&COMMON_D_LED_ZONE, &COMMON_LED_C_2_ZONE];
static IT5702_5_DEVICE: [&ZoneDef; 2] = [&COMMON_D_LED1_ZONE, &COMMON_LED_C1_2_ZONE];
static IT5702_6_DEVICE: [&ZoneDef; 2] = [&COMMON_D_LED1_ZONE, &COMMON_D_LED2_ZONE];
static IT5702_7_DEVICE: [&ZoneDef; 3] = [
    &COMMON_ARGB_V2_1_3_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5702_8_DEVICE: [&ZoneDef; 3] =
    [&COMMON_D_LED_ZONE, &COMMON_BRS_3_ZONE, &COMMON_LED_C_5_ZONE];
static IT5702_9_DEVICE: [&ZoneDef; 3] = [
    &COMMON_D_LED_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5702_10_DEVICE: [&ZoneDef; 3] = [
    &COMMON_D_LED_ZONE,
    &COMMON_LED_C_2_ZONE,
    &COMMON_CHIP_ACC_4_ZONE,
];
static IT5702_11_DEVICE: [&ZoneDef; 3] = [
    &COMMON_D_LED_ZONE,
    &COMMON_LED_C_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
];
static IT5702_12_DEVICE: [&ZoneDef; 3] = [
    &COMMON_D_LED_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
];
static IT5702_13_DEVICE: [&ZoneDef; 3] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C_2_ZONE,
];
static IT5702_14_DEVICE: [&ZoneDef; 4] = [
    &COMMON_ARGB_V2_1_3_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_CHIP_ACC_4_ZONE,
    &COMMON_LED_C_2_ZONE,
];
static IT5702_15_DEVICE: [&ZoneDef; 4] = [
    &COMMON_ARGB_V2_1_3_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_C_2_ZONE,
];
static IT5702_16_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_LED_C_2_ZONE,
];
static IT5702_17_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_18_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C_2_ZONE,
    &COMMON_CHIP_ACC_4_ZONE,
];
static IT5702_19_DEVICE: [&ZoneDef; 4] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
];
static IT5702_20_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_3_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_IO_COV_BTM_4_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5702_21_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_3_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_C3_4_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5702_22_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_23_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_24_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_25_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_26_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_27_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_TOP_1_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_IO_COV_BTM_4_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5702_28_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED_ZONE,
    &COMMON_BRST_1_ZONE,
    &COMMON_BRSTM_2_ZONE,
    &COMMON_BRSBM_3_ZONE,
    &COMMON_BRSB_4_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5702_29_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_30_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_31_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_CHIP_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_32_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_BRST_3_ZONE,
    &COMMON_BRSTM_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_33_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_34_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_35_DEVICE: [&ZoneDef; 7] = [
    &COMMON_ARGB_V2_1_3_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_IO_COV_BTM_1_ZONE,
    &COMMON_IO_COV_BTM_MID_2_ZONE,
    &COMMON_CHIP_IO_COV_TM_3_ZONE,
    &COMMON_IO_COV_TOP_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_36_DEVICE: [&ZoneDef; 7] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_TOP_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_IO_COV_BTM_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_37_DEVICE: [&ZoneDef; 7] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_BRST_3_ZONE,
    &COMMON_BRSTM_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_38_DEVICE: [&ZoneDef; 7] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_PCIE_ACC_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_39_DEVICE: [&ZoneDef; 1] = [&COMMON_IO_COV_1_ZONE];
static IT5702_40_DEVICE: [&ZoneDef; 1] = [&COMMON_CHIP_ACC_3_ZONE];
static IT5702_41_DEVICE: [&ZoneDef; 2] = [&COMMON_CHIP_ACC_3_ZONE, &COMMON_LED_CPU_8_ZONE];
static IT5702_42_DEVICE: [&ZoneDef; 3] = [
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_CPU_8_ZONE,
];
static IT5702_43_DEVICE: [&ZoneDef; 4] = [
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_RAM_COV_4_ZONE,
    &COMMON_LED_CPU_8_ZONE,
];
static IT5702_44_DEVICE: [&ZoneDef; 7] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_IO_COV_TOP_1_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_IO_COV_BTM_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_45_DEVICE: [&ZoneDef; 6] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_LED_CPU_3_ZONE,
    &COMMON_BRS_4_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5702_46_DEVICE: [&ZoneDef; 5] = [
    &COMMON_D_LED1_ZONE,
    &COMMON_D_LED2_ZONE,
    &COMMON_LED_C1_2_ZONE,
    &COMMON_AOR_LOGO_3_ZONE,
    &COMMON_LED_C2_5_ZONE,
];
static IT5711_1_DEVICE: [&ZoneDef; 2] = [&COMMON_ARGB_V2_1_ZONE, &COMMON_LED_C_5_ZONE];
static IT5711_2_DEVICE: [&ZoneDef; 2] = [&COMMON_ARGB_V2_1_ZONE, &COMMON_ARGB_V2_2_ZONE];
static IT5711_3_DEVICE: [&ZoneDef; 3] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5711_4_DEVICE: [&ZoneDef; 3] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_IO_COV_10_ZONE,
];
static IT5711_5_DEVICE: [&ZoneDef; 4] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5711_6_DEVICE: [&ZoneDef; 4] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_PCIE_ACC_1_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5711_7_DEVICE: [&ZoneDef; 4] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_PCIE_ACC_1_ZONE,
];
static IT5711_8_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_PCIE_ACC_1_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5711_9_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_C_5_ZONE,
];
static IT5711_10_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_CHIP_ACC_11_ZONE,
];
static IT5711_11_DEVICE: [&ZoneDef; 6] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_IO_COV_10_ZONE,
    &COMMON_CHIP_ACC_11_ZONE,
];
static IT5711_12_DEVICE: [&ZoneDef; 6] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_IO_COV_10_ZONE,
];
static IT5711_13_DEVICE: [&ZoneDef; 7] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_ARGB_V2_4_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_IO_COV_10_ZONE,
    &COMMON_CHIP_ACC_11_ZONE,
];
static IT5711_14_DEVICE: [&ZoneDef; 7] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_WIFI_ANT_9_ZONE,
    &COMMON_IO_COV_10_ZONE,
    &COMMON_CHIP_ACC_11_ZONE,
];
static IT5711_15_DEVICE: [&ZoneDef; 7] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_GAME_ON_1_ZONE,
    &COMMON_CHIP_ACC_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_IO_COV_10_ZONE,
];
static IT5711_16_DEVICE: [&ZoneDef; 6] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_ARGB_V2_4_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_WIFI_ANT_11_ZONE,
];
static IT5711_17_DEVICE: [&ZoneDef; 7] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_ARGB_V2_4_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_IO_COV_10_ZONE,
    &COMMON_WIFI_ANT_11_ZONE,
];
static IT5711_18_DEVICE: [&ZoneDef; 3] = [
    &COMMON_CHIP_ACC_6_ZONE,
    &COMMON_RAM_COV_7_ZONE,
    &COMMON_SSD_COV_8_ZONE,
];
static IT5711_19_DEVICE: [&ZoneDef; 3] = [
    &COMMON_CHIP_ACC_6_ZONE,
    &COMMON_SSD_COV_7_ZONE,
    &COMMON_RAM_COV_8_ZONE,
];
static IT5711_20_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_TEAM_UP_LOGO_11_ZONE,
];
static IT5711_21_DEVICE: [&ZoneDef; 5] = [
    &COMMON_ARGB_V2_1_ZONE,
    &COMMON_ARGB_V2_2_ZONE,
    &COMMON_ARGB_V2_3_ZONE,
    &COMMON_LED_C_5_ZONE,
    &COMMON_RAM_ACCENT_11_ZONE,
];

/// OpenRGB `gb_fusion2_device_list` in its original order. Entries 0-5
/// are the generic fallbacks; the first entry whose name and device
/// number match the board wins.
pub static DEVICES: [BoardLayout; 549] = [
    BoardLayout {
        zones: &IT8297_DEVICE,
        layout_id: 0x0000005F,
        device_num: 1,
        name: "GENERIC IT8297/IT5702 LAYOUT",
    },
    BoardLayout {
        zones: &IT8297_GEN_1_DEVICE,
        layout_id: 0x0000005F,
        device_num: 1,
        name: "GENERIC IT8297/IT5702 MCU1 LAYOUT",
    },
    BoardLayout {
        zones: &IT8950_DEVICE,
        layout_id: 0x0000005F,
        device_num: 0,
        name: "GENERIC IT82950 LAYOUT",
    },
    BoardLayout {
        zones: &IT5711_DEVICE,
        layout_id: 0x000001DF,
        device_num: 0,
        name: "GENERIC IT5711 LAYOUT",
    },
    BoardLayout {
        zones: &IT5711_GEN_2_DEVICE,
        layout_id: 0x000001DF,
        device_num: 1,
        name: "GENERIC IT5711 MCU1 LAYOUT",
    },
    BoardLayout {
        zones: &GC_USB_DEVICE,
        layout_id: 0x0000004D,
        device_num: 0,
        name: "GC-USB",
    },
    BoardLayout {
        zones: &IT8297_1_DEVICE,
        layout_id: 0x1110005F,
        device_num: 0,
        name: "B450 GAMING X",
    },
    BoardLayout {
        zones: &IT8297_1_DEVICE,
        layout_id: 0x1010005F,
        device_num: 0,
        name: "B450M DS3H WIFI",
    },
    BoardLayout {
        zones: &IT8297_4_DEVICE,
        layout_id: 0x0210005F,
        device_num: 0,
        name: "TRX40 DESIGNARE",
    },
    BoardLayout {
        zones: &IT8297_4_DEVICE,
        layout_id: 0x0210005F,
        device_num: 0,
        name: "TRX40 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT8297_5_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "TRX40 AORUS PRO WIFI",
    },
    BoardLayout {
        zones: &IT8297_15_DEVICE,
        layout_id: 0x023001DF,
        device_num: 1,
        name: "TRX40 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT8297_14_DEVICE,
        layout_id: 0x023001DF,
        device_num: 0,
        name: "TRX40 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT8297_9_DEVICE,
        layout_id: 0x0130005F,
        device_num: 0,
        name: "X570 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT8297_9_DEVICE,
        layout_id: 0x0130005F,
        device_num: 0,
        name: "X570 AORUS ELITE WIFI",
    },
    BoardLayout {
        zones: &IT8297_6_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "X570 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT8297_9_DEVICE,
        layout_id: 0x0130005F,
        device_num: 0,
        name: "X570 AORUS PRO",
    },
    BoardLayout {
        zones: &IT8297_9_DEVICE,
        layout_id: 0x0130005F,
        device_num: 0,
        name: "X570 AORUS PRO WIFI",
    },
    BoardLayout {
        zones: &IT8297_9_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "X570 AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT8297_10_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X570 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT8297_3_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "X570 GAMING X",
    },
    BoardLayout {
        zones: &IT8297_11_DEVICE,
        layout_id: 0x0350007F,
        device_num: 0,
        name: "X570 I AORUS PRO WIFI",
    },
    BoardLayout {
        zones: &IT8297_8_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z390 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT8297_12_DEVICE,
        layout_id: 0x01A0005F,
        device_num: 0,
        name: "Z390 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT8297_12_DEVICE,
        layout_id: 0x01A0005F,
        device_num: 0,
        name: "Z390 AORUS MASTER G2 EDITION",
    },
    BoardLayout {
        zones: &IT8297_8_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z390 AORUS PRO",
    },
    BoardLayout {
        zones: &IT8297_8_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z390 AORUS PRO WIFI",
    },
    BoardLayout {
        zones: &IT8297_7_DEVICE,
        layout_id: 0x0190005F,
        device_num: 0,
        name: "Z390 AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT8297_13_DEVICE,
        layout_id: 0x01B0005F,
        device_num: 0,
        name: "Z390 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT8297_13_DEVICE,
        layout_id: 0x01B0005F,
        device_num: 0,
        name: "Z390 AORUS XTREME WATERFORCE 5G",
    },
    BoardLayout {
        zones: &IT8297_13_DEVICE,
        layout_id: 0x01B0005F,
        device_num: 0,
        name: "Z390 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT8297_2_DEVICE,
        layout_id: 0x0370005F,
        device_num: 0,
        name: "Z390 I AORUS PRO WIFI",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x1810004D,
        device_num: 0,
        name: "H810M GAMING WIFI6",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x1810004D,
        device_num: 0,
        name: "H810M H",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x1810004D,
        device_num: 0,
        name: "H810M H GEN5",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x1810004D,
        device_num: 0,
        name: "H810M S2H",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x1810004D,
        device_num: 0,
        name: "H810M S2H GEN5",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08F1004D,
        device_num: 0,
        name: "B860M D",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08E1004D,
        device_num: 0,
        name: "B860M D3HP",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08F1004D,
        device_num: 0,
        name: "B860M E",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08F1004D,
        device_num: 0,
        name: "B860M E GEN5",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08F1004D,
        device_num: 0,
        name: "B860M H",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08F1004D,
        device_num: 0,
        name: "B860M K",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x08F1004D,
        device_num: 0,
        name: "B860M K GEN5",
    },
    BoardLayout {
        zones: &IT8950_2_DEVICE,
        layout_id: 0x1820004D,
        device_num: 0,
        name: "H810M D2HX SI GEN5",
    },
    BoardLayout {
        zones: &IT8950_1_DEVICE,
        layout_id: 0x00F1004D,
        device_num: 0,
        name: "Z890M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0150005F,
        device_num: 0,
        name: "A520 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0040005F,
        device_num: 0,
        name: "A520I AC",
    },
    BoardLayout {
        zones: &IT5702_46_DEVICE,
        layout_id: 0x0050005F,
        device_num: 0,
        name: "A520M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0040005F,
        device_num: 0,
        name: "A520M DS3H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0040005F,
        device_num: 0,
        name: "A520M DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0040005F,
        device_num: 0,
        name: "A520M H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0040005F,
        device_num: 0,
        name: "A520M S2H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1330005F,
        device_num: 0,
        name: "A620I AX",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "A620M C",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "A620M DS3H",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "A620M DS3H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "A620M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "A620M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "A620M GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "A620M GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "A620M H",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "A620M H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "A620M S2H",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "A620M S2H",
    },
    BoardLayout {
        zones: &IT5702_16_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B450M DS3H V3",
    },
    BoardLayout {
        zones: &IT5702_16_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B450M DS3H WIFI",
    },
    BoardLayout {
        zones: &IT5702_29_DEVICE,
        layout_id: 0x1170005F,
        device_num: 0,
        name: "B460 AORUS PRO AC",
    },
    BoardLayout {
        zones: &IT5702_23_DEVICE,
        layout_id: 0x1060005F,
        device_num: 0,
        name: "B460M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_23_DEVICE,
        layout_id: 0x1060005F,
        device_num: 0,
        name: "B460M AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x1080005F,
        device_num: 0,
        name: "B460M DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_5_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B460M DS3H V2",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS ELITE AX V2",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS ELITE AX V3",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS ELITE V2",
    },
    BoardLayout {
        zones: &IT5702_33_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "B550 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS PRO AC",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "B550 AORUS PRO V2",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 EAGLE",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 EAGLE WIFI6",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 GAMING X V2",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 VISION D",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 VISION D-P",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 UD AC",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "B550 UD AC-Y1",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x0360007F,
        device_num: 0,
        name: "B550I AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_34_DEVICE,
        layout_id: 0x0050005F,
        device_num: 0,
        name: "B550M AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_34_DEVICE,
        layout_id: 0x0050005F,
        device_num: 0,
        name: "B550M AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_34_DEVICE,
        layout_id: 0x0050005F,
        device_num: 0,
        name: "B550M AORUS PRO-P",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M DS3H",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M DS3H AC R2",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M DS3H R2",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0020005F,
        device_num: 0,
        name: "B550M GAMING",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0030005F,
        device_num: 0,
        name: "B550M GAMING X WIFI6",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0020005F,
        device_num: 0,
        name: "B550M H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0020005F,
        device_num: 0,
        name: "B550M S2H",
    },
    BoardLayout {
        zones: &IT5702_34_DEVICE,
        layout_id: 0x1150005F,
        device_num: 0,
        name: "B560 AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_5_DEVICE,
        layout_id: 0x1160005F,
        device_num: 0,
        name: "B560 DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1120005F,
        device_num: 0,
        name: "B560 HD3",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x1310007F,
        device_num: 0,
        name: "B560I AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_23_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B560M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_23_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B560M AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_23_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B560M AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M D2V",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M D3H",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M DS3H",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1060005F,
        device_num: 0,
        name: "B560M DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M DS3H PLUS",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M GAMING HD",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M H",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x1020005F,
        device_num: 0,
        name: "B560M POWER",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0910005F,
        device_num: 0,
        name: "B650 AERO G",
    },
    BoardLayout {
        zones: &IT5702_31_DEVICE,
        layout_id: 0x0960015F,
        device_num: 0,
        name: "B650 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_31_DEVICE,
        layout_id: 0x0960015F,
        device_num: 0,
        name: "B650 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_14_DEVICE,
        layout_id: 0x2110015F,
        device_num: 0,
        name: "B650 AORUS ELITE AX ICE",
    },
    BoardLayout {
        zones: &IT5702_14_DEVICE,
        layout_id: 0x2110015F,
        device_num: 0,
        name: "B650 AORUS ELITE AX V2",
    },
    BoardLayout {
        zones: &IT5702_14_DEVICE,
        layout_id: 0x2110015F,
        device_num: 0,
        name: "B650 AORUS ELITE V2",
    },
    BoardLayout {
        zones: &IT5702_14_DEVICE,
        layout_id: 0x2110015F,
        device_num: 0,
        name: "B650E AORUS ELITE X AX ICE",
    },
    BoardLayout {
        zones: &IT5702_36_DEVICE,
        layout_id: 0x09A001DF,
        device_num: 0,
        name: "B650 AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_7_DEVICE,
        layout_id: 0x2130005F,
        device_num: 0,
        name: "B650 EAGLE",
    },
    BoardLayout {
        zones: &IT5702_7_DEVICE,
        layout_id: 0x2130005F,
        device_num: 0,
        name: "B650 EAGLE AX",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0910005F,
        device_num: 0,
        name: "B650 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0910005F,
        device_num: 0,
        name: "B650 GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0910005F,
        device_num: 0,
        name: "B650 GAMING X AX V2",
    },
    BoardLayout {
        zones: &IT5702_2_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B650 UD AC",
    },
    BoardLayout {
        zones: &IT5702_2_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B650 UD AX",
    },
    BoardLayout {
        zones: &IT5702_36_DEVICE,
        layout_id: 0x09A001DF,
        device_num: 0,
        name: "B650E AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_27_DEVICE,
        layout_id: 0x214001DF,
        device_num: 0,
        name: "B650E AORUS PRO X USB4",
    },
    BoardLayout {
        zones: &IT5702_9_DEVICE,
        layout_id: 0x0950005F,
        device_num: 0,
        name: "B650E AORUS TACHYON",
    },
    BoardLayout {
        zones: &IT5702_3_DEVICE,
        layout_id: 0x0B30005F,
        device_num: 0,
        name: "B650I AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0B20005F,
        device_num: 0,
        name: "B650I AX",
    },
    BoardLayout {
        zones: &IT5702_31_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B650M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_31_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B650M AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_31_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B650M AORUS ELITE AX ICE",
    },
    BoardLayout {
        zones: &IT5702_31_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B650M AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M C",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M C V2",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M C V3",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M D2H",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M D2H DDR4",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M D2HP",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M D3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M D3HP",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M D3HP AX",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M DS3H",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M DS3H",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M DS3H AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M DS3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M GAMING AC",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M GAMING AC DDR4",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M GAMING DDR4",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M GAMING PLUS WIFI",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M GAMING WIFI",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M GAMING WIFI6E",
    },
    BoardLayout {
        zones: &IT5702_10_DEVICE,
        layout_id: 0x0840015F,
        device_num: 0,
        name: "B650M GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_18_DEVICE,
        layout_id: 0x0880015F,
        device_num: 0,
        name: "B650M GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M H",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M K",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B650M K",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B660M POWER DDR4",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B650M S2H",
    },
    BoardLayout {
        zones: &IT5702_32_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B660 AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_32_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B660 AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x094001DF,
        device_num: 0,
        name: "B660 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x094001DF,
        device_num: 0,
        name: "B660 AORUS MASTER DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 DS3H AC DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 DS3H AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 DS3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 GAMING X AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B660 GAMING X DDR4",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x0B5001DF,
        device_num: 0,
        name: "B660I AORUS PRO DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B660M AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B660M AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0870015F,
        device_num: 0,
        name: "B660M AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0870015F,
        device_num: 0,
        name: "B660M AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0870015F,
        device_num: 0,
        name: "B660M AORUS PRO AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0870015F,
        device_num: 0,
        name: "B660M AORUS PRO DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B660M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B660M GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B660M GAMING X AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B660M GAMING X DDR4",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z690I AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z690I AORUS ULTRA DDR4",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z690I AORUS ULTRA LITE",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z690I AORUS ULTRA LITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z690I AORUS ULTRA PLUS",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z690I AORUS ULTRA PLUS DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x094001DF,
        device_num: 0,
        name: "B760 AORUS MASTER DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H AC",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H AC DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H AX V2",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 DS3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 GAMING X AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "B760 GAMING X DDR4",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x0B3001DF,
        device_num: 0,
        name: "B760I AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x0B3001DF,
        device_num: 0,
        name: "B760I AORUS PRO DDR4",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B760M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B760M AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B760M AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0860015F,
        device_num: 0,
        name: "B760M AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_35_DEVICE,
        layout_id: 0x181001DF,
        device_num: 0,
        name: "B760M AORUS ELITE X AX",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0840015F,
        device_num: 0,
        name: "B760M AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0840015F,
        device_num: 0,
        name: "B760M AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0840015F,
        device_num: 0,
        name: "B760M AORUS PRO AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0840015F,
        device_num: 0,
        name: "B760M AORUS PRO DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B760M C",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B760M C V2",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D2H",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D2H DDR4",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D3H",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D3HP",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D3HP DDR4",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M D3HP WIFI6",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M DS3H",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M DS3H AX",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M DS3H AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M DS3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_19_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B760M G AX",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M GAMING",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M GAMING AC",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M GAMING AC DDR4",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M GAMING DDR4",
    },
    BoardLayout {
        zones: &IT5702_12_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M GAMING PLUS WIFI DDR4",
    },
    BoardLayout {
        zones: &IT5702_19_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B760M GAMING WIFI",
    },
    BoardLayout {
        zones: &IT5702_19_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B760M GAMING WIFI PLUS",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B760M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B760M GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B760M GAMING X AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B760M GAMING X DDR4",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x1830005F,
        device_num: 0,
        name: "B760M H V2",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M POWER",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0810005F,
        device_num: 0,
        name: "B760M POWER DDR4",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034001DF,
        device_num: 0,
        name: "Z790I AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_29_DEVICE,
        layout_id: 0x0960005F,
        device_num: 0,
        name: "H470 AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_13_DEVICE,
        layout_id: 0x0970005F,
        device_num: 0,
        name: "H470 HD3",
    },
    BoardLayout {
        zones: &IT5702_8_DEVICE,
        layout_id: 0x0B50007F,
        device_num: 0,
        name: "H470I AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_5_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "H470M DS3H",
    },
    BoardLayout {
        zones: &IT5702_1_DEVICE,
        layout_id: 0x1810005F,
        device_num: 0,
        name: "H610M D3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_1_DEVICE,
        layout_id: 0x1810005F,
        device_num: 0,
        name: "H610M D3H WIFI DDR4",
    },
    BoardLayout {
        zones: &IT5702_1_DEVICE,
        layout_id: 0x1810005F,
        device_num: 0,
        name: "H610M D3W",
    },
    BoardLayout {
        zones: &IT5702_1_DEVICE,
        layout_id: 0x1810005F,
        device_num: 0,
        name: "H610M D3W WIFI6",
    },
    BoardLayout {
        zones: &IT5702_1_DEVICE,
        layout_id: 0x1810005F,
        device_num: 0,
        name: "H610M GAMING WIFI DDR4",
    },
    BoardLayout {
        zones: &IT5702_7_DEVICE,
        layout_id: 0x2A10005F,
        device_num: 0,
        name: "TRX50 AERO D",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x2110005F,
        device_num: 0,
        name: "W480 VISION D",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0110015F,
        device_num: 0,
        name: "X570S AERO G",
    },
    BoardLayout {
        zones: &IT5702_45_DEVICE,
        layout_id: 0x0120015F,
        device_num: 0,
        name: "X570S AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_45_DEVICE,
        layout_id: 0x0120015F,
        device_num: 0,
        name: "X570S AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_33_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "X570S AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_38_DEVICE,
        layout_id: 0x0150015F,
        device_num: 0,
        name: "X570S AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_45_DEVICE,
        layout_id: 0x0120015F,
        device_num: 0,
        name: "X570S GAMING X",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x034000FF,
        device_num: 0,
        name: "X570SI AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "X670 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_39_DEVICE,
        layout_id: 0x023001DF,
        device_num: 1,
        name: "X670E AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "X670 GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_7_DEVICE,
        layout_id: 0x1910005F,
        device_num: 0,
        name: "X670 GAMING X AX V2",
    },
    BoardLayout {
        zones: &IT5702_36_DEVICE,
        layout_id: 0x024001DF,
        device_num: 0,
        name: "X670E AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_20_DEVICE,
        layout_id: 0x192001DF,
        device_num: 0,
        name: "X670E AORUS PRO X",
    },
    BoardLayout {
        zones: &IT5702_24_DEVICE,
        layout_id: 0x023001DF,
        device_num: 0,
        name: "X670E AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_29_DEVICE,
        layout_id: 0x0160005F,
        device_num: 0,
        name: "Z490 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_29_DEVICE,
        layout_id: 0x0160005F,
        device_num: 0,
        name: "Z490 AORUS ELITE AC",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "Z490 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "Z490 AORUS MASTER WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_29_DEVICE,
        layout_id: 0x0160005F,
        device_num: 0,
        name: "Z490 AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "Z490 AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "Z490 AORUS ULTRA G2",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x029001DF,
        device_num: 0,
        name: "Z490 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_42_DEVICE,
        layout_id: 0x029001DF,
        device_num: 1,
        name: "Z490 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x029001DF,
        device_num: 0,
        name: "Z490 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_42_DEVICE,
        layout_id: 0x029001DF,
        device_num: 1,
        name: "Z490 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "Z490 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "Z490 GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "Z490 UD",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "Z490 UD AC",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z490 VISION D",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x01B0005F,
        device_num: 0,
        name: "Z490 VISION G",
    },
    BoardLayout {
        zones: &IT5702_8_DEVICE,
        layout_id: 0x0350007F,
        device_num: 0,
        name: "Z490I AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_5_DEVICE,
        layout_id: 0x00A0005F,
        device_num: 0,
        name: "Z490M",
    },
    BoardLayout {
        zones: &IT5702_23_DEVICE,
        layout_id: 0x0040005F,
        device_num: 0,
        name: "Z490M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_34_DEVICE,
        layout_id: 0x01A0005F,
        device_num: 0,
        name: "Z590 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_34_DEVICE,
        layout_id: 0x01A0005F,
        device_num: 0,
        name: "Z590 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x0170005F,
        device_num: 0,
        name: "Z590 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_29_DEVICE,
        layout_id: 0x0160005F,
        device_num: 0,
        name: "Z590 AORUS PRO AX",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z590 AORUS TACHYON",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z590 AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_30_DEVICE,
        layout_id: 0x02B001DF,
        device_num: 0,
        name: "Z590 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x029001DF,
        device_num: 0,
        name: "Z590 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_42_DEVICE,
        layout_id: 0x029001DF,
        device_num: 1,
        name: "Z590 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z590 D",
    },
    BoardLayout {
        zones: &IT5702_32_DEVICE,
        layout_id: 0x0140005F,
        device_num: 0,
        name: "Z590 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z590 UD",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z590 UD AC",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z590 VISION D",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z590 VISION G",
    },
    BoardLayout {
        zones: &IT5702_28_DEVICE,
        layout_id: 0x0350007F,
        device_num: 0,
        name: "Z590I AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_4_DEVICE,
        layout_id: 0x0310005F,
        device_num: 0,
        name: "Z590I VISION D",
    },
    BoardLayout {
        zones: &IT5702_26_DEVICE,
        layout_id: 0x0020005F,
        device_num: 0,
        name: "Z590M",
    },
    BoardLayout {
        zones: &IT5702_26_DEVICE,
        layout_id: 0x0020005F,
        device_num: 0,
        name: "Z590M GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 AERO D",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 AERO G",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 AERO G DDR4",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "Z690 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "Z690 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "Z690 AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "Z690 AORUS ELITE AX DDR4 V2",
    },
    BoardLayout {
        zones: &IT5702_37_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "Z690 AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_44_DEVICE,
        layout_id: 0x017001DF,
        device_num: 0,
        name: "Z690 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z690 AORUS PRO",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z690 AORUS PRO DDR4",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0120015F,
        device_num: 0,
        name: "Z690 AORUS TACHYON",
    },
    BoardLayout {
        zones: &IT5702_22_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z690 AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x028001DF,
        device_num: 0,
        name: "Z690 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_43_DEVICE,
        layout_id: 0x028001DF,
        device_num: 1,
        name: "Z690 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x029001DF,
        device_num: 0,
        name: "Z690 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_41_DEVICE,
        layout_id: 0x029001DF,
        device_num: 1,
        name: "Z690 AORUS XTREME WATERFORCE",
    },
    BoardLayout {
        zones: &IT5702_32_DEVICE,
        layout_id: 0x01A001DF,
        device_num: 0,
        name: "Z690 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_32_DEVICE,
        layout_id: 0x01A001DF,
        device_num: 0,
        name: "Z690 GAMING X DDR4",
    },
    BoardLayout {
        zones: &IT5702_32_DEVICE,
        layout_id: 0x01A001DF,
        device_num: 0,
        name: "Z690 GAMING X DDR4 V2",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD AC",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD AX DDR4 V2",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD AX V2",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z690 UD DDR4 V2",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0010005F,
        device_num: 0,
        name: "Z690M AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0010005F,
        device_num: 0,
        name: "Z690M AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_11_DEVICE,
        layout_id: 0x00C0005F,
        device_num: 0,
        name: "Z690M DS3H DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 AERO G",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS ELITE AX DDR4",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS ELITE AX ICE",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS ELITE AX-W",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS ELITE DDR4",
    },
    BoardLayout {
        zones: &IT5702_15_DEVICE,
        layout_id: 0x1120015F,
        device_num: 0,
        name: "Z790 AORUS ELITE X",
    },
    BoardLayout {
        zones: &IT5702_15_DEVICE,
        layout_id: 0x1120015F,
        device_num: 0,
        name: "Z790 AORUS ELITE X AX",
    },
    BoardLayout {
        zones: &IT5702_15_DEVICE,
        layout_id: 0x1120015F,
        device_num: 0,
        name: "Z790 AORUS ELITE X WIFI7",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "Z790 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_39_DEVICE,
        layout_id: 0x015001DF,
        device_num: 1,
        name: "Z790 AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5702_7_DEVICE,
        layout_id: 0x123001DF,
        device_num: 0,
        name: "Z790 AORUS MASTER X",
    },
    BoardLayout {
        zones: &IT5702_39_DEVICE,
        layout_id: 0x123001DF,
        device_num: 1,
        name: "Z790 AORUS MASTER X",
    },
    BoardLayout {
        zones: &IT5702_20_DEVICE,
        layout_id: 0x111001DF,
        device_num: 0,
        name: "Z790 AORUS PRO X",
    },
    BoardLayout {
        zones: &IT5702_20_DEVICE,
        layout_id: 0x111001DF,
        device_num: 0,
        name: "Z790 AORUS PRO X WIFI7",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0130015F,
        device_num: 0,
        name: "Z790 AORUS TACHYON",
    },
    BoardLayout {
        zones: &IT5702_15_DEVICE,
        layout_id: 0x1120015F,
        device_num: 0,
        name: "Z790 AORUS TACHYON X",
    },
    BoardLayout {
        zones: &IT5702_21_DEVICE,
        layout_id: 0x124001DF,
        device_num: 0,
        name: "Z790 AORUS XTREME X",
    },
    BoardLayout {
        zones: &IT5702_21_DEVICE,
        layout_id: 0x1250005F,
        device_num: 0,
        name: "Z790 AORUS XTREME X ICE",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x026001DF,
        device_num: 0,
        name: "Z790 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_40_DEVICE,
        layout_id: 0x026001DF,
        device_num: 1,
        name: "Z790 AORUS XTREME",
    },
    BoardLayout {
        zones: &IT5702_40_DEVICE,
        layout_id: 0x124001DF,
        device_num: 1,
        name: "Z790 AORUS XTREME X",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z790 D",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z790 D AC",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z790 D AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 D DDR4",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z790 D WIFI",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z790 EAGLE",
    },
    BoardLayout {
        zones: &IT5702_6_DEVICE,
        layout_id: 0x0180005F,
        device_num: 0,
        name: "Z790 EAGLE AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0920005F,
        device_num: 0,
        name: "Z790 GAMING PLUS AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 GAMING X",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 GAMING X AX",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 S DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 S WIFI DDR4",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 UD",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 UD AC",
    },
    BoardLayout {
        zones: &IT5702_17_DEVICE,
        layout_id: 0x0120005F,
        device_num: 0,
        name: "Z790 UD AX",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0030015F,
        device_num: 0,
        name: "Z790M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0030015F,
        device_num: 0,
        name: "Z790M AORUS ELITE AX",
    },
    BoardLayout {
        zones: &IT5702_25_DEVICE,
        layout_id: 0x0030015F,
        device_num: 0,
        name: "Z790M AORUS ELITE AX ICE",
    },
    BoardLayout {
        zones: &IT5711_1_DEVICE,
        layout_id: 0x4310005F,
        device_num: 0,
        name: "A620I AX",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x4020005F,
        device_num: 0,
        name: "A620M DS3H",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x4020005F,
        device_num: 0,
        name: "A620M GAMING X",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x4030005F,
        device_num: 0,
        name: "A620M H",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x4030005F,
        device_num: 0,
        name: "A620M S2H",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x311001DF,
        device_num: 0,
        name: "B650E AORUS STEALTH ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x3130005F,
        device_num: 0,
        name: "B650E EAGLE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x3030005F,
        device_num: 0,
        name: "B650EM C",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x3030005F,
        device_num: 0,
        name: "B650EM DS3H WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x3030005F,
        device_num: 0,
        name: "B650EM FORCE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B760 DS3H GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B760 DS3H WIFI6E GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B760 GAMING X DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B760 GAMING X GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2120005F,
        device_num: 0,
        name: "B760 GAMING X WIFI6E GEN5",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x2030015F,
        device_num: 0,
        name: "B760M AORUS ELITE DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x2030015F,
        device_num: 0,
        name: "B760M AORUS ELITE GEN5",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x2030015F,
        device_num: 0,
        name: "B760M AORUS ELITE WIFI6E DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x2030015F,
        device_num: 0,
        name: "B760M AORUS ELITE WIFI6E GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2020005F,
        device_num: 0,
        name: "B760M C V3",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M DS3H DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M DS3H GEN5",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M DS3H WIFI6E DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M DS3H WIFI6E GEN5",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M GAMING AC DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M GAMING WIFI6 PLUS GEN5",
    },
    BoardLayout {
        zones: &IT5711_6_DEVICE,
        layout_id: 0x2010005F,
        device_num: 0,
        name: "B760M GAMING WIFI6E GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2020005F,
        device_num: 0,
        name: "B760M GAMING X DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2020005F,
        device_num: 0,
        name: "B760M GAMING X GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2020005F,
        device_num: 0,
        name: "B760M GAMING X WIFI6E DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x2030015F,
        device_num: 0,
        name: "B760M GAMING X WIFI6E DDR4 GEN5",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2020005F,
        device_num: 0,
        name: "B760M GAMING X WIFI6E GEN5",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x112001DF,
        device_num: 0,
        name: "B840 EAGLE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x112001DF,
        device_num: 0,
        name: "B840 GAMING X WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x102001DF,
        device_num: 0,
        name: "B840M AORUS ELITE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x1010005F,
        device_num: 0,
        name: "B840M D2H",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B840M D3HP",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B840M D3HP WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x1010005F,
        device_num: 0,
        name: "B840M DS3H",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x1010005F,
        device_num: 0,
        name: "B840M DS3H WIFI6",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x1010005F,
        device_num: 0,
        name: "B840M EAGLE WIFI6",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B840M FORCE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x1040005F,
        device_num: 0,
        name: "B840M GAMING PLUS WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x1010005F,
        device_num: 0,
        name: "B840M GAMING X WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x1030005F,
        device_num: 0,
        name: "B840M H",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 AI TOP",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B850 AORUS ELITE-P ICE",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x094001DF,
        device_num: 0,
        name: "B850 AORUS ELITE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x094001DF,
        device_num: 0,
        name: "B850 AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B850 AORUS ELITE X3D",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 AORUS STEALTH",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 AORUS STEALTH ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 EAGLE ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 EAGLE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 EAGLE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0930005F,
        device_num: 0,
        name: "B850 GAMING WIFI6",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x094001DF,
        device_num: 0,
        name: "B850 GAMING X WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x0B20005F,
        device_num: 0,
        name: "B850I AORUS PRO",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x084001DF,
        device_num: 0,
        name: "B850M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x084001DF,
        device_num: 0,
        name: "B850M AORUS ELITE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x084001DF,
        device_num: 0,
        name: "B850M AORUS ELITE WIFI6E ICE",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x084001DF,
        device_num: 0,
        name: "B850M AORUS ELITE WIFI7 ICE-P",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x085001DF,
        device_num: 0,
        name: "B850M AORUS PRO WIFI7",
    },
    BoardLayout {
        zones: &IT5711_21_DEVICE,
        layout_id: 0x087001DF,
        device_num: 0,
        name: "B850M AORUS STEALTH",
    },
    BoardLayout {
        zones: &IT5711_21_DEVICE,
        layout_id: 0x087001DF,
        device_num: 0,
        name: "B850M AORUS STEALTH ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M C",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x0820005F,
        device_num: 0,
        name: "B850M D3HP",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M DS3H",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M DS3H ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M EAGLE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M EAGLE WIFI6E ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M EAGLE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M FORCE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M FORCE V2",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M FORCE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0830005F,
        device_num: 0,
        name: "B850M FORCE WIFI6E V2",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x084001DF,
        device_num: 0,
        name: "B850M GAMING X WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B860 AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0940005F,
        device_num: 0,
        name: "B860 DS3H",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0940005F,
        device_num: 0,
        name: "B860 DS3H WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B860 EAGLE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x096001DF,
        device_num: 0,
        name: "B860 GAMING X WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_2_DEVICE,
        layout_id: 0x0B10005F,
        device_num: 0,
        name: "B860I AORUS PRO ICE",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x086001DF,
        device_num: 0,
        name: "B860M AORUS ELITE",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x086001DF,
        device_num: 0,
        name: "B860M AORUS ELITE WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x086001DF,
        device_num: 0,
        name: "B860M AORUS ELITE WIFI6E ICE",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x086001DF,
        device_num: 0,
        name: "B860M AORUS PRO WIFI7",
    },
    BoardLayout {
        zones: &IT5711_8_DEVICE,
        layout_id: 0x0850005F,
        device_num: 0,
        name: "B860M C",
    },
    BoardLayout {
        zones: &IT5711_7_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B860M D2H",
    },
    BoardLayout {
        zones: &IT5711_8_DEVICE,
        layout_id: 0x0850005F,
        device_num: 0,
        name: "B860M DS3H",
    },
    BoardLayout {
        zones: &IT5711_8_DEVICE,
        layout_id: 0x0850005F,
        device_num: 0,
        name: "B860M DS3H WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_8_DEVICE,
        layout_id: 0x0850005F,
        device_num: 0,
        name: "B860M EAGLE PLUS WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_7_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B860M EAGLE V2",
    },
    BoardLayout {
        zones: &IT5711_7_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B860M EAGLE WIFI6",
    },
    BoardLayout {
        zones: &IT5711_7_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B860M EAGLE WIFI6 V2",
    },
    BoardLayout {
        zones: &IT5711_7_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B860M GAMING WIFI6",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0840005F,
        device_num: 0,
        name: "B860M GAMING X",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0840005F,
        device_num: 0,
        name: "B860M GAMING X WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_7_DEVICE,
        layout_id: 0x0870005F,
        device_num: 0,
        name: "B860M POWER",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x3910005F,
        device_num: 0,
        name: "TRX50 AI TOP",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x2210005F,
        device_num: 0,
        name: "W790 AI TOP",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x1110005F,
        device_num: 0,
        name: "W880 AI TOP",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "X870 AORUS ELITE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "X870 AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_10_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870 AORUS ELITE X3D",
    },
    BoardLayout {
        zones: &IT5711_10_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870 AORUS ELITE X3D ICE",
    },
    BoardLayout {
        zones: &IT5711_20_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870 AORUS STEALTH",
    },
    BoardLayout {
        zones: &IT5711_20_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870 AORUS STEALTH ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0230005F,
        device_num: 0,
        name: "X870 AORUS TACHYON ICE",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "X870 EAGLE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0230005F,
        device_num: 0,
        name: "X870 GAMING WIFI6",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "X870 GAMING X WIFI7",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AERO X3D DARK WOOD",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AERO X3D WOOD",
    },
    BoardLayout {
        zones: &IT5711_10_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870E AORUS ELITE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_10_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870E AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AORUS ELITE X3D",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AORUS ELITE X3D ICE",
    },
    BoardLayout {
        zones: &IT5711_13_DEVICE,
        layout_id: 0x017001DF,
        device_num: 0,
        name: "X870E AORUS MASTER",
    },
    BoardLayout {
        zones: &IT5711_13_DEVICE,
        layout_id: 0x017001DF,
        device_num: 0,
        name: "X870E AORUS MASTER X3D",
    },
    BoardLayout {
        zones: &IT5711_13_DEVICE,
        layout_id: 0x017001DF,
        device_num: 0,
        name: "X870E AORUS MASTER X3D ICE",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AORUS PRO",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AORUS PRO ICE",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AORUS PRO X3D",
    },
    BoardLayout {
        zones: &IT5711_11_DEVICE,
        layout_id: 0x016001DF,
        device_num: 0,
        name: "X870E AORUS PRO X3D ICE",
    },
    BoardLayout {
        zones: &IT5711_14_DEVICE,
        layout_id: 0x028001DF,
        device_num: 0,
        name: "X870E AORUS XTREME AI TOP",
    },
    BoardLayout {
        zones: &IT5711_18_DEVICE,
        layout_id: 0x029001DF,
        device_num: 1,
        name: "X870E AORUS XTREME X3D AI TOP",
    },
    BoardLayout {
        zones: &IT5711_16_DEVICE,
        layout_id: 0x029001DF,
        device_num: 0,
        name: "X870E AORUS XTREME X3D AI TOP",
    },
    BoardLayout {
        zones: &IT5711_10_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870E EAGLE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_10_DEVICE,
        layout_id: 0x015001DF,
        device_num: 0,
        name: "X870E EAGLE X3D WIFI7",
    },
    BoardLayout {
        zones: &IT5711_3_DEVICE,
        layout_id: 0x0310005F,
        device_num: 0,
        name: "X870I AORUS PRO ICE",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x004001DF,
        device_num: 0,
        name: "X870M AORUS ELITE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_9_DEVICE,
        layout_id: 0x004001DF,
        device_num: 0,
        name: "X870M AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z890 AERO D",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z890 AERO G",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z890 AI TOP",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 AORUS ELITE DUO X",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 AORUS ELITE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 AORUS ELITE WIFI7 PLUS",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 AORUS ELITE X ICE",
    },
    BoardLayout {
        zones: &IT5711_13_DEVICE,
        layout_id: 0x026001DF,
        device_num: 0,
        name: "Z890 AORUS MASTER AI TOP",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 AORUS PRO ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0210005F,
        device_num: 0,
        name: "Z890 AORUS TACHYON DUO X ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0210005F,
        device_num: 0,
        name: "Z890 AORUS TACHYON ICE",
    },
    BoardLayout {
        zones: &IT5711_17_DEVICE,
        layout_id: 0x027001DF,
        device_num: 0,
        name: "Z890 AORUS XTREME AI TOP",
    },
    BoardLayout {
        zones: &IT5711_19_DEVICE,
        layout_id: 0x027001DF,
        device_num: 1,
        name: "Z890 AORUS XTREME AI TOP",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z890 D PLUS",
    },
    BoardLayout {
        zones: &IT5711_15_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "Z890 EAGLE",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 EAGLE PLUS",
    },
    BoardLayout {
        zones: &IT5711_15_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "Z890 EAGLE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x013001DF,
        device_num: 0,
        name: "Z890 EAGLE WIFI7 PLUS",
    },
    BoardLayout {
        zones: &IT5711_15_DEVICE,
        layout_id: 0x014001DF,
        device_num: 0,
        name: "Z890 GAMING X WIFI7",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z890 UD",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0110005F,
        device_num: 0,
        name: "Z890 UD WIFI6E",
    },
    BoardLayout {
        zones: &IT5711_4_DEVICE,
        layout_id: 0x032001DF,
        device_num: 0,
        name: "Z890I AORUS ULTRA",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x003001DF,
        device_num: 0,
        name: "Z890M AORUS ELITE WIFI7",
    },
    BoardLayout {
        zones: &IT5711_12_DEVICE,
        layout_id: 0x003001DF,
        device_num: 0,
        name: "Z890M AORUS ELITE WIFI7 ICE",
    },
    BoardLayout {
        zones: &IT5711_5_DEVICE,
        layout_id: 0x0010005F,
        device_num: 0,
        name: "Z890M FORCE DUO X WIFI7",
    },
];
