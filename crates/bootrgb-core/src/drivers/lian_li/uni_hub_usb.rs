// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The hubs OpenRGB drives with libusb vendor control transfers: the
//! original Uni Hub (0cf2:7750, `LianLiUniHubController`) and the Uni Hub
//! AL with firmware v1.0 (0cf2:a101, `LianLiUniHub_AL10Controller`).
//!
//! Every write is `bmRequestType 0x40, bRequest 0x80, wValue 0` with the
//! register address as `wIndex` and the payload as data; a "commit" writes
//! `01` to a commit address and waits 5 ms. Colours are in R, B, G order.

use std::thread;
use std::time::Duration;

use super::{
    channel_zones, find_usb_device, import_colors, io_error, parse_usb_location, resize,
    usb_device_of, zone_colors, ENE_VID, PACKET_PAUSE, VENDOR,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;
use crate::usb::{self, UsbDevice};

/// OpenRGB `UNI_HUB_PID`.
pub(super) const UNI_HUB_PID: u16 = 0x7750;
/// OpenRGB `UNI_HUB_AL_PID`.
pub(super) const UNI_HUB_AL_PID: u16 = 0xA101;

const UNI_HUB_NAME: &str = "Lian Li Uni Hub";
pub(super) const UNI_HUB_AL_NAME: &str = "Lian Li Uni Hub - AL";

const CHANNELS: usize = 4;
const REQUEST_TYPE_VENDOR_OUT: u8 = 0x40;
const REQUEST_WRITE: u8 = 0x80;
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(1000);

/// One vendor control write followed by a pause (zero for none).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct ControlWrite {
    pub index: u16,
    pub data: Vec<u8>,
    pub pause: Duration,
}

impl ControlWrite {
    fn new(index: u16, data: Vec<u8>) -> ControlWrite {
        ControlWrite {
            index,
            data,
            pause: Duration::ZERO,
        }
    }

    fn paused(index: u16, data: Vec<u8>) -> ControlWrite {
        ControlWrite {
            index,
            data,
            pause: PACKET_PAUSE,
        }
    }
}

/// `UNIHUB_ANY_FAN_COUNT_*`: 0 fans is a dummy 0xFF, n fans is n - 1.
fn any_fan_count(fans: usize) -> u8 {
    match fans {
        0 => 0xFF,
        1..=4 => (fans - 1) as u8,
        _ => 0x00,
    }
}

// ----------------------------------------------------------------------
// Uni Hub (0cf2:7750)
// ----------------------------------------------------------------------

const UNIHUB_ACTION_ADDRESS: u16 = 0xE021;
const UNIHUB_COMMIT_ADDRESS: u16 = 0xE02F;
const UNIHUB_CHANLED_COUNT: usize = 0x40;
const UNIHUB_FAN_COUNT_OFFSETS: [u8; CHANNELS] = [0x00, 0x10, 0x20, 0x30];
const UNIHUB_LED_ACTION_ADDRESSES: [u16; CHANNELS] = [0xE300, 0xE3C0, 0xE480, 0xE540];
const UNIHUB_LED_COMMIT_ADDRESSES: [u16; CHANNELS] = [0xE02F, 0xE03F, 0xE04F, 0xE05F];
/// Mode address per channel; speed, direction and brightness follow at +1,
/// +2 and +8.
const UNIHUB_LED_MODE_ADDRESSES: [u16; CHANNELS] = [0xE021, 0xE031, 0xE041, 0xE051];
const UNIHUB_LED_MODE_STATIC_COLOR: u8 = 0x01;
/// "Custom" has no speed flag, so OpenRGB sends `UNIHUB_LED_SPEED_000`.
const UNIHUB_LED_SPEED_000: u8 = 0x04;
const UNIHUB_LED_DIRECTION_LTR: u8 = 0x00;
/// Never changed by OpenRGB's RGBController: `UNIHUB_LED_BRIGHTNESS_100`.
const UNIHUB_LED_BRIGHTNESS_100: u8 = 0x00;

/// `convertLedCountToFanCount`: 0 -> 0, 1-16 -> 1, ..., 49-64+ -> 4.
fn uni_hub_fan_count(leds: usize) -> usize {
    match leds {
        0 => 0,
        _ => (leds.min(UNIHUB_CHANLED_COUNT) - 1) / 16 + 1,
    }
}

fn commit(index: u16) -> ControlWrite {
    ControlWrite::paused(index, vec![0x01])
}

/// The writes of `LianLiUniHubController::Synchronize()` after OpenRGB's
/// "Custom" mode was set up with these per-channel colours (sync and RGB
/// header modes off).
pub(super) fn uni_hub_plan(channels: &[Vec<Rgb>]) -> Vec<ControlWrite> {
    let any_counts: Vec<u8> = (0..CHANNELS)
        .map(|channel| any_fan_count(uni_hub_fan_count(channels.get(channel).map_or(0, Vec::len))))
        .collect();
    let mut plan = vec![
        ControlWrite::new(UNIHUB_ACTION_ADDRESS, vec![0x34]),
        commit(UNIHUB_COMMIT_ADDRESS),
    ];

    for channel in 0..CHANNELS {
        // The hub does not know zero fans.
        let count = match any_counts[channel] {
            0xFF => 0x00,
            count => count,
        };
        plan.push(ControlWrite::new(
            UNIHUB_ACTION_ADDRESS,
            vec![0x32, UNIHUB_FAN_COUNT_OFFSETS[channel] | count],
        ));
        plan.push(commit(UNIHUB_COMMIT_ADDRESS));
    }

    for channel in 0..CHANNELS {
        let mode_address = UNIHUB_LED_MODE_ADDRESSES[channel];
        let mut colors = vec![0u8; UNIHUB_CHANLED_COUNT * 3];

        if any_counts[channel] != 0xFF {
            if let Some(leds) = channels.get(channel) {
                for (slot, color) in colors.as_chunks_mut::<3>().0.iter_mut().zip(leds) {
                    *slot = [color.r, color.b, color.g];
                }
            }
        }

        plan.push(ControlWrite::new(
            UNIHUB_LED_ACTION_ADDRESSES[channel],
            colors,
        ));
        plan.push(ControlWrite::new(
            mode_address,
            vec![UNIHUB_LED_MODE_STATIC_COLOR],
        ));
        plan.push(ControlWrite::new(
            mode_address + 1,
            vec![UNIHUB_LED_SPEED_000],
        ));
        plan.push(ControlWrite::new(
            mode_address + 2,
            vec![UNIHUB_LED_DIRECTION_LTR],
        ));
        plan.push(ControlWrite::new(
            mode_address + 8,
            vec![UNIHUB_LED_BRIGHTNESS_100],
        ));
        plan.push(commit(UNIHUB_LED_COMMIT_ADDRESSES[channel]));
    }

    // RGB header pass-through off.
    plan.push(ControlWrite::new(UNIHUB_ACTION_ADDRESS, vec![0x30, 0x00]));
    plan.push(commit(UNIHUB_COMMIT_ADDRESS));
    plan
}

// ----------------------------------------------------------------------
// Uni Hub AL, firmware v1.0 (0cf2:a101)
// ----------------------------------------------------------------------

const AL10_ACTION_ADDRESS: u16 = 0xE020;
const AL10_CHANLED_COUNT: usize = 0x50;
const AL10_LED_ACTION_ADDRESSES: [u16; CHANNELS] = [0xE500, 0xE5F0, 0xE6E0, 0xE7D0];
const AL10_LED_MODE_STATIC_COLOR: u8 = 0x01;
/// "Custom" has no speed flag: OpenRGB sends `UNIHUB_AL10_LED_SPEED_075`.
const AL10_LED_SPEED_075: u8 = 0xFF;
const AL10_LED_DIRECTION_LTR: u8 = 0x00;
/// "Custom" has no brightness flag: `UNIHUB_AL10_LED_BRIGHTNESS_100`.
const AL10_LED_BRIGHTNESS_100: u8 = 0x00;
const AL10_LEDS_PER_FAN: usize = 20;
const AL10_FAN_LEDS: usize = 8;
const AL10_RIM_LEDS: usize = 12;

/// OpenRGB's `convertLedCountToFanCount` for the AL v1.0: 0 -> 0, exact
/// multiples of 20 -> fans, anything else is passed through (an LED strip),
/// which `convertAnyFanCount` then treats as one fan.
fn al10_fan_count(leds: usize) -> usize {
    let leds = leds.min(AL10_CHANLED_COUNT);

    if leds.is_multiple_of(AL10_LEDS_PER_FAN) {
        leds / AL10_LEDS_PER_FAN
    } else {
        leds
    }
}

/// OpenRGB's LED limiter: bright whites above 153 are reduced to 153.
pub(super) fn limit_white(color: Rgb) -> Rgb {
    if color.r > 153 && color.r == color.b && color.r == color.g {
        Rgb::new(153, 153, 153)
    } else {
        color
    }
}

/// The writes of `LianLiUniHub_AL10Controller::Synchronize()` after
/// OpenRGB's "Custom" mode was set up with these per-channel colours.
pub(super) fn al10_plan(channels: &[Vec<Rgb>]) -> Vec<ControlWrite> {
    let mut init = vec![0u8; 16];
    init[0x0F] = 0x01;
    let mut plan = vec![ControlWrite::paused(AL10_ACTION_ADDRESS, init)];

    let any_counts: Vec<u8> = (0..CHANNELS)
        .map(|channel| any_fan_count(al10_fan_count(channels.get(channel).map_or(0, Vec::len))))
        .collect();

    for (channel, &any) in any_counts.iter().enumerate() {
        let count = if any == 0xFF { 0x00 } else { any };
        let mut packet = vec![0u8; 16];
        packet[0x01] = 0x40;
        packet[0x02] = channel as u8 + 1;
        packet[0x03] = count + 1;
        packet[0x0F] = 0x01;
        plan.push(ControlWrite::paused(AL10_ACTION_ADDRESS, packet));
    }

    for (channel, &any) in any_counts.iter().enumerate() {
        let in_use = any != 0xFF;
        let action = AL10_LED_ACTION_ADDRESSES[channel];
        let mode_address = AL10_ACTION_ADDRESS + channel as u16 * 32;

        // 80 LEDs in R, B, G order; LEDs after the configured ones are black.
        let mut colors = vec![0u8; AL10_CHANLED_COUNT * 3];
        if in_use {
            if let Some(leds) = channels.get(channel) {
                for (slot, &color) in colors.as_chunks_mut::<3>().0.iter_mut().zip(leds) {
                    let color = limit_white(color);
                    *slot = [color.r, color.b, color.g];
                }
            }
        }

        let mut led_config = vec![0u8; 16];
        led_config[0x01] = AL10_LED_MODE_STATIC_COLOR;
        led_config[0x02] = AL10_LED_SPEED_075;
        led_config[0x03] = AL10_LED_DIRECTION_LTR;
        if in_use {
            led_config[0x09] = AL10_LED_BRIGHTNESS_100;
        }
        led_config[0x0F] = 0x01;

        for fan in 0..4 {
            let start = fan * AL10_LEDS_PER_FAN * 3;
            plan.push(ControlWrite::paused(
                action + (60 * fan) as u16,
                colors[start..start + AL10_FAN_LEDS * 3].to_vec(),
            ));
        }

        plan.push(ControlWrite::paused(mode_address, led_config.clone()));

        for fan in 0..4 {
            let start = (fan * AL10_LEDS_PER_FAN + AL10_FAN_LEDS) * 3;
            plan.push(ControlWrite::paused(
                action + 24 + (60 * fan) as u16,
                colors[start..start + AL10_RIM_LEDS * 3].to_vec(),
            ));
        }

        plan.push(ControlWrite::paused(mode_address + 16, led_config));
    }

    plan
}

// ----------------------------------------------------------------------
// Devices and drivers
// ----------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    UniHub,
    Al10,
}

struct UsbHub {
    info: DeviceInfo,
    device: UsbDevice,
    protocol: Protocol,
}

impl Device for UsbHub {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let channels = zone_colors(&self.info, colors);
        let plan = match self.protocol {
            Protocol::UniHub => uni_hub_plan(&channels),
            Protocol::Al10 => al10_plan(&channels),
        };

        for write in plan {
            let mut data = write.data;
            self.device
                .control_transfer(
                    REQUEST_TYPE_VENDOR_OUT,
                    REQUEST_WRITE,
                    0,
                    write.index,
                    &mut data,
                    TRANSFER_TIMEOUT,
                )
                .map_err(|err| {
                    io_error(
                        &self.info.name,
                        &format!("control write to 0x{:04X}", write.index),
                        err,
                    )
                })?;

            if !write.pause.is_zero() {
                thread::sleep(write.pause);
            }
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        resize(&mut self.info, zone, leds)
    }
}

/// OpenRGB `DetectLianLiUniHub`: every 0cf2:7750 USB device.
pub(super) struct UniHubDriver;

impl Driver for UniHubDriver {
    fn name(&self) -> &'static str {
        "lian_li_uni_hub"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in usb::enumerate() {
            if !info.matches(ENE_VID, UNI_HUB_PID)
                || !ctx.claim(info.dev_path.display().to_string())
            {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!(
                        "cannot open {} ({UNI_HUB_NAME}): {err}",
                        info.dev_path.display()
                    ));
                    continue;
                }
            };

            devices.push(Box::new(UsbHub {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: UNI_HUB_NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::Cooler,
                    location: info.location(),
                    driver: self.name().into(),
                    zones: channel_zones(CHANNELS, UNIHUB_CHANLED_COUNT),
                },
                device,
                protocol: Protocol::UniHub,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != UNI_HUB_NAME {
            return None;
        }

        let ports = parse_usb_location(&controller.location);
        let info = find_usb_device(ENE_VID, UNI_HUB_PID, ports.as_deref())?;
        let mut config = DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            import_colors(controller),
        );
        config.zone_sizes = controller.zone_sizes();
        Some(config)
    }
}

/// Creates the AL v1.0 device for the USB device behind an AL hidraw node
/// whose product string reported firmware v1.0. The id is the HID node's,
/// so the configuration does not depend on the firmware variant.
pub(super) fn detect_al10(
    ctx: &mut DetectContext,
    hid_info: &HidDeviceInfo,
    driver: &'static str,
) -> Option<Box<dyn Device>> {
    let Some(info) = usb_device_of(hid_info) else {
        ctx.log(format!(
            "{}: no USB device found for {UNI_HUB_AL_NAME} v1.0",
            hid_info.path.display()
        ));
        return None;
    };

    if !ctx.claim(info.dev_path.display().to_string()) {
        return None;
    }

    let device = match info.open() {
        Ok(device) => device,
        Err(err) => {
            ctx.log(format!(
                "cannot open {} ({UNI_HUB_AL_NAME} v1.0): {err}",
                info.dev_path.display()
            ));
            return None;
        }
    };

    Some(Box::new(UsbHub {
        info: DeviceInfo {
            id: hid_info.stable_id(),
            name: UNI_HUB_AL_NAME.into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Cooler,
            location: info.location(),
            driver: driver.into(),
            zones: channel_zones(CHANNELS, AL10_CHANLED_COUNT),
        },
        device,
        protocol: Protocol::Al10,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn indexes(plan: &[ControlWrite]) -> Vec<u16> {
        plan.iter().map(|write| write.index).collect()
    }

    #[test]
    fn fan_counts() {
        assert_eq!(uni_hub_fan_count(0), 0);
        assert_eq!(uni_hub_fan_count(1), 1);
        assert_eq!(uni_hub_fan_count(16), 1);
        assert_eq!(uni_hub_fan_count(17), 2);
        assert_eq!(uni_hub_fan_count(64), 4);
        assert_eq!(uni_hub_fan_count(200), 4);
        assert_eq!(any_fan_count(0), 0xFF);
        assert_eq!(any_fan_count(3), 0x02);
        assert_eq!(any_fan_count(30), 0x00);

        assert_eq!(al10_fan_count(0), 0);
        assert_eq!(al10_fan_count(40), 2);
        assert_eq!(al10_fan_count(30), 30);
        assert_eq!(al10_fan_count(100), 4);
        assert_eq!(any_fan_count(al10_fan_count(30)), 0x00);
    }

    #[test]
    fn uni_hub_synchronize_sequence() {
        let red = Rgb::new(0x11, 0x22, 0x33);
        let channels = vec![vec![red; 17], vec![], vec![], vec![]];
        let plan = uni_hub_plan(&channels);

        // init + commit, 4 x (fan count + commit), 4 x 6 LED writes, header + commit
        assert_eq!(plan.len(), 2 + 8 + 24 + 2);
        assert_eq!(plan[0], ControlWrite::new(0xE021, vec![0x34]));
        assert_eq!(plan[1], ControlWrite::paused(0xE02F, vec![0x01]));
        // channel 1: 17 LEDs = 2 fans -> 0x01; empty channels report one fan
        assert_eq!(plan[2].data, [0x32, 0x01]);
        assert_eq!(plan[4].data, [0x32, 0x10]);
        assert_eq!(plan[8].data, [0x32, 0x30]);

        let channel1 = &plan[10..16];
        assert_eq!(
            indexes(channel1),
            [0xE300, 0xE021, 0xE022, 0xE023, 0xE029, 0xE02F]
        );
        assert_eq!(channel1[0].data.len(), 192);
        assert_eq!(
            &channel1[0].data[..6],
            &[0x11, 0x33, 0x22, 0x11, 0x33, 0x22]
        );
        assert_eq!(&channel1[0].data[48..54], &[0x11, 0x33, 0x22, 0, 0, 0]);
        assert_eq!(channel1[1].data, [0x01]);
        assert_eq!(channel1[2].data, [0x04]);
        assert_eq!(channel1[3].data, [0x00]);
        assert_eq!(channel1[4].data, [0x00]);

        let channel4 = &plan[28..34];
        assert_eq!(
            indexes(channel4),
            [0xE540, 0xE051, 0xE052, 0xE053, 0xE059, 0xE05F]
        );
        assert!(channel4[0].data.iter().all(|&byte| byte == 0));
        assert_eq!(channel4[1].data, [0x01]);

        assert_eq!(plan[34], ControlWrite::new(0xE021, vec![0x30, 0x00]));
        assert_eq!(plan[35].index, 0xE02F);
    }

    #[test]
    fn al10_synchronize_sequence() {
        let white = Rgb::new(200, 200, 200);
        let mut leds = vec![Rgb::new(1, 2, 3); 40];
        leds[8] = white;
        let channels = vec![vec![], leds, vec![], vec![]];
        let plan = al10_plan(&channels);

        // init, 4 fan counts, 4 x (4 fan + mode + 4 rim + mode)
        assert_eq!(plan.len(), 1 + 4 + 40);
        assert!(plan.iter().all(|write| write.pause == PACKET_PAUSE));
        assert_eq!(plan[0].index, 0xE020);
        assert_eq!(plan[0].data[0x0F], 0x01);
        assert!(plan[0].data[..0x0F].iter().all(|&byte| byte == 0));

        assert_eq!(&plan[1].data[..4], &[0x00, 0x40, 0x01, 0x01]);
        assert_eq!(&plan[2].data[..4], &[0x00, 0x40, 0x02, 0x02]);

        // channel 2 (index 1): fans at 0xE5F0 + 60n, rims at +24
        let channel2 = &plan[15..25];
        assert_eq!(
            indexes(channel2),
            [0xE5F0, 0xE62C, 0xE668, 0xE6A4, 0xE040, 0xE608, 0xE644, 0xE680, 0xE6BC, 0xE050]
        );
        assert_eq!(channel2[0].data.len(), 24);
        assert_eq!(&channel2[0].data[..3], &[1, 3, 2]);
        assert_eq!(channel2[5].data.len(), 36);
        // LED 8 is the first rim LED, limited to 153
        assert_eq!(&channel2[5].data[..3], &[153, 153, 153]);
        assert!(channel2[2].data.iter().all(|&byte| byte == 0));
        assert_eq!(&channel2[4].data[..4], &[0x00, 0x01, 0xFF, 0x00]);
        assert_eq!(channel2[4].data[0x09], 0x00);
        assert_eq!(channel2[4].data[0x0F], 0x01);
        assert_eq!(
            channel2[4],
            ControlWrite {
                index: 0xE040,
                ..channel2[9].clone()
            }
        );

        // an unused channel still gets black colours and the static mode
        let channel1 = &plan[5..15];
        assert_eq!(channel1[4].index, 0xE020);
        assert_eq!(&channel1[4].data[..4], &[0x00, 0x01, 0xFF, 0x00]);
    }

    #[test]
    fn white_limiter() {
        assert_eq!(
            limit_white(Rgb::new(255, 255, 255)),
            Rgb::new(153, 153, 153)
        );
        assert_eq!(
            limit_white(Rgb::new(153, 153, 153)),
            Rgb::new(153, 153, 153)
        );
        assert_eq!(
            limit_white(Rgb::new(255, 255, 254)),
            Rgb::new(255, 255, 254)
        );
    }
}
