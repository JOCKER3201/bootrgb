// SPDX-License-Identifier: MIT
//
// Port of OpenRGB's qt/hsv.cpp, whose notice follows as it is:
//
// RGB <--> HSV conversion in integer arithmetics, to be used on Windows.
// Copyright (c) 2013 Martin Mitas
//
// Permission is hereby granted, free of charge, to any person obtaining
// a copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

//! OpenRGB's integer RGB to HSV conversion (`qt/hsv.cpp`, `rgb2hsv`,
//! MIT-licensed code by Martin Mitas used by OpenRGB), which the QMK
//! protocols need because VialRGB, Keychron and the QMK OpenRGB "set mode"
//! command take HSV.

use crate::device::Rgb;

/// `hsv_t`: hue in degrees 0..=359, saturation and value 0..=255.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hsv {
    /// `None` for grey (OpenRGB stores -1 in an unsigned field).
    pub hue: Option<u16>,
    pub saturation: u8,
    pub value: u8,
}

/// `rgb2hsv`, bit for bit.
pub fn rgb_to_hsv(color: Rgb) -> Hsv {
    let (r, g, b) = (i32::from(color.r), i32::from(color.g), i32::from(color.b));
    let min = r.min(g).min(b);
    let max = r.max(g).max(b);
    let delta = max - min;

    if delta == 0 {
        return Hsv {
            hue: None,
            saturation: 0,
            value: max as u8,
        };
    }

    let mut hue = if r == max {
        ((g - b) * 60) / delta
    } else if g == max {
        ((b - r) * 60) / delta + 120
    } else {
        ((r - g) * 60) / delta + 240
    };

    if hue < 0 {
        hue += 360;
    }

    Hsv {
        hue: Some(hue as u16),
        saturation: ((256 * delta - 8) / max) as u8,
        value: max as u8,
    }
}

/// `(unsigned char)((float)hue * (256.0f / 360.0f))`, the hue byte of
/// VialRGB and Keychron packets. Grey has no hue; OpenRGB's conversion of
/// its -1 is undefined behaviour in C++, 0 is used here (saturation is 0,
/// so the hue does not matter).
pub fn hue_to_byte_256(hsv: Hsv) -> u8 {
    match hsv.hue {
        Some(hue) => (f32::from(hue) * (256.0f32 / 360.0f32)) as u8,
        None => 0,
    }
}

/// `hsv_color.hue * 255 / 359` in `unsigned int` arithmetic, the hue byte
/// of the QMK OpenRGB "set mode" command (grey wraps like in OpenRGB).
pub fn hue_to_byte_255(hsv: Hsv) -> u8 {
    let hue = hsv.hue.map_or(u32::MAX, u32::from);
    (hue.wrapping_mul(255) / 359) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_like_openrgb() {
        assert_eq!(
            rgb_to_hsv(Rgb::new(255, 0, 0)),
            Hsv {
                hue: Some(0),
                saturation: 255,
                value: 255
            }
        );
        assert_eq!(rgb_to_hsv(Rgb::new(0, 255, 0)).hue, Some(120));
        assert_eq!(rgb_to_hsv(Rgb::new(0, 0, 255)).hue, Some(240));
        assert_eq!(rgb_to_hsv(Rgb::new(255, 0, 6)).hue, Some(359));
        // (256 * 128 - 8) / 255 = 128
        assert_eq!(rgb_to_hsv(Rgb::new(255, 127, 127)).saturation, 128);
        assert_eq!(
            rgb_to_hsv(Rgb::new(40, 40, 40)),
            Hsv {
                hue: None,
                saturation: 0,
                value: 40
            }
        );
    }

    #[test]
    fn hue_bytes() {
        let blue = rgb_to_hsv(Rgb::new(0, 0, 255));
        assert_eq!(hue_to_byte_256(blue), 170);
        assert_eq!(hue_to_byte_255(blue), 170);
        let rose = rgb_to_hsv(Rgb::new(255, 0, 6));
        assert_eq!(hue_to_byte_256(rose), 255);
        assert_eq!(hue_to_byte_255(rose), 255);
        let grey = rgb_to_hsv(Rgb::WHITE);
        assert_eq!(hue_to_byte_256(grey), 0);
        assert_eq!(
            hue_to_byte_255(grey),
            ((u32::MAX.wrapping_mul(255)) / 359) as u8
        );
    }
}
