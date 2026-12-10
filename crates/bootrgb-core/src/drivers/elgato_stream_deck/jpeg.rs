// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A minimal baseline JPEG encoder for single-colour images.
//!
//! The Stream Deck shows JPEG images on its keys; bootrgb only ever needs
//! flat colours. A flat image has no AC coefficients and the same DC value
//! in every block, so the whole entropy-coded segment is a handful of bits
//! per block. The file layout follows what OpenRGB's stb_image_write
//! produces at quality 95: JFIF header, 4:4:4 sampling and the standard
//! Huffman tables of ITU-T T.81 annex K. All quantisation steps are 1, so
//! the colour is stored without rounding loss beyond the YCbCr conversion.

/// Huffman table: code lengths 1 to 16 and the symbols in code order.
struct HuffmanSpec {
    counts: [u8; 16],
    symbols: &'static [u8],
}

const DC_LUMINANCE: HuffmanSpec = HuffmanSpec {
    counts: [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0],
    symbols: &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
};

const DC_CHROMINANCE: HuffmanSpec = HuffmanSpec {
    counts: [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0],
    symbols: &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
};

const AC_LUMINANCE: HuffmanSpec = HuffmanSpec {
    counts: [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7D],
    symbols: &AC_LUMINANCE_SYMBOLS,
};

const AC_CHROMINANCE: HuffmanSpec = HuffmanSpec {
    counts: [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77],
    symbols: &AC_CHROMINANCE_SYMBOLS,
};

const AC_LUMINANCE_SYMBOLS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

const AC_CHROMINANCE_SYMBOLS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

/// The end-of-block symbol of the AC tables.
const EOB: u8 = 0x00;

/// A Huffman code and its length in bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Code {
    bits: u32,
    length: u32,
}

impl HuffmanSpec {
    /// The canonical code of `symbol` (T.81 annex C).
    fn code(&self, symbol: u8) -> Code {
        let mut code = 0u32;
        let mut index = 0usize;

        for (length_minus_one, &count) in self.counts.iter().enumerate() {
            for _ in 0..count {
                if self.symbols[index] == symbol {
                    return Code {
                        bits: code,
                        length: length_minus_one as u32 + 1,
                    };
                }

                code += 1;
                index += 1;
            }

            code <<= 1;
        }

        panic!("symbol {symbol} is not in the Huffman table");
    }
}

/// Collects bits MSB first and stuffs a zero byte after every 0xFF.
#[derive(Default)]
struct BitWriter {
    bytes: Vec<u8>,
    accumulator: u32,
    pending: u32,
}

impl BitWriter {
    fn put(&mut self, bits: u32, length: u32) {
        if length == 0 {
            return;
        }

        self.accumulator = (self.accumulator << length) | (bits & ((1 << length) - 1));
        self.pending += length;

        while self.pending >= 8 {
            let byte = (self.accumulator >> (self.pending - 8)) as u8;

            self.bytes.push(byte);

            if byte == 0xFF {
                self.bytes.push(0x00);
            }

            self.pending -= 8;
        }

        self.accumulator &= (1 << self.pending) - 1;
    }

    fn put_code(&mut self, code: Code) {
        self.put(code.bits, code.length);
    }

    /// Pads the last byte with 1 bits, as the standard asks.
    fn finish(mut self) -> Vec<u8> {
        if self.pending > 0 {
            let padding = 8 - self.pending;

            self.put((1 << padding) - 1, padding);
        }

        self.bytes
    }
}

fn push_segment(out: &mut Vec<u8>, marker: u8, payload: &[u8]) {
    out.extend_from_slice(&[0xFF, marker]);
    out.extend_from_slice(&(payload.len() as u16 + 2).to_be_bytes());
    out.extend_from_slice(payload);
}

fn push_huffman_table(out: &mut Vec<u8>, class_and_id: u8, spec: &HuffmanSpec) {
    let mut payload = vec![class_and_id];

    payload.extend_from_slice(&spec.counts);
    payload.extend_from_slice(spec.symbols);
    push_segment(out, 0xC4, &payload);
}

/// JFIF YCbCr of an RGB colour, each component in 0 to 255.
fn ycbcr(r: u8, g: u8, b: u8) -> [f64; 3] {
    let (r, g, b) = (f64::from(r), f64::from(g), f64::from(b));

    [
        0.299 * r + 0.587 * g + 0.114 * b,
        -0.168_736 * r - 0.331_264 * g + 0.5 * b + 128.0,
        0.5 * r - 0.418_688 * g - 0.081_312 * b + 128.0,
    ]
}

/// Size category of a DC difference: the number of bits of its magnitude.
fn category(value: i32) -> u32 {
    32 - value.unsigned_abs().leading_zeros()
}

/// The additional bits of a value of known category (negative values are
/// stored in one's complement).
fn additional_bits(value: i32, category: u32) -> u32 {
    let raw = if value < 0 { value - 1 } else { value };

    raw as u32 & ((1 << category) - 1)
}

/// Encodes a `width` x `height` image of one colour. Both sizes must be
/// multiples of 8 and at most 65528.
pub fn solid_color(width: u16, height: u16, r: u8, g: u8, b: u8) -> Vec<u8> {
    assert!(
        width > 0
            && height > 0
            && width & 7 == 0
            && height & 7 == 0
            && width <= 65528
            && height <= 65528,
        "image sizes must be multiples of 8"
    );

    let mut out = vec![0xFF, 0xD8];

    // JFIF 1.01, no units, 1:1 aspect, no thumbnail
    push_segment(
        &mut out,
        0xE0,
        &[b'J', b'F', b'I', b'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0],
    );

    // Two quantisation tables, every step 1
    for id in 0..2u8 {
        let mut payload = vec![id];

        payload.extend_from_slice(&[1u8; 64]);
        push_segment(&mut out, 0xDB, &payload);
    }

    // Baseline frame: 8 bit, three components without subsampling
    let mut frame = vec![8];

    frame.extend_from_slice(&height.to_be_bytes());
    frame.extend_from_slice(&width.to_be_bytes());
    frame.extend_from_slice(&[3, 1, 0x11, 0, 2, 0x11, 1, 3, 0x11, 1]);
    push_segment(&mut out, 0xC0, &frame);

    push_huffman_table(&mut out, 0x00, &DC_LUMINANCE);
    push_huffman_table(&mut out, 0x10, &AC_LUMINANCE);
    push_huffman_table(&mut out, 0x01, &DC_CHROMINANCE);
    push_huffman_table(&mut out, 0x11, &AC_CHROMINANCE);

    push_segment(&mut out, 0xDA, &[3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);

    // DC coefficient of a flat block: 8 * (level - 128), quantiser 1
    let components = ycbcr(r, g, b);
    let dc = components.map(|level| ((level - 128.0) * 8.0).round() as i32);

    let dc_tables = [&DC_LUMINANCE, &DC_CHROMINANCE, &DC_CHROMINANCE];
    let ac_tables = [&AC_LUMINANCE, &AC_CHROMINANCE, &AC_CHROMINANCE];
    let blocks = usize::from(width / 8) * usize::from(height / 8);
    let mut writer = BitWriter::default();

    for block in 0..blocks {
        for component in 0..3 {
            // The first block carries the DC value, later ones a zero
            // difference
            let difference = if block == 0 { dc[component] } else { 0 };
            let size = category(difference);

            writer.put_code(dc_tables[component].code(size as u8));
            writer.put(additional_bits(difference, size), size);
            writer.put_code(ac_tables[component].code(EOB));
        }
    }

    out.extend_from_slice(&writer.finish());
    out.extend_from_slice(&[0xFF, 0xD9]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_are_consistent() {
        for spec in [
            &DC_LUMINANCE,
            &DC_CHROMINANCE,
            &AC_LUMINANCE,
            &AC_CHROMINANCE,
        ] {
            let total: usize = spec.counts.iter().map(|&count| usize::from(count)).sum();

            assert_eq!(total, spec.symbols.len());
        }

        assert_eq!(AC_LUMINANCE.symbols.len(), 162);
        assert_eq!(AC_CHROMINANCE.symbols.len(), 162);
    }

    #[test]
    fn standard_codes() {
        // T.81 tables K.3 to K.6
        assert_eq!(
            DC_LUMINANCE.code(0),
            Code {
                bits: 0b00,
                length: 2
            }
        );
        assert_eq!(
            DC_LUMINANCE.code(6),
            Code {
                bits: 0b1110,
                length: 4
            }
        );
        assert_eq!(
            DC_LUMINANCE.code(11),
            Code {
                bits: 0b1_1111_1110,
                length: 9
            }
        );
        assert_eq!(
            DC_CHROMINANCE.code(0),
            Code {
                bits: 0b00,
                length: 2
            }
        );
        assert_eq!(
            DC_CHROMINANCE.code(3),
            Code {
                bits: 0b110,
                length: 3
            }
        );
        assert_eq!(
            AC_LUMINANCE.code(EOB),
            Code {
                bits: 0b1010,
                length: 4
            }
        );
        assert_eq!(
            AC_CHROMINANCE.code(EOB),
            Code {
                bits: 0b00,
                length: 2
            }
        );
        assert_eq!(
            AC_LUMINANCE.code(0xF0),
            Code {
                bits: 0b111_1111_1001,
                length: 11
            }
        );
        assert_eq!(
            AC_CHROMINANCE.code(0xFA),
            Code {
                bits: 0xFFFE,
                length: 16
            }
        );
        assert_eq!(
            AC_LUMINANCE.code(0xFA),
            Code {
                bits: 0xFFFE,
                length: 16
            }
        );
    }

    #[test]
    fn size_categories() {
        assert_eq!(category(0), 0);
        assert_eq!(category(1), 1);
        assert_eq!(category(-1), 1);
        assert_eq!(category(-1024), 11);
        assert_eq!(category(1016), 10);
        assert_eq!(additional_bits(5, 3), 0b101);
        assert_eq!(additional_bits(-5, 3), 0b010);
        assert_eq!(additional_bits(-1, 1), 0);
        assert_eq!(additional_bits(0, 0), 0);
    }

    #[test]
    fn bits_are_stuffed_and_padded() {
        let mut writer = BitWriter::default();

        writer.put(0xFF, 8);
        writer.put(0b1, 1);
        // the padded byte is 0xFF as well and gets stuffed too
        assert_eq!(writer.finish(), [0xFF, 0x00, 0xFF, 0x00]);

        let mut writer = BitWriter::default();

        writer.put(0b10, 2);
        assert_eq!(writer.finish(), [0b1011_1111]);
    }

    #[test]
    fn structure_of_a_key_image() {
        let jpeg = solid_color(72, 72, 255, 0, 0);

        assert_eq!(jpeg[..2], [0xFF, 0xD8]);
        assert_eq!(jpeg[jpeg.len() - 2..], [0xFF, 0xD9]);
        // fits the 1016 data bytes of a Stream Deck packet
        assert!(jpeg.len() <= 1016, "{} bytes", jpeg.len());

        // 72 x 72 in the frame header
        let frame = jpeg
            .windows(2)
            .position(|pair| pair == [0xFF, 0xC0])
            .unwrap();
        assert_eq!(jpeg[frame + 5..frame + 9], [0, 72, 0, 72]);
    }

    #[test]
    fn colours_change_the_image() {
        assert_ne!(
            solid_color(72, 72, 255, 0, 0),
            solid_color(72, 72, 0, 255, 0)
        );
        assert_eq!(solid_color(72, 72, 1, 2, 3), solid_color(72, 72, 1, 2, 3));
    }

    #[test]
    #[should_panic(expected = "multiples of 8")]
    fn odd_sizes_are_rejected() {
        solid_color(70, 72, 0, 0, 0);
    }
}
