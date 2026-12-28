//! The anti-aliased glyphs of the scale 2, 3 and 5 text (font_aa.bin,
//! rendered by tools/mkfont.py from JetBrains Mono Bold, SIL OFL 1.1). Each
//! fills the 5*scale x 7*scale cell of the 5x7 font, which stays in use for
//! scale 1. No hardware here: tools/docs-shots compiles this file too.

static AA: &[u8] = include_bytes!("font_aa.bin");

/// Characters at scale 2 and 3: 0x20..=0x7E, then the degree sign.
const ALL: usize = 96;
/// Characters at scale 5, the overview's big readings.
const BIG: &[u8] = b" -.0123456789AVW";

/// Bytes of one glyph: two pixels each, high nibble first.
const fn size(scale: usize) -> usize {
    (5 * scale * 7 * scale).div_ceil(2)
}

const AT_3: usize = ALL * size(2);
const AT_5: usize = AT_3 + ALL * size(3);
const _: () = assert!(AA.len() == AT_5 + BIG.len() * size(5));

/// The coverage of `ch` at `scale`; None = drawn from the 5x7 font.
pub fn glyph(ch: u8, scale: u8) -> Option<&'static [u8]> {
    let all = || match ch {
        0x20..=0x7E => usize::from(ch - 0x20),
        0xB0 => ALL - 1,
        _ => 0,
    };
    let (base, index) = match scale {
        2 => (0, all()),
        3 => (AT_3, all()),
        5 => (AT_5, BIG.iter().position(|&c| c == ch)?),
        _ => return None,
    };
    let size = size(usize::from(scale));
    AA.get(base + index * size..)?.get(..size)
}

/// Pixel `i` (row by row) of a glyph: 0 = background .. 15 = foreground.
pub fn coverage(glyph: &[u8], i: usize) -> usize {
    let pair = glyph[i / 2];
    usize::from(if i % 2 == 0 { pair >> 4 } else { pair & 0xF })
}

/// The RGB565 colour of each coverage.
pub fn ramp(fg: u16, bg: u16) -> [u16; 16] {
    core::array::from_fn(|a| {
        let a = a as u32;
        let mix = |shift: u32, mask: u32| {
            let (f, b) = (u32::from(fg) >> shift & mask, u32::from(bg) >> shift & mask);
            ((f * a + b * (15 - a) + 7) / 15) << shift
        };
        (mix(11, 0x1F) | mix(5, 0x3F) | mix(0, 0x1F)) as u16
    })
}
