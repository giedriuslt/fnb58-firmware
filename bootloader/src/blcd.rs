//! Minimal ST7789 banner for the bootloader — a trimmed copy of the
//! proven `firmware/src/lcd.rs` (same pins, same init sequence, same 5x7
//! font glyphs, same 12 MHz SPI2 rate). Purpose: update mode must be
//! visible from across the room; a black screen in update mode looks
//! like a brick. Only what a three-line banner needs survives the trim:
//! blocking SPI writes (no async), a table-driven init, and only the
//! glyphs the banner strings use.

use crate::pins::{self, B};
use embassy_at32::spi::{Divider, Mode, Spi};

/// Screen geometry: landscape 320x240.
const W: u16 = 320;
const H: u16 = 240;

/// Control pins on port B: CS (active low), DC, RST, backlight gate PB3
/// (verified; bl3 forgot it and update mode looked like a brick).
const CS: u32 = 12;
const DC: u32 = 11;
const RST: u32 = 10;
const BACKLIGHT: u32 = 3;

fn spi() -> Spi {
    // SAFETY: SPI2 belongs to this module alone; `new_spi2` only
    // (re)programs the same mode/divider, so calling it once in `init`
    // and stealing the handle later is the same peripheral state.
    unsafe { Spi::new_spi2(Mode::Mode0, Divider::Div4) }
}

/// One command byte (D/C low) and its data bytes (D/C high), CS framed.
/// `write_busy` drains the shifter before returning, so D/C and CS never
/// change under a byte in flight.
fn cmd_data(spi: &Spi, cmd: u8, data: &[u8]) {
    pins::set(B, DC, false);
    pins::set(B, CS, false);
    let _ = spi.write_busy(&[cmd]);
    pins::set(B, DC, true);
    let _ = spi.write_busy(data);
    pins::set(B, CS, true);
}

/// Pixel data (D/C high) inside one CS frame.
fn pixels(spi: &Spi, data: &[u8]) {
    pins::set(B, CS, false);
    let _ = spi.write_busy(data);
    pins::set(B, CS, true);
}

/// The app driver's init sequence verbatim (proven on this panel), as
/// `[cmd, delay_ms, len, data...]` records.
#[rustfmt::skip]
const INIT: &[u8] = &[
    0x01, 150, 0,                               // SWRESET
    0x11, 120, 0,                               // SLPOUT
    0xB2, 0, 5, 0x0C, 0x0C, 0x00, 0x33, 0x33,   // porch
    0xB7, 0, 1, 0x35,                           // gate ctrl
    0xBB, 0, 1, 0x19,                           // VCOMS
    0xC0, 0, 1, 0x2C,                           // LCMCTRL
    0xC2, 0, 1, 0x01,                           // VDV/VRH enable
    0xC3, 0, 1, 0x12,                           // VRHS
    0xC4, 0, 1, 0x20,                           // VDVS
    0xC6, 0, 1, 0x0F,                           // FRCTRL2 60 Hz
    0xD0, 0, 2, 0xA4, 0xA1,                     // power ctrl 1
    0xE0, 0, 14, 0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23, // +gamma
    0xE1, 0, 14, 0xD0, 0x04, 0x0E, 0x11, 0x12, 0x2A, 0x3D, 0x51, 0x4F, 0x1B, 0x0E, 0x0B, 0x1F, 0x23, // -gamma
    0x3A, 0, 1, 0x55,                           // RGB565
    0x36, 0, 1, 0x60,                           // MADCTL: landscape
    0x21, 0, 0,                                 // INVON: IPS panels need inversion
];

/// Claim the pins and SPI2, then bring the controller up (hardware
/// reset, wake, registers, black fill, display on) — the app
/// `Lcd::init` sequence verbatim. Needs `pins::enable_clocks` first.
pub fn init() {
    // CS/DC/RST push-pull idle high; backlight gate PB3 claimed HIGH (the
    // app driver's exact behavior — without it the screen stays dark).
    pins::output(B, CS, true);
    pins::output(B, DC, true);
    pins::output(B, RST, true);
    pins::output(B, BACKLIGHT, true);
    pins::alternate(B, 13); // SCK
    pins::alternate(B, 15); // MOSI
    let spi = spi();

    crate::delay_ms(50);
    pins::set(B, RST, false);
    crate::delay_ms(20);
    pins::set(B, RST, true);
    crate::delay_ms(150);

    let mut rest = INIT;
    while let [cmd, delay, len, tail @ ..] = rest {
        let (data, next) = tail.split_at(usize::from(*len));
        cmd_data(&spi, *cmd, data);
        crate::delay_ms(u32::from(*delay));
        rest = next;
    }

    fill(&spi);
    cmd_data(&spi, 0x29, &[]); // DISPON
    crate::delay_ms(100);
}

/// Address window (landscape); RAMWR follows.
fn set_window(spi: &Spi, x0: u16, y0: u16, x1: u16, y1: u16) {
    let [a, b] = x0.to_be_bytes();
    let [c, d] = x1.to_be_bytes();
    cmd_data(spi, 0x2A, &[a, b, c, d]); // CASET
    let [a, b] = y0.to_be_bytes();
    let [c, d] = y1.to_be_bytes();
    cmd_data(spi, 0x2B, &[a, b, c, d]); // RASET
    cmd_data(spi, 0x2C, &[]); // RAMWR (pixel data follows)
}

/// Full-screen black fill.
fn fill(spi: &Spi) {
    set_window(spi, 0, 0, W - 1, H - 1);
    let chunk = [0u8; 640];
    pins::set(B, CS, false);
    for _ in 0..(u32::from(W) * u32::from(H) * 2 / 640) {
        let _ = spi.write_busy(&chunk);
    }
    pins::set(B, CS, true);
}

/// The glyphs the banner strings use (unsupported characters render as
/// blanks — never put a character in a banner string without adding it
/// here). Columns verbatim from the app driver's 5x7 font.
const FONT_CHARS: &[u8] = b"0123456789 -ABCDEFLMNOPSTU";
#[rustfmt::skip]
const FONT_5X7: [[u8; 5]; 26] = [
    [0x3E, 0x51, 0x49, 0x45, 0x3E], // 0
    [0x00, 0x42, 0x7F, 0x40, 0x00], // 1
    [0x62, 0x51, 0x49, 0x49, 0x46], // 2
    [0x41, 0x49, 0x49, 0x49, 0x36], // 3
    [0x18, 0x14, 0x12, 0x7F, 0x10], // 4
    [0x27, 0x45, 0x45, 0x45, 0x39], // 5
    [0x3C, 0x4A, 0x49, 0x49, 0x30], // 6
    [0x01, 0x71, 0x09, 0x05, 0x03], // 7
    [0x36, 0x49, 0x49, 0x49, 0x36], // 8
    [0x06, 0x49, 0x49, 0x29, 0x1E], // 9
    [0x00, 0x00, 0x00, 0x00, 0x00], // space
    [0x08, 0x08, 0x08, 0x08, 0x08], // -
    [0x7E, 0x09, 0x09, 0x09, 0x7E], // A
    [0x7F, 0x49, 0x49, 0x49, 0x36], // B
    [0x3E, 0x41, 0x41, 0x41, 0x22], // C
    [0x7F, 0x41, 0x41, 0x41, 0x3E], // D
    [0x7F, 0x49, 0x49, 0x49, 0x41], // E
    [0x7F, 0x09, 0x09, 0x09, 0x01], // F
    [0x7F, 0x40, 0x40, 0x40, 0x40], // L
    [0x7F, 0x02, 0x0C, 0x02, 0x7F], // M
    [0x7F, 0x04, 0x08, 0x10, 0x7F], // N
    [0x3E, 0x41, 0x41, 0x41, 0x3E], // O
    [0x7F, 0x09, 0x09, 0x09, 0x06], // P
    [0x46, 0x49, 0x49, 0x49, 0x31], // S
    [0x01, 0x01, 0x7F, 0x01, 0x01], // T
    [0x3F, 0x40, 0x40, 0x40, 0x3F], // U
];

/// Draw a string, white on black, `scale` (1..=3) pixels per font pixel
/// and one scaled pixel of letter spacing. Each glyph is composed into a
/// buffer (scale 3: 15x21x2 = 630 B) and streamed with one busy write.
fn draw_text(spi: &Spi, mut x: u16, y: u16, s: &[u8], scale: u16) {
    let (w, h) = (5 * scale, 7 * scale);
    for &ch in s {
        let idx = FONT_CHARS.iter().position(|&c| c == ch).unwrap_or(10);
        let glyph = &FONT_5X7[idx];
        set_window(spi, x, y, x + w - 1, y + h - 1);
        let mut buf = [0u8; 640];
        let mut i = 0;
        for r in 0..h {
            for c in 0..w {
                if glyph[usize::from(c / scale)] & (1 << (r / scale)) != 0 {
                    buf[i] = 0xFF;
                    buf[i + 1] = 0xFF;
                }
                i += 2;
            }
        }
        pixels(spi, &buf[..i]);
        x += w + scale;
    }
}

/// The update-mode banner: one big line, two small lines (the screen is
/// already black from `init`).
pub fn banner(big: &[u8], l2: &[u8], l3: &[u8]) {
    let spi = spi();
    draw_text(&spi, 16, 48, big, 3);
    draw_text(&spi, 16, 120, l2, 2);
    draw_text(&spi, 16, 170, l3, 2);
}
