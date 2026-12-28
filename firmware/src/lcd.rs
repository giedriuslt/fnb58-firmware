//! ST7789V 320x240 LCD driver in Rust, on the embassy HAL (SPI2 + GPIO).
//!
//! Ported 1:1 from the proven vendor C glue (`c/fnb58_lcd.c`, r40-r53):
//! same init sequence, same geometry, same 5x7 font, same 12 MHz SPI2
//! rate (APB1 48 MHz / 4, mode 0). The pins are the user-traced map:
//! PB13=SCK, PB15=MOSI (write-only), CS=PB12, DC=PB11, RST=PB10,
//! backlight gate PB3 (high = on).
//!
//! The driver performs the SWJTAG remap in `new()` (releasing PA15/PB3/PB4
//! from JTAG) — it must be constructed before anything configures those
//! pins. Bulk pixel data goes out through [`Spi::write_busy`] (tight
//! polling, executor-blocking like the C driver was; 12 MHz SCK is
//! ~0.7 us/byte).

use crate::console::{push_byte, push_bytes, push_crlf};
use crate::console;
use crate::font;
use embassy_at32::gpio::{AlternatePin, Drive, OutputPin, Port};
use embassy_at32::spi::Spi;
use embassy_time::Timer;

/// Screen geometry: landscape 320x240.
pub const W: u16 = 320;
pub const H: u16 = 240;

pub struct Lcd {
    spi: Spi,
    dc: OutputPin,
    cs: OutputPin,
    #[allow(dead_code)]
    rst: OutputPin,
    /// r223: the screenshot capture — when armed, every draw primitive
    /// ALSO streams to the console as a line (tools/fnb58-shot.py
    /// replays them into an image). The panel's data line is write-only
    /// (no MISO, the r45 trace), so GRAM read-back is impossible and
    /// the primitive stream IS the framebuffer. Consumed by the main
    /// loop's 'shot' block: it forces a full repaint with this armed.
    pub capture: bool,
    /// Primitives streamed since the capture was armed (the done line).
    pub capture_n: u32,
    // r216: the backlight (PB3) moved to backlight.rs — TMR2 CH2 PWM
    // for idle dimming; a plain GPIO output would keep the pad off the
    // timer. PB3 is no longer claimed here.
}

impl Lcd {
    /// Claim the pins and SPI2, and release PA15/PB3/PB4 from JTAG (the
    /// SWJTAG remap the C driver performed — without it PB3 stays JTDO and
    /// the button pins are inaccessible).
    ///
    /// # Safety
    ///
    /// Exclusive-startup contract: claims SPI2, PB10-PB12/PB13/PB15 and
    /// the IOMUX remap register; call once, before anything touches those
    /// pins. PB3 belongs to backlight.rs since r216 (TMR2 CH2 PWM).
    pub unsafe fn new(spi: Spi) -> Self {
        // SWJTAG remap = vendor gpio_pin_remap_config(SWJTAG_GMUX_010):
        // IOMUX_REMAP7.SWJTAG_GMUX = 010 (JTAG-DP disabled, SW-DP enabled).
        let crm = unsafe { embassy_at32::pac::at32f403a::CRM::steal() };
        crm.apb2en().modify(|_, w| w.iomux().bit(true));
        let iomux = unsafe { embassy_at32::pac::at32f403a::IOMUX::steal() };
        // Remap 100 = full SWJ disabled: PA13/PA14 join PA15/PB3/PB4 as
        // GPIO (PA13 is the W25Q128 flash chip-select). Flashing is
        // unaffected — it uses the BOOT0-high USB DFU (PA11/PA12), which
        // never touches the SWD pins.
        iomux.remap7().modify(|_, w| unsafe { w.swjtag_gmux().bits(0x04) });

        // Control pins: CS/DC/RST push-pull, idle high. The backlight is
        // backlight.rs's PWM (PB3, TMR2 CH2).
        let cs = unsafe { OutputPin::new_push_pull(Port::B, 12, true, Drive::Moderate) }
            .expect("PB12 claim");
        let dc = unsafe { OutputPin::new_push_pull(Port::B, 11, true, Drive::Moderate) }
            .expect("PB11 claim");
        let rst = unsafe { OutputPin::new_push_pull(Port::B, 10, true, Drive::Moderate) }
            .expect("PB10 claim");
        let _sck =
            unsafe { AlternatePin::new_push_pull(Port::B, 13, Drive::Moderate) }.expect("PB13");
        let _mosi =
            unsafe { AlternatePin::new_push_pull(Port::B, 15, Drive::Moderate) }.expect("PB15");

        // SPI2 master, mode 0, 8-bit MSB, software CS; APB1 48 MHz / 4 =
        // 12 MHz (the C driver's exact rate). The handle is passed in so
        // the W25Q128 flash driver can share the bus.
        Self {
            spi,
            dc,
            cs,
            rst,
            capture: false,
            capture_n: 0,
        }
    }

    /// r223: stream one fill primitive (`F x0 y0 x1 y1 cccc`). Sent via
    /// send_direct — the console queue's 20 slots drain one line per
    /// tick and would drop a capture burst mid-draw; send_direct blocks
    /// until the endpoint accepts, and a whole capture is well under
    /// the stall watch's 2 s window.
    fn capture_fill(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, color: u16) {
        if !self.capture {
            return;
        }
        self.capture_n += 1;
        let mut d = [0u8; 32];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"F ");
        for v in [x0, y0, x1, y1] {
            n = console::push_dec(&mut d, n, u32::from(v));
            n = push_byte(&mut d, n, b' ');
        }
        n = console::push_hex16(&mut d, n, u32::from(color));
        n = push_crlf(&mut d, n);
        crate::console::send_direct(&d[..n]);
    }

    /// r223: stream one glyph primitive (`C x y s <fg4> <bg4> <hh>`) —
    /// the char itself as two hex digits, so any byte survives the
    /// text-line console.
    fn capture_char(&mut self, x: u16, y: u16, scale: u8, fg: u16, bg: u16, ch: u8) {
        if !self.capture {
            return;
        }
        self.capture_n += 1;
        let mut d = [0u8; 32];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"C ");
        for v in [x, y] {
            n = console::push_dec(&mut d, n, u32::from(v));
            n = push_byte(&mut d, n, b' ');
        }
        n = console::push_dec(&mut d, n, u32::from(scale));
        n = push_byte(&mut d, n, b' ');
        n = console::push_hex16(&mut d, n, u32::from(fg));
        n = push_byte(&mut d, n, b' ');
        n = console::push_hex16(&mut d, n, u32::from(bg));
        n = push_byte(&mut d, n, b' ');
        n = console::push_hex8(&mut d, n, u32::from(ch));
        n = push_crlf(&mut d, n);
        crate::console::send_direct(&d[..n]);
    }

    /// Integer square root (corner radii and dot radii are single
    /// digits; Newton on u32, converges immediately at this size).
    fn isqrt(v: u32) -> u32 {
        if v == 0 {
            return 0;
        }
        let mut g = v;
        loop {
            let n = (g + v / g) / 2;
            if n >= g {
                return g;
            }
            g = n;
        }
    }

    /// The corner-row inset of a rounded shape's left boundary: the
    /// quarter circle centered (x0+r, y0+r), one pixel-step per row —
    /// at dy=0 the inset is r (the top edge starts at x0+r), at dy=r
    /// it is 0 (the left edge begins). kws-x1's rounded_outline /
    /// RoundedRectangle geometry.
    fn corner_inset(r: u16, dy: u16) -> u16 {
        let d = r - dy;
        r - Self::isqrt(u32::from(r) * u32::from(r) - u32::from(d) * u32::from(d)) as u16
    }

    /// r224: a 1 px outline with rounded corners (kws-x1's
    /// `rounded_outline` — the card look). Everything decomposes into
    /// fill_window calls, so the screenshot capture sees it all.
    pub async fn rounded_outline(
        &mut self,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
        r: u16,
        color: u16,
    ) {
        // Straight edges (the corner arcs end where these begin).
        self.fill_window(x0 + r, y0, x1 - r, y0, color).await;
        self.fill_window(x0 + r, y1, x1 - r, y1, color).await;
        self.fill_window(x0, y0 + r, x0, y1 - r, color).await;
        self.fill_window(x1, y0 + r, x1, y1 - r, color).await;
        // Four corner arcs, continuous: each row spans horizontally from
        // its own inset back to the previous row's. The chord inset can
        // jump two-three columns between adjacent rows (r=5: 5,2,1,1,1),
        // and a one-pixel-per-row arc left HOLES there — the corners
        // rendered discontinuous (the user's broken-corner report).
        // The row's own inset stays the span's outer end, so the arc's
        // outer boundary still matches rounded_fill's corner cut.
        let mut prev = r;
        for dy in 1..r {
            let inset = Self::corner_inset(r, dy);
            let lo = inset.min(prev);
            let hi = inset.max(prev);
            self.fill_window(x0 + lo, y0 + dy, x0 + hi, y0 + dy, color).await;
            self.fill_window(x1 - hi, y0 + dy, x1 - lo, y0 + dy, color).await;
            self.fill_window(x0 + lo, y1 - dy, x0 + hi, y1 - dy, color).await;
            self.fill_window(x1 - hi, y1 - dy, x1 - lo, y1 - dy, color).await;
            prev = inset;
        }
        // The r-inset pixel where each arc meets an edge (dy = r is the
        // edge start, already drawn; the column arcs between the last
        // arc row and the straight edge need their own pixels).
        self.fill_window(x0, y0 + r, x0, y0 + r, color).await;
        self.fill_window(x1, y0 + r, x1, y0 + r, color).await;
        self.fill_window(x0, y1 - r, x0, y1 - r, color).await;
        self.fill_window(x1, y1 - r, x1, y1 - r, color).await;
    }

    /// r224: a filled rounded rectangle (row spans with corner insets) —
    /// the header's tab bars and the strip's heartbeat square.
    pub async fn rounded_fill(
        &mut self,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
        r: u16,
        color: u16,
    ) {
        for dy in 0..=(y1 - y0) {
            let inset = if dy < r && y1 - y0 >= r {
                Self::corner_inset(r, dy)
            } else if y1 - dy < r && y1 - y0 >= r {
                Self::corner_inset(r, y1 - dy)
            } else {
                0
            };
            self.fill_window(x0 + inset, y0 + dy, x1 - inset, y0 + dy, color)
                .await;
        }
    }

    /// r227: a 1 px line between two points (kws-x1's stroked Line),
    /// drawn as one vertical span per column — a line is single-valued
    /// in x, so each column's [y(x_left), y(x_right)] range covers all
    /// its pixels with no gaps; a horizontal-ish line gets thin spans, a
    /// steep one thick ones. Each span is a fill_window, so the
    /// screenshot capture sees the whole line.
    pub async fn line(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, color: u16) {
        let (x0, y0, x1, y1) = if x1 < x0 { (x1, y1, x0, y0) } else { (x0, y0, x1, y1) };
        let dx = i32::from(x1) - i32::from(x0);
        let dy = i32::from(y1) - i32::from(y0);
        if dx == 0 {
            // Vertical: one span.
            let (a, b) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
            self.fill_window(x0, a, x0, b, color).await;
            return;
        }
        for x in x0..=x1 {
            // The line's y over this column's 1-px x interval: y at the
            // left and right edges, spanned (kws-x1's stroke, no gaps).
            // r280: the right edge stops at the end point — the last
            // column used to span to y(x1 + 1), one whole dy/dx step PAST
            // the end, so a steep segment (the graph's 0 -> full jump over
            // 2 px) shot up to ~60 px out of the plot.
            let t = i32::from(x) - i32::from(x0);
            let ya = t as i64 * dy as i64 / dx as i64;
            let yb = (t + 1).min(dx) as i64 * dy as i64 / dx as i64;
            let (ya, yb) = (ya.min(yb), ya.max(yb));
            let a = (i64::from(y0) + ya).clamp(0, 239) as u16;
            let b = (i64::from(y0) + yb).clamp(0, 239) as u16;
            self.fill_window(x, a, x, b, color).await;
        }
    }

    /// One command byte (D/C low), CS toggled around it.
    /// r363: written busily, like the pixels: a byte takes 0.3 us, but the
    /// HAL's async wait for it sleeps until the next 1 ms tick.
    async fn cmd(&mut self, cmd: u8) {
        self.dc.set_low();
        self.cs.set_low();
        let _ = self.spi.write_busy(&[cmd]);
        self.cs.set_high();
        self.dc.set_high();
    }

    /// Command plus its data bytes (D/C high for the data).
    async fn cmd_data(&mut self, cmd: u8, data: &[u8]) {
        self.cmd(cmd).await;
        self.cs.set_low();
        self.dc.set_high();
        let _ = self.spi.write_busy(data);
        self.cs.set_high();
    }

    /// ST7789V power/gamma init — the C driver's register block verbatim
    /// (Adafruit-style defaults, proven on this panel).
    async fn init_regs(&mut self) {
        self.cmd_data(0xB2, &[0x0C, 0x0C, 0x00, 0x33, 0x33]).await; // porch
        self.cmd_data(0xB7, &[0x35]).await; // gate ctrl
        self.cmd_data(0xBB, &[0x19]).await; // VCOMS
        self.cmd_data(0xC0, &[0x2C]).await; // LCMCTRL
        self.cmd_data(0xC2, &[0x01]).await; // VDV/VRH enable
        self.cmd_data(0xC3, &[0x12]).await; // VRHS
        self.cmd_data(0xC4, &[0x20]).await; // VDVS
        self.cmd_data(0xC6, &[0x0F]).await; // FRCTRL2 60 Hz
        self.cmd_data(0xD0, &[0xA4, 0xA1]).await; // power ctrl 1
        self.cmd_data(
            0xE0,
            &[
                0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F,
                0x23,
            ],
        )
        .await; // positive gamma
        self.cmd_data(
            0xE1,
            &[
                0xD0, 0x04, 0x0E, 0x11, 0x12, 0x2A, 0x3D, 0x51, 0x4F, 0x1B, 0x0E, 0x0B, 0x1F,
                0x23,
            ],
        )
        .await; // negative gamma
    }

    /// Bring the controller up (hardware reset, wake, registers, display
    /// on) — the C `fnb58_lcd_init` sequence verbatim.
    pub async fn init(&mut self) {
        // r307: the waits trimmed to the ST7789V datasheet's own (590 ms
        // -> ~140 ms): RESX low >= 10 us, 120 ms after the reset release
        // (the controller comes out in Sleep In, fully reset — the old
        // SWRESET + 150 ms repeated that), SLPOUT then 5 ms before the
        // next command (10 ms here), no wait after DISPON.
        self.rst.set_high();
        Timer::after_millis(1).await;
        self.rst.set_low();
        Timer::after_millis(1).await;
        self.rst.set_high();
        Timer::after_millis(120).await;

        self.cmd(0x11).await; // SLPOUT
        Timer::after_millis(10).await;

        self.init_regs().await;

        self.cmd_data(0x3A, &[0x55]).await; // RGB565
        self.cmd_data(0x36, &[0x60]).await; // MADCTL: landscape
        self.cmd(0x21).await; // INVON: IPS panels need inversion

        self.fill(0x0000).await;
        self.cmd(0x29).await; // DISPON
    }

    /// Address window (landscape: x 0-319, y 0-239); RAMWR follows.
    async fn set_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16) {
        let ca = [(x0 >> 8) as u8, x0 as u8, (x1 >> 8) as u8, x1 as u8];
        let ra = [(y0 >> 8) as u8, y0 as u8, (y1 >> 8) as u8, y1 as u8];
        // r361b: every draw starts here. The other tasks get a turn, so the PD
        // listener waits for one glyph or fill, not for a whole page.
        embassy_futures::yield_now().await;
        self.cmd_data(0x2A, &ca).await; // CASET
        self.cmd_data(0x2B, &ra).await; // RASET
        self.cmd(0x2C).await; // RAMWR (pixel data follows)
    }

    /// Fill the window with one RGB565 color (chunked busy-write).
    pub async fn fill_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, color: u16) {
        self.capture_fill(x0, y0, x1, y1, color);
        self.set_window(x0, y0, x1, y1).await;
        let n = (u32::from(x1 - x0 + 1)) * (u32::from(y1 - y0 + 1));
        let hi = (color >> 8) as u8;
        let lo = color as u8;
        let mut chunk = [0u8; 512];
        for pair in chunk.chunks_mut(2) {
            pair[0] = hi;
            pair[1] = lo;
        }
        self.cs.set_low();
        self.dc.set_high();
        let mut left = n as usize * 2;
        let mut sent = 0usize;
        while left > 0 {
            let take = left.min(chunk.len());
            let _ = self.spi.write_busy(&chunk[..take]);
            left -= take;
            // r362: a turn for the other tasks every 2 KB: a full screen is
            // 150 KB. The window stays open meanwhile, so nothing but the main
            // task may use SPI2 (the LCD and the W25Q128). Only the last chunk
            // can be short, so `sent` meets every multiple.
            sent += take;
            if left > 0 && sent.is_multiple_of(2048) {
                embassy_futures::yield_now().await;
            }
        }
        self.cs.set_high();
    }

    /// r262: write one pixel column, `colors[i]` at (x, y0 + i), in a
    /// single window. Each pixel goes straight to its final colour (no
    /// clear-then-draw), so a plot redrawn this way cannot flicker.
    /// The screenshot capture sees it as one fill per same-colour run.
    pub async fn write_column(&mut self, x: u16, y0: u16, colors: &[u16]) {
        if colors.is_empty() {
            return;
        }
        if self.capture {
            let mut start = 0;
            for i in 1..=colors.len() {
                if i == colors.len() || colors[i] != colors[start] {
                    let (a, b) = (y0 + start as u16, y0 + i as u16 - 1);
                    self.capture_fill(x, a, x, b, colors[start]);
                    start = i;
                }
            }
        }
        self.set_window(x, y0, x, y0 + colors.len() as u16 - 1).await;
        self.cs.set_low();
        self.dc.set_high();
        let mut buf = [0u8; 256];
        for part in colors.chunks(buf.len() / 2) {
            for (pair, &color) in buf.chunks_mut(2).zip(part) {
                pair[0] = (color >> 8) as u8;
                pair[1] = color as u8;
            }
            let _ = self.spi.write_busy(&buf[..part.len() * 2]);
        }
        self.cs.set_high();
    }

    /// Full-screen fill.
    pub async fn fill(&mut self, color: u16) {
        self.fill_window(0, 0, W - 1, H - 1, color).await;
    }

    /// 180-degree orientation: MADCTL 0x60 (normal: MX|MV) vs 0xA0
    /// (inverted: MY|MV — MX cleared, MY set, so BOTH scan directions are
    /// flipped relative to normal = a true 180-degree rotation; adding MY
    /// alone r124-style only mirrored the screen). The controller does the
    /// mirroring, so every window coordinate keeps working unchanged.
    pub async fn set_inverted(&mut self, inverted: bool) {
        let madctl: u8 = if inverted { 0x60 ^ 0xC0 } else { 0x60 };
        self.cmd_data(0x36, &[madctl]).await;
    }

    /// r262: the 5x7 glyph for `ch` (one byte per column, bit r = row
    /// r), shared by draw_char and the ripple plot, which composes its
    /// labels into whole pixel columns instead of drawing text over them.
    pub fn glyph(ch: u8) -> &'static [u8; 5] {
        // r189: Q and X appended (the QC screen title + the BK:EX hint);
        // r199: k s d i v p ~ appended (the ripple screen's kHz / us /
        // div / p-p / nominal-timebase labels); r238: b ? , _ appended
        // (the cable page's Gbps / "A ?" / "YES, ACTIVE" / GET_STATUS
        // strings); the blank fallback stays at index 11 — append only
        // at the end. r343: all of printable ASCII, plus the degree sign as
        // byte 0xB0.
        const FONT_CHARS: &[u8] = b"0123456789. VAWmu-PSCDBEFGHIKLMNORTUY:/QXksdivp~<>+hb?,_#%JZ\xB0!\"$&'()*;=@[\\]^`{|}acefgjlnoqrtwxyz";
        static FONT_5X7: [[u8; 5]; 96] = [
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
            [0x00, 0x60, 0x60, 0x00, 0x00], // .
            [0x00, 0x00, 0x00, 0x00, 0x00], // space
            [0x1F, 0x20, 0x40, 0x20, 0x1F], // V
            [0x7E, 0x09, 0x09, 0x09, 0x7E], // A
            [0x3F, 0x40, 0x38, 0x40, 0x3F], // W
            [0x7C, 0x08, 0x10, 0x08, 0x7C], // m
            [0x3C, 0x40, 0x40, 0x20, 0x7C], // u
            [0x08, 0x08, 0x08, 0x08, 0x08], // -
            [0x7F, 0x09, 0x09, 0x09, 0x06], // P
            [0x46, 0x49, 0x49, 0x49, 0x31], // S
            [0x3E, 0x41, 0x41, 0x41, 0x22], // C
            [0x7F, 0x41, 0x41, 0x41, 0x3E], // D
            [0x7F, 0x49, 0x49, 0x49, 0x36], // B
            [0x7F, 0x49, 0x49, 0x49, 0x41], // E
            [0x7F, 0x09, 0x09, 0x09, 0x01], // F
            [0x3E, 0x41, 0x41, 0x51, 0x32], // G
            [0x7F, 0x08, 0x08, 0x08, 0x7F], // H
            [0x00, 0x41, 0x7F, 0x41, 0x00], // I
            [0x7F, 0x08, 0x14, 0x22, 0x41], // K
            [0x7F, 0x40, 0x40, 0x40, 0x40], // L
            [0x7F, 0x02, 0x0C, 0x02, 0x7F], // M
            [0x7F, 0x04, 0x08, 0x10, 0x7F], // N
            [0x3E, 0x41, 0x41, 0x41, 0x3E], // O
            [0x7F, 0x09, 0x19, 0x29, 0x46], // R
            [0x01, 0x01, 0x7F, 0x01, 0x01], // T
            [0x3F, 0x40, 0x40, 0x40, 0x3F], // U
            [0x03, 0x04, 0x78, 0x04, 0x03], // Y
            [0x00, 0x36, 0x36, 0x00, 0x00], // :
            [0x00, 0x60, 0x18, 0x06, 0x01], // /
            [0x3E, 0x51, 0x49, 0x45, 0x3B], // Q (r189: tail on the O)
            [0x33, 0x33, 0x1E, 0x33, 0x33], // X (r189)
            [0x7C, 0x10, 0x28, 0x44, 0x00], // k (r199, x-height like m/u)
            [0x58, 0x14, 0x54, 0x14, 0x70], // s (r199)
            [0x78, 0x44, 0x44, 0x44, 0x7F], // d (r199, tall right stem)
            [0x00, 0x00, 0x7A, 0x00, 0x00], // i (r199, dot + stem one column)
            [0x0C, 0x1C, 0x70, 0x1C, 0x0C], // v (r199)
            [0x7F, 0x24, 0x24, 0x24, 0x3C], // p (r199, bowl no descender)
            [0x08, 0x04, 0x08, 0x10, 0x08], // ~ (r199, nominal-value mark)
            [0x08, 0x14, 0x22, 0x00, 0x00], // < (r224, the overview hint)
            [0x00, 0x00, 0x22, 0x14, 0x08], // > (r224)
            [0x08, 0x08, 0x3E, 0x08, 0x08], // + (r225, the D+ card label)
            [0x7C, 0x04, 0x04, 0x78, 0x00], // h (r226, the Ah/Wh units)
            [0x7E, 0x48, 0x48, 0x78, 0x30], // b (r238, the cable page's Gbps)
            [0x02, 0x01, 0x51, 0x09, 0x06], // ? (r238, the reserved-rating mark)
            [0x00, 0x40, 0x20, 0x00, 0x00], // , (r238, "YES, ACTIVE")
            [0x40, 0x40, 0x40, 0x40, 0x40], // _ (r238, "PD2 NO GET_STATUS")
            [0x14, 0x7F, 0x14, 0x7F, 0x14], // # (the PD SNIFF rows' message id)
            [0x23, 0x13, 0x08, 0x64, 0x62], // % (r340, the SET screen's 20%)
            // r343: the rest of printable ASCII, and the degree sign.
            [0x20, 0x40, 0x41, 0x3F, 0x01], // J
            [0x61, 0x51, 0x49, 0x45, 0x43], // Z
            [0x00, 0x06, 0x09, 0x09, 0x06], // degree (byte 0xB0)
            [0x00, 0x00, 0x5F, 0x00, 0x00], // !
            [0x00, 0x07, 0x00, 0x07, 0x00], // "
            [0x24, 0x2A, 0x7F, 0x2A, 0x12], // $
            [0x36, 0x49, 0x55, 0x22, 0x50], // &
            [0x00, 0x05, 0x03, 0x00, 0x00], // '
            [0x00, 0x1C, 0x22, 0x41, 0x00], // (
            [0x00, 0x41, 0x22, 0x1C, 0x00], // )
            [0x14, 0x08, 0x3E, 0x08, 0x14], // *
            [0x00, 0x56, 0x36, 0x00, 0x00], // ;
            [0x14, 0x14, 0x14, 0x14, 0x14], // =
            [0x32, 0x49, 0x79, 0x41, 0x3E], // @
            [0x00, 0x7F, 0x41, 0x41, 0x00], // left bracket
            [0x01, 0x06, 0x18, 0x60, 0x00], // backslash
            [0x00, 0x41, 0x41, 0x7F, 0x00], // right bracket
            [0x04, 0x02, 0x01, 0x02, 0x04], // ^
            [0x00, 0x01, 0x02, 0x04, 0x00], // `
            [0x00, 0x08, 0x36, 0x41, 0x00], // {
            [0x00, 0x00, 0x7F, 0x00, 0x00], // |
            [0x00, 0x41, 0x36, 0x08, 0x00], // }
            [0x20, 0x54, 0x54, 0x54, 0x78], // a
            [0x38, 0x44, 0x44, 0x44, 0x20], // c
            [0x38, 0x54, 0x54, 0x54, 0x18], // e
            [0x08, 0x7E, 0x09, 0x01, 0x02], // f
            [0x0C, 0x52, 0x52, 0x52, 0x3E], // g
            [0x20, 0x40, 0x44, 0x3D, 0x00], // j
            [0x00, 0x41, 0x7F, 0x40, 0x00], // l
            [0x7C, 0x08, 0x04, 0x04, 0x78], // n
            [0x38, 0x44, 0x44, 0x44, 0x38], // o
            [0x08, 0x14, 0x14, 0x18, 0x7C], // q
            [0x7C, 0x08, 0x04, 0x04, 0x08], // r
            [0x04, 0x3F, 0x44, 0x40, 0x20], // t
            [0x3C, 0x40, 0x30, 0x40, 0x3C], // w
            [0x44, 0x28, 0x10, 0x28, 0x44], // x
            [0x0C, 0x50, 0x50, 0x50, 0x3C], // y
            [0x44, 0x64, 0x54, 0x4C, 0x44], // z
        ];
        let idx = FONT_CHARS
            .iter()
            .position(|&c| c == ch)
            .unwrap_or(11); // default: blank
        &FONT_5X7[idx]
    }

    /// Draw one character at (x, y) in a 5*scale x 7*scale cell, fg on bg:
    /// anti-aliased where font.rs has the size, else the 5x7 glyph with
    /// `scale` px per font pixel. Returns the cell's width. The pixels
    /// stream through a small buffer inside one window, each straight to its
    /// final colour.
    pub async fn draw_char(&mut self, x: u16, y: u16, ch: u8, scale: u8, fg: u16, bg: u16) -> u16 {
        self.capture_char(x, y, scale, fg, bg, ch);
        let w = 5 * u16::from(scale);
        let h = 7 * u16::from(scale);
        self.set_window(x, y, x + w - 1, y + h - 1).await;

        let smooth = font::glyph(ch, scale);
        let blocks = Self::glyph(ch);
        // r361b: the blend is for the smooth glyphs only. It costs about as
        // much as a third of a small character's pixels.
        let ramp = if smooth.is_some() {
            font::ramp(fg, bg)
        } else {
            let mut plain = [bg; 16];
            plain[15] = fg;
            plain
        };
        let (columns, step) = (usize::from(w), usize::from(scale));
        let pixels = columns * usize::from(h);
        self.cs.set_low();
        self.dc.set_high();
        let mut buf = [0u8; 512];
        let mut i = 0;
        while i < pixels {
            let mut n = 0;
            for pair in buf.chunks_exact_mut(2).take(pixels - i) {
                let level = match smooth {
                    Some(glyph) => font::coverage(glyph, i),
                    None => {
                        let (row, column) = (i / columns / step, i % columns / step);
                        if blocks[column] & (1 << row) != 0 { 15 } else { 0 }
                    }
                };
                pair.copy_from_slice(&ramp[level].to_be_bytes());
                i += 1;
                n += 2;
            }
            let _ = self.spi.write_busy(&buf[..n]);
        }
        self.cs.set_high();
        w
    }

    /// Draw a string; 1px letter spacing (scale pixels), unsupported
    /// characters render as blanks. Returns the final x.
    pub async fn draw_text(&mut self, x: u16, y: u16, s: &[u8], scale: u8, fg: u16, bg: u16) -> u16 {
        let mut x = x;
        for &ch in s {
            if ch == 0 {
                break;
            }
            x += self.draw_char(x, y, ch, scale, fg, bg).await + u16::from(scale);
        }
        x
    }
}
