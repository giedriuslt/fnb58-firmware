//! Host render harness for fnb58-firmware's `ui.rs`.
//!
//! The REAL `firmware/src/ui.rs` is compiled into this crate (`ui`), against
//! stand-ins for the firmware modules it names (`qc_task`, `pd_task`,
//! `settings`, `rec`, `ripple`, `cable_page`, `buttons`, `console`) and a
//! recording fake of `lcd::Lcd`. The fake reproduces lcd.rs's pixel
//! semantics (inclusive windows, 5x7 glyphs with `scale` px per font pixel
//! and one `scale`-px letter gap, the rounded-outline arcs) and counts what
//! the panel would throw away: pixels outside 320x240, and characters that
//! are not in lcd.rs's FONT_CHARS (they render blank on the device).
//!
//! Nothing here touches the firmware: the ui.rs file is included by path.

#![allow(dead_code, unused_imports, unused_variables, unused_mut)]

use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, AtomicUsize};

pub mod buttons {
    pub const LEFT: usize = 0;
    pub const OK: usize = 1;
    pub const BACK: usize = 2;
    pub const RIGHT: usize = 3;

    pub fn pending() -> bool {
        false
    }
}

/// main.rs's `use console::push_dec` puts this at the crate root for ui.rs.
pub use console::push_dec;

/// main.rs BUILD (the SETTINGS header's FW tag); set from the firmware's main.rs.
pub const BUILD: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/build_tag"));

pub mod console {
pub fn push_byte(buf: &mut [u8], pos: usize, b: u8) -> usize {
    if pos < buf.len() {
        buf[pos] = b;
        pos + 1
    } else {
        pos.min(buf.len())
    }
}

/// Append as much of `s` as fits. A literal that ends in CRLF keeps its
/// CRLF even when its body is cut (the line stays a line).
pub fn push_bytes(buf: &mut [u8], pos: usize, s: &[u8]) -> usize {
    let pos = pos.min(buf.len());
    let room = buf.len() - pos;
    if s.len() <= room {
        buf[pos..pos + s.len()].copy_from_slice(s);
        return pos + s.len();
    }
    buf[pos..].copy_from_slice(&s[..room]);
    if s.ends_with(b"\r\n") {
        push_crlf(buf, buf.len())
    } else {
        buf.len()
    }
}

/// Terminate the line with CRLF. If there is no room, the last two bytes
/// are overwritten so a truncated line still ends the console line.
pub fn push_crlf(buf: &mut [u8], pos: usize) -> usize {
    if buf.len() < 2 {
        return pos.min(buf.len());
    }
    let p = pos.min(buf.len() - 2);
    buf[p] = b'\r';
    buf[p + 1] = b'\n';
    p + 2
}

/// Append decimal representation of `v` to `buf` at `pos`, returning the
/// new position. r292: truncating (digits past the end are dropped).
pub fn push_dec(buf: &mut [u8], pos: usize, v: u32) -> usize {
    let mut tmp = [0u8; 10];
    let mut n = 0;
    let mut x = v;
    if x == 0 {
        tmp[0] = b'0';
        n = 1;
    } else {
        while x > 0 && n < 10 {
            tmp[n] = b'0' + (x % 10) as u8;
            x /= 10;
            n += 1;
        }
    }
    let mut p = pos;
    for k in (0..n).rev() {
        p = push_byte(buf, p, tmp[k]);
    }
    p
}
}

/// Poll an immediately-ready future (every fake Lcd method is one).
pub fn block_on<F: std::future::Future>(fut: F) -> F::Output {
    use std::task::{Context, Poll, Waker};
    let mut fut = std::pin::pin!(fut);
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(value) = fut.as_mut().poll(&mut cx) {
            return value;
        }
    }
}

/// The firmware's own anti-aliased glyphs.
#[path = "../../../firmware/src/font.rs"]
pub mod font;

pub mod lcd {
    pub const W: u16 = 320;
    pub const H: u16 = 240;

    /// What one draw call did.
    #[derive(Clone, Debug, Default, PartialEq, Eq)]
    pub struct Stats {
        /// Pixel-writing operations (fill windows and glyphs).
        pub blits: u64,
        /// Pixels aimed outside the 320x240 panel: the controller drops them.
        pub oob_pixels: u64,
        pub first_oob: Option<String>,
        /// Drawn characters missing from lcd.rs FONT_CHARS (blank on device).
        pub unknown_glyphs: Vec<u8>,
        /// Every blit as "x0,y0-x1,y1 rgb565", in order.
        pub log: Vec<String>,
    }

    pub struct Lcd {
        pub fb: Vec<u16>,
        pub stats: Stats,
        /// The panel at the last [`Lcd::watch_flashes`], and the pixels that
        /// showed another colour since.
        watched: Vec<u16>,
        strayed: Vec<bool>,
        chars: Vec<u8>,
        glyphs: Vec<[u8; 5]>,
    }

    impl Lcd {
        pub fn new() -> Self {
            let (chars, glyphs) = parse_font();
            assert_eq!(chars.len(), glyphs.len(), "lcd.rs font tables disagree");
            Self {
                fb: vec![0; W as usize * H as usize],
                stats: Stats::default(),
                watched: vec![0; W as usize * H as usize],
                strayed: vec![false; W as usize * H as usize],
                chars,
                glyphs,
            }
        }

        /// lcd.rs glyph(): the 5x7 columns of `ch` (blank when unknown).
        pub fn glyph(ch: u8) -> &'static [u8; 5] {
            static FONT: std::sync::OnceLock<(Vec<u8>, Vec<[u8; 5]>)> = std::sync::OnceLock::new();
            let (chars, glyphs) = FONT.get_or_init(parse_font);
            let i = chars.iter().position(|&c| c == ch).unwrap_or(11);
            &glyphs[i]
        }

        pub fn reset_stats(&mut self) -> Stats {
            std::mem::take(&mut self.stats)
        }

        /// Start counting flashes from the picture now on the panel.
        pub fn watch_flashes(&mut self) {
            self.watched.copy_from_slice(&self.fb);
            self.strayed.fill(false);
        }

        /// Pixels that changed and came back since [`Lcd::watch_flashes`]:
        /// the ones the eye sees blink.
        pub fn flashes(&self) -> usize {
            (0..self.fb.len()).filter(|&i| self.strayed[i] && self.fb[i] == self.watched[i]).count()
        }

        pub fn pixel(&self, x: u16, y: u16) -> u16 {
            self.fb[y as usize * W as usize + x as usize]
        }

        /// The inclusive window, as the ST7789 addresses take it.
        fn blit(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, tag: &str, mut px: impl FnMut(i32, i32) -> u16) {
            self.stats.blits += 1;
            self.stats.log.push(format!("{x0},{y0}-{x1},{y1} {tag}"));
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let color = px(x, y);
                    if (0..W as i32).contains(&x) && (0..H as i32).contains(&y) {
                        let i = y as usize * W as usize + x as usize;
                        self.fb[i] = color;
                        self.strayed[i] |= color != self.watched[i];
                    } else {
                        self.stats.oob_pixels += 1;
                        if self.stats.first_oob.is_none() {
                            self.stats.first_oob = Some(format!("{tag} window {x0},{y0}-{x1},{y1} reaches ({x},{y})"));
                        }
                    }
                }
            }
        }

        pub async fn fill_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, color: u16) {
            self.blit(
                i32::from(x0),
                i32::from(y0),
                i32::from(x1),
                i32::from(y1),
                &format!("{color:04X}"),
                |_, _| color,
            );
        }

        pub async fn fill(&mut self, color: u16) {
            self.fill_window(0, 0, W - 1, H - 1, color).await;
        }

        /// lcd.rs draw_char: a 5*scale by 7*scale opaque cell.
        pub async fn draw_char(&mut self, x: u16, y: u16, ch: u8, scale: u8, fg: u16, bg: u16) -> u16 {
            let index = self.chars.iter().position(|&c| c == ch).unwrap_or(11);
            if !self.chars.contains(&ch) {
                self.stats.unknown_glyphs.push(ch);
            }
            let blocks = self.glyphs[index];
            let smooth = crate::font::glyph(ch, scale);
            let ramp = crate::font::ramp(fg, bg);
            let scale = u16::from(scale);
            let w = 5 * scale;
            let h = 7 * scale;
            let (x0, y0) = (i32::from(x), i32::from(y));
            self.blit(x0, y0, x0 + w as i32 - 1, y0 + h as i32 - 1, &format!("'{}' s{scale}", ch as char), |gx, gy| {
                let (column, row) = ((gx - x0) as usize, (gy - y0) as usize);
                match smooth {
                    Some(glyph) => ramp[crate::font::coverage(glyph, row * w as usize + column)],
                    None if blocks[column / scale as usize] & (1 << (row / scale as usize)) != 0 => fg,
                    None => bg,
                }
            });
            w
        }

        /// lcd.rs draw_text: `scale` px letter gap, NUL ends the string.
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

        fn corner_inset(r: u16, dy: u16) -> u16 {
            let d = r - dy;
            r - Self::isqrt(u32::from(r) * u32::from(r) - u32::from(d) * u32::from(d)) as u16
        }

        /// lcd.rs rounded_outline, call for call.
        pub async fn rounded_outline(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, r: u16, color: u16) {
            self.fill_window(x0 + r, y0, x1 - r, y0, color).await;
            self.fill_window(x0 + r, y1, x1 - r, y1, color).await;
            self.fill_window(x0, y0 + r, x0, y1 - r, color).await;
            self.fill_window(x1, y0 + r, x1, y1 - r, color).await;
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
            self.fill_window(x0, y0 + r, x0, y0 + r, color).await;
            self.fill_window(x1, y0 + r, x1, y0 + r, color).await;
            self.fill_window(x0, y1 - r, x0, y1 - r, color).await;
            self.fill_window(x1, y1 - r, x1, y1 - r, color).await;
        }

        /// lcd.rs rounded_fill, call for call.
        pub async fn rounded_fill(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, r: u16, color: u16) {
            for dy in 0..=(y1 - y0) {
                let inset = if dy < r && y1 - y0 >= r {
                    Self::corner_inset(r, dy)
                } else if y1 - dy < r && y1 - y0 >= r {
                    Self::corner_inset(r, y1 - dy)
                } else {
                    0
                };
                self.fill_window(x0 + inset, y0 + dy, x1 - inset, y0 + dy, color).await;
            }
        }

        /// lcd.rs line.
        pub async fn line(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, color: u16) {
            let (x0, y0, x1, y1) = if x1 < x0 { (x1, y1, x0, y0) } else { (x0, y0, x1, y1) };
            let dx = i32::from(x1) - i32::from(x0);
            let dy = i32::from(y1) - i32::from(y0);
            if dx == 0 {
                let (a, b) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
                self.fill_window(x0, a, x0, b, color).await;
                return;
            }
            for x in x0..=x1 {
                let t = i32::from(x) - i32::from(x0);
                let ya = t as i64 * dy as i64 / dx as i64;
                let yb = (t + 1).min(dx) as i64 * dy as i64 / dx as i64;
                let (ya, yb) = (ya.min(yb), ya.max(yb));
                let a = (i64::from(y0) + ya).max(0).min(239) as u16;
                let b = (i64::from(y0) + yb).max(0).min(239) as u16;
                self.fill_window(x, a, x, b, color).await;
            }
        }

        /// lcd.rs write_column.
        pub async fn write_column(&mut self, x: u16, y0: u16, colors: &[u16]) {
            for (i, &c) in colors.iter().enumerate() {
                self.fill_window(x, y0 + i as u16, x, y0 + i as u16, c).await;
            }
        }

        /// lcd.rs dot.
        pub async fn dot(&mut self, cx: u16, cy: u16, r: u16, color: u16) {
            for dy in 0..=r {
                let half = Self::isqrt(u32::from(r) * u32::from(r) - u32::from(dy) * u32::from(dy)) as u16;
                self.fill_window(cx - half, cy + dy, cx + half, cy + dy, color).await;
                if dy > 0 {
                    self.fill_window(cx - half, cy - dy, cx + half, cy - dy, color).await;
                }
            }
        }
    }

    /// FONT_CHARS and FONT_5X7, read from the firmware's own lcd.rs so the
    /// harness cannot drift from it.
    fn parse_font() -> (Vec<u8>, Vec<[u8; 5]>) {
        let src = include_str!("../../../firmware/src/lcd.rs");
        let head = "const FONT_CHARS: &[u8] = b\"";
        let a = src.find(head).expect("FONT_CHARS") + head.len();
        let b = a + src[a..].find("\";").expect("FONT_CHARS end");
        // The literal's escapes: \", \\ and \xNN.
        let mut chars = Vec::new();
        let mut raw = src[a..b].bytes();
        while let Some(c) = raw.next() {
            chars.push(match c {
                b'\\' => match raw.next().expect("escape") {
                    b'x' => {
                        let mut digit = || (raw.next().expect("hex") as char).to_digit(16).unwrap() as u8;
                        digit() << 4 | digit()
                    }
                    plain => plain,
                },
                _ => c,
            });
        }

        // Skip the type ([[u8; 5]; N]) up to the initializer's "= ["; the
        // rows follow, one per line, each "[0x.., 0x.., 0x.., 0x.., 0x..]".
        let start = src.find("static FONT_5X7").expect("FONT_5X7");
        let init = src[start..].find("= [").expect("FONT_5X7 initializer") + 2;
        let mut rest = &src[start + init + 1..];
        let mut glyphs: Vec<[u8; 5]> = Vec::new();
        while glyphs.len() < chars.len() {
            let j = rest.find(']').expect("glyph row end");
            // Between two rows sits the previous row's comment, so take
            // what follows the last '[' before this ']'.
            let inner = rest[..j].rsplit('[').next().expect("row body");
            let vals: Vec<u8> = inner
                .split(',')
                .map(|s| u8::from_str_radix(s.trim().trim_start_matches("0x"), 16).expect("glyph byte"))
                .collect();
            assert_eq!(vals.len(), 5, "a glyph is five columns");
            glyphs.push([vals[0], vals[1], vals[2], vals[3], vals[4]]);
            rest = &rest[j + 1..];
        }
        (chars, glyphs)
    }
}

pub mod qc_task {
    /// qc_task/detect.rs: what a detection run published.
    pub mod detect {
        use std::sync::Mutex;
        use trigger_core::detect::{Dcp, End, PROBES, Verdict};

        #[derive(Clone, Copy)]
        pub struct Report {
            pub running: bool,
            pub step: usize,
            pub end: End,
            pub verdicts: [Verdict; PROBES],
            pub apple: Option<u8>,
            pub idle_mv: Option<(u16, u16)>,
            pub dcp: Option<Dcp>,
            pub resumes_in: u8,
        }

        pub static REPORT: Mutex<Report> = Mutex::new(Report {
            running: false,
            step: 0,
            end: End::None,
            verdicts: [Verdict::Untested; PROBES],
            apple: None,
            idle_mv: None,
            dcp: None,
            resumes_in: 0,
        });

        pub fn report() -> Report {
            *REPORT.lock().unwrap()
        }
    }
    use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8};
// --- UI-facing state (atomics only) ---

/// Selected QC2 target: an index into Voltage::ALL (0 = V5 .. 3 = V20).
/// Default 9 V — the reason the QC2 screen exists.
pub static TARGET: AtomicU8 = AtomicU8::new(1);
/// r336: the QC2 level the charger holds (mV), valid in STATE 3. Apart from
/// TARGET, which LEFT/RIGHT move before OK: the QC2 page's ACTIVE badge and
/// the overview's badge read this. r338: the output's level, so a request
/// the charger ignores is not shown as held.
pub static QC2_SET_MV: AtomicU16 = AtomicU16::new(0);
/// r337: the target a live QC3 session works toward (mV), valid in STATE 5.
/// Apart from M3_TARGET, which LEFT/RIGHT move before OK.
pub static QC3_REQ_MV: AtomicU16 = AtomicU16::new(0);
/// Selected QC3 target in mV (the QC3 screen cycles it in 200 mV steps,
/// clamped to qc3::MIN_MV..=20000).
pub static M3_TARGET: AtomicU16 = AtomicU16::new(9000);
/// r198: the AFC screen's PENDING request in mV — one of AFC_TARGETS_MV
/// (r252: 5000, 9000 or 12000; 5 V is the stop/restore).
pub static AFC_TARGET: AtomicU16 = AtomicU16::new(9000);
/// r252: the output a live AFC session is HOLDING (mV; 0 = none).
/// Published apart from the pending request because LEFT/RIGHT may move the
/// pending one while the session holds its own; the AFC screen's ACTIVE
/// badge and the overview's badge read this. r339: the output's level, so a
/// request the charger ignores is not shown as held.
pub static AFC_SET_MV: AtomicU16 = AtomicU16::new(0);
/// r257: the highest D− level (mV) the last AFC detection exchange saw
/// in its receive windows (0 = no exchange yet). The AFC screen prints it
/// on a FAIL row, so a failure is diagnosable without the console.
pub static AFC_RX_PEAK_MV: AtomicU16 = AtomicU16::new(0);
pub static COMMIT: AtomicBool = AtomicBool::new(false);
/// TPA626 bus voltage in mV, published by the main loop's meter read.
pub static VBUS_MV: AtomicU16 = AtomicU16::new(0);
/// r221: the last meter read's RAW registers (Bus Voltage, Current) and
/// whether the read succeeded — the calibration screen's live rows read
/// them (calibration applies at draw time, the wizard's pending one).
/// The protocol paths (VBUS_MV here, pd_phy) stay RAW: kws-x1's
/// calibration is display-path only.
pub static METER_BUS_RAW: AtomicU16 = AtomicU16::new(0);
pub static METER_CUR_RAW: AtomicU16 = AtomicU16::new(0);
pub static METER_FRESH: AtomicBool = AtomicBool::new(false);
/// Measured line taps in mV (PA3 = D+, PA2 = D−), for the QC screens.
pub static DP_MV: AtomicU16 = AtomicU16::new(0);
pub static DM_MV: AtomicU16 = AtomicU16::new(0);
/// 0 Off, 1 Releasing, 2 Entering, 3 Active (fixed), 4 Failed,
/// 5 Stepping (continuous), 6 Exiting (leaving continuous).
pub static UFCS_SET_MV: AtomicU16 = AtomicU16::new(0);
pub static UFCS_MIN_MV: AtomicU16 = AtomicU16::new(0);
pub static UFCS_MAX_MV: AtomicU16 = AtomicU16::new(0);
pub static UFCS_MAX_MA: AtomicU16 = AtomicU16::new(0);
pub static UFCS_MODES: AtomicU8 = AtomicU8::new(0);
pub static UFCS_TARGET: AtomicU16 = AtomicU16::new(9000);
pub static UFCS_SET_MA: AtomicU16 = AtomicU16::new(0);
pub const STATE_UFCS: u8 = 11;
pub const MODE_UFCS: u8 = 5;
pub static UFCS_NOTE: AtomicU8 = AtomicU8::new(0);
pub static STATE: AtomicU8 = AtomicU8::new(0);
/// 0 none, 1 Waiting, 2 Followed, 3 Ignored.
pub static OUTCOME: AtomicU8 = AtomicU8::new(0);
/// 0 none, 1 NotDcp, 2 NoEntry, 3 AFC silent, 4 AFC wire damage,
/// 5 no VBUS in the entry window, 6 a PD session owns the lines (r257),
/// 7 AFC refused; r269 FCP/SCP: 8 not FCP, 9 neither SCP nor FCP, 10 the
/// FCP level is not offered, 11 protection/watchdog, 12 readback, 13 no
/// valid setpoint.
pub static FAILURE: AtomicU8 = AtomicU8::new(0);
/// The continuous-mode set point in mV (the crate's own count), for the
/// QC3 screen.
pub static SET_MV: AtomicU16 = AtomicU16::new(0);

// --- r269: Huawei FCP / SCP (trigger_core::single_wire on the AFC PHY) ---

/// The FCP screen's pending request in mV: one of FCP_TARGETS_MV (5 V is
/// the stop/restore). Matched to the adapter's listed levels within
/// trigger_core::single_wire::FCP_MATCH_MV (a 5.2 V level serves 5 V).
pub static FCP_TARGET: AtomicU16 = AtomicU16::new(9000);
/// The SCP screen's pending setpoint in mV (100 mV steps on the screen;
/// the adapter's own step snaps it). 5000 is the stop/restore.
pub static SCP_TARGET: AtomicU16 = AtomicU16::new(9000);
/// The voltage a live FCP/SCP session holds (0 = no verdict yet) and, for
/// SCP, the requested current limit (0 for FCP). r339: the voltage is the
/// output's, so a request the adapter ignores is not shown as held.
pub static SW_SET_MV: AtomicU16 = AtomicU16::new(0);
pub static SW_SET_MA: AtomicU16 = AtomicU16::new(0);
/// The live SCP request fell back to FCP (an FCP-only adapter, or SCP
/// without usable ratings).
pub static SW_FELL_BACK: AtomicBool = AtomicBool::new(false);
/// The setpoint's writes are done (keepalive phase) vs. still queued.
pub static SW_WRITTEN: AtomicBool = AtomicBool::new(false);
/// The last FCP detection: listed levels (mV, 0 = none) and rated power.
pub static FCP_LEVELS: [AtomicU16; 3] = [AtomicU16::new(0), AtomicU16::new(0), AtomicU16::new(0)];
pub static FCP_POWER_MW: AtomicU32 = AtomicU32::new(0);
/// The last SCP detection's usable range (0 = unknown): min/max mV, the
/// voltage step and the rated maximum current.
pub static SCP_MIN_MV: AtomicU16 = AtomicU16::new(0);
pub static SCP_MAX_MV: AtomicU16 = AtomicU16::new(0);
pub static SCP_STEP_MV: AtomicU16 = AtomicU16::new(0);
pub static SCP_MAX_MA: AtomicU16 = AtomicU16::new(0);
/// r269 bench experiment (console `Fd` toggles): hold D+ at the draft
/// standard's VDP_SRC_SCP (2.8 V, kws-x1's SCP/FCP level) during the
/// FCP/SCP exchange instead of Huawei sc8545's BC1.2 0.6 V. Off by
/// default; for an adapter that stays SILENT at 0.6 V.
pub static SW_DP_SCP: AtomicBool = AtomicBool::new(false);
/// r270: the SCP detection line was logged for this run.
static SW_SCP_LOGGED: AtomicBool = AtomicBool::new(false);
/// r270: this run's previous tick (ms, 0 = none) and longest tick gap.
static SW_LAST_TICK: AtomicU32 = AtomicU32::new(0);
pub static SW_MAX_GAP: AtomicU32 = AtomicU32::new(0);
/// The FCP rows (5 V = the stop/restore).
pub const FCP_TARGETS_MV: [u16; 3] = [5000, 9000, 12000];
/// The SCP screen's target range and step before an adapter's ratings
/// are known (trigger_core's envelope).
pub const SCP_UI_STEP_MV: u16 = 100;

const STATE_OFF: u8 = 0;
const STATE_RELEASING: u8 = 1;
const STATE_ENTERING: u8 = 2;
const STATE_ACTIVE: u8 = 3;
const STATE_FAILED: u8 = 4;
const STATE_STEPPING: u8 = 5;
/// r198: AFC states — the wire detection exchange, then the session.
const STATE_AFC_DETECT: u8 = 6;
const STATE_AFC: u8 = 7;
/// r269: FCP/SCP states - the entry settle and register detection, then
/// a session (setting or holding, with keepalive refreshes).
const STATE_SW_DETECT: u8 = 8;
const STATE_SW: u8 = 9;

/// The selectable QC2 targets in cycle order (5 V = the stop/restore).
pub const TARGETS_MV: [u16; 4] = [5000, 9000, 12000, 20000];
/// The selectable AFC requests in cycle order (5 V = the stop/restore).
/// r252: 12 V is an fnb58 EXTENSION — the reference driver, kws-x1 and the
/// pinned crate revision carry only 5 V and 9 V. Its byte is derived from
/// the AFC V_I_Byte layout (vendor/single-wire-protocols src/afc.rs, the
/// module docs). r291: the byte is 0x79 (12 V / 2.1 A) — the only 12 V
/// byte a bench Samsung AFC adapter answered (console 'ar' scan,
/// 2026-12-06); the earlier 0x75 got silence after the slave ping. A
/// 9 V-only adapter fails NOT OFFERED (it lists) or REFUSED (silence).
pub const AFC_TARGETS_MV: [u16; 3] = [5000, 9000, 12000];
/// The QC3 target range (the crate floors stepping at qc3::MIN_MV).
pub const M3_MIN_MV: u16 = 3600;
pub const M3_MAX_MV: u16 = 20_000;

/// Cycle [`TARGET`] one step in `dir` (+1 right / −1 left), wraparound.
const MODE_FIXED: u8 = 0;
const MODE_CONTINUOUS: u8 = 1;
const MODE_AFC: u8 = 2;
/// r269: Huawei FCP / SCP.
pub const MODE_FCP: u8 = 3;
pub const MODE_SCP: u8 = 4;
/// r224: which trigger owns the protocol-strip badge while a QC/AFC
/// session is live (the overview reads it when STATE is Active/
/// Stepping). Stored by every commit path before COMMIT.
pub static MODE: AtomicU8 = AtomicU8::new(MODE_FIXED);

/// r224: session peaks (kws-x1's meter.peaks — the overview's MAX
/// card). Millivolts / milliamps (magnitude — the meter block's
/// calibrated value) / milliwatts; positive
/// power only (the negative direction is the shunt's other side).
pub static PEAK_MV: AtomicU32 = AtomicU32::new(0);
pub static PEAK_UA: AtomicU32 = AtomicU32::new(0);
pub static PEAK_MW: AtomicU32 = AtomicU32::new(0);

pub fn sw_failure_name(code: u8) -> &'static [u8] {
    match code {
        1 => b"NODCP",
        2 => b"NOENTRY",
        3 => b"SILENT",
        4 => b"WIRE",
        5 => b"NO VBUS",
        6 => b"PD BUSY",
        8 => b"NOT FCP",
        9 => b"NO SCP/FCP",
        10 => b"NOT OFFERED",
        11 => b"PROTECT",
        12 => b"READBACK",
        13 => b"NO SETPOINT",
        _ => b"",
    }
}

}

pub mod pd_task {
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::blocking_mutex::Mutex as BMutex;
    use embassy_sync::mutex::Mutex as AMutex;
    use std::cell::RefCell;
    use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, AtomicUsize, Ordering};

    const Z16: AtomicU16 = AtomicU16::new(0);
    const Z8: AtomicU8 = AtomicU8::new(0);
    const Z32: AtomicU32 = AtomicU32::new(0);

    pub struct View {
        pub phase: AtomicU8,
        pub selected_mv: AtomicU16,
        pub selected_ma: AtomicU16,
        pub accept: AtomicBool,
        pub psrdy: AtomicBool,
        pub contract: AtomicBool,
        pub peer_rev: AtomicU8,
        pub rx_packets: AtomicU16,
        pub error: AtomicU16,
        pub vbus_mv: AtomicU16,
        pub cc1: AtomicU8,
        pub cc2: AtomicU8,
        pub listen: AtomicU8,
        pub boot_step: AtomicU8,
        pub tx_written: AtomicBool,
        pub rx_error: AtomicU8,
    }

    pub static VIEW: View = View {
        phase: AtomicU8::new(0),
        selected_mv: AtomicU16::new(0),
        selected_ma: AtomicU16::new(0),
        accept: AtomicBool::new(false),
        psrdy: AtomicBool::new(false),
        contract: AtomicBool::new(false),
        peer_rev: AtomicU8::new(0),
        rx_packets: AtomicU16::new(0),
        error: AtomicU16::new(0),
        vbus_mv: AtomicU16::new(0),
        cc1: AtomicU8::new(0),
        cc2: AtomicU8::new(0),
        listen: AtomicU8::new(0),
        boot_step: AtomicU8::new(0),
        tx_written: AtomicBool::new(false),
        rx_error: AtomicU8::new(0),
    };

    pub static CONTRACT_KIND: AtomicU8 = AtomicU8::new(0xFF);
    pub static CAPS_N: AtomicUsize = AtomicUsize::new(0);
    pub static CAPS_MV: [AtomicU16; 6] = [Z16; 6];
    pub static CAPS_MA: [AtomicU16; 6] = [Z16; 6];
    pub static PPS_N: AtomicUsize = AtomicUsize::new(0);
    pub static PPS_OBJ: [AtomicU8; 4] = [Z8; 4];
    pub static PPS_MIN_MV: [AtomicU16; 4] = [Z16; 4];
    pub static PPS_MAX_MV: [AtomicU16; 4] = [Z16; 4];
    pub static PPS_MAX_MA: [AtomicU16; 4] = [Z16; 4];
    pub static CAPS_COUNT: AtomicU8 = AtomicU8::new(0);
    pub static CAPS_RAW: [AtomicU32; 7] = [Z32; 7];

    pub fn caps_raw() -> ([u32; 7], usize) {
        let mut raws = [0u32; 7];
        for (raw, slot) in raws.iter_mut().zip(CAPS_RAW.iter()) {
            *raw = slot.load(Ordering::Relaxed);
        }
        let count = usize::from(CAPS_COUNT.load(Ordering::Relaxed)).min(raws.len());
        (raws, count)
    }

    pub static SNIFFING: AtomicBool = AtomicBool::new(false);
    pub static SNIFF_STOPPED: AtomicBool = AtomicBool::new(false);
    pub static SNIFF_WAITING: AtomicU8 = AtomicU8::new(0);
    pub const WAIT_NO_SOURCE: u8 = 1;
    pub const WAIT_NO_VBUS: u8 = 2;
    pub static REQUEST_DECLINED: AtomicBool = AtomicBool::new(false);
    pub static LISTENING: AtomicBool = AtomicBool::new(false);
    pub static FLIP_PLUG: AtomicBool = AtomicBool::new(false);
    pub static AUTO_PASS: AtomicBool = AtomicBool::new(false);
    pub fn auto_passthrough() -> bool {
        AUTO_PASS.load(Ordering::Relaxed)
    }
    #[derive(Clone, Copy, PartialEq, Eq)]
    pub struct DevicePd {
        pub revision: u8,
        pub supply: Option<(u16, u16)>,
    }
    pub static DEVICE: BMutex<CriticalSectionRawMutex, RefCell<Option<DevicePd>>> =
        BMutex::new(RefCell::new(None));
    pub static EXTERNAL_PD: AtomicBool = AtomicBool::new(false);
    pub fn external_pd() -> bool {
        EXTERNAL_PD.load(Ordering::Relaxed)
    }
    pub fn device_pd() -> Option<DevicePd> {
        DEVICE.lock(|device| *device.borrow())
    }
    pub fn sink_off() -> bool {
        SNIFFING.load(Ordering::Relaxed) || SNIFF_WAITING.load(Ordering::Relaxed) != 0
    }

    pub static SNIFF_HEAD: AMutex<CriticalSectionRawMutex, [u8; 24]> = AMutex::new([0; 24]);
    pub static SNIFF_HISTORY: BMutex<CriticalSectionRawMutex, RefCell<trigger_core::sniff_history::History>> =
        BMutex::new(RefCell::new(trigger_core::sniff_history::History::new()));

    pub static CABLE_SECTION: AtomicU8 = AtomicU8::new(0);

    #[derive(Clone, Copy, PartialEq, Eq)]
    pub struct CableData {
        pub spr: bool,
    }
    impl CableData {
        pub const EMPTY: Self = Self { spr: false };
    }
    pub static CABLE: BMutex<CriticalSectionRawMutex, RefCell<CableData>> =
        BMutex::new(RefCell::new(CableData::EMPTY));

    pub struct SvidStore;
    pub static CABLE_SVID_STORE: SvidStore = SvidStore;

    pub fn cable_cursor_svid() -> Option<u16> {
        None
    }
}
/// The firmware's REAL settings store (firmware/src/settings.rs), on the
/// RAM flash below — not a stand-in: open()/save() run their real scans,
/// appends and sector claims here, and ui.rs reads the real statics.
#[path = "../../../firmware/src/settings.rs"]
pub mod settings;

/// A RAM model of the W25Q128 with NOR semantics: a program can only
/// clear bits, an erase sets them all. A program that tries to SET a bit
/// is counted (`illegal_bits`) — the real part would silently leave it 0.
pub mod flash {
    pub const JEDEC_W25Q128: [u8; 3] = [0xEF, 0x40, 0x18];
    pub const SECTOR_SIZE: usize = 4096;
    pub const PAGE_SIZE: usize = 256;
    const SECTORS: usize = 4096;

    pub struct Flash {
        pub mem: Vec<u8>,
        pub programs: u32,
        pub erases: u32,
        pub illegal_bits: u32,
    }

    impl Flash {
        pub fn new() -> Self {
            Self {
                mem: vec![0xFF; SECTORS * SECTOR_SIZE],
                programs: 0,
                erases: 0,
                illegal_bits: 0,
            }
        }

        pub fn read_jedec_id(&mut self) -> Result<[u8; 3], ()> {
            Ok(JEDEC_W25Q128)
        }

        pub fn read_sector(&mut self, sector: u32, out: &mut [u8; SECTOR_SIZE]) -> Result<(), ()> {
            let at = sector as usize * SECTOR_SIZE;
            out.copy_from_slice(&self.mem[at..at + SECTOR_SIZE]);
            Ok(())
        }

        pub fn read_u32le(&mut self, addr: u32) -> Result<u32, ()> {
            let at = addr as usize;
            Ok(u32::from_le_bytes([self.mem[at], self.mem[at + 1], self.mem[at + 2], self.mem[at + 3]]))
        }

        pub fn page_program(&mut self, addr: u32, bytes: &[u8]) -> Result<(), ()> {
            assert!(
                bytes.len() <= PAGE_SIZE && addr as usize % PAGE_SIZE + bytes.len() <= PAGE_SIZE,
                "a program crossed a 256-byte page"
            );
            self.programs += 1;
            for (i, &b) in bytes.iter().enumerate() {
                let old = self.mem[addr as usize + i];
                self.illegal_bits += (!old & b).count_ones();
                self.mem[addr as usize + i] &= b;
            }
            Ok(())
        }

        pub fn erase_sector(&mut self, sector: u32) -> Result<(), ()> {
            self.erases += 1;
            let at = sector as usize * SECTOR_SIZE;
            self.mem[at..at + SECTOR_SIZE].fill(0xFF);
            Ok(())
        }
    }
}

/// The firmware's console log sink (main.rs pd_log): the harness keeps
/// the lines, without their line ends.
static LOG: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());

pub fn pd_log(line: &[u8]) {
    LOG.lock()
        .unwrap()
        .push(String::from_utf8_lossy(line).replace("\r\n", ""));
}

pub fn log_lines() -> Vec<String> {
    LOG.lock().unwrap().clone()
}

pub fn clear_log() {
    LOG.lock().unwrap().clear();
}

pub mod rec {
    use std::sync::atomic::{AtomicU16, AtomicU32, AtomicU8, Ordering};
    pub const NO_LOG: u8 = 0;
    pub const RUNNING: u8 = 1;
    pub const STOPPED: u8 = 2;
    pub const CLEARING: u8 = 3;
    pub const MOVING: u8 = 4;
    pub const MOVE_FAILED: u8 = 5;
    pub const SAMPLES_PER_SECTOR: u32 = 1024;
    pub static STATE: AtomicU8 = AtomicU8::new(NO_LOG);
    pub static COUNT: AtomicU32 = AtomicU32::new(0);
    pub static INTERVAL: AtomicU8 = AtomicU8::new(1);
    pub static CLEAR_DONE: AtomicU16 = AtomicU16::new(0);
    pub static CLEAR_TOTAL: AtomicU16 = AtomicU16::new(0);
    pub fn state() -> u8 {
        STATE.load(Ordering::Relaxed)
    }
    pub fn count() -> u32 {
        COUNT.load(Ordering::Relaxed)
    }
    pub fn interval() -> u32 {
        u32::from(INTERVAL.load(Ordering::Relaxed))
    }
    pub fn used_sectors() -> u32 {
        count().div_ceil(SAMPLES_PER_SECTOR)
    }
    pub fn capacity() -> u32 {
        settings_core::rec_log::CAPACITY
    }
pub fn menu(state: u8) -> &'static [&'static [u8]] {
    match state {
        NO_LOG => &[b"START"],
        RUNNING => &[b"STOP", b"CLEAR"],
        STOPPED => &[b"RESUME", b"CLEAR"],
        MOVE_FAILED => &[b"CLEAR"],
        _ => &[],
    }
}

}

pub mod ripple {
    use std::sync::atomic::{AtomicBool, AtomicU16};
    pub const ADC_CLOCK_HZ: u32 = 12_000_000;
    pub const REFERENCE_MV: u16 = 1200;
    pub static LIVE: AtomicBool = AtomicBool::new(false);
    pub static REFERENCE: AtomicU16 = AtomicU16::new(0);
}

pub mod cable_page {
    use super::pd_task::{CableData, SvidStore};
    pub type Lines = [[u8; 30]; 8];
    pub fn sections(_data: &CableData) -> u32 {
        1
    }
    pub fn position(_data: &CableData, _page: u32, _svids: &SvidStore) -> (u32, u32) {
        (1, 1)
    }
    pub fn lines(_data: &CableData, _page: u32, _svid: Option<u16>, _svids: &SvidStore) -> Lines {
        [[0; 30]; 8]
    }
}

/// The firmware's working-tree ui.rs.
#[path = "../../../firmware/src/ui.rs"]
pub mod ui;
use critical_section as _;
