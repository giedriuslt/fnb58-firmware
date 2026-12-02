//! fnb58-bootloader — occupies the first 16 KiB of the flash bank.
//!
//! Boot flow:
//! 1. `clocks::configure_usb(8 MHz)` — the round-15 crystal recipe (192 MHz
//!    PLL, USB /4; falls back to HICK48 without a crystal). A hard clock
//!    failure leaves no USB/LCD: the only useful act is a direct trailer
//!    check + jump, else stall (`clockless_path`).
//! 2. OK (PB4, active-low, internal pull-up) sampled exactly like the app
//!    samples its boot-mode button — 8 rounds with pull-up settle.
//! 3. OK not held + valid image (trailer magic/size/CRC all agree) → jump:
//!    IRQs off, SysTick off, NVIC fully cleared, MSP/PC loaded from
//!    [`APP_BASE`]. The app sets its own VTOR (kws-x1 pattern).
//! 4. Otherwise (OK held, the BPR request, or the app is empty/invalid):
//!    update mode — LCD banner + one beep, the vendor C CDC stack (the
//!    only USB stack ever proven on this board), and the upload protocol.
//!
//! Update protocol over CDC (2E3C:5740, the same VID/PID as the app
//! console — the host flasher MUST confirm a `[bl]` reply to INFO before
//! writing anything):
//! - `INFO` → `[bl] INFO tag=bl9 state=<empty|valid|invalid> size=<n> crc=<hex8> base=<hex8>`
//!   (`base` = the app link address; bl8 and older omit it and mean
//!   0x08010000 — the flasher refuses an image linked elsewhere)
//! - `BEGIN <size>` → `[bl] OK begin size=<n> blocks=<n>`
//!   then the raw block stream: 2056 bytes per block,
//!   `[u32 seq LE][u32 crc32 LE][2048 bytes]`, one per 2 KiB flash
//!   sector, streamed back-to-back after a single BEGIN. Each block is
//!   CRC-checked, the sector erased, 512 words programmed with read-back
//!   verify, and answered `[bl] ACK <seq>` or `[bl] NAK <seq> <reason>`
//!   (the host retries a NAK'd block in place; the countdown advances
//!   only on ACK). After the last announced block — or 3 s of silence —
//!   the device returns to Text.
//! - `COMMIT <size> <crc32hex8>` → device CRCs the written region, and
//!   only on an exact match writes the trailer sector
//!   (`[bl] OK committed crc=<hex8>`, else `[bl] ERR ...` and no trailer —
//!   the app stays invalid, recovery intact).
//! - `RESET` → `[bl] OK reset`, then a system reset into the app.
//! - Anything else → `[bl] ERR ...`. No silent failure branches.
//!
//! bl9 (16 KiB slim): no async executor and no time driver (a plain
//! `#[entry]` loop with cycle-counted delays), GPIO through direct
//! register writes, responses streamed straight into the TX ring, a
//! nibble-table CRC — the same protocol and the same behavior in a
//! quarter of the flash.

#![no_std]
#![no_main]

mod blcd;
mod fmc;
mod pins;
mod usb;

use embassy_at32::pac::at32f403a::interrupt;
use fnb58_bootloader::meta::{self, State, APP_BASE, APP_CAPACITY};

/// The board crystal (same value as the app's board.rs; the bootloader
/// must not depend on the app crate).
const HEXT_HZ: u32 = 8_000_000;

/// Build tag, carried in the LCD banner, the ready line and every INFO —
/// a paste can never be mistaken for another build. bl10: a vector
/// table not linked at APP_BASE means update mode, not a jump. bl9: 16 KiB layout,
/// app at 0x08004000 (INFO reports it as `base=`). bl6: the BPR access
/// path drains its posted APB enable writes. bl5: consume the app's
/// battery-domain boot-to-bootloader request (BPR DT2 = 0xB007). bl4:
/// claim the PB3 backlight gate high. bl3: the trailer sector guard
/// covers the whole 2 KiB. bl2: blocks stay in the Block phase
/// (countdown on ACK) + 3 s idle timeout.
const TAG: &[u8] = b"bl10";

/// Block payload size = one internal-flash sector.
const BLOCK_DATA: usize = 2048;
/// Wire format of one block: `[u32 seq][u32 crc32][2048 bytes]`.
const BLOCK_WIRE: usize = 8 + BLOCK_DATA;
/// A Block session abandoned mid-stream (host crash, desync) returns to
/// Text after this much silence — otherwise it would swallow the next
/// session's commands as block data.
const BLOCK_IDLE_MS: u32 = 3000;

/// No console worth trusting during a bootloader panic; stall. Recovery:
/// reset with OK held → update mode.
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {
        cortex_m::asm::nop();
    }
}

// --- timing: no SysTick, no time driver — cycle-counted busy waits ---

/// Core cycles per millisecond, set from the configured HCLK (192 MHz on
/// the crystal path, 48 MHz on the HICK fallback).
static mut CYC_PER_MS: u32 = 192_000;

fn cyc_per_ms() -> u32 {
    unsafe { core::ptr::addr_of!(CYC_PER_MS).read() }
}

pub fn delay_ms(ms: u32) {
    for _ in 0..ms {
        cortex_m::asm::delay(cyc_per_ms());
    }
}

// --- console (single-task access, same contract as the app's BootLog) ---

static mut TX_RING: usb::TxRing = usb::TxRing::new();

fn tx_ring() -> &'static mut usb::TxRing {
    unsafe { &mut *core::ptr::addr_of_mut!(TX_RING) }
}

fn say(msg: &[u8]) {
    tx_ring().push(msg);
}

fn say_dec(mut v: u32) {
    let mut tmp = [0u8; 10];
    let mut i = tmp.len();
    loop {
        i -= 1;
        tmp[i] = b'0' + (v % 10) as u8;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    say(&tmp[i..]);
}

fn say_hex8(v: u32) {
    let mut tmp = [0u8; 8];
    for (i, slot) in tmp.iter_mut().enumerate() {
        let d = ((v >> (28 - 4 * i)) & 0xF) as u8;
        *slot = if d < 10 { b'0' + d } else { b'A' - 10 + d };
    }
    say(&tmp);
}

fn eol() {
    say(b"\r\n");
}

fn err_line(what: &[u8]) {
    say(b"[bl] ERR ");
    say(what);
    eol();
}

// --- protocol state (single-task access) ---

struct Proto {
    line: [u8; 96],
    line_len: usize,
    /// Block phase = consuming the raw block stream entered by BEGIN;
    /// otherwise line commands (Text).
    in_block: bool,
    /// The size committed to by BEGIN; governs which block seqs are legal.
    begin_size: u32,
    /// Block accumulator: exactly `remaining` successful blocks are
    /// expected; a NAK'd block is retried in place (remaining does not
    /// advance), and the last successful block returns to Text.
    buf: [u8; BLOCK_WIRE],
    len: usize,
    remaining: u32,
    /// Milliseconds of silence while in the Block phase.
    idle_ms: u32,
}

static mut PROTO: Proto = Proto {
    line: [0; 96],
    line_len: 0,
    in_block: false,
    begin_size: 0,
    buf: [0; BLOCK_WIRE],
    len: 0,
    remaining: 0,
    idle_ms: 0,
};

fn proto() -> &'static mut Proto {
    unsafe { &mut *core::ptr::addr_of_mut!(PROTO) }
}

/// Feed raw CDC bytes into the state machine.
fn proto_feed(data: &[u8]) {
    let p = proto();
    for &byte in data {
        if p.in_block {
            p.idle_ms = 0;
            p.buf[p.len] = byte;
            p.len += 1;
            if p.len == BLOCK_WIRE {
                // Accepted: count the slot down (the last one returns to
                // Text for COMMIT / RESET / INFO). NAK'd: the host
                // retries this same block in place.
                p.len = 0;
                if handle_block(&p.buf, p.begin_size) {
                    p.remaining -= 1;
                    if p.remaining == 0 {
                        p.in_block = false;
                    }
                }
            }
        } else if byte == b'\r' {
            continue;
        } else if byte == b'\n' {
            let len = p.line_len;
            p.line_len = 0;
            dispatch(&p.line[..len]);
        } else if p.line_len >= p.line.len() {
            // Oversized command line: answer loudly, drop it.
            p.line_len = 0;
            err_line(b"line too long");
        } else {
            p.line[p.line_len] = byte;
            p.line_len += 1;
        }
    }
}

/// One idle millisecond: a Block session left idle past
/// [`BLOCK_IDLE_MS`] returns to Text, loudly — a crashed host must not
/// leave the device swallowing the next session's INFO as block data.
fn block_idle_tick() {
    let p = proto();
    if p.in_block {
        p.idle_ms += 1;
        if p.idle_ms > BLOCK_IDLE_MS {
            p.in_block = false;
            err_line(b"block idle -> text (send BEGIN to restart)");
        }
    }
}

/// Split `line` at the first space: (token, rest).
fn split_cmd(line: &[u8]) -> (&[u8], &[u8]) {
    match line.iter().position(|&b| b == b' ') {
        Some(i) => (&line[..i], &line[i + 1..]),
        None => (line, &[]),
    }
}

/// Parse a decimal (`radix` 10) or exactly-8-digit hex (`radix` 16) u32.
fn parse(s: &[u8], radix: u32) -> Option<u32> {
    if s.is_empty() || (radix == 16 && s.len() != 8) {
        return None;
    }
    let mut v: u32 = 0;
    for &c in s {
        let d = (c as char).to_digit(radix)?;
        v = v.checked_mul(radix)?.checked_add(d)?;
    }
    Some(v)
}

fn dispatch(line: &[u8]) {
    if line.is_empty() {
        return;
    }
    let (cmd, rest) = split_cmd(line);
    match cmd {
        b"INFO" => info(),
        b"BEGIN" => match parse(rest, 10) {
            Some(size) => begin(size),
            None => err_line(b"begin wants size"),
        },
        b"COMMIT" => {
            let (size_s, crc_s) = split_cmd(rest);
            match (parse(size_s, 10), parse(crc_s, 16)) {
                (Some(size), Some(crc)) => commit(size, crc),
                _ => err_line(b"commit wants size crc8"),
            }
        }
        b"RESET" => reset_flow(),
        _ => err_line(b"unknown cmd"),
    }
}

fn info() {
    let trailer = meta::read_trailer();
    say(b"[bl] INFO tag=");
    say(TAG);
    say(b" state=");
    say(meta::check().word().as_bytes());
    say(b" size=");
    say_dec(trailer.size);
    say(b" crc=");
    say_hex8(trailer.crc);
    say(b" base=");
    say_hex8(APP_BASE);
    eol();
}

fn begin(size: u32) {
    if size == 0 || size > APP_CAPACITY {
        err_line(b"begin size out of range");
        return;
    }
    let blocks = size.div_ceil(BLOCK_DATA as u32);
    let p = proto();
    p.begin_size = size;
    // Next bytes on the wire are the raw block stream: `blocks` of them,
    // retried in place on NAK, counted down only on ACK.
    p.in_block = true;
    p.len = 0;
    p.remaining = blocks;
    p.idle_ms = 0;
    say(b"[bl] OK begin size=");
    say_dec(size);
    say(b" blocks=");
    say_dec(blocks);
    eol();
}

/// One complete wire block: verify CRC, erase + program the sector with
/// per-word read-back verify, answer ACK or NAK. Returns true only when
/// the block was accepted (the caller counts the slot down on ACK).
fn handle_block(buf: &[u8; BLOCK_WIRE], begin_size: u32) -> bool {
    let seq = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
    let want = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
    let data = &buf[8..];

    let offset = seq.saturating_mul(BLOCK_DATA as u32);
    // seq*2048 must name a byte inside the BEGIN size (the final block
    // may pad past it with 0xFF) and stay inside the app region.
    let result = if begin_size == 0 || offset >= begin_size || offset >= APP_CAPACITY {
        Err("range")
    } else if fnb58_bootloader::crc32::crc32(data) != want {
        Err("crc")
    } else {
        fmc::program_sector(APP_BASE + offset, data).map_err(|e| e.word())
    };
    match result {
        Ok(()) => {
            say(b"[bl] ACK ");
            say_dec(seq);
            eol();
            true
        }
        Err(reason) => {
            say(b"[bl] NAK ");
            say_dec(seq);
            say(b" ");
            say(reason.as_bytes());
            eol();
            false
        }
    }
}

/// COMMIT <size> <crc8hex>: verify the written region matches the host's
/// CRC, and only then write the trailer. A mismatch leaves the trailer
/// untouched — the app stays invalid and update mode stays reachable.
fn commit(size: u32, want: u32) {
    if size == 0 || size > APP_CAPACITY {
        err_line(b"commit size out of range");
        return;
    }
    let got = meta::image_crc(size);
    if got != want {
        say(b"[bl] ERR commit crc got=");
        say_hex8(got);
        say(b" want=");
        say_hex8(want);
        eol();
        return;
    }
    if let Err(e) = write_trailer(size, want) {
        err_line(e.word().as_bytes());
        return;
    }
    // Verify the metadata exactly, then confirm to the host.
    let t = meta::read_trailer();
    if t.magic != meta::MAGIC || t.size != size || t.crc != want || t.crc_inv != !want {
        err_line(b"commit verify");
        return;
    }
    say(b"[bl] OK committed crc=");
    say_hex8(want);
    eol();
}

fn write_trailer(size: u32, crc: u32) -> Result<(), fmc::Error> {
    fmc::erase_sector(meta::META_BASE)?;
    let words = [meta::MAGIC, size, crc, !crc];
    for (i, &word) in words.iter().enumerate() {
        fmc::word_program(meta::META_BASE + (i as u32) * 4, word)?;
    }
    Ok(())
}

fn reset_flow() -> ! {
    say(b"[bl] OK reset\r\n");
    // Bounded drain: a configured host gets the line; an unconfigured
    // one (the ring can never drain) just costs two seconds, then the
    // reset happens either way.
    for _ in 0..2000 {
        tx_ring().flush_step();
        if tx_ring().pending() == 0 {
            break;
        }
        delay_ms(1);
    }
    cortex_m::peripheral::SCB::sys_reset();
}

// --- boot flow ---

/// OK = PB4, to-GND switch with an internal pull-up — sampled exactly
/// like the app samples its boot-mode button (`main.rs` pc_link block).
fn sample_ok() -> bool {
    pins::input_pull_up(pins::B, 4);
    for _ in 0..8 {
        if pins::read(pins::B, 4) {
            return false;
        }
        cortex_m::asm::delay(cyc_per_ms() / 20); // ~50 us pull-up settle
    }
    true
}

// --- battery-domain boot request (the app's `run-bootloader` command) ---

/// The magic in BPR DT2 meaning "enter update mode". The app's console
/// command writes it and soft-resets (firmware/src/console.rs
/// `request_bootloader`); a power cycle loses it, which is the safe
/// failure mode — the device just boots normally.
const BOOT_REQUEST_MAGIC: u16 = 0xB007;

/// Read BPR DT2 and consume the request if present: clearing it here is
/// what keeps a normal reset (or the flasher's RESET command) from
/// looping into update mode forever. Returns (honored, raw) — the raw
/// value lands in the ring, so a cookie the app wrote but this side
/// cannot see is distinguishable from one never written.
///
/// r168/r188 lessons, copied from the app's console.rs: the BPR sits in
/// the battery domain — CRM's APB1 PWC clock AND the BPR's own APB1
/// clock (bit 27) must be ON and PWC.CTRL.BPWEN set before the DT
/// registers respond at all; otherwise every read returns 0 and every
/// write drops. APB writes are POSTED — read the enable registers back
/// before touching BPR.
fn consume_bootloader_request() -> (bool, u16) {
    use embassy_at32::pac::at32f403a::{BPR, CRM, PWC};
    let (crm, pwc, bpr) = unsafe { (CRM::steal(), PWC::steal(), BPR::steal()) };
    crm.apb1en().modify(|_, w| w.pwc().bit(true).bpr().bit(true));
    let _ = crm.apb1en().read();
    pwc.ctrl().modify(|_, w| w.bpwen().set_bit());
    let _ = pwc.ctrl().read();
    let raw = bpr.dt(2).read().dt().bits();
    if raw != BOOT_REQUEST_MAGIC {
        return (false, raw);
    }
    bpr.dt(2).write(|w| unsafe { w.dt().bits(0) });
    (true, raw)
}

/// Disable IRQs, stop the SysTick, clear every NVIC enable/pending bit,
/// then load the app's stack pointer and reset handler and branch. The
/// app sets its own VTOR as its first act (kws-x1 pattern). Callers
/// check [`app_valid`] first, which vets both vectors.
fn jump_to_app() -> ! {
    unsafe {
        cortex_m::interrupt::disable();
        // bl9 never starts the SysTick, but stopping it costs nothing and
        // keeps the app's entry state exact whatever ran before.
        let syst = &*cortex_m::peripheral::SYST::PTR;
        syst.csr.modify(|csr| csr & !0b111);
        // Clear every external IRQ enable and pending bit.
        let nvic = &*cortex_m::peripheral::NVIC::PTR;
        for reg in nvic.icer.iter() {
            reg.write(!0);
        }
        for reg in nvic.icpr.iter() {
            reg.write(!0);
        }
        cortex_m::asm::dsb();
        cortex_m::asm::isb();

        let sp = core::ptr::read_volatile(APP_BASE as *const u32);
        let pc = core::ptr::read_volatile((APP_BASE + 4) as *const u32);
        core::arch::asm!(
            "msr msp, {sp}",
            "bx {pc}",
            sp = in(reg) sp,
            pc = in(reg) pc,
            options(noreturn)
        );
    }
}

/// The image may be jumped to: the trailer agrees with flash AND the
/// vector table belongs to an app linked at [`APP_BASE`]. SP must sit in
/// the 96 KiB SRAM; the reset vector must carry the Thumb bit and point
/// within 4 KiB past APP_BASE (cortex-m-rt places Reset first in .text,
/// right after the vector table). The CRC alone cannot catch an app
/// linked for the 64 KiB layout: it is internally consistent, and its
/// reset vector (0x0801_01xx) even lies inside a ~300 KiB image here —
/// bl9's first bench round jumped into one and hung. A refused image now
/// lands in update mode (no OK-held reset needed) instead of a stall.
fn app_valid() -> bool {
    if !matches!(meta::check(), State::Valid { .. }) {
        return false;
    }
    let sp = unsafe { core::ptr::read_volatile(APP_BASE as *const u32) };
    let pc = unsafe { core::ptr::read_volatile((APP_BASE + 4) as *const u32) };
    const RAM_END: u32 = 0x2000_0000 + 96 * 1024;
    (0x2000_0000..=RAM_END).contains(&sp)
        && pc & 1 == 1
        && (APP_BASE..APP_BASE + 0x1000).contains(&(pc & !1))
}

#[cortex_m_rt::entry]
fn main() -> ! {
    // Crystal clock: 192 MHz PLL, USB /4 — the round-15 recipe. Falls
    // back to HICK48 without a crystal (USB out of spec but alive). No
    // clocks → no USB, no LCD: check the trailer directly (works at the
    // reset 8 MHz HICK) and jump if the image is intact; otherwise this is
    // unrecoverable except by BOOT0 DFU.
    let Ok((clocks, _)) = (unsafe { embassy_at32::clocks::configure_usb(HEXT_HZ) }) else {
        if app_valid() {
            jump_to_app();
        }
        loop {
            cortex_m::asm::nop();
        }
    };
    unsafe { core::ptr::addr_of_mut!(CYC_PER_MS).write(clocks.hclk_hz / 1000) };
    pins::enable_clocks();

    let ok_held = sample_ok();

    // r184: the app can request update mode over its console
    // ('run-bootloader' -> BPR DT2 = 0xB007 -> soft reset). Honor it
    // regardless of the OK button; the cookie is consumed (cleared) here
    // so the flasher's RESET or a normal reboot cannot loop back in.
    // r187: the raw DT2 always lands in the ring — the handshake's
    // failing link names itself.
    let (bl_requested, dt2_raw) = consume_bootloader_request();
    say(b"[bl] dt2=");
    say_hex8(u32::from(dt2_raw));
    say(if bl_requested { b" requested=1\r\n" } else { b" requested=0\r\n" });
    if bl_requested {
        // Queued before USB is up: the ring drains once the host connects.
        say(b"[bl] boot-to-bootloader requested via BPR\r\n");
    }

    if !ok_held && !bl_requested && app_valid() {
        jump_to_app();
    }
    // OK held (explicit update request), the BPR request, or the app is
    // empty/invalid (recovery): update mode either way.
    update_mode()
}

/// LCD banner + beep + CDC + the command loop. Never returns.
fn update_mode() -> ! {
    // LCD first: visible state before anything else can fail.
    blcd::init();
    let l2: &[u8] = if app_valid() { b"UPDATE MODE" } else { b"NO APP - UPDATE" };
    blcd::banner(b"FNB58 BL10", l2, b"CONNECT USB");

    // One distinct beep marks update mode (the app's boot beep is
    // 500 Hz / 30 ms): 1 kHz on PA8, busy-toggled — 160 periods, the
    // exact length bl8's buzz(1000, 80) produced.
    pins::output(pins::A, 8, false);
    let half_period = cyc_per_ms() / 2;
    for _ in 0..160 {
        pins::set(pins::A, 8, true);
        cortex_m::asm::delay(half_period);
        pins::set(pins::A, 8, false);
        cortex_m::asm::delay(half_period);
    }

    // Vendor C CDC (round-15 recipe): init, then unmask the two USB lines
    // — the same order the app's main.rs uses.
    unsafe { usb::init() };
    unsafe {
        cortex_m::peripheral::NVIC::unmask(interrupt::USBFS_L_CAN1_RX0);
        cortex_m::peripheral::NVIC::unmask(interrupt::USBFS_H_CAN1_TX);
        cortex_m::interrupt::enable();
    }
    say(b"[bl] bl10 update mode ready\r\n");

    loop {
        tx_ring().flush_step();
        let mut pkt = [0u8; 64];
        let n = usb::recv(&mut pkt);
        if n > 0 {
            proto_feed(&pkt[..n]);
        } else {
            delay_ms(1);
            block_idle_tick();
        }
    }
}
