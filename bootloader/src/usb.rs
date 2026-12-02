//! Rust glue over the bootloader's C CDC stack (`c/bl_usb.c`): init,
//! configured check, one-packet receive poll, and a small TX ring the
//! main loop drains (the app's `console.rs` `BootLog`/`send_direct`
//! pattern: single-task access, never blocking on a busy endpoint).

// SAFETY contracts on each item: the C functions are the vendor CDC
// stack behind `bl_usb.c`; `init` once at startup before unmasking the
// USB interrupt lines, send/recv/configured from the single main task.
unsafe extern "C" {
    fn bl_usb_init();
    fn bl_usb_recv(buffer: *mut u8) -> u16;
    fn bl_usb_send(data: *const u8, len: u16) -> i32;
    fn bl_usb_configured() -> u32;
}

/// Vendor CDC init + attach. The USB clock (192 MHz PLL / 4) is already
/// programmed by the Rust clock setup, exactly like the app.
///
/// # Safety
///
/// Exclusive-startup contract: call once, then unmask the USB NVIC lines.
pub unsafe fn init() {
    // SAFETY: forwarded from this function's exclusive-startup contract.
    unsafe { bl_usb_init() }
}

/// True once the host has configured the CDC interface.
pub fn configured() -> bool {
    unsafe { bl_usb_configured() != 0 }
}

/// One receive poll: copies at most one 64-byte CDC packet into `buf`
/// (caller supplies ≥64 bytes). Returns the byte count, 0 when nothing
/// is pending.
pub fn recv(buf: &mut [u8]) -> usize {
    debug_assert!(buf.len() >= 64, "CDC packet size");
    let n = unsafe { bl_usb_recv(buf.as_mut_ptr()) } as usize;
    n.min(64)
}

/// TX ring: responses queue here and `flush_step` pushes up to four
/// 64-byte packets per call, stopping early on a busy endpoint (the next
/// loop tick continues). Overflow drops the OLDEST bytes — recent
/// evidence wins, same rule as the app's boot-log ring.
pub struct TxRing {
    buf: [u8; RING],
    head: usize,
    len: usize,
}

/// Ring size (a power of two: indices wrap with a mask).
const RING: usize = 1024;

impl TxRing {
    pub const fn new() -> Self {
        Self {
            buf: [0; RING],
            head: 0,
            len: 0,
        }
    }

    /// Queue bytes for the host; a full ring drops its oldest byte per
    /// new one.
    pub fn push(&mut self, data: &[u8]) {
        for &b in data {
            if self.len == RING {
                self.head = (self.head + 1) % RING;
                self.len -= 1;
            }
            self.buf[(self.head + self.len) % RING] = b;
            self.len += 1;
        }
    }

    /// Bytes still waiting in the ring.
    pub fn pending(&self) -> usize {
        self.len
    }

    /// Drain step: up to four packets, stopping on a busy endpoint.
    pub fn flush_step(&mut self) {
        if !configured() {
            return;
        }
        for _ in 0..4 {
            if self.len == 0 {
                break;
            }
            let n = self.len.min(64);
            let mut chunk = [0u8; 64];
            for (i, item) in chunk.iter_mut().enumerate().take(n) {
                *item = self.buf[(self.head + i) % RING];
            }
            // 0 = accepted, nonzero = endpoint busy (retry next tick).
            if unsafe { bl_usb_send(chunk.as_ptr(), n as u16) } != 0 {
                break;
            }
            self.head = (self.head + n) % RING;
            self.len -= n;
        }
    }
}
