//! r314: the UFCS physical layer - the handshake pins and USART2 on the
//! data-line taps.
//!
//! Hardware (Hardware.md): D- is driven by DAC1 (PA4) through 100 R and
//! tapped by PA2 through 1 k; D+ by DAC2 (PA5) through 100 R, tapped by
//! PA3 through 1 k. USART2's default pins are exactly the taps: TX = PA2
//! (-> D-, the sink's UFCS transmit line) and RX = PA3 (<- D+, the
//! source's transmit line), as on the open-k2 tester (same MCU, same map).
//!
//! - Handshake: D- is driven 0 V / 3.3 V by DAC1 (cached codes, register
//!   writes only); D+ is read by single raw ADC3 conversions on the PA3
//!   tap (~2.2 us each) against a 1.2 V threshold (sink VIL max 0.54 V,
//!   VIH min 2.31 V).
//! - UART: both DAC channels powered down (high impedance, r194), PA2 as
//!   USART2_TX alternate push-pull, PA3 as a floating input (USART2_RX).
//!   Through the 1 k tap the TX high still meets the source's D- VIH
//!   (1.40 V min): at the spec's 500 uA worst-case input current the drop
//!   is 0.5 V (3.3 -> 2.8 V), and a low stays under its 0.99 V VIL max
//!   (0.5 V). The ADC3 reader (the QC task's 20 Hz D+/D- readings) is
//!   paused while the UART owns the pins: [`claimed`] gates it, and
//!   [`release`] puts the pins back to analog for it.
//! - Receive: the RDBF interrupt fills a 256-byte ring the task drains
//!   (115200 baud is a byte every 87 us; the task polls every ~1 ms).

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};
use cortex_m::peripheral::{DWT, NVIC};
use embassy_at32::pac;
use embassy_at32::pac::at32f403a::interrupt;
use qc_protocol::qc2::Level;
use trigger_core::ufcs::HsPins;

use crate::dac::{self, Line};

/// APB1 clock (USART2's), stored by main from the clock setup.
pub static PCLK1_HZ: AtomicU32 = AtomicU32::new(96_000_000);

/// Cycles per microsecond at the 192 MHz SCLK (afc_phy's clock).
const CYCLES_PER_US: u32 = 192;

/// D+ high threshold for the handshake in raw ADC counts (~1.2 V at a
/// 3.3 V VDDA).
pub const DP_HIGH_RAW: u16 = 1_490;

// USART STS / CTRL1 bits (RM: USART chapter; the STM32F1 layout).
const STS_NERR: u32 = 1 << 2;
const STS_FERR: u32 = 1 << 1;
const STS_ROERR: u32 = 1 << 3;
const STS_RDBF: u32 = 1 << 5;
const STS_TDC: u32 = 1 << 6;
const STS_TDBE: u32 = 1 << 7;
const CTRL1_REN: u32 = 1 << 2;
const CTRL1_TEN: u32 = 1 << 3;
const CTRL1_RDBFIEN: u32 = 1 << 5;
const CTRL1_UEN: u32 = 1 << 13;

const RING: usize = 256;
static RX: [AtomicU8; RING] = [const { AtomicU8::new(0) }; RING];
/// Written by the interrupt only.
static HEAD: AtomicU16 = AtomicU16::new(0);
/// Written by the task only.
static TAIL: AtomicU16 = AtomicU16::new(0);
/// Receive errors (framing, noise, overrun) and ring overflows since the
/// claim.
pub static RX_ERRORS: AtomicU32 = AtomicU32::new(0);
pub static RX_OVERFLOWS: AtomicU32 = AtomicU32::new(0);
static CLAIMED: AtomicBool = AtomicBool::new(false);

/// The UART owns PA2/PA3 (the ADC3 tap reader must stay off them).
pub fn claimed() -> bool {
    CLAIMED.load(Ordering::Relaxed)
}

fn cycles() -> u32 {
    DWT::cycle_count()
}

/// Spin `us` microseconds on the cycle counter.
pub fn spin_us(us: u32) {
    let start = cycles();
    while cycles().wrapping_sub(start) / CYCLES_PER_US < us {}
}

/// Both lines to 0 V: the handshake's 50 ms low.
pub fn lines_low() {
    dac::drive(Line::Dp, Some(Level::Low));
    dac::drive(Line::Dm, Some(Level::Low));
}

/// The handshake's pins: DAC1 on D-, the ADC3 tap on D+ (D+ released).
pub struct HsLines {
    start: u32,
}

impl HsLines {
    /// Release D+ (D- stays where it is) and start the clock.
    pub fn new() -> Self {
        dac::release(Line::Dp);
        Self { start: cycles() }
    }
}

impl HsPins for HsLines {
    fn drive_dm(&mut self, high: bool) {
        dac::drive_fast(Line::Dm, high);
    }
    fn release_dm(&mut self) {
        dac::release(Line::Dm);
    }
    fn dp_high(&mut self) -> bool {
        crate::adc::read_tap_raw(3).is_some_and(|raw| raw > DP_HIGH_RAW)
    }
    fn now_us(&mut self) -> u32 {
        // Relative to the attempt's start (the raw counter / 192 would jump
        // at its 22 s wrap).
        cycles().wrapping_sub(self.start) / CYCLES_PER_US
    }
}

fn divisor(baud: u32) -> u32 {
    let pclk = PCLK1_HZ.load(Ordering::Relaxed);
    (pclk + baud / 2) / baud.max(1)
}

/// Hand PA2/PA3 to USART2 at `baud` (8N1): DACs off, USART up with its
/// receive interrupt, then the pins (TX idles high, so D- goes high as the
/// UART phase starts - the UART idle level).
pub fn claim(baud: u32) {
    dac::release(Line::Dm);
    dac::release(Line::Dp);
    let crm = unsafe { pac::at32f403a::CRM::steal() };
    crm.apb1en().modify(|_, w| w.usart2().set_bit());
    crm.apb2en().modify(|_, w| w.gpioa().set_bit());
    let u = unsafe { pac::at32f403a::USART2::steal() };
    // SAFETY: whole-register writes of documented bit patterns; this
    // module alone touches USART2.
    unsafe {
        u.ctrl1().write(|w| w.bits(0));
        u.ctrl2().write(|w| w.bits(0));
        u.ctrl3().write(|w| w.bits(0));
        u.baudr().write(|w| w.bits(divisor(baud) as u16));
    }
    let _ = u.sts().read().bits();
    let _ = u.dt().read().bits();
    HEAD.store(0, Ordering::Relaxed);
    TAIL.store(0, Ordering::Relaxed);
    RX_ERRORS.store(0, Ordering::Relaxed);
    RX_OVERFLOWS.store(0, Ordering::Relaxed);
    unsafe {
        u.ctrl1()
            .write(|w| w.bits(CTRL1_UEN | CTRL1_TEN | CTRL1_REN | CTRL1_RDBFIEN));
    }
    // PA2: MODE 11 (50 MHz) CNF 10 (alternate push-pull) = 0xB; PA3: MODE
    // 00 CNF 01 (floating input) = 0x4.
    let gpioa = unsafe { pac::at32f403a::GPIOA::steal() };
    gpioa
        .cfglr()
        .modify(|r, w| unsafe { w.bits((r.bits() & !(0xFF << 8)) | (0xB << 8) | (0x4 << 12)) });
    CLAIMED.store(true, Ordering::Relaxed);
    // SAFETY: the handler below only touches USART2 and the ring.
    unsafe { NVIC::unmask(interrupt::USART2) };
}

/// Change the bit rate (between packets).
pub fn set_baud(baud: u32) {
    let u = unsafe { pac::at32f403a::USART2::steal() };
    unsafe { u.baudr().write(|w| w.bits(divisor(baud) as u16)) };
}

/// Give PA2/PA3 back: USART off, pins analog (the ADC3 taps), lines free.
pub fn release() {
    NVIC::mask(interrupt::USART2);
    let u = unsafe { pac::at32f403a::USART2::steal() };
    unsafe { u.ctrl1().write(|w| w.bits(0)) };
    let gpioa = unsafe { pac::at32f403a::GPIOA::steal() };
    gpioa
        .cfglr()
        .modify(|r, w| unsafe { w.bits(r.bits() & !(0xFF << 8)) });
    CLAIMED.store(false, Ordering::Relaxed);
}

/// Send `bytes` (blocking, ~87 us a byte at 115200). False when the
/// transmitter stalled (2 ms a byte).
pub fn write(bytes: &[u8]) -> bool {
    let u = unsafe { pac::at32f403a::USART2::steal() };
    let wait = |mask: u32| {
        let start = cycles();
        while u.sts().read().bits() & mask == 0 {
            if cycles().wrapping_sub(start) / CYCLES_PER_US > 2_000 {
                return false;
            }
        }
        true
    };
    for &b in bytes {
        if !wait(STS_TDBE) {
            return false;
        }
        unsafe { u.dt().write(|w| w.bits(u16::from(b))) };
    }
    wait(STS_TDC)
}

/// Take the received bytes (up to `out.len()`).
pub fn read(out: &mut [u8]) -> usize {
    let head = HEAD.load(Ordering::Acquire);
    let mut tail = TAIL.load(Ordering::Relaxed);
    let mut n = 0;
    while tail != head && n < out.len() {
        out[n] = RX[usize::from(tail)].load(Ordering::Relaxed);
        tail = (tail + 1) % RING as u16;
        n += 1;
    }
    TAIL.store(tail, Ordering::Release);
    n
}

#[cortex_m_rt::interrupt]
fn USART2() {
    let u = unsafe { pac::at32f403a::USART2::steal() };
    loop {
        let sts = u.sts().read().bits();
        if sts & (STS_RDBF | STS_ROERR | STS_FERR | STS_NERR) == 0 {
            break;
        }
        // Reading STS then DT clears RDBF and the error flags.
        let byte = u.dt().read().bits() as u8;
        if sts & (STS_ROERR | STS_FERR | STS_NERR) != 0 {
            RX_ERRORS.fetch_add(1, Ordering::Relaxed);
        }
        if sts & STS_RDBF != 0 {
            let head = HEAD.load(Ordering::Relaxed);
            let next = (head + 1) % RING as u16;
            if next == TAIL.load(Ordering::Acquire) {
                RX_OVERFLOWS.fetch_add(1, Ordering::Relaxed);
            } else {
                RX[usize::from(head)].store(byte, Ordering::Relaxed);
                HEAD.store(next, Ordering::Release);
            }
        }
    }
}
