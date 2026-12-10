//! AFC physical layer: the single-wire-protocols `Transport` trait over
//! the traced data-line front end (r198).
//!
//! D− (PA4 = DAC1_OUT via 100 Ω, PA2 = ADC3_IN2 via 1 kΩ) carries the
//! single-wire data; D+ (PA5/PA3 pair) is held at 0.6 V by the task during
//! an exchange. The wire layer's timing guards demand: samples ≤ 8 µs
//! (one raw ADC conversion, no VREFINT pass), drives well inside the
//! ¼-UI hold budget (cached DAC codes — no VDDA read per drive), and a
//! real µs clock (the DWT cycle counter at the 192 MHz SCLK).
//!
//! r210: `now_us` is RELATIVE to the exchange start, exactly like
//! kws-x1's Phy (single_wire_drive.rs `Phy::new` captures `start`) —
//! dividing the raw cycle counter by 192 restarted the µs timeline at
//! every 22.36 s counter wrap, and any deadline arithmetic straddling it
//! would corrupt an in-flight exchange. The wire layer also records the
//! raw-count envelope of every exchange (min/max/count, r210) so a
//! failed detection names whether the charger's D− ever moved at all.

use core::sync::atomic::{AtomicU16, AtomicU32, Ordering};
use cortex_m::peripheral::{DWT, Peripherals};
use single_wire_protocols::Transport;

use crate::dac::{self, Line};

/// The only failure this PHY can report: a line-tap conversion timed out
/// (never observed — the bound is generous).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Tap,
}

/// Cycles per microsecond at the 192 MHz SCLK (clocks::configure_usb).
const CYCLES_PER_US: u32 = 192;

/// r257: the D- receive threshold in raw counts, about 0.75 V at VDDA
/// 3.3 V (was 1750, about 1.41 V). On the bench the EP-TA200's slave ping
/// lifts the tap to about 1.8 V (raw about 2245) and the idle line sits
/// near 0 (noise up to raw about 200), so both thresholds would decode it;
/// the lower one keeps margin for an adapter whose high follows a 1.8 V
/// phone GPIO more loosely.
pub const RX_THRESHOLD_RAW: u16 = 930;

/// r210: the exchange's raw-count envelope — sample count, minimum and
/// maximum raw counts seen on the D− tap. Read (and reset) by the task
/// right after a detection exchange: `hi` never lifting above the
/// threshold means the charger never drove D− (a silent or unreachable
/// adapter); `hi` well above it with a failure means framing/timing.
static SAMPLES: AtomicU32 = AtomicU32::new(0);
static RAW_MIN: AtomicU16 = AtomicU16::new(u16::MAX);
static RAW_MAX: AtomicU16 = AtomicU16::new(0);
/// r213: the ping-time sample (our own drive) recorded SEPARATELY from
/// the receive-window envelope — merging them hid whether the adapter's
/// response ever crossed the threshold (its high may sit near 1.2-1.4 V
/// if it is 1.8 V-logic, like the reference phone's GPIO).
static PING_RAW: AtomicU16 = AtomicU16::new(0);

/// Take the recorded envelope (r210/r213), resetting it for the next
/// exchange: `(receive_samples, receive_min, receive_max, ping_raw)`.
pub fn take_envelope() -> (u32, u16, u16, u16) {
    let samples = SAMPLES.swap(0, Ordering::Relaxed);
    let min = RAW_MIN.swap(u16::MAX, Ordering::Relaxed);
    let max = RAW_MAX.swap(0, Ordering::Relaxed);
    let ping = PING_RAW.swap(0, Ordering::Relaxed);
    (samples, min, max, ping)
}

/// Enable the DWT cycle counter (once, at task start).
pub fn init() {
    // SAFETY: exclusive-startup contract — the AFC paths are the only
    // cycle-counter users; stealing the core peripherals does not touch
    // any peripheral state.
    let mut periph = unsafe { Peripherals::steal() };
    periph.DCB.enable_trace();
    periph.DWT.enable_cycle_counter();
}

/// r214: a raw ping-sweep probe, independent of the crate — does ANY
/// master-ping width wake this adapter? For each width: drive D− at the
/// AFC level for `width_ms`, release, then watch the tap for 20 ms
/// recording the peak. Called from the qc task (console 'ap') AFTER a
/// DCP entry (D+ already at 0.6 V, D− free). The adapter answering some
/// width shows a peak far above the ~200-count noise; flat peaks at
/// every width mean this adapter does not speak the D− single-wire AFC
/// we know.
pub fn ping_sweep(log_line: &mut dyn FnMut(&[u8])) {
    // r257: an edge timeline instead of one peak per width. Each round:
    // 20 ms released, a ping of `width_us` (rounds 2 and 3 at the rail
    // level, the rest at the 1.8 V AFC level), release, then 25 ms of
    // ~10 us samples; logs the level mid-ping, the first raw samples and
    // the level changes (threshold RX_THRESHOLD_RAW) as `+t`/`-t` us
    // after the release. Before r257 every width here was ~0 (spin_us's
    // doc), so the r215 'verdict' from this sweep was void.
    const WIDTHS_US: [u32; 6] = [2_560, 2_560, 2_560, 2_560, 1_000, 5_000];
    for (round, &width_us) in WIDTHS_US.iter().enumerate() {
        dac::release(Line::Dm);
        spin_us(20_000);
        ping_and_watch(width_us, round == 1 || round == 2, log_line);
    }
}

fn ping_and_watch(width_us: u32, rail: bool, log_line: &mut dyn FnMut(&[u8])) {
    const EDGES: usize = 48;
    {
        if rail {
            dac::drive_fast(Line::Dm, true);
        } else {
            dac::drive_afc(Line::Dm, true);
        }
        spin_us(width_us / 2);
        let mid = crate::adc::read_tap_raw(2).unwrap_or(0);
        spin_us(width_us / 2);
        dac::drive_afc(Line::Dm, false);
        dac::release(Line::Dm);
        let start = cycles();
        let mut raws = [0u16; 24];
        let mut nr = 0;
        let mut peak: u16 = 0;
        let mut high = false;
        let mut edges = [0u32; EDGES];
        let mut levels = [false; EDGES];
        let mut ne = 0;
        loop {
            let t = cycles().wrapping_sub(start) / CYCLES_PER_US;
            if t >= 25_000 {
                break;
            }
            if let Some(raw) = crate::adc::read_tap_raw(2) {
                if nr < raws.len() {
                    raws[nr] = raw;
                    nr += 1;
                }
                peak = peak.max(raw);
                let h = raw > RX_THRESHOLD_RAW;
                if h != high {
                    high = h;
                    if ne < EDGES {
                        edges[ne] = t;
                        levels[ne] = h;
                        ne += 1;
                    }
                }
            }
            spin_us(8);
        }
        let mut d = [0u8; 512];
        let mut n = 0;
        let put = |d: &mut [u8; 512], n: &mut usize, s: &[u8]| {
            d[*n..*n + s.len()].copy_from_slice(s);
            *n += s.len();
        };
        put(&mut d, &mut n, b"[afc] ping w=");
        n = crate::push_dec(&mut d, n, width_us);
        put(&mut d, &mut n, b"us hi=");
        n = crate::push_dec(&mut d, n, u32::from(peak));
        put(&mut d, &mut n, b" mid=");
        n = crate::push_dec(&mut d, n, u32::from(mid));
        put(&mut d, &mut n, b" raw:");
        for &r in raws[..nr].iter() {
            put(&mut d, &mut n, b" ");
            n = crate::push_dec(&mut d, n, u32::from(r));
        }
        put(&mut d, &mut n, b" edges:");
        for i in 0..ne {
            put(&mut d, &mut n, if levels[i] { b" +" } else { b" -" });
            n = crate::push_dec(&mut d, n, edges[i]);
        }
        put(&mut d, &mut n, b"\r\n");
        log_line(&d[..n]);
    }
}

/// Busy-wait `us` microseconds on the DWT cycle counter.
///
/// r257 ROOT CAUSE of the AFC FAIL SILENT: since r198 this (and
/// `DmWire::delay_us`) looped `while cycles - target < 2^31`, i.e. while
/// the counter was already PAST the target. Entered before the target,
/// the difference wraps to a huge value and the loop exited at once, so
/// every wait returned immediately: the crate's 2.56 ms master ping and
/// every data bit lasted a few µs (its `hold` guard only catches
/// overruns, never a short hold), and the probes' widths and gaps were
/// zero too. The adapter never saw a ping. Elapsed-count form now.
fn spin_us(us: u32) {
    let start = cycles();
    let span = us * CYCLES_PER_US;
    while cycles().wrapping_sub(start) < span {
        cortex_m::asm::nop();
    }
}

/// r306: run `f` with interrupts masked, then hand the SysTick time
/// driver the ticks the mask swallowed. The driver counts SysTick
/// exceptions (one tick each); a 10-70 ms masked FCP/SCP transaction
/// pends only ONE, so embassy time fell behind by the rest and every
/// timer, the energy integration and SW_MAX_GAP ran slow. The SysTick
/// wraps inside the window are counted from its phase at entry (CVR)
/// and the DWT cycles spent (both on the 192 MHz core clock); the one
/// left pending fires on unmask as usual. Needs [`init`] (the DWT).
pub fn masked<R>(f: impl FnOnce() -> R) -> R {
    use cortex_m::peripheral::SYST;
    let (r, wraps) = cortex_m::interrupt::free(|_| {
        let period = SYST::get_reload() + 1;
        let phase = period - 1 - SYST::get_current(); // cycles since the last wrap
        let start = cycles();
        let r = f();
        let spent = cycles().wrapping_sub(start);
        (r, (phase + spent) / period)
    });
    for _ in 1..wraps {
        embassy_at32::time_driver::systick_tick();
    }
    r
}

/// The raw DWT cycle count (r290 probe settle).
pub fn now_cycles() -> u32 {
    cycles()
}

fn cycles() -> u32 {
    DWT::get_cycle_count()
}

/// The D− single-wire PHY. One exchange per instance: `new()` captures
/// the DWT start so `now_us` runs relative to it (kws-x1's Phy shape).
/// The FIRST high drive of the exchange samples the line once (r211) —
/// the master ping is 2.56 ms long, so one ≈3 µs conversion cannot hurt
/// its hold budget, and the envelope then PROVES whether our DAC drive
/// lifts D− against the charger's hold-low (contention would leave the
/// raw count near 0 while we drive).
pub struct DmWire {
    start: u32,
    ping_sampled: bool,
}

impl DmWire {
    pub fn new() -> Self {
        Self {
            start: cycles(),
            ping_sampled: false,
        }
    }

    fn record(&mut self, raw: u16) {
        SAMPLES.fetch_add(1, Ordering::Relaxed);
        RAW_MIN.fetch_min(raw, Ordering::Relaxed);
        RAW_MAX.fetch_max(raw, Ordering::Relaxed);
    }
}

impl Transport for DmWire {
    type Error = Error;

    fn drive(&mut self, high: Option<bool>) -> Result<(), Error> {
        match high {
            Some(true) => {
                // r214: the 1.8 V level, not the rail — the reference
                // phone's GPIO drives AFC data at 1.8 V.
                dac::drive_afc(Line::Dm, true);
                if !self.ping_sampled {
                    self.ping_sampled = true;
                    if let Some(raw) = crate::adc::read_tap_raw(2) {
                        PING_RAW.store(raw, Ordering::Relaxed);
                    }
                }
            }
            Some(false) => {
                dac::drive_afc(Line::Dm, false);
            }
            None => {
                dac::release(Line::Dm);
            }
        }
        Ok(())
    }

    fn sample(&mut self) -> Result<bool, Error> {
        // One raw conversion of CH2 (PA2 = D−) on ADC3, compared against
        // RX_THRESHOLD_RAW. The raw value feeds the exchange envelope
        // (r210).
        match crate::adc::read_tap_raw(2) {
            Some(raw) => {
                self.record(raw);
                Ok(raw > RX_THRESHOLD_RAW)
            }
            None => Err(Error::Tap),
        }
    }

    fn now_us(&self) -> u32 {
        // Relative to this exchange's start (r210): deadline arithmetic
        // survives the 22.36 s cycle-counter wrap that dividing the raw
        // count could not.
        cycles().wrapping_sub(self.start) / CYCLES_PER_US
    }

    fn delay_us(&mut self, us: u32) {
        // r257: the shared elapsed-count wait (spin_us's doc — the old
        // inverted comparison returned at once).
        spin_us(us);
    }
}
