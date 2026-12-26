//! AT32F403A ADCs, split by role (r201, user-directed):
//! - **ADC1**: internal temperature sensor (CH16) + VREFINT (CH17) +
//!   the ripple scope's DMA bursts on PA6/CH6 (ripple.rs). One-shot
//!   reads here are fail-fast while a ripple burst owns the converter
//!   (the BURST flag below).
//! - **ADC3**: the D+/D− line taps (PA3 = ADC123_IN3, PA2 =
//!   ADC123_IN2 — the datasheet names all three ADCs on those pins).
//!   ADC2 is unusable for either role: it has NO DMA request line (RM
//!   Table 9-5: 0x02 is reserved) and ADC3 cannot see IN6/PA6, so the
//!   ripple bursts stay on ADC1 while the timing-critical QC/AFC tap
//!   reads get a converter of their own — no ADC_LOCK contention with
//!   the 2 s temperature read or the bursts.
//!
//! Artery's `internal_temperature_sensor` example on PAC registers
//! (the embassy HAL has no ADC yet): software-triggered one-shot
//! ordinary conversions, 239.5-cycle sample time, calibration at init.
//! Formula from the example: T = (1.28 V - V_sense) / (-0.00426) + 25,
//! except V_sense is scaled by the measured VDDA (1.2 V internal
//! reference) instead of the example's fixed 3.3 V.

use embassy_at32::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;

/// ADC clock: PCLK2 96 MHz / 8 = 12 MHz (the vendor example runs the
/// same ADC at 30 MHz, so this is comfortably in range). CRM_ADC_DIV_8
/// = 0b011 split across cfg.adcdiv1_0 (bits 14:15) and cfg.adcdiv2
/// (bit 28).
const ADCDIV_LOW: u8 = 0b11;
const ADCDIV_HIGH: bool = false;

/// Wait bound for one 12-bit conversion at 12 MHz (~21 us) and for the
/// calibration steps: generous, they take far less.
const WAIT_BOUND: u32 = 2_000_000;

/// r189: ADC1 is shared — the main loop's temperature read and the QC
/// task's line taps would race on the sequence/trigger registers. One
/// conversion per critical-section lock (~40 us, far under the >1 ms
/// IRQ-mask window that loses SysTick ticks).
static ADC_LOCK: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());

/// r200: while a ripple DMA burst owns ADC1 (repeat mode + OCDMAEN, up
/// to ~4 ms), one-shot readers must NOT reprogram the sequence/trigger
/// registers mid-burst. Fail-fast flag instead of a long-held lock: the
/// readers are passive (they keep their previous value for one tick),
/// and on this single-core cooperative executor a synchronous
/// check-then-convert cannot interleave with the equally synchronous
/// burst claim (no ADC use from ISRs), so no tighter race exists.
static BURST: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Claim ADC1 for a ripple DMA burst (ripple.rs). Returns false if a
/// burst already runs (one task bursts; the guard is for form).
pub fn burst_begin() -> bool {
    ADC_LOCK.lock(|_| {
        if BURST.load(core::sync::atomic::Ordering::Relaxed) {
            return false;
        }
        BURST.store(true, core::sync::atomic::Ordering::Relaxed);
        true
    })
}

/// Release ADC1 after a burst (always paired with [`burst_begin`], even
/// on failure).
pub fn burst_end() {
    ADC_LOCK.lock(|_| BURST.store(false, core::sync::atomic::Ordering::Relaxed));
}

/// Enable and calibrate ADC1 with CH16/CH17 ready. Call once at boot,
/// before either USB mode's loop runs.
pub fn init() {
    let crm = unsafe { pac::at32f403a::CRM::steal() };
    let adc = unsafe { pac::at32f403a::ADC1::steal() };

    // Peripheral clock + divider, then the vendor adc_reset pulse.
    crm.apb2en().modify(|_, w| w.adc1().set_bit());
    crm.cfg().modify(|_, w| unsafe {
        w.adcdiv1_0().bits(ADCDIV_LOW);
        w.adcdiv2().bit(ADCDIV_HIGH);
        w
    });
    crm.apb2rst().modify(|_, w| w.adc1().set_bit());
    crm.apb2rst().modify(|_, w| w.adc1().clear_bit());

    // Base config: no sequence mode, no repeat, right-aligned data,
    // internal temperature sensor + VINTRV enabled, software trigger
    // for the ordinary group.
    adc.ctrl1().modify(|_, w| w.sqen().clear_bit());
    adc.ctrl2().modify(|_, w| {
        w.rpen().disable();
        w.dtalign().right();
        w.itsrven().set_bit();
        unsafe { w.octesel_l().bits(0b111) }; // ADC12_ORDINARY_TRIG_SOFTWARE
        w.octesel_h().clear_bit();
        w.octen().set_bit();
        w.adcen().enable()
    });

    // r189: CH16/CH17 keep the long window (sensor needs it). r198: the
    // CH2/CH3 data-line taps drop to a 13.5-cycle window — the
    // single-wire (AFC) wire layer's sample guard is 8 µs, and one
    // conversion at 13.5+12.5 = 26 cycles @ 12 MHz is ≈ 2.2 µs; the 1 kΩ
    // tap source is stiff enough for the short window (the QC 4-sample
    // mean tolerates the small noise cost).
    adc.spt1().modify(|_, w| unsafe {
        w.cspt16().bits(0b111);
        w.cspt17().bits(0b111)
    });
    adc.spt2().modify(|_, w| unsafe {
        w.cspt2().bits(0b010);
        w.cspt3().bits(0b010)
    });
    // Ordinary sequence length 1; the channel is written per read.
    adc.osq1().modify(|_, w| unsafe { w.oclen().bits(0) });

    // r200: CTRL2.OCDMAEN (bit 8 — the PAC lacks this field; layout per
    // the vendor header's ctrl2_bit struct), a DMA request per ordinary
    // conversion for the ripple bursts. Left permanently enabled: with
    // no channel armed the request is simply ignored, so the one-shot
    // reads are unaffected.
    adc.ctrl2().modify(|r, w| unsafe { w.bits(r.bits() | (1 << 8)) });

    // Calibration (vendor example: init -> wait, start -> wait).
    adc.ctrl2().modify(|_, w| w.adcalinit().init());
    for _ in 0..WAIT_BOUND {
        if adc.ctrl2().read().adcalinit().is_completed() {
            break;
        }
    }
    adc.ctrl2().modify(|_, w| w.adcal().calibrate());
    for _ in 0..WAIT_BOUND {
        if adc.ctrl2().read().adcal().is_completed() {
            break;
        }
    }

    // r201: ADC3 owns the data-line taps (see the module doc).
    init_adc3();
}

/// r201: bring up ADC3 for the D+/D− taps — the same one-shot
/// software-trigger pattern as ADC1, on its own register set. No lock:
/// only the QC task's single context reads taps (qc_task and its
/// afc_phy sampler) — in both USB modes since r295; the PC-link stream
/// takes the QC task's published DP_MV/DM_MV instead of reading ADC3 —
/// and ADC1's bursts cannot reach these registers.
/// PA2/PA3 also move to true analog mode here (they sampled fine as
/// floating digital inputs, but analog mode removes the Schmitt
/// trigger's loading).
fn init_adc3() {
    use embassy_at32::gpio::{AnalogPin, Port};
    let crm = unsafe { pac::at32f403a::CRM::steal() };
    let adc = unsafe { pac::at32f403a::ADC3::steal() };

    // SAFETY: exclusive-startup contract — adc::init runs once at boot,
    // before any task; the pin claims are leaked like every other claim.
    unsafe {
        crm.apb2en().modify(|_, w| w.adc3().set_bit());
        crm.apb2rst().modify(|_, w| w.adc3().set_bit());
        crm.apb2rst().modify(|_, w| w.adc3().clear_bit());

        core::mem::forget(AnalogPin::new(Port::A, 2).ok());
        core::mem::forget(AnalogPin::new(Port::A, 3).ok());

        adc.ctrl1().modify(|_, w| w.sqen().clear_bit());
        adc.ctrl2().modify(|_, w| {
            w.rpen().disable();
            w.dtalign().right();
            w.octesel_l().bits(0b111); // ADC12_ORDINARY_TRIG_SOFTWARE
            w.octesel_h().clear_bit();
            w.octen().set_bit();
            w.adcen().enable()
        });
        // The taps keep r198's fast 13.5-cycle window (2.2 us/conversion
        // — the single-wire sampler's budget).
        adc.spt2().modify(|_, w| {
            w.cspt2().bits(0b010);
            w.cspt3().bits(0b010)
        });
        adc.osq1().modify(|_, w| w.oclen().bits(0));

        adc.ctrl2().modify(|_, w| w.adcalinit().init());
        for _ in 0..WAIT_BOUND {
            if adc.ctrl2().read().adcalinit().is_completed() {
                break;
            }
        }
        adc.ctrl2().modify(|_, w| w.adcal().calibrate());
        for _ in 0..WAIT_BOUND {
            if adc.ctrl2().read().adcal().is_completed() {
                break;
            }
        }
    }
}

/// One software-triggered conversion of `ch` (2 = D−, 3 = D+) on ADC3.
fn adc3_raw_once(ch: u8) -> Option<u16> {
    let adc = unsafe { pac::at32f403a::ADC3::steal() };
    adc.osq3().modify(|_, w| unsafe { w.osn1().bits(ch) });
    adc.sts().write(|w| w.occe().bit(true));
    adc.ctrl2().modify(|_, w| w.ocswtrg().triggered());
    for _ in 0..WAIT_BOUND {
        if adc.sts().read().occe().bit() {
            return Some(adc.odt().read().odt().bits());
        }
    }
    None
}

/// One software-triggered conversion of `ch` (0..=17), under the ADC
/// lock. Returns None on the (never-seen) EOC timeout, or while a
/// ripple burst owns ADC1 (r200 — callers keep their previous value;
/// the AFC wire sampler's None becomes a retried Error::Timing).
fn read_raw(ch: u8) -> Option<u16> {
    if BURST.load(core::sync::atomic::Ordering::Relaxed) {
        return None;
    }
    ADC_LOCK.lock(|_| raw_once(ch))
}

fn raw_once(ch: u8) -> Option<u16> {
    let adc = unsafe { pac::at32f403a::ADC1::steal() };
    adc.osq3().modify(|_, w| unsafe { w.osn1().bits(ch) });
    adc.sts().write(|w| w.occe().bit(true)); // write-1-to-clear
    adc.ctrl2().modify(|_, w| w.ocswtrg().triggered());
    for _ in 0..WAIT_BOUND {
        if adc.sts().read().occe().bit() {
            return Some(adc.odt().read().odt().bits());
        }
    }
    None
}

/// Measured VDDA in mV from the 1.2 V internal reference — the DAC code
/// math and the line-tap mV both scale against this. None on timeout.
/// The last good vref count is cached (r201) so the ADC3 tap reads can
/// scale during a ripple burst, when this ADC1 read is fail-fast; VDDA
/// drifts far slower than the cache refreshes (temp read every 2 s,
/// ripple's vref every 100 ms).
static VREF_CACHE: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);

pub fn vdda_mv() -> Option<u32> {
    let vref = u32::from(read_raw(17)?);
    if vref == 0 {
        return None;
    }
    VREF_CACHE.store(vref as u16, core::sync::atomic::Ordering::Relaxed);
    Some(1200 * 4095 / vref)
}

/// [`vdda_mv`] with the cached fallback for burst windows (r201).
fn vdda_mv_cached() -> Option<u32> {
    if let Some(vdda) = vdda_mv() {
        return Some(vdda);
    }
    let cached = u32::from(VREF_CACHE.load(core::sync::atomic::Ordering::Relaxed));
    (cached > 0).then(|| 1200 * 4095 / cached)
}

/// r204: one diagnostic conversion of `ch` (0..=7, the PA0..PA7 block)
/// with a FORCED 239.5-cycle sample window — the per-channel windows
/// default to the fast end and a high-impedance node (the PA6
/// diode/100k front end) cannot charge the S/H cap in 1.5 cycles. The
/// channel's configured window is saved and restored. For the console
/// 'a' pin scan; read-only, fails fast under a ripple burst.
pub fn probe_raw(ch: u8) -> Option<u16> {
    if ch > 9 {
        return None;
    }
    let adc = unsafe { pac::at32f403a::ADC1::steal() };
    ADC_LOCK.lock(|_| {
        if BURST.load(core::sync::atomic::Ordering::Relaxed) {
            return None;
        }
        let saved = adc.spt2().read().bits();
        adc.spt2().modify(|_, w| unsafe {
            match ch {
                0 => w.cspt0().bits(0b111),
                1 => w.cspt1().bits(0b111),
                2 => w.cspt2().bits(0b111),
                3 => w.cspt3().bits(0b111),
                4 => w.cspt4().bits(0b111),
                5 => w.cspt5().bits(0b111),
                6 => w.cspt6().bits(0b111),
                _ => w.cspt7().bits(0b111),
            };
            w
        });
        let result = raw_once(ch);
        adc.spt2().write(|w| unsafe { w.bits(saved) });
        result
    })
}

/// r199: one raw VREFINT (CH17) conversion — the ripple task reads it
/// as the ratiometric reference before each PA6 burst (the kws-x1
/// borrow idea, same converter). None on timeout.
pub fn read_vref_raw() -> Option<u16> {
    read_raw(17)
}

/// One external line conversion in mV (PA2 = ADC3_IN2 = D−, PA3 =
/// ADC3_IN3 = D+), 4-sample mean on ADC3, VDDA-ratiometric — the kws-x1
/// LineAdc pattern. None on timeout (caller keeps the previous value).
/// r201: on ADC3, so a ripple burst can no longer stall the tap reads.
pub fn read_line_mv(ch: u8) -> Option<u16> {
    let vdda = vdda_mv_cached()?;
    let mut sum: u32 = 0;
    for _ in 0..4 {
        sum += u32::from(adc3_raw_once(ch)?);
    }
    Some((sum * vdda / 4095 / 4) as u16)
}

/// r198: one raw tap conversion (counts, ≈2.2 µs) for the single-wire
/// sampler — no VREFINT pass, no averaging. The caller thresholds the
/// counts directly (the wire levels are 0 and ~VDDA, far from mid).
/// r201: ADC3 — no ADC1 lock, no ripple-burst interaction; the r198
/// ADC_LOCK-collision risk with the temp read is gone entirely.
pub fn read_tap_raw(ch: u8) -> Option<u16> {
    adc3_raw_once(ch)
}

/// Internal die temperature in tenths of a degree C, measured against
/// the 1.2 V internal reference so USB-supply drift does not skew it.
/// None = conversion timed out (caller keeps the previous value).
pub fn read_temp_deci() -> Option<i32> {
    // r309: ONE VREFINT conversion (r136 read it twice and threw the
    // first away). Not needed for settling: the sensor/VINTRV stay
    // enabled from init, CH16/CH17 sample for the longest window
    // (239.5 cycles), and vdda_mv() has always used a single read.
    let vref_raw = u32::from(read_raw(17)?);
    let temp_raw = u32::from(read_raw(16)?);
    if vref_raw == 0 {
        return None;
    }
    // VDDA from the 1.2 V reference, then the sensor voltage in uV.
    // u64 for the product: raw*vdda*1000 reaches ~5.2e9 and WRAPS u32
    // (release builds wrap silently) - the r136 "0.0 C" was exactly
    // that overflow computing -221 C, clamped back to 0.
    let vdda_mv = 1200 * 4095 / vref_raw;
    let vsense_uv = u64::from(temp_raw) * u64::from(vdda_mv) * 1000 / 4095;
    // T = (Vs - 1.28 V) / 4.26 mV/K + 25 C, in millidegrees first
    // (the raw span would brush i32::MAX).
    let t_milli: i64 = (vsense_uv as i64 - 1_280_000) * 1000 / 4260 + 25_000;
    Some((t_milli / 100) as i32)
}

/// r343: the mean of eight readings, for the screen: one count is about
/// 0.2 C, so single readings jitter. About 0.4 ms. None = a read failed.
pub fn read_temp_deci_mean() -> Option<i32> {
    let mut sum = 0;
    for _ in 0..8 {
        sum += read_temp_deci()?;
    }
    Some(sum / 8)
}
