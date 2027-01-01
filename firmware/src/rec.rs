//! r239: the offline recorder — calibrated V/I samples into the W25Q128's
//! free area, kws-x1's energy-journal spirit scaled to a long log.
//!
//! The log's place and format are `settings_core::rec_log`'s: since r370
//! (format 3) the meta in sector 50 and the samples in 51..4095, 4 bytes each
//! (u16 mV LE, u16 mA LE - magnitudes, the overview's own display units). r306:
//! mV 0xFFFF + mA 0 marks a GAP (no reading for that slot; see GAP_MV).
//! Capacity 4,045 sectors x 1024 = 4,142,080 samples (~48 days at 1 s).
//!
//! An older log (meta in sector 20) is moved after boot, one sector per
//! main-loop tick ([`move_step`]), and recorded on afterwards.
//!
//! Time axis: sample n was taken n x interval seconds after the log's
//! start (pauses stretch nothing — no samples are written while
//! stopped). The interval is captured at START from the settings row and
//! kept for the whole log; RESUME re-programs the meta with the SAME
//! value, so a log is always single-interval and the exporter reads it
//! from the meta.
//!
//! Interrupted sessions (a VBUS dip kills the meter mid-log) recover:
//! the meta has no FEND, so the next boot auto-resumes at the recovered
//! cursor.
//!
//! Every long flash operation runs from the MAIN task only while
//! `pd_task::BUSY` is false (the r160 draw-starvation rule: a 60-400 ms
//! sector erase must never land inside a PD exchange), and CLEAR is a
//! step function the main loop drives one sector per tick so the UI
//! stays live.

use crate::console::{push_bytes};
use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

use crate::flash::Flash;
pub use settings_core::rec_log::{SAMPLES_PER_SECTOR, sector};
use settings_core::rec_log::{self, CAPACITY, Log, Move, SAMPLES_PER_MARK};

/// The recorder's state (the UI and the console read these).
pub const NO_LOG: u8 = 0;
pub const RUNNING: u8 = 1;
pub const STOPPED: u8 = 2;
pub const CLEARING: u8 = 3;
/// r370: an older log is being moved to the new place.
pub const MOVING: u8 = 4;
/// That failed. The old log is still there; the next boot tries again.
pub const MOVE_FAILED: u8 = 5;

pub static STATE: AtomicU8 = AtomicU8::new(NO_LOG);
/// Samples written so far — the write cursor.
pub static COUNT: AtomicU32 = AtomicU32::new(0);
/// The active log's interval in seconds (the log's own meta value, not
/// the setting — they differ between a resume and a fresh start).
pub static INTERVAL: AtomicU8 = AtomicU8::new(1);
/// COUNT reached a multiple of 128 whose mark is not written yet (and at
/// a sector's end, the next sector is not erased yet).
static UNSAVED: AtomicBool = AtomicBool::new(false);
/// Clear progress (sectors erased / to erase), live while CLEARING.
pub static CLEAR_DONE: AtomicU16 = AtomicU16::new(0);
pub static CLEAR_TOTAL: AtomicU16 = AtomicU16::new(0);
static MOVE: Mutex<CriticalSectionRawMutex, Cell<Option<Move>>> = Mutex::new(Cell::new(None));

pub fn state() -> u8 {
    STATE.load(Ordering::Relaxed)
}
pub fn count() -> u32 {
    COUNT.load(Ordering::Relaxed)
}
pub fn interval() -> u32 {
    u32::from(INTERVAL.load(Ordering::Relaxed))
}
/// Sample sectors touched by the log (>= 1 once anything is stored).
pub fn used_sectors() -> u32 {
    let count = count();
    if count == 0 {
        0
    } else {
        count.div_ceil(SAMPLES_PER_SECTOR)
    }
}
/// Total sample capacity (the UI's FULL check).
pub fn capacity() -> u32 {
    CAPACITY
}
/// The menu the REC screen offers in this state ("CLEARING" has none —
/// the step loop owns the screen until it finishes).
pub fn menu(state: u8) -> &'static [&'static [u8]] {
    match state {
        NO_LOG => &[b"START"],
        RUNNING => &[b"STOP", b"CLEAR"],
        STOPPED => &[b"RESUME", b"CLEAR"],
        MOVE_FAILED => &[b"CLEAR"],
        _ => &[],
    }
}

/// An older log still lies in sectors 20 and up: nothing else may use them.
pub fn old_log() -> bool {
    matches!(state(), MOVING | MOVE_FAILED)
}

/// Save the count at a multiple of 128 (`rec_log::save_count`). Safe to repeat
/// after a failure; until it succeeds no further sample is written.
fn save_count(flash: &mut Flash) -> Result<(), ()> {
    rec_log::save_count(flash, count())?;
    UNSAVED.store(false, Ordering::Relaxed);
    Ok(())
}

/// Boot recovery: read the meta and the count, set the statics. A log
/// without FEND auto-resumes (the offline recorder survives the VBUS dip
/// that killed it); one with FEND stays stopped. Loud either way — the
/// boot ring must show what happened to the log.
pub fn recover(flash: &mut Flash) {
    match rec_log::begin_move(flash) {
        Ok(None) => load(flash),
        Ok(Some(old)) => {
            MOVE.lock(|cell| cell.set(Some(old)));
            INTERVAL.store(old.log.interval, Ordering::Relaxed);
            COUNT.store(old.log.count, Ordering::Relaxed);
            STATE.store(MOVING, Ordering::Relaxed);
            report(b"[rec] old log, moving: int=", &old.log);
            if old.lost != 0 {
                let mut d = [0u8; 56];
                let mut n = push_bytes(&mut d, 0, b"[rec] area is smaller: newest lost n=");
                n = crate::push_dec(&mut d, n, old.lost);
                n = push_bytes(&mut d, n, b"\r\n");
                crate::pd_log(&d[..n]);
            }
            progress(&old);
        }
        Err(()) => {
            STATE.store(MOVE_FAILED, Ordering::Relaxed);
            crate::pd_log(b"[rec] boot read FAIL\r\n");
        }
    }
}

fn progress(old: &Move) {
    let (done, total) = old.progress();
    CLEAR_DONE.store(done as u16, Ordering::Relaxed);
    CLEAR_TOTAL.store(total as u16, Ordering::Relaxed);
}

/// r370: one sector of an older log's move (under [`clear_step`]'s rules).
pub fn move_step(flash: &mut Flash) {
    let Some(mut old) = MOVE.lock(Cell::get) else {
        return;
    };
    match old.step(flash) {
        Ok(false) => {
            progress(&old);
            MOVE.lock(|cell| cell.set(Some(old)));
        }
        Ok(true) => {
            MOVE.lock(|cell| cell.set(None));
            crate::pd_log(b"[rec] moved, log format 3\r\n");
            load(flash);
        }
        Err(()) => {
            MOVE.lock(|cell| cell.set(None));
            STATE.store(MOVE_FAILED, Ordering::Relaxed);
            crate::pd_log(b"[rec] move FAIL, again at the next boot\r\n");
        }
    }
}

fn load(flash: &mut Flash) {
    let log = match rec_log::read(flash) {
        Ok(Some(log)) => log,
        result => {
            STATE.store(NO_LOG, Ordering::Relaxed);
            COUNT.store(0, Ordering::Relaxed);
            if result.is_err() {
                crate::pd_log(b"[rec] boot read FAIL\r\n");
            }
            return;
        }
    };
    INTERVAL.store(log.interval, Ordering::Relaxed);
    COUNT.store(log.count, Ordering::Relaxed);
    // At a multiple of 128 the mark may be missing (a power cut before
    // it), and at a sector's end the next sector may not be erased. The
    // next sample saves the count again; no erase during boot.
    UNSAVED.store(log.count.is_multiple_of(SAMPLES_PER_MARK), Ordering::Relaxed);
    STATE.store(if log.stopped { STOPPED } else { RUNNING }, Ordering::Relaxed);
    report(if log.stopped { b"[rec] boot stop int=" } else { b"[rec] boot run int=" }, &log);
}

fn report(head: &[u8], log: &Log) {
    let mut d = [0u8; 64];
    let mut n = push_bytes(&mut d, 0, head);
    n = crate::push_dec(&mut d, n, u32::from(log.interval));
    n = push_bytes(&mut d, n, b"s n=");
    n = crate::push_dec(&mut d, n, log.count);
    n = push_bytes(&mut d, n, b"\r\n");
    crate::pd_log(&d[..n]);
}

/// Start a FRESH log with the setting's interval (a fresh log discards
/// the old one — the UI only offers START with no log present, CLEAR is
/// the explicit destructive path). The first sample sector is erased
/// before the meta makes the log exist.
pub fn start(flash: &mut Flash, interval: u8) -> Result<(), ()> {
    flash.erase_sector(sector(0))?;
    rec_log::write_meta(flash, &Log { interval, stopped: false, count: 0 })?;
    UNSAVED.store(false, Ordering::Relaxed);
    INTERVAL.store(interval, Ordering::Relaxed);
    COUNT.store(0, Ordering::Relaxed);
    STATE.store(RUNNING, Ordering::Relaxed);
    Ok(())
}

/// Explicit stop: program the FEND marker (the data stays, the boot
/// will not auto-resume). Idempotent by the state check — a second
/// program into the same bytes would corrupt them.
pub fn stop(flash: &mut Flash) -> Result<(), ()> {
    if state() != RUNNING {
        return Ok(());
    }
    rec_log::write_end(flash)?;
    STATE.store(STOPPED, Ordering::Relaxed);
    Ok(())
}

/// Resume a stopped log: erase + re-program the meta WITHOUT the FEND
/// marker, keeping the log's own interval, its samples and its marks. The
/// cursor (COUNT) is already recovered.
pub fn resume(flash: &mut Flash) -> Result<(), ()> {
    if state() != STOPPED {
        return Ok(());
    }
    let interval = INTERVAL.load(Ordering::Relaxed);
    let count = count();
    rec_log::write_meta(flash, &Log { interval, stopped: false, count })?;
    // The last mark of a multiple of 128 is left to the next sample.
    UNSAVED.store(count.is_multiple_of(SAMPLES_PER_MARK), Ordering::Relaxed);
    STATE.store(RUNNING, Ordering::Relaxed);
    Ok(())
}

/// Begin a CLEAR: bound the erases by the scanned cursor and hand the
/// work to [`clear_step`] (one sector per main-loop tick). A count of
/// zero is just the meta sector, done inline. r360: the meta goes FIRST:
/// a power cut mid-clear then leaves no log, instead of the old count
/// over erased samples.
pub fn clear_begin(flash: &mut Flash) {
    let count = count();
    if state() == CLEARING {
        return;
    }
    if count == 0 || state() == MOVE_FAILED {
        let _ = rec_log::forget(flash);
        COUNT.store(0, Ordering::Relaxed);
        STATE.store(NO_LOG, Ordering::Relaxed);
        let mut d = [0u8; 24];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"[rec] clear empty\r\n");
        crate::pd_log(&d[..n]);
        return;
    }
    CLEAR_DONE.store(0, Ordering::Relaxed);
    CLEAR_TOTAL.store((used_sectors() + 1) as u16, Ordering::Relaxed);
    STATE.store(CLEARING, Ordering::Relaxed);
}

/// One CLEAR step: erase the meta or one used sector (call only while CLEARING and
/// only from the main loop with `pd_task::BUSY` false). Returns true
/// when the clear is finished (state back to NO_LOG).
pub fn clear_step(flash: &mut Flash) -> bool {
    if state() != CLEARING {
        return true;
    }
    let done = CLEAR_DONE.load(Ordering::Relaxed);
    if done < CLEAR_TOTAL.load(Ordering::Relaxed) {
        let _ = flash.erase_sector(match done {
            0 => rec_log::META,
            _ => sector(u32::from(done) - 1),
        });
        CLEAR_DONE.store(done + 1, Ordering::Relaxed);
        false
    } else {
        STATE.store(NO_LOG, Ordering::Relaxed);
        COUNT.store(0, Ordering::Relaxed);
        crate::pd_log(b"[rec] clear done\r\n");
        true
    }
}

/// Record one sample (calibrated mV and the mA magnitude, the overview's
/// display units). Saves the count every 128 samples, which also erases the
/// next sector once per 1024; stops loudly when the area is full.
/// Called from the meter block's cadence — never inside a PD exchange.
pub fn sample(flash: &mut Flash, mv: u16, ma: u16) {
    if state() != RUNNING {
        return;
    }
    // A save that failed, or that a power cut prevented: the sector under
    // the cursor may not be erased, so no sample before it succeeds.
    if UNSAVED.load(Ordering::Relaxed) && save_count(flash).is_err() {
        crate::pd_log(b"[rec] save FAIL\r\n");
        return;
    }
    let n = count();
    if n >= CAPACITY {
        let _ = stop(flash);
        crate::pd_log(b"[rec] FLASH FULL - stopped\r\n");
        return;
    }
    let word = (u32::from(ma) << 16) | u32::from(mv);
    if flash
        .page_program(rec_log::addr(n), &word.to_le_bytes())
        .is_err()
    {
        crate::pd_log(b"[rec] write FAIL\r\n");
        return;
    }
    COUNT.store(n + 1, Ordering::Relaxed);
    if (n + 1).is_multiple_of(SAMPLES_PER_MARK) {
        UNSAVED.store(true, Ordering::Relaxed);
        if save_count(flash).is_err() {
            crate::pd_log(b"[rec] save FAIL\r\n");
        }
    }
}

/// r306: the mV value of a GAP record — a slot of the timeline with no
/// reading (the meter failed, or a long PD exchange held the bus past
/// it). The word is mV 0xFFFF, mA 0: no real reading has 65.535 V (the
/// TPA tops out near 41 V), and it is not the blank word, so the boot
/// cursor scan still counts it as written. The exporter leaves the
/// slot's values empty.
pub const GAP_MV: u16 = 0xFFFF;

/// r306: write a GAP record into the next slot (see [`GAP_MV`]).
pub fn sample_gap(flash: &mut Flash) {
    sample(flash, GAP_MV, 0);
}

/// One record's raw word, for the console dump.
pub fn read_word(flash: &mut Flash, n: u32) -> Result<u32, ()> {
    flash.read_u32le(rec_log::addr(n))
}
