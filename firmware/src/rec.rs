//! r239: the offline recorder — calibrated V/I samples into the W25Q128's
//! free area, kws-x1's energy-journal spirit scaled to a long log.
//!
//! Layout (user directive: the settings area keeps its first 20 sectors;
//! everything here is beyond it):
//!   sector 20           meta (format version 2, r360):
//!                         0..3   magic "FNRL"
//!                         4      version the log was started with
//!                         5      interval seconds
//!                         6..7   0
//!                         8..11  "FEND", programmed ONLY by an explicit
//!                                stop (blank = recording / interrupted)
//!                         12     2 = the marks below are valid; blank in
//!                                a version 1 log
//!                         13..15 blank
//!                         16..   the marks: one bit per 128 samples,
//!                                lowest bit first, cleared once those
//!                                samples are written (no erase needed)
//!   sectors 21..4096    samples, 4 bytes each (u16 mV LE, u16 mA LE —
//!                       magnitudes, the overview's own display units),
//!                       1024 per 4 KiB sector; sample n lives at a fixed
//!                       address, so the write cursor IS the sample count.
//!                       r306: mV 0xFFFF + mA 0 marks a GAP (no reading
//!                       for that slot; see GAP_MV).
//! Capacity 4,075 sectors x 1024 = 4,172,800 samples (~48 days at 1 s).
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
//! cursor. r360: the marks give the count to 128 samples, a scan of the
//! next 128 gives the rest. That scan must never meet old data, so the
//! next sample sector is erased BEFORE the mark that completes a sector
//! (and the first one before a new log's meta). Before r360 the cursor
//! was a binary search over the whole area, which took old data past the
//! log for samples. A version 1 log is migrated at boot, see [`migrate`].
//!
//! Every long flash operation runs from the MAIN task only while
//! `pd_task::BUSY` is false (the r160 draw-starvation rule: a 60-400 ms
//! sector erase must never land inside a PD exchange), and CLEAR is a
//! step function the main loop drives one sector per tick so the UI
//! stays live.

use crate::console::{push_bytes};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

use crate::flash::Flash;

/// The log header's magic ("FNRL", little-endian bytes F N R L).
const META_MAGIC: u32 = 0x4C52_4E46;
/// The explicit-stop marker ("FEND"), programmed at meta+8 only by
/// [`stop`]; its blank state means "recording or interrupted".
const FEND: u32 = 0x444E_4546;
/// The meta sector (inside nothing else's range: the settings store
/// keeps sectors 0..19).
const META_SECTOR: u32 = 20;
/// First sample sector.
pub const REC_FIRST: u32 = 21;
/// Samples per 4 KiB sector (4 bytes each).
pub const SAMPLES_PER_SECTOR: u32 = 1024;
/// The W25Q128's sector count; the sample area ends with the chip.
const SECTOR_COUNT: u32 = 4096;
/// Total sample capacity.
const CAPACITY: u32 = (SECTOR_COUNT - REC_FIRST) * SAMPLES_PER_SECTOR;

/// The log format (see the module head).
const VERSION: u8 = 2;
/// Meta offset of the version byte that makes the marks valid. It lies in
/// an area version 1 left blank, so a migration needs no erase.
const MARKS_VERSION: u32 = 12;
/// Meta offset of the marks.
const MARKS: u32 = 16;
/// Samples per mark.
const SAMPLES_PER_MARK: u32 = 128;
// A full log's marks must fit the meta sector.
const _: () = assert!(
    MARKS + (CAPACITY / SAMPLES_PER_MARK).div_ceil(8) <= crate::flash::SECTOR_SIZE as u32
);

/// The recorder's state (the UI and the console read these).
pub const NO_LOG: u8 = 0;
pub const RUNNING: u8 = 1;
pub const STOPPED: u8 = 2;
pub const CLEARING: u8 = 3;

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
/// Next sector to erase during CLEARING.
static CLEAR_NEXT: AtomicU16 = AtomicU16::new(0);
/// Last used sample sector during CLEARING.
static CLEAR_LAST: AtomicU16 = AtomicU16::new(0);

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
        _ => &[],
    }
}

/// The sample `n`'s byte address.
fn addr(n: u32) -> u32 {
    (REC_FIRST + n / SAMPLES_PER_SECTOR) * crate::flash::SECTOR_SIZE as u32
        + (n % SAMPLES_PER_SECTOR) * 4
}

/// Byte address of `offset` in the meta sector.
fn meta(offset: u32) -> u32 {
    META_SECTOR * crate::flash::SECTOR_SIZE as u32 + offset
}

/// Write a running log's meta sector: erase, program the first `marks`
/// marks and the header. The magic goes last, so a power cut on the way
/// never leaves a log with too few marks.
fn write_meta(flash: &mut Flash, interval: u8, marks: u32) -> Result<(), ()> {
    flash.erase_sector(META_SECTOR)?;
    write_marks(flash, marks)?;
    flash.page_program(meta(4), &[VERSION, interval, 0, 0])?;
    flash.page_program(meta(0), &META_MAGIC.to_le_bytes())
}

/// Program the first `marks` marks, then the version byte that makes
/// them valid.
fn write_marks(flash: &mut Flash, marks: u32) -> Result<(), ()> {
    const PAGE: u32 = crate::flash::PAGE_SIZE as u32;
    let mut done = 0;
    while done < marks {
        let offset = MARKS + done / 8;
        let room = (PAGE - offset % PAGE) * 8;
        let now = room.min(marks - done);
        let mut bytes = [0u8; crate::flash::PAGE_SIZE];
        let len = now.div_ceil(8) as usize;
        if !now.is_multiple_of(8) {
            bytes[len - 1] = 0xFF << (now % 8);
        }
        flash.page_program(meta(offset), &bytes[..len])?;
        done += now;
    }
    flash.page_program(meta(MARKS_VERSION), &[VERSION])
}

/// Count the marks: the cleared bits up to the first blank one.
fn read_marks(flash: &mut Flash) -> Result<u32, ()> {
    let total = CAPACITY / SAMPLES_PER_MARK;
    let mut marks = 0;
    while marks < total {
        let word = flash.read_u32le(meta(MARKS + marks / 8))?;
        marks += word.trailing_zeros();
        if word != 0 {
            break;
        }
    }
    Ok(marks.min(total))
}

/// The marks COUNT stands for, without the one still [`UNSAVED`].
fn saved_marks() -> u32 {
    let marks = count() / SAMPLES_PER_MARK;
    if UNSAVED.load(Ordering::Relaxed) {
        marks.saturating_sub(1)
    } else {
        marks
    }
}

/// Save the count at a multiple of 128: at a sector's end erase the next
/// sector first, then clear the mark's bit. Safe to repeat after a
/// failure; until it succeeds no further sample is written.
fn save_count(flash: &mut Flash) -> Result<(), ()> {
    let count = count();
    if count.is_multiple_of(SAMPLES_PER_SECTOR) && count < CAPACITY {
        flash.erase_sector(REC_FIRST + count / SAMPLES_PER_SECTOR)?;
    }
    if let Some(mark) = (count / SAMPLES_PER_MARK).checked_sub(1) {
        flash.page_program(meta(MARKS + mark / 8), &[!(1 << (mark % 8))])?;
    }
    UNSAVED.store(false, Ordering::Relaxed);
    Ok(())
}

/// Written samples from `first` on, up to `limit` (one sector at most).
fn scan(flash: &mut Flash, first: u32, limit: u32) -> Result<u32, ()> {
    let mut n = 0;
    while n < limit && flash.read_u32le(addr(first + n))? != 0xFFFF_FFFF {
        n += 1;
    }
    Ok(n)
}

/// Bring a version 1 log (no saved count) to version 2 and return its
/// count: walk the sectors from the first one to the first that is not
/// full (its last word is blank), then scan that one. Unlike the old
/// binary search this never looks past the log's end.
///
/// Nothing is erased, so a power cut here cannot lose the log: the marks
/// go into bytes version 1 left blank, and their version byte is last; a
/// cut before it just repeats the migration at the next boot. The header
/// keeps its version 1 byte until RESUME rewrites the meta.
fn migrate(flash: &mut Flash) -> Result<u32, ()> {
    let mut full = 0;
    while full < CAPACITY && scan(flash, full + SAMPLES_PER_SECTOR - 1, 1)? == 1 {
        full += SAMPLES_PER_SECTOR;
    }
    let count = if full < CAPACITY {
        full + scan(flash, full, SAMPLES_PER_SECTOR)?
    } else {
        full
    };
    // Version 1 erased a sector only on entering it. With the log ending
    // exactly at a sector's end, leave the last mark to the next sample's
    // save_count, which erases the next sector first.
    let mut marks = count / SAMPLES_PER_MARK;
    if count.is_multiple_of(SAMPLES_PER_SECTOR) {
        marks = marks.saturating_sub(1);
    }
    write_marks(flash, marks)?;
    crate::pd_log(b"[rec] log format 1 -> 2\r\n");
    Ok(count)
}

/// Read the log's meta and count: `Some((interval, stopped, count))`, or
/// None without a log.
fn read_log(flash: &mut Flash) -> Result<Option<(u8, bool, u32)>, ()> {
    if flash.read_u32le(meta(0))? != META_MAGIC {
        return Ok(None);
    }
    let interval = (flash.read_u32le(meta(4))? >> 8) as u8;
    let fend = flash.read_u32le(meta(8))? == FEND;
    let count = if flash.read_u32le(meta(MARKS_VERSION))? as u8 == VERSION {
        let saved = read_marks(flash)? * SAMPLES_PER_MARK;
        saved + scan(flash, saved, SAMPLES_PER_MARK.min(CAPACITY - saved))?
    } else {
        migrate(flash)?
    };
    Ok(Some((interval, fend, count)))
}

/// Boot recovery: read the meta and the count, set the statics. A log
/// without FEND auto-resumes (the offline recorder survives the VBUS dip
/// that killed it); one with FEND stays stopped. Loud either way — the
/// boot ring must show what happened to the log.
pub fn recover(flash: &mut Flash) {
    let (interval, fend, count) = match read_log(flash) {
        Ok(Some(log)) => log,
        Ok(None) => {
            STATE.store(NO_LOG, Ordering::Relaxed);
            return;
        }
        Err(()) => {
            STATE.store(NO_LOG, Ordering::Relaxed);
            crate::pd_log(b"[rec] boot read FAIL\r\n");
            return;
        }
    };
    INTERVAL.store(interval, Ordering::Relaxed);
    COUNT.store(count, Ordering::Relaxed);
    // At a multiple of 128 the mark may be missing (a power cut before
    // it), and at a sector's end the next sector may not be erased. The
    // next sample saves the count again; no erase during boot.
    UNSAVED.store(count.is_multiple_of(SAMPLES_PER_MARK), Ordering::Relaxed);
    let (state, label): (u8, &[u8]) = if fend {
        (STOPPED, b"stop")
    } else {
        (RUNNING, b"run")
    };
    STATE.store(state, Ordering::Relaxed);
    let mut d = [0u8; 56];
    let mut n = 0;
    n = push_bytes(&mut d, n, b"[rec] boot ");
    n = push_bytes(&mut d, n, label);
    n = push_bytes(&mut d, n, b" int=");
    n = crate::push_dec(&mut d, n, u32::from(interval));
    n = push_bytes(&mut d, n, b"s n=");
    n = crate::push_dec(&mut d, n, count);
    n = push_bytes(&mut d, n, b"\r\n");
    crate::pd_log(&d[..n]);
}

/// Start a FRESH log with the setting's interval (a fresh log discards
/// the old one — the UI only offers START with no log present, CLEAR is
/// the explicit destructive path). The first sample sector is erased
/// before the meta makes the log exist.
pub fn start(flash: &mut Flash, interval: u8) -> Result<(), ()> {
    flash.erase_sector(REC_FIRST)?;
    write_meta(flash, interval, 0)?;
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
    flash.page_program(
        meta(8),
        &FEND.to_le_bytes(),
    )?;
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
    write_meta(flash, interval, saved_marks())?;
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
    if count == 0 {
        let _ = flash.erase_sector(META_SECTOR);
        STATE.store(NO_LOG, Ordering::Relaxed);
        let mut d = [0u8; 24];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"[rec] clear empty\r\n");
        crate::pd_log(&d[..n]);
        return;
    }
    let last = REC_FIRST + (count - 1) / SAMPLES_PER_SECTOR;
    CLEAR_NEXT.store(META_SECTOR as u16, Ordering::Relaxed);
    CLEAR_LAST.store(last as u16, Ordering::Relaxed);
    CLEAR_DONE.store(0, Ordering::Relaxed);
    CLEAR_TOTAL.store((last - REC_FIRST + 1 + 1) as u16, Ordering::Relaxed);
    STATE.store(CLEARING, Ordering::Relaxed);
}

/// One CLEAR step: erase the meta or one used sector (call only while CLEARING and
/// only from the main loop with `pd_task::BUSY` false). Returns true
/// when the clear is finished (state back to NO_LOG).
pub fn clear_step(flash: &mut Flash) -> bool {
    if state() != CLEARING {
        return true;
    }
    let next = CLEAR_NEXT.load(Ordering::Relaxed);
    let last = CLEAR_LAST.load(Ordering::Relaxed);
    if next <= last {
        let _ = flash.erase_sector(u32::from(next));
        CLEAR_NEXT.store(next + 1, Ordering::Relaxed);
        CLEAR_DONE.store(CLEAR_DONE.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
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
        .page_program(addr(n), &word.to_le_bytes())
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
    flash.read_u32le(addr(n))
}
