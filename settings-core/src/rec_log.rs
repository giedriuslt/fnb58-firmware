//! The offline recorder's log in flash: where it lies, how its length is found
//! at boot, and (r370) its move from the old place to the new one.
//!
//! | Format | meta | samples |
//! |---|---|---|
//! | 1, 2 (up to r369) | sector 20 | sectors 21..4095 in order |
//! | 3 (r370) | sector 50 | sectors 51..4095, starting at [`TURN`] |
//!
//! Meta sector:
//!   0..3   magic "FNRL", written last
//!   4      the version the log was started with
//!   5      interval, seconds
//!   6..7   0
//!   8..11  "FEND" after an explicit stop, else blank
//!   12     the version again once the marks are valid (blank in format 1)
//!   13     format 2: not blank = the first sectors are copied (see [`Move`])
//!   14..15 blank
//!   16..   the marks: one bit per 128 samples, lowest bit first, cleared
//!          once those samples are written
//!
//! Sample n lives at a fixed address, so the count is the write cursor. At boot
//! the marks give it to 128 samples and a scan of the next 128 the rest. That
//! scan must never meet old data: the next sample sector is erased before the
//! mark that completes a sector.

use crate::nor::{Nor, PAGE, SECTOR, word};

const MAGIC: u32 = 0x4C52_4E46;
pub const FEND: u32 = 0x444E_4546;
/// Samples per sector (4 bytes each) and per mark.
pub const SAMPLES_PER_SECTOR: u32 = 1024;
pub const SAMPLES_PER_MARK: u32 = 128;
const MARKS_VERSION: u32 = 12;
const COPIED: u32 = 13;
const MARKS: u32 = 16;
/// The chip's sectors; the sample area ends with it.
const CHIP: u32 = 4096;

/// Sectors the log's start moved up by.
pub const MOVED: u32 = 30;
const OLD_META: u32 = 20;
const OLD_FIRST: u32 = OLD_META + 1;
const OLD_SECTORS: u32 = CHIP - OLD_FIRST;
/// The version whose marks an old log must have before it is moved.
const OLD_VERSION: u8 = 2;

pub const META: u32 = OLD_META + MOVED;
const FIRST: u32 = META + 1;
pub const SECTORS: u32 = CHIP - FIRST;
pub const VERSION: u8 = 3;
/// Where the samples start in their area. It is a ring, turned so that an old
/// log's sectors from the 31st on are where they were: only the first
/// [`MOVED`] are copied, to the chip's end.
const TURN: u32 = SECTORS - MOVED;
pub const CAPACITY: u32 = SECTORS * SAMPLES_PER_SECTOR;
// A full old log's marks fit, one bit per 128 samples.
const _: () = assert!(MARKS + OLD_SECTORS <= SECTOR);

/// The flash sector of the log's sector `i`.
pub fn sector(i: u32) -> u32 {
    FIRST + (i + TURN) % SECTORS
}

fn old_sector(i: u32) -> u32 {
    OLD_FIRST + i
}

fn at(sector: u32, n: u32) -> u32 {
    sector * SECTOR + n % SAMPLES_PER_SECTOR * 4
}

/// Sample `n`'s address.
pub fn addr(n: u32) -> u32 {
    at(sector(n / SAMPLES_PER_SECTOR), n)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Log {
    pub interval: u8,
    pub stopped: bool,
    pub count: u32,
}

fn byte(flash: &mut impl Nor, addr: u32) -> Result<u8, ()> {
    let mut b = [0];
    flash.read(addr, &mut b)?;
    Ok(b[0])
}

/// Written samples from `first` on, up to `limit`.
fn scan(
    flash: &mut impl Nor,
    place: impl Fn(u32) -> u32,
    first: u32,
    limit: u32,
) -> Result<u32, ()> {
    let mut n = 0;
    while n < limit {
        let i = first + n;
        if word(flash, at(place(i / SAMPLES_PER_SECTOR), i))? == u32::MAX {
            break;
        }
        n += 1;
    }
    Ok(n)
}

/// The count from `meta`'s marks and the samples after them.
fn count(
    flash: &mut impl Nor,
    meta: u32,
    place: impl Fn(u32) -> u32,
    sectors: u32,
) -> Result<u32, ()> {
    let capacity = sectors * SAMPLES_PER_SECTOR;
    let total = capacity / SAMPLES_PER_MARK;
    let mut marks = 0;
    while marks < total {
        let w = word(flash, meta * SECTOR + MARKS + marks / 8)?;
        marks += w.trailing_zeros();
        if w != 0 {
            break;
        }
    }
    let saved = marks.min(total) * SAMPLES_PER_MARK;
    Ok(saved + scan(flash, place, saved, SAMPLES_PER_MARK.min(capacity - saved))?)
}

fn header(flash: &mut impl Nor, meta: u32) -> Result<(u8, bool), ()> {
    let interval = byte(flash, meta * SECTOR + 5)?;
    Ok((interval, word(flash, meta * SECTOR + 8)? == FEND))
}

/// The log at its new place.
pub fn read(flash: &mut impl Nor) -> Result<Option<Log>, ()> {
    if !present(flash)? {
        return Ok(None);
    }
    let (interval, stopped) = header(flash, META)?;
    Ok(Some(Log { interval, stopped, count: count(flash, META, sector, SECTORS)? }))
}

fn present(flash: &mut impl Nor) -> Result<bool, ()> {
    Ok(word(flash, META * SECTOR)? == MAGIC
        && byte(flash, META * SECTOR + 4)? == VERSION
        && byte(flash, META * SECTOR + MARKS_VERSION)? == VERSION)
}

/// The marks for a log of `count`. At a multiple of 128 the last one is left to
/// the next [`save_count`]: at a sector's end that erases the next sector first.
pub fn marks(count: u32) -> u32 {
    count.saturating_sub(1) / SAMPLES_PER_MARK
}

/// Program the first `marks` marks, then the version that makes them valid.
fn write_marks(flash: &mut impl Nor, meta: u32, marks: u32, version: u8) -> Result<(), ()> {
    let base = meta * SECTOR;
    let mut done = 0;
    while done < marks {
        let offset = MARKS + done / 8;
        let room = (PAGE as u32 - offset % PAGE as u32) * 8;
        let now = room.min(marks - done);
        let mut bytes = [0u8; PAGE];
        let len = now.div_ceil(8) as usize;
        if !now.is_multiple_of(8) {
            bytes[len - 1] = 0xFF << (now % 8);
        }
        flash.program(base + offset, &bytes[..len])?;
        done += now;
    }
    flash.program(base + MARKS_VERSION, &[version])
}

/// Write the log's meta sector. The magic goes last, so a power cut on the way
/// never leaves a log with too few marks.
pub fn write_meta(flash: &mut impl Nor, log: &Log) -> Result<(), ()> {
    flash.erase(META)?;
    write_marks(flash, META, marks(log.count), VERSION)?;
    flash.program(META * SECTOR + 4, &[VERSION, log.interval, 0, 0])?;
    if log.stopped {
        write_end(flash)?;
    }
    flash.program(META * SECTOR, &MAGIC.to_le_bytes())
}

/// The explicit stop's mark.
pub fn write_end(flash: &mut impl Nor) -> Result<(), ()> {
    flash.program(META * SECTOR + 8, &FEND.to_le_bytes())
}

/// Save the count at a multiple of 128: at a sector's end erase the next sector
/// first, then clear the mark's bit. Safe to repeat after a failure.
pub fn save_count(flash: &mut impl Nor, count: u32) -> Result<(), ()> {
    if count.is_multiple_of(SAMPLES_PER_SECTOR) && count < CAPACITY {
        flash.erase(sector(count / SAMPLES_PER_SECTOR))?;
    }
    if let Some(mark) = (count / SAMPLES_PER_MARK).checked_sub(1) {
        flash.program(META * SECTOR + MARKS + mark / 8, &[!(1 << (mark % 8))])?;
    }
    Ok(())
}

/// Bring a format 1 log to format 2 where it is: count its sectors from the
/// first to the first that is not full, and write the marks into bytes format 1
/// left blank. Nothing is erased, and a power cut repeats it.
fn add_marks(flash: &mut impl Nor) -> Result<(), ()> {
    let mut full = 0;
    while full < OLD_SECTORS
        && scan(flash, old_sector, (full + 1) * SAMPLES_PER_SECTOR - 1, 1)? == 1
    {
        full += 1;
    }
    let mut count = full * SAMPLES_PER_SECTOR;
    if full < OLD_SECTORS {
        count += scan(flash, old_sector, count, SAMPLES_PER_SECTOR)?;
    }
    write_marks(flash, OLD_META, marks(count), OLD_VERSION)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// Copy this sector of the log.
    Copy(u32),
    Meta,
    Retire,
}

/// The move of a log of format 1 or 2, one sector per step. The old log stays
/// as it is until its first sectors are copied and read back; byte 13 of its
/// meta says so, since the new meta sector then overwrites one of them. The
/// old meta goes last. A power cut at any point is made good at the next boot.
#[derive(Clone, Copy, Debug)]
pub struct Move {
    stage: Stage,
    copies: u32,
    pub log: Log,
    /// Samples past the new capacity, which are given up.
    pub lost: u32,
}

/// An old log that is still to be moved. After a downgrade both may be there:
/// the old format's log is the newer one and replaces the other.
pub fn begin_move(flash: &mut impl Nor) -> Result<Option<Move>, ()> {
    let base = OLD_META * SECTOR;
    if word(flash, base)? != MAGIC {
        return Ok(None);
    }
    let copied = byte(flash, base + COPIED)? != 0xFF;
    if copied && let Some(log) = read(flash)? {
        return Ok(Some(Move { stage: Stage::Retire, copies: 0, log, lost: 0 }));
    }
    if byte(flash, base + MARKS_VERSION)? != OLD_VERSION {
        add_marks(flash)?;
    }
    let (interval, mut stopped) = header(flash, OLD_META)?;
    let old = if copied {
        // The first sectors are read from their copies. The last ones of a log
        // over the new capacity are gone, with their marks still there.
        count(flash, OLD_META, |i| if i < SECTORS { sector(i) } else { old_sector(i) }, OLD_SECTORS)?
    } else {
        count(flash, OLD_META, old_sector, OLD_SECTORS)?
    };
    let count = old.min(CAPACITY);
    stopped |= old > CAPACITY;
    Ok(Some(Move {
        stage: if copied { Stage::Meta } else { Stage::Copy(0) },
        // With the sector under the cursor: at a sector's end that is the next,
        // erased one, where a repeated move looks for more samples.
        copies: (count / SAMPLES_PER_SECTOR + 1).min(MOVED),
        log: Log { interval, stopped, count },
        lost: old - count,
    }))
}

impl Move {
    /// Sectors done and to do, for the screen.
    pub fn progress(&self) -> (u32, u32) {
        let done = match self.stage {
            Stage::Copy(i) => i,
            Stage::Meta => self.copies,
            Stage::Retire => self.copies + 1,
        };
        (done, self.copies + 2)
    }

    /// Do one sector; true when the move is finished. After an error the old
    /// log is still there: try again at the next boot.
    pub fn step(&mut self, flash: &mut impl Nor) -> Result<bool, ()> {
        match self.stage {
            Stage::Copy(i) => {
                if i == 0 && present(flash)? {
                    // Another log's, and no sample sector of this one.
                    flash.program(META * SECTOR, &[0; 4])?;
                }
                copy(flash, old_sector(i), sector(i))?;
                self.stage = Stage::Copy(i + 1);
                if i + 1 == self.copies {
                    flash.program(OLD_META * SECTOR + COPIED, &[0])?;
                    self.stage = Stage::Meta;
                }
            }
            Stage::Meta => {
                write_meta(flash, &self.log)?;
                if read(flash)? != Some(self.log) {
                    return Err(());
                }
                self.stage = Stage::Retire;
            }
            Stage::Retire => {
                // Not by the erase alone: cut short, that could leave the magic
                // and take byte 13.
                flash.program(OLD_META * SECTOR, &[0; 4])?;
                flash.erase(OLD_META)?;
                return Ok(true);
            }
        }
        Ok(false)
    }
}

fn copy(flash: &mut impl Nor, from: u32, to: u32) -> Result<(), ()> {
    flash.erase(to)?;
    for offset in (0..SECTOR).step_by(PAGE) {
        let (mut page, mut back) = ([0; PAGE], [0; PAGE]);
        flash.read(from * SECTOR + offset, &mut page)?;
        if page != [0xFF; PAGE] {
            flash.program(to * SECTOR + offset, &page)?;
        }
        flash.read(to * SECTOR + offset, &mut back)?;
        if back != page {
            return Err(());
        }
    }
    Ok(())
}

/// Erase both metas: no log at all.
pub fn forget(flash: &mut impl Nor) -> Result<(), ()> {
    if word(flash, OLD_META * SECTOR)? == MAGIC {
        flash.erase(OLD_META)?;
    }
    flash.erase(META)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nor::sim::Sim;
    use std::vec::Vec;

    fn sample(n: u32) -> u32 {
        // Never blank.
        n.wrapping_mul(0x9E37_79B1) & 0x7FFF_FFFF
    }

    /// A log as r369 (format 2) or a build before r360 (format 1) left it, with
    /// old data past its end.
    fn old_log(version: u8, count: u32, stopped: bool) -> Sim {
        let mut f = Sim::default();
        let used = count.div_ceil(1024).max(1);
        for i in 0..used {
            let mut s = [0xFF; 4096];
            for k in 0..1024 {
                let n = i * 1024 + k;
                if n < count {
                    s[k as usize * 4..][..4].copy_from_slice(&sample(n).to_le_bytes());
                }
            }
            f.set(old_sector(i), s);
        }
        // Format 2 erases the next sector at a sector's end.
        let mut stale = used;
        if version == 2 && count > 0 && count.is_multiple_of(1024) {
            stale += 1;
        }
        if version == 1 {
            // Its walk takes a full sector for its own.
            stale = used + 1;
        }
        for i in stale..(stale + 3).min(OLD_SECTORS) {
            f.set(old_sector(i), [0x55; 4096]);
        }
        let mut m = [0xFF; 4096];
        m[..4].copy_from_slice(&MAGIC.to_le_bytes());
        m[4..8].copy_from_slice(&[version, 5, 0, 0]);
        if stopped {
            m[8..12].copy_from_slice(&FEND.to_le_bytes());
        }
        if version == 2 {
            m[12] = 2;
            for mark in 0..count / 128 {
                m[16 + mark as usize / 8] &= !(1 << (mark % 8));
            }
        }
        f.set(OLD_META, m);
        f
    }

    /// The log is at its new place, every sector as it was in `old`.
    fn check(f: &mut Sim, old: &Sim, count: u32, stopped: bool) {
        let kept = count.min(CAPACITY);
        let log = Log { interval: 5, stopped: stopped || count > CAPACITY, count: kept };
        assert_eq!(read(f), Ok(Some(log)));
        for i in 0..kept.div_ceil(1024) {
            assert!(f.same(sector(i), old, old_sector(i)), "sector {i} of {count}");
        }
        assert!(begin_move(f).unwrap().is_none());
    }

    /// One boot: true once the log is at its new place.
    fn boot(f: &mut Sim) -> Result<bool, ()> {
        let Some(mut m) = begin_move(f)? else { return Ok(true) };
        while !m.step(f)? {}
        Ok(true)
    }

    fn counts() -> Vec<u32> {
        let s = 1024;
        std::vec![
            0, 1, 127, 128, 129, 1023, s, s + 1, 1476, 2 * s, 28 * s + 5, 29 * s - 1, 29 * s,
            29 * s + 1, 29 * s + 700, 30 * s - 1, 30 * s, 30 * s + 1, 31 * s, 31 * s + 130,
            SECTORS * s - 1, SECTORS * s, SECTORS * s + 1, OLD_SECTORS * s - 1, OLD_SECTORS * s,
        ]
    }

    #[test]
    fn places() {
        assert_eq!((META, SECTORS, CAPACITY), (50, 4045, 4_142_080));
        assert_eq!((sector(0), sector(29), sector(30), sector(4044)), (4066, 4095, 51, 4065));
        let mut all: Vec<u32> = (0..SECTORS).map(sector).collect();
        all.sort_unstable();
        assert!(all.iter().copied().eq(51..4096));
        assert!((30..SECTORS).all(|i| sector(i) == old_sector(i)));
    }

    /// The power goes at every program and erase, in the middle of it.
    #[test]
    fn a_power_cut_anywhere_loses_no_sample() {
        for version in [1, 2] {
            for count in counts() {
                let stopped = count % 2 == 0;
                let start = old_log(version, count, stopped);
                let mut f = start.clone();
                boot(&mut f).unwrap();
                check(&mut f, &start, count, stopped);
                let ops = f.ops;
                // The largest logs: every 7th place.
                let every = if count > 40 * 1024 { 7 } else { 1 };
                for left in (1..=ops).step_by(every) {
                    let mut f = start.clone();
                    (f.left, f.rng) = (left, left * 7919 + count + 1);
                    assert!(boot(&mut f).is_err());
                    f.left = u32::MAX;
                    boot(&mut f).unwrap();
                    check(&mut f, &start, count, stopped);
                }
            }
        }
    }

    /// And again at the next boots, until one gets through.
    #[test]
    fn many_power_cuts_in_a_row() {
        for seed in 1..400u32 {
            let counts = counts();
            let count = counts[seed as usize % (counts.len() - 5)];
            let version = 1 + (seed / 3 % 2) as u8;
            let mut f = old_log(version, count, seed % 2 == 0);
            let start = f.clone();
            f.rng = seed * 104_729;
            let mut boots = 0;
            loop {
                // Longer and longer, so that one gets through.
                f.left = 1 + f.random() % (20 + boots * 4);
                if boot(&mut f).is_ok() {
                    break;
                }
                boots += 1;
            }
            f.left = u32::MAX;
            boot(&mut f).unwrap();
            check(&mut f, &start, count, seed % 2 == 0);
        }
    }

    /// Back on r369 a new log was made; the next update takes that one.
    #[test]
    fn a_log_made_after_a_downgrade_wins() {
        for count in [3, 1024, 29 * 1024, 35 * 1024 + 9] {
            let mut f = old_log(2, 2_000, true);
            boot(&mut f).unwrap();
            let newer = old_log(2, count, false);
            for s in OLD_META..OLD_META + 40 {
                // At a sector's end the next one is erased already.
                if OLD_FIRST + count / 1024 >= s {
                    f.set(s, newer.sector(s));
                }
            }
            let start = f.clone();
            for left in [u32::MAX, 1, 2, 3, 20, 40] {
                let mut f = start.clone();
                f.left = left;
                let _ = boot(&mut f);
                f.left = u32::MAX;
                boot(&mut f).unwrap();
                check(&mut f, &newer, count, false);
            }
        }
    }

    /// The recorder's own steps, as firmware/src/rec.rs makes them: a log goes
    /// on over old data, with the power going anywhere.
    #[test]
    fn recording_goes_on_after_a_power_cut() {
        for from in [0, 1_000, 1_024, 30 * 1024 - 40] {
            for left in 1..400 {
                let mut f = Sim::default();
                for i in 0..40 {
                    f.set(sector(i), [0x33; 4096]);
                }
                // As it was written: each sector erased first.
                for i in 0..=from / 1024 {
                    let mut s = [0xFF; 4096];
                    for k in 0..1024.min(from - i * 1024) {
                        s[k as usize * 4..][..4]
                            .copy_from_slice(&sample(i * 1024 + k).to_le_bytes());
                    }
                    f.set(sector(i), s);
                }
                write_meta(&mut f, &Log { interval: 1, stopped: false, count: from }).unwrap();
                f.left = left;
                f.rng = left + from;
                let mut done = from;
                for _ in 0..2 {
                    let log = read(&mut f).unwrap().unwrap();
                    // The sample the power went in may be there, damaged.
                    assert!(log.count == done || log.count == done + 1, "{} {done}", log.count);
                    for n in 0..done {
                        assert_eq!(word(&mut f, addr(n)).unwrap(), sample(n));
                    }
                    let torn = (log.count > done).then_some(done);
                    done = log.count;
                    let mut unsaved = done.is_multiple_of(128);
                    while done < from + 300 {
                        if unsaved && save_count(&mut f, done).is_err() {
                            break;
                        }
                        unsaved = false;
                        if f.program(addr(done), &sample(done).to_le_bytes()).is_err() {
                            break;
                        }
                        done += 1;
                        unsaved = done.is_multiple_of(128);
                    }
                    if f.left == 0 && torn.is_none() {
                        f.left = u32::MAX;
                        continue;
                    }
                    break;
                }
            }
        }
    }
}
