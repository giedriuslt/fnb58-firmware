//! r370: the detection run in flash, in the first two sectors after the energy
//! journal. On charger power a charger that cuts its output restarts the
//! tester; the log lets it go on with the run.
//!
//! A record is the whole [`State`]: the results so far, the step and how often
//! it was begun. It is written before the step, so a restart can only ever
//! find a step further on, or the same one with a try less to go. Each run has
//! a sector to itself, and the runs take turns; a run needs at most
//! [`SLOTS`] records.

use crate::detect::{End, Info, PROBES, State, Verdict, after_restart};
use settings_core::nor::{Nor, SECTOR};

/// The two sectors. 22 to 49 are free, 50 on is the recorder's.
pub const SECTORS: [u32; 2] = [20, 21];
const RECORD: usize = 64;
pub const SLOTS: usize = SECTOR as usize / RECORD;
const MAGIC: [u8; 2] = *b"DL";
const VERSION: u8 = 1;
const CRC: usize = RECORD - 4;
/// Record: magic, version, flags, run, step, tries, end, short, D+, D-, kept,
/// verdicts.
const VERDICTS: usize = 21;
const _: () = assert!(VERDICTS + PROBES * 6 <= CRC);

/// Where the next record goes.
#[derive(Clone, Copy, Debug)]
pub struct Log {
    run: u32,
    sector: usize,
    slot: usize,
}

fn crc(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(u32::MAX, |crc, &b| {
        (0..8).fold(crc ^ u32::from(b), |crc, _| crc >> 1 ^ (0xEDB8_8320 & (crc & 1).wrapping_neg()))
    })
}

fn hundreds(mv: u16) -> u8 {
    u8::try_from((u32::from(mv) + 50) / 100).unwrap_or(u8::MAX)
}

const ENDS: [End; 10] = [
    End::None, End::Done, End::Stopped, End::NoInput, End::Load, End::Overvoltage, End::Pd,
    End::Gone, End::High, End::Store,
];

fn encode(run: u32, state: &State) -> [u8; RECORD] {
    let mut b = [0u8; RECORD];
    b[..2].copy_from_slice(&MAGIC);
    b[2] = VERSION;
    b[3] = u8::from(state.running) | u8::from(state.idle_mv.is_some()) << 1;
    b[4..8].copy_from_slice(&run.to_le_bytes());
    b[8] = state.step;
    b[9] = state.tries;
    b[10] = ENDS.iter().position(|&end| end == state.end).unwrap_or(0) as u8;
    b[11] = state.short.map_or(0, |short| 1 + u8::from(short));
    let (dp, dm) = state.idle_mv.unwrap_or_default();
    b[12..14].copy_from_slice(&dp.to_le_bytes());
    b[14..16].copy_from_slice(&dm.to_le_bytes());
    b[16] = hundreds(state.kept.0);
    b[17..21].copy_from_slice(&state.kept.1);
    for (i, &verdict) in state.verdicts.iter().enumerate() {
        let (tag, mv, info) = match verdict {
            // A step under test has no result.
            Verdict::Untested | Verdict::Testing => (0, 0, [0; 4]),
            Verdict::Found { mv, info: Info(info) } => (1, mv, info),
            Verdict::Refused => (2, 0, [0; 4]),
            Verdict::No => (3, 0, [0; 4]),
            Verdict::Broken => (4, 0, [0; 4]),
            Verdict::Cut => (5, 0, [0; 4]),
        };
        let at = VERDICTS + i * 6;
        b[at] = tag;
        b[at + 1] = hundreds(mv);
        b[at + 2..at + 6].copy_from_slice(&info);
    }
    let sum = crc(&b[..CRC]);
    b[CRC..].copy_from_slice(&sum.to_le_bytes());
    b
}

fn decode(b: &[u8; RECORD]) -> Option<(u32, State)> {
    if b[..2] != MAGIC || b[2] != VERSION || b[CRC..] != crc(&b[..CRC]).to_le_bytes() {
        return None;
    }
    let u16_at = |at: usize| u16::from_le_bytes([b[at], b[at + 1]]);
    let verdict = |i: usize| {
        let at = VERDICTS + i * 6;
        match b[at] {
            1 => Verdict::Found {
                mv: u16::from(b[at + 1]) * 100,
                info: Info([b[at + 2], b[at + 3], b[at + 4], b[at + 5]]),
            },
            2 => Verdict::Refused,
            3 => Verdict::No,
            4 => Verdict::Broken,
            5 => Verdict::Cut,
            _ => Verdict::Untested,
        }
    };
    let state = State {
        running: b[3] & 1 != 0,
        step: b[8],
        tries: b[9],
        kept: (u16::from(b[16]) * 100, [b[17], b[18], b[19], b[20]]),
        end: ENDS.get(usize::from(b[10])).copied().unwrap_or_default(),
        verdicts: core::array::from_fn(verdict),
        idle_mv: (b[3] & 2 != 0).then(|| (u16_at(12), u16_at(14))),
        short: b[11].checked_sub(1).map(|short| short != 0),
    };
    Some((u32::from_le_bytes([b[4], b[5], b[6], b[7]]), state))
}

fn at(sector: usize, slot: usize) -> u32 {
    SECTORS[sector] * SECTOR + (slot * RECORD) as u32
}

/// Read the log: where it goes on, and its last record. Reads only.
pub fn open(flash: &mut impl Nor) -> Result<(Log, Option<State>), ()> {
    let mut log = Log { run: 0, sector: 1, slot: SLOTS };
    let mut last = None;
    for sector in 0..SECTORS.len() {
        let (mut used, mut newest) = (0, None);
        for slot in 0..SLOTS {
            let mut b = [0; RECORD];
            flash.read(at(sector, slot), &mut b)?;
            if b != [0xFF; RECORD] {
                used = slot + 1;
            }
            newest = decode(&b).or(newest);
        }
        if let Some((run, state)) = newest
            && (last.is_none() || run > log.run)
        {
            log = Log { run, sector, slot: used };
            last = Some(state);
        }
    }
    Ok((log, last))
}

/// At boot: a run that was broken off, one try less to go. That is in flash
/// when this returns it, so no number of restarts can repeat a step. Without
/// it in flash there is no run.
pub fn resume(flash: &mut impl Nor) -> Result<(Log, Option<State>), ()> {
    let (mut log, last) = open(flash)?;
    let Some(state) = last.filter(|state| state.running).map(after_restart) else {
        return Ok((log, None));
    };
    log.append(flash, &state)?;
    Ok((log, Some(state)))
}

impl Log {
    /// A new run: erase the other sector for it.
    pub fn begin(&mut self, flash: &mut impl Nor) -> Result<(), ()> {
        let sector = 1 - self.sector;
        flash.erase(SECTORS[sector])?;
        *self = Self { run: self.run.wrapping_add(1), sector, slot: 0 };
        Ok(())
    }

    pub fn append(&mut self, flash: &mut impl Nor, state: &State) -> Result<(), ()> {
        if self.slot >= SLOTS {
            return Err(());
        }
        let addr = at(self.sector, self.slot);
        self.slot += 1;
        let record = encode(self.run, state);
        flash.program(addr, &record)?;
        let mut back = [0; RECORD];
        flash.read(addr, &mut back)?;
        if back == record { Ok(()) } else { Err(()) }
    }
}
