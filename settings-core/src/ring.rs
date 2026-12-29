//! r365: the settings store's sectors as a ring. Up to r364 a full sector
//! was never used again, so saving stopped for good after 18 sectors
//! (about 9,200 records). Now the oldest sector is erased and reused.
//!
//! The order needs no sequence number: one sector is always left unclaimed,
//! and the sector before that gap is the newest. Sectors are claimed upward
//! from 0, so a store written by an older build reads the same way; only a
//! completely full one has no gap, and there the last sector is the newest.
//!
//! [`claim`] writes the CLAIM word last: a power cut at any point leaves
//! either the old newest sector or the complete new one.

use crate::energy_store::Storage;
use crate::{BLANK, CLAIM, FIRST, RECORD};

/// Sectors in the ring.
pub const SECTORS: usize = 18;

/// Which sectors carry the claim word.
pub type Claims = [bool; SECTORS];

pub fn claims(flash: &mut impl Storage) -> Claims {
    core::array::from_fn(|sector| flash.read(sector, 0) == CLAIM)
}

/// The sector claimed last, `None` when the store is empty.
pub fn newest(claims: &Claims) -> Option<usize> {
    match claims.iter().position(|&claimed| !claimed) {
        // No gap: filled by a build before r365, never reused.
        None => Some(SECTORS - 1),
        // The gap is (or starts) at sector 0, or includes the top sector.
        Some(0) => claims.iter().rposition(|&claimed| claimed),
        Some(gap) => Some(gap - 1),
    }
}

/// The claimed sectors, oldest first.
pub fn oldest_first(claims: &Claims) -> impl Iterator<Item = usize> + use<> {
    let (start, count) = match newest(claims) {
        None => (0, 0),
        Some(newest) => {
            let count = (0..SECTORS)
                .take_while(|back| claims[(newest + SECTORS - back) % SECTORS])
                .count();
            ((newest + SECTORS + 1 - count) % SECTORS, count)
        }
    };
    (0..count).map(move |i| (start + i) % SECTORS)
}

/// Move on from the full sector `current` (`None` = empty store): erase the
/// next one, keep a gap after it, and write `records` as its first records.
/// Returns the new sector and its next free slot. `records` must be the full
/// record set, since the oldest sector is lost. After a failure `current` is
/// still the newest sector and the call can be repeated.
pub fn claim(
    flash: &mut impl Storage,
    current: Option<usize>,
    records: &[u32],
) -> Option<(usize, usize)> {
    // Never erase on a doubtful read: the flash must still agree.
    if newest(&claims(flash)) != current {
        return None;
    }
    let target = current.map_or(0, |sector| (sector + 1) % SECTORS);
    let gap = (target + 1) % SECTORS;
    // The target first: in a store without a gap it makes one, and the
    // newest sector stays recognizable. It is erased even when unclaimed (an
    // earlier claim may have been cut short in it).
    if !flash.erase(target)
        || (0..crate::energy_store::SECTOR_BYTES)
            .step_by(4)
            .any(|offset| flash.read(target, offset) != BLANK)
    {
        return None;
    }
    if flash.read(gap, 0) == CLAIM && (!flash.erase(gap) || flash.read(gap, 0) != BLANK) {
        return None;
    }
    let mut slot = FIRST;
    for &record in records {
        if !flash.write(target, slot, &[record, !record])
            || flash.read(target, slot) != record
            || flash.read(target, slot + 4) != !record
        {
            return None;
        }
        slot += RECORD;
    }
    (flash.write(target, 0, &[CLAIM]) && flash.read(target, 0) == CLAIM).then_some((target, slot))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calibration::Calibration;
    use crate::energy_store::SECTOR_BYTES;
    use crate::{boot_bits, scan_records, settings_word, ScanState, FILLER};

    const WORDS: usize = SECTOR_BYTES / 4;

    /// NOR flash with a power cut after `left` steps. A program step is one
    /// 16-bit half of a word, an erase takes two steps and is cut half way.
    #[derive(Clone)]
    struct Nor {
        words: Vec<[u32; WORDS]>,
        erases: [u32; SECTORS],
        left: usize,
    }

    impl Nor {
        fn new(fill: u32) -> Self {
            Self { words: vec![[fill; WORDS]; SECTORS], erases: [0; SECTORS], left: usize::MAX }
        }
        fn step(&mut self) -> bool {
            if self.left == 0 {
                return false;
            }
            self.left -= 1;
            true
        }
    }

    impl Storage for Nor {
        fn read(&mut self, sector: usize, offset: usize) -> u32 {
            self.words[sector][offset / 4]
        }
        fn write(&mut self, sector: usize, offset: usize, words: &[u32]) -> bool {
            for (i, &word) in words.iter().enumerate() {
                for half in [0xFFFF_0000, 0x0000_FFFF] {
                    if !self.step() {
                        return false;
                    }
                    self.words[sector][offset / 4 + i] &= word | half;
                }
            }
            true
        }
        fn erase(&mut self, sector: usize) -> bool {
            // The cut leaves the claim standing or gone, by sector parity.
            if !self.step() {
                return false;
            }
            let half = if sector % 2 == 0 { 0..WORDS / 2 } else { WORDS / 2..WORDS };
            self.words[sector][half].fill(BLANK);
            if !self.step() {
                return false;
            }
            self.words[sector].fill(BLANK);
            self.erases[sector] += 1;
            true
        }
    }

    /// The board layer's open(): the settings, the newest sector, its slot.
    fn open(flash: &mut Nor) -> (ScanState, Option<usize>, Option<usize>) {
        let claims = claims(flash);
        let (mut state, mut slot) = (ScanState::default(), None);
        for sector in oldest_first(&claims) {
            let words = flash.words[sector];
            let pairs = words[FIRST / 4..].as_chunks::<2>().0.iter().map(|p| (p[0], p[1]));
            (state, slot) = scan_records(pairs, state, SECTOR_BYTES);
        }
        (state, newest(&claims), slot)
    }

    fn cal() -> Calibration {
        Calibration { zero_ua: -2_500, current_ppm: 8_000, voltage_ppm: -1_000, zero_uv: 3_750 }
    }

    fn full_set(word: u32) -> Vec<u32> {
        [word].into_iter().chain(cal().records()).collect()
    }

    /// The board layer's save() of a changed settings word, after a restart.
    fn save(flash: &mut Nor, word: u32) -> bool {
        let (_, newest, slot) = open(flash);
        match (newest, slot) {
            (Some(sector), Some(slot)) => flash.write(sector, slot, &[word, !word]),
            _ => claim(flash, newest, &full_set(word)).is_some(),
        }
    }

    fn word(i: usize) -> u32 {
        let boot = if i % 2 == 0 { boot_bits(0, 5_000 + (i / 2 % 700 * 20) as u16) } else { 0 };
        settings_word(5, 2, false, 3, true) | boot
    }

    fn check(flash: &mut Nor, word: u32) {
        let (state, ..) = open(flash);
        assert_eq!((state.dim, state.boot), (Some(5), word & 0x3FFF_0000));
        assert_eq!(state.cal.calibration(), cal());
    }

    /// A store as r364 left it: `count` sectors claimed from 0, all full.
    fn old_store(count: usize) -> Nor {
        let mut flash = Nor::new(0x5A5A_1234);
        for sector in 0..count {
            flash.words[sector] = [BLANK; WORDS];
            flash.words[sector][0] = CLAIM;
            for (i, pair) in flash.words[sector][2..].as_chunks_mut::<2>().0.iter_mut().enumerate() {
                let full = full_set(word(sector * 2));
                let record = full.get(i).copied().unwrap_or(word(sector * 2 + i));
                *pair = [record, !record];
            }
        }
        flash
    }

    #[test]
    fn saves_go_on_for_many_laps_and_wear_evenly() {
        let mut flash = Nor::new(0x5A5A_1234);
        for i in 0..20_000 {
            assert!(save(&mut flash, word(i)), "save {i}");
            check(&mut flash, word(i));
        }
        let (min, max) = (flash.erases.iter().min().unwrap(), flash.erases.iter().max().unwrap());
        assert!(*min >= 3 && max - min <= 2, "{:?}", flash.erases);
    }

    #[test]
    fn stores_of_older_builds_are_continued() {
        for count in 1..=SECTORS {
            let mut flash = old_store(count);
            let last = word((count - 1) * 2 + (SECTOR_BYTES - FIRST) / RECORD - 1);
            assert_eq!(newest(&claims(&mut flash)), Some(count - 1));
            check(&mut flash, last);
            for i in 0..1_100 {
                assert!(save(&mut flash, word(i)));
                check(&mut flash, word(i));
            }
        }
        // A partly filled tail padded by the old build's rollover.
        let mut flash = old_store(1);
        flash.words[0][WORDS - 4..].fill(FILLER);
        assert!(save(&mut flash, word(7)));
        check(&mut flash, word(7));
    }

    /// A cut at every step of every rollover: the settings are the old or the
    /// new ones, never lost or older, and the next save works.
    #[test]
    fn a_power_cut_keeps_the_old_or_the_new_settings() {
        let mut starts: Vec<Nor> = vec![old_store(1), old_store(17), old_store(SECTORS)];
        // Every position of the ring, on its second lap.
        let mut flash = Nor::new(BLANK);
        let mut i = 0;
        for _ in 0..2 * SECTORS {
            while open(&mut flash).2.is_some() || open(&mut flash).1.is_none() {
                assert!(save(&mut flash, word(i)));
                i += 1;
            }
            starts.push(flash.clone());
            assert!(save(&mut flash, word(i)));
            i += 1;
        }
        let new = settings_word(5, 2, false, 3, true) | boot_bits(1, 11_000);
        for start in starts {
            let old = open(&mut start.clone()).0;
            let mut cuts = 0;
            loop {
                let mut flash = start.clone();
                flash.left = cuts;
                let done = save(&mut flash, new);
                flash.left = usize::MAX;
                let state = open(&mut flash).0;
                assert_eq!(state.cal.calibration(), cal());
                if done || state.boot != old.boot {
                    check(&mut flash, new);
                } else {
                    assert_eq!(state, old, "cut at {cuts}");
                }
                assert!(save(&mut flash, word(3)), "save after a cut at {cuts}");
                check(&mut flash, word(3));
                if done {
                    break;
                }
                cuts += 1;
            }
            assert!(cuts >= 24);
        }
    }

    #[test]
    fn nothing_is_erased_when_the_flash_disagrees() {
        let mut flash = old_store(3);
        let before = flash.words.clone();
        for wrong in [None, Some(0), Some(5)] {
            assert_eq!(claim(&mut flash, wrong, &full_set(word(0))), None);
        }
        assert_eq!(flash.words, before);
    }
}
