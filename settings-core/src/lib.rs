//! Settings-store record format (r218): a port of kws-x1's
//! `firmware/src/settings_store.rs` rotating-record scheme — `"KWST"`
//! claim word, 8-byte `[word, !word]` records appended after the claim,
//! newest valid record wins, a nearly-full sector is padded with
//! `FILLER` words before moving to the next claimed sector (so only the
//! newest claimed sector ever has room). Pure logic: codecs, record
//! validity and the sector scan fold; the flash access itself is the
//! board layer's (`firmware/src/settings.rs`).
//!
//! r221: calibration rides the same records — one per field, kws-x1's
//! tag/field/value codec (module [`calibration`]).
//!
//! Ported deviation (hardware-forced, documented in the board layer):
//! kws-x1 never erases (their internal flash starts blank); the FNB58's
//! W25Q128 carries the stock firmware's littlefs, so claiming a sector
//! erases it first. The record format is unchanged.

#![cfg_attr(not(test), no_std)]

pub mod calibration;
pub mod energy;
pub mod energy_store;
pub mod flow;
pub mod nor;
pub mod power_history;
pub mod rec_log;
pub mod ring;

use calibration::Found;

/// First word of a sector claimed for settings ("KWST" — kws-x1's
/// claim, kept verbatim; the diagnostic log claims other words and
/// never takes this one).
pub const CLAIM: u32 = 0x4b57_5354;
/// Record size in bytes: the settings word, then its complement.
pub const RECORD: usize = 8;
/// First record's offset in a claimed sector, after the claim word.
pub const FIRST: usize = 8;
/// Pads a nearly-full sector before the store moves on: a word whose
/// check would not be its complement — every scan skips it.
pub const FILLER: u32 = 0;

/// A record is valid when the check word is the complement of the data
/// word and neither is blank (an interrupted write fails the check and
/// is skipped by the scan; blank pairs END the scan instead).
pub const fn valid(word: u32, check: u32) -> bool {
    word != BLANK && check == !word
}

/// The erased state of NOR flash.
pub const BLANK: u32 = 0xFFFF_FFFF;

/// The stored word for `minutes`, or `None` when the value is not one
/// this build knows (unknown records are skipped, so older builds
/// tolerate newer fields in other bits).
pub fn dim_minutes_to_record(minutes: u32) -> Option<u32> {
    match minutes {
        0 | 1 | 2 | 5 | 10 => Some(minutes & 0xFF),
        _ => None,
    }
}

/// Decode a record word's dim-minutes setting: bits 0..5 (bit 6 is
/// [`PC_LINK_K2`] since r357, bit 7 [`IDLE_SCREEN_OFF`] since r340), valid
/// values only. r226: the bits above now carry the energy-memory index
/// (the r218 reservation taken) — they are ignored here.
pub fn dim_minutes_from_record(word: u32) -> Option<u32> {
    match word & 0x3F {
        0 | 1 | 2 | 5 | 10 => Some(word & 0x3F),
        _ => None,
    }
}

/// r226: energy checkpoint interval (kws-x1's EnergyMemory). Off never
/// writes totals and starts each boot from zero; the other choices
/// trade flash endurance for less power-loss lag.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EnergyMemory {
    #[default]
    Off,
    Seconds5,
    Seconds10,
    Seconds30,
    Seconds60,
}

impl EnergyMemory {
    pub const ALL: [Self; 5] = [
        Self::Off,
        Self::Seconds5,
        Self::Seconds10,
        Self::Seconds30,
        Self::Seconds60,
    ];

    pub fn seconds(self) -> Option<u64> {
        match self {
            Self::Off => None,
            Self::Seconds5 => Some(5),
            Self::Seconds10 => Some(10),
            Self::Seconds30 => Some(30),
            Self::Seconds60 => Some(60),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Seconds5 => "5S",
            Self::Seconds10 => "10S",
            Self::Seconds30 => "30S",
            Self::Seconds60 => "60S",
        }
    }
}

/// The settings record word: the dim minutes in bits 0..6, the
/// energy-memory index in bits 8..10 (kws-x1 packs its settings word
/// as bitfields; the r218 word's reserved bits were held for exactly
/// this), the PD passthrough flag in bit 11 (r233), the recording
/// interval index in bits 12..14 (r239) and the button-click mute flag
/// in bit 15 (r253). Callers validate `minutes` via
/// [`dim_minutes_to_record`].
pub fn settings_word(
    minutes: u32,
    energy_idx: usize,
    passthrough: bool,
    rec_idx: usize,
    tone_muted: bool,
) -> u32 {
    (minutes & 0x7F)
        | ((energy_idx as u32 & 0x7) << 8)
        | (u32::from(passthrough) << 11)
        | ((rec_idx as u32 & 0x7) << 12)
        | (u32::from(tone_muted) << 15)
}

/// Decode a record word's energy-memory index (bits 8..10, valid
/// indices only).
pub fn energy_memory_from_record(word: u32) -> Option<usize> {
    let idx = (word >> 8 & 0x7) as usize;
    if idx < EnergyMemory::ALL.len() { Some(idx) } else { None }
}

/// Decode a record word's PD passthrough flag (bit 11).
pub fn passthrough_from_record(word: u32) -> bool {
    word >> 11 & 1 == 1
}

/// The recording interval choices the word's 3-bit index selects
/// (seconds). Index 0 = 1 s; an old record without the field reads as
/// index 0 (1 s), the same rule the energy field uses.
pub const REC_INTERVALS: [u32; 8] = [1, 2, 3, 5, 10, 20, 30, 60];

/// Decode a record word's recording-interval index (bits 12..14). Any
/// of the 8 codes is valid.
pub fn rec_interval_from_record(word: u32) -> usize {
    (word >> 12 & 0x7) as usize
}

/// Decode a record word's button-click mute flag (bit 15, r253). The bit
/// means MUTED on purpose: every record written before the flag existed
/// has it clear, so those devices keep the click they were shipped with
/// — an "enabled" bit would have silenced them all on the first boot.
pub fn tone_muted_from_record(word: u32) -> bool {
    word >> 15 & 1 == 1
}

/// r283: the one-shot "next boot contracts" field of the settings word,
/// bits 16..29: bit 16 set = armed, bits 17..18 the kind (0 fixed, 1 PPS,
/// 2 AVS), bits 19..29 the target in 20 mV units. Bits 30..31 stay clear,
/// so the top byte never reaches the calibration tag (0xca). Older builds
/// decode only bits 0..15 and ignore it.
pub const BOOT_ARMED: u32 = 1 << 16;

/// Pack a boot target (`kind` 0 fixed, 1 PPS, 2 AVS).
pub fn boot_bits(kind: u8, mv: u16) -> u32 {
    BOOT_ARMED | (u32::from(kind & 0b11) << 17) | (((u32::from(mv) / 20) & 0x7FF) << 19)
}

/// Decode a record word's boot target: `(kind, mv)` when armed with a
/// PD kind (0..2). r289: kind 3 is the TRIGGER-page boot
/// ([`boot_trigger_from_record`]), never a PD target.
pub fn boot_from_record(word: u32) -> Option<(u8, u16)> {
    if word & BOOT_ARMED == 0 || word >> 17 & 0b11 == BOOT_KIND_TRIGGER {
        return None;
    }
    Some(((word >> 17 & 0b11) as u8, ((word >> 19 & 0x7FF) * 20) as u16))
}

/// r289: the boot field's fourth kind: "open a TRIGGER protocol page" —
/// stored by the PD-ACTIVE modal's OK before the reboot that drops the
/// PD contract, so the meter comes back listening (no contract) on the
/// legacy page the user was on. Bits 19..21 the picker row's low three bits
/// (r346: [`BOOT_TRIGGER_ROWS`]), bits 22..29 the page's target in 100 mV units
/// (every legacy target is a 100 mV multiple <= 25.5 V). Bits 30..31 stay clear
/// (no calibration tag).
pub const BOOT_KIND_TRIGGER: u32 = 3;

/// r346: the picker rows a TRIGGER-page boot can hold, eight for three bits. The
/// PD rows 0..2 are never stored, so their codes stand for rows 8..10; UFCS is
/// row 8 and used to come back as row 0. Rows 3..7 are stored as ever.
pub const BOOT_TRIGGER_ROWS: core::ops::RangeInclusive<u8> = 3..=10;

/// r289: pack a TRIGGER-page boot. A row outside [`BOOT_TRIGGER_ROWS`] stores
/// nothing (0): the next boot opens the start screen.
pub fn boot_trigger_bits(row: u8, mv: u16) -> u32 {
    if !BOOT_TRIGGER_ROWS.contains(&row) {
        return 0;
    }
    BOOT_ARMED
        | (BOOT_KIND_TRIGGER << 17)
        | (u32::from(row & 0b111) << 19)
        | (((u32::from(mv) / 100) & 0xFF) << 22)
}

/// r289: decode a TRIGGER-page boot: `(row, mv)` when armed with kind 3.
pub fn boot_trigger_from_record(word: u32) -> Option<(u8, u16)> {
    if word & BOOT_ARMED == 0 || word >> 17 & 0b11 != BOOT_KIND_TRIGGER {
        return None;
    }
    let code = (word >> 19 & 0b111) as u8;
    let row = if code < *BOOT_TRIGGER_ROWS.start() { code + 8 } else { code };
    Some((row, ((word >> 22 & 0xFF) * 100) as u16))
}

/// r333: bit 30 = the screen does NOT wake on motion (the SET screen's
/// MOTION WAKE row). The bit means OFF, like the mute flag, so records
/// written before it existed read as ON. Bit 31 stays clear, so the top
/// byte never reaches the calibration tag (0xca).
pub const MOTION_WAKE_OFF: u32 = 1 << 30;

/// r333: decode a record word's motion-wake flag (true = off).
pub fn motion_wake_off_from_record(word: u32) -> bool {
    word & MOTION_WAKE_OFF != 0
}

/// r340: bit 7 = the idle screen goes fully dark instead of to 20 % (the
/// SET screen's IDLE SCREEN row). Every older record has it clear, so it
/// reads as 20 %. Firmware before r340 sees an unknown dim value in a word
/// with this bit: it keeps the dim time of an earlier record (or its
/// default) and still reads every other field. Not bit 31: with bit 30 set
/// the top byte could then become the calibration tag (0xca).
pub const IDLE_SCREEN_OFF: u32 = 1 << 7;

/// r340: decode a record word's idle-screen flag (true = fully off).
pub fn idle_screen_off_from_record(word: u32) -> bool {
    word & IDLE_SCREEN_OFF != 0
}

/// r357: bit 6 = the PC link speaks the WITRN K2's protocol instead of the
/// FNB58's (the SET screen's PC PROTOCOL row). Every older record has it clear.
/// Firmware before r357 treats a word with it like [`IDLE_SCREEN_OFF`]: only
/// the dim time is skipped.
pub const PC_LINK_K2: u32 = 1 << 6;

/// r357: decode a record word's PC-link flag (true = WITRN K2).
pub fn pc_link_k2_from_record(word: u32) -> bool {
    word & PC_LINK_K2 != 0
}

/// The scan fold's carried findings: the newest dim minutes, the newest
/// energy-memory index and the newest calibration fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ScanState {
    pub dim: Option<u32>,
    pub energy: Option<usize>,
    pub passthrough: bool,
    pub rec: Option<usize>,
    /// r253: false (the click on) until a record says otherwise.
    pub tone_muted: bool,
    /// r283: the newest settings word's boot field (0 = not armed).
    pub boot: u32,
    /// r333: false (motion wakes the screen) until a record says otherwise.
    pub motion_wake_off: bool,
    /// r340: false (the idle screen stays at 20 %) until a record says
    /// otherwise.
    pub idle_screen_off: bool,
    /// r357: false (the FNB58's PC link) until a record says otherwise.
    pub pc_link_k2: bool,
    pub cal: Found,
}

/// The scan fold over one claimed sector's record words (later records
/// win). Every valid non-calibration word decodes BOTH settings fields
/// (kws-x1's scan: the calibration reader first, then the settings
/// word — one word is one settings snapshot); returns the updated state
/// and the byte offset of the next free record slot, or `None` when the
/// sector is full (`slot + RECORD > end`). Blank pair = end of records.
pub fn scan_records(
    words: impl Iterator<Item = (u32, u32)>,
    mut state: ScanState,
    end: usize,
) -> (ScanState, Option<usize>) {
    let mut slot = FIRST;
    for (word, check) in words {
        if word == BLANK && check == BLANK {
            return (state, Some(slot));
        }
        if valid(word, check)
            && !state.cal.read(word)
        {
            // kws-x1's fold (settings_store.rs:67): the LATER record
            // replaces — records iterate oldest-to-newest, and claims
            // advance 0,1,... (r220) — a later-claimed (newer) sector
            // scanned later overrides an earlier one, exactly the
            // "only the newest claimed sector has room" invariant.
            if let Some(minutes) = dim_minutes_from_record(word) {
                state.dim = Some(minutes);
            }
            if let Some(idx) = energy_memory_from_record(word) {
                state.energy = Some(idx);
            }
            state.passthrough = passthrough_from_record(word);
            state.rec = Some(rec_interval_from_record(word));
            state.tone_muted = tone_muted_from_record(word);
            state.boot = word & 0x3FFF_0000;
            state.motion_wake_off = motion_wake_off_from_record(word);
            state.idle_screen_off = idle_screen_off_from_record(word);
            state.pc_link_k2 = pc_link_k2_from_record(word);
        }
        slot += RECORD;
        if slot + RECORD > end {
            return (state, None);
        }
    }
    (state, None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_validity_distinguishes_blank_filler_and_complement() {
        assert!(valid(0x1234_5678, !0x1234_5678));
        // Blank pair is the scan terminator, not a record.
        assert!(!valid(BLANK, BLANK));
        // A FILLER pair is (0, 0) — the check is not the complement, so
        // every scan skips it (kws-x1's filler trick).
        assert!(!valid(FILLER, FILLER));
        // An interrupted write fails the complement check.
        assert!(!valid(0x1234_5678, !0x1234_5678 ^ 1));
        // The claim pair passes valid() mathematically but is never
        // SCANNED: records start at FIRST, after the claim word (the
        // kws-x1 structure, kept verbatim).
        assert!(valid(CLAIM, !CLAIM));
    }

    #[test]
    fn boot_field_roundtrips_and_never_looks_like_calibration() {
        for (kind, mv) in [(0u8, 5_000u16), (0, 20_000), (1, 3_300), (1, 11_020), (2, 28_000)] {
            let word = settings_word(1, 0, false, 0, false) | boot_bits(kind, mv);
            assert_eq!(boot_from_record(word), Some((kind, mv)));
            assert_ne!(word >> 24, 0xca);
            assert_eq!(dim_minutes_from_record(word), Some(1));
        }
        assert_eq!(boot_from_record(settings_word(1, 0, true, 3, true)), None);
    }

    #[test]
    fn trigger_boot_roundtrips_and_is_never_a_pd_target() {
        for (row, mv) in [(3u8, 9_000u16), (4, 20_000), (5, 12_000), (7, 3_000), (8, 21_000), (10, 25_500)] {
            let word = settings_word(5, 2, true, 1, true) | boot_trigger_bits(row, mv);
            assert_eq!(boot_trigger_from_record(word), Some((row, mv)));
            assert_eq!(boot_from_record(word), None);
            assert_ne!(word >> 24, 0xca);
            assert_eq!(word & 0x3FFF_0000, boot_trigger_bits(row, mv));
            assert_eq!(dim_minutes_from_record(word), Some(5));
        }
        let pd = settings_word(1, 0, false, 0, false) | boot_bits(1, 9_000);
        assert_eq!(boot_trigger_from_record(pd), None);
        // Rows 3..7 keep the r289 word.
        assert_eq!(boot_trigger_bits(7, 9_000), BOOT_ARMED | 3 << 17 | 7 << 19 | 90 << 22);
        // The PD rows and a row that does not fit store nothing.
        for row in [0, 1, 2, 11, 255] {
            assert_eq!(boot_trigger_bits(row, 9_000), 0);
        }
    }

    #[test]
    fn dim_minutes_codec_roundtrips_known_values_only() {
        for minutes in [0u32, 1, 2, 5, 10] {
            let word = dim_minutes_to_record(minutes).unwrap();
            assert_eq!(dim_minutes_from_record(word), Some(minutes));
        }
        assert_eq!(dim_minutes_to_record(3), None);
        assert_eq!(dim_minutes_to_record(60), None);
        // Unknown values are skipped by the scan; r226: the high bits now
        // carry the energy index and no longer reject the word.
        assert_eq!(dim_minutes_from_record(3), None);
        assert_eq!(dim_minutes_from_record(0x100), Some(0));
    }

    /// r226: the settings word packs dim + energy; both decode from one
    /// record (one word = one settings snapshot, later records win).
    #[test]
    fn settings_word_packs_dim_and_energy() {
        for (minutes, idx) in [(0u32, 0usize), (10, 4), (5, 2)] {
            let word = settings_word(minutes, idx, false, 0, false);
            assert_eq!(dim_minutes_from_record(word), Some(minutes));
            assert_eq!(energy_memory_from_record(word), Some(idx));
        }
        // An invalid energy index decodes as nothing; dim survives.
        assert_eq!(energy_memory_from_record(settings_word(5, 6, false, 0, false)), None);
        // The old single-field words read as energy=Off (index 0).
        assert_eq!(energy_memory_from_record(5), Some(0));
    }

    #[test]
    fn rec_interval_roundtrips_and_old_words_default() {
        assert_eq!(rec_interval_from_record(settings_word(1, 0, false, 7, false)), 7);
        assert_eq!(REC_INTERVALS[7], 60);
        // An old single-field word reads as 1 s (index 0).
        assert_eq!(rec_interval_from_record(5), 0);
        assert_eq!(REC_INTERVALS[rec_interval_from_record(0x0000_2000)], 3);
    }

    /// r253: the button click's mute flag rides bit 15. The bit means
    /// MUTED, so every record written before the flag existed — and a
    /// store with no record at all — reads as the click ON, which is
    /// what those devices already did.
    #[test]
    fn button_tone_mute_flag_roundtrips_and_old_words_keep_the_click() {
        for (minutes, idx, pass, rec) in [(0u32, 0usize, false, 0usize), (10, 4, true, 7)] {
            let on = settings_word(minutes, idx, pass, rec, false);
            let off = settings_word(minutes, idx, pass, rec, true);
            assert!(!tone_muted_from_record(on));
            assert!(tone_muted_from_record(off));
            // The flag is the only difference: the other fields survive it.
            assert_eq!(off, on | 1 << 15);
            assert_eq!(dim_minutes_from_record(off), Some(minutes));
            assert_eq!(energy_memory_from_record(off), Some(idx));
            assert_eq!(passthrough_from_record(off), pass);
            assert_eq!(rec_interval_from_record(off), rec);
            // Still one valid record: the complement check holds.
            assert!(valid(off, !off));
            // And not a calibration record (those are tagged in the top byte).
            let mut found = Found::default();
            assert!(!found.read(off));
        }
        // Words from every earlier build (the flag's bit clear) keep the click.
        assert!(!tone_muted_from_record(5));
        assert!(!tone_muted_from_record(1 | 1 << 11 | 7 << 12));
        // An empty scan (no record at all) starts with the click on.
        assert!(!ScanState::default().tone_muted);
        // A scan reads the flag, and the newest record wins for it too.
        let word = settings_word(5, 0, false, 0, false);
        let (state, _) =
            scan_records([(word, !word)].into_iter(), ScanState::default(), FIRST + RECORD);
        assert!(!state.tone_muted);
        let muted = settings_word(5, 0, false, 0, true);
        let records = [(muted, !muted), (word, !word)];
        let (state, _) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + 2 * RECORD);
        assert!(!state.tone_muted);
        let records = [(word, !word), (muted, !muted)];
        let (state, _) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + 2 * RECORD);
        assert!(state.tone_muted);
    }

    /// r333: the motion-wake flag shares the word with every other field.
    #[test]
    fn motion_wake_flag_roundtrips_and_old_words_wake() {
        for rest in [
            settings_word(10, 4, true, 7, true) | boot_trigger_bits(7, 20_000),
            settings_word(1, 0, false, 0, false) | boot_bits(2, 28_000),
            settings_word(0, 0, false, 0, false),
        ] {
            assert!(!motion_wake_off_from_record(rest));
            let off = rest | MOTION_WAKE_OFF;
            assert!(motion_wake_off_from_record(off));
            assert!(!Found::default().read(off));
            assert_eq!(boot_from_record(off), boot_from_record(rest));
            assert_eq!(boot_trigger_from_record(off), boot_trigger_from_record(rest));
            let (state, _) =
                scan_records([(off, !off)].into_iter(), ScanState::default(), FIRST + RECORD);
            assert!(state.motion_wake_off);
            assert_eq!(state.boot, rest & 0x3FFF_0000);
            // The newest record wins.
            let (state, _) = scan_records(
                [(off, !off), (rest, !rest)].into_iter(),
                ScanState::default(),
                FIRST + 2 * RECORD,
            );
            assert!(!state.motion_wake_off);
        }
        assert!(!ScanState::default().motion_wake_off);
    }

    /// r340: the idle-screen flag shares the low byte with the dim time and
    /// the word with every other field.
    #[test]
    fn idle_screen_flag_roundtrips_and_old_words_dim() {
        for minutes in [0, 1, 2, 5, 10] {
            for rest in [
                settings_word(minutes, 4, true, 7, true)
                    | boot_trigger_bits(7, 20_000)
                    | MOTION_WAKE_OFF,
                settings_word(minutes, 0, false, 0, false) | boot_bits(2, 28_000),
                settings_word(minutes, 2, false, 3, false),
            ] {
                assert!(!idle_screen_off_from_record(rest));
                let off = rest | IDLE_SCREEN_OFF;
                assert!(!Found::default().read(off));
                let scan = |words: &[u32]| {
                    let words = words.iter().map(|&w| (w, !w));
                    scan_records(words, ScanState::default(), FIRST + 4 * RECORD).0
                };
                let (dims, dark) = (scan(&[rest]), scan(&[off]));
                assert_eq!(dims.dim, Some(minutes));
                assert!(!dims.idle_screen_off && dark.idle_screen_off);
                // Nothing else differs.
                assert_eq!(ScanState { idle_screen_off: false, ..dark }, dims);
                // The newest record wins, either way round.
                assert_eq!(scan(&[off, rest]), dims);
                assert_eq!(scan(&[rest, off]), dark);
            }
        }
        assert!(!ScanState::default().idle_screen_off);
    }

    /// r357: the PC-link flag shares the low byte with the dim time and the
    /// idle-screen flag.
    #[test]
    fn pc_link_flag_roundtrips_and_old_words_are_fnb58() {
        for minutes in [0, 1, 2, 5, 10] {
            for idle in [0, IDLE_SCREEN_OFF] {
                let fnb58 = settings_word(minutes, 4, true, 7, true) | idle | MOTION_WAKE_OFF;
                let k2 = fnb58 | PC_LINK_K2;
                assert!(!Found::default().read(k2));
                let scan = |words: &[u32]| {
                    let words = words.iter().map(|&w| (w, !w));
                    scan_records(words, ScanState::default(), FIRST + 4 * RECORD).0
                };
                assert_eq!(scan(&[k2]).dim, Some(minutes));
                assert!(scan(&[k2]).pc_link_k2 && !scan(&[fnb58]).pc_link_k2);
                assert_eq!(ScanState { pc_link_k2: false, ..scan(&[k2]) }, scan(&[fnb58]));
                assert_eq!(scan(&[k2, fnb58]), scan(&[fnb58]));
            }
        }
        assert!(!ScanState::default().pc_link_k2);
    }

    #[test]
    fn scan_wins_latest_and_stops_at_blank() {
        let dim = dim_minutes_to_record(2).unwrap();
        let dim5 = dim_minutes_to_record(5).unwrap();
        // words: dim(2), filler, dim(5), blank, blank... — the LATER
        // (newer) record wins (kws-x1's decode.or fold).
        let records = [
            (dim, !dim),
            (FILLER, FILLER),
            (dim5, !dim5),
            (BLANK, BLANK),
            (BLANK, BLANK),
        ];
        let (state, next) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + records.len() * RECORD);
        assert_eq!(state.dim, Some(5));
        assert_eq!(state.energy, Some(0));
        assert_eq!(next, Some(FIRST + 3 * RECORD));
        // Full sector: no blank pair before the end.
        let records = [(dim, !dim), (dim5, !dim5)];
        let (state, next) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + records.len() * RECORD);
        assert_eq!(state.dim, Some(5));
        assert_eq!(next, None);
        // Empty sector: blank at the first slot.
        let (state, next) =
            scan_records([(BLANK, BLANK), (BLANK, BLANK)].into_iter(), ScanState::default(), 32);
        assert_eq!(state.dim, None);
        assert_eq!(next, Some(FIRST));
        // Interrupted writes and garbage are skipped.
        let records = [(0xABCD, BLANK), (dim, !dim), (BLANK, BLANK)];
        let (state, _) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + records.len() * RECORD);
        assert_eq!(state.dim, Some(2));
        // Across sectors (claims advance 0,1,...: later-claimed sectors
        // hold newer records) — the accumulated fold lets the later scan
        // override: the r218 hardware bug was first-wins keeping the
        // stale record from the same sector.
        let (state, _) = scan_records([(dim, !dim)].into_iter(), ScanState { dim: Some(10), ..ScanState::default() }, 32);
        assert_eq!(state.dim, Some(2));
        // A packed word updates every field.
        let word = settings_word(5, 3, true, 0, true);
        let (state, _) =
            scan_records([(word, !word)].into_iter(), ScanState::default(), FIRST + RECORD);
        assert_eq!(state.dim, Some(5));
        assert_eq!(state.energy, Some(3));
        assert!(state.passthrough);
        assert!(state.tone_muted);
    }

    /// r221: calibration records ride the same scan — a calibration word
    /// feeds the calibration reader (later records win), never the dim
    /// decode, and a newer claim's records override older ones.
    #[test]
    fn scan_reads_calibration_records_too() {
        use crate::calibration::Calibration;
        let dim = dim_minutes_to_record(5).unwrap();
        let cal = Calibration {
            zero_ua: -2_500,
            current_ppm: 8_000,
            voltage_ppm: -1_000,
            zero_uv: 3_750,
        };
        let records: Vec<(u32, u32)> = cal
            .records()
            .iter()
            .map(|&w| (w, !w))
            .chain([(dim, !dim)])
            .collect();
        let (state, _) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + 5 * RECORD);
        assert_eq!(state.dim, Some(5));
        assert_eq!(state.cal.calibration(), cal);
        // A newer (later-scanned) calibration record overrides.
        let newer = Calibration {
            zero_ua: 100,
            ..cal
        };
        let records: Vec<(u32, u32)> = cal
            .records()
            .iter()
            .map(|&w| (w, !w))
            .chain(newer.records().iter().map(|&w| (w, !w)))
            .collect();
        let (state, _) =
            scan_records(records.into_iter(), ScanState::default(), FIRST + 8 * RECORD);
        assert_eq!(state.cal.calibration(), newer);
        // Carried across sectors: a later scan merges over the earlier
        // findings (the zero field only in the older sector survives).
        let (state, _) = scan_records(
            [(dim, !dim)].into_iter(),
            state,
            FIRST + RECORD,
        );
        assert_eq!(state.dim, Some(5));
        assert_eq!(state.cal.calibration(), newer);
    }
}
