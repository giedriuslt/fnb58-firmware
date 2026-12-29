//! r218: the settings store — the port of kws-x1's
//! `firmware/src/settings_store.rs` rotating-record scheme onto the
//! W25Q128's first 20 sectors (user directive).
//!
//! kws-x1's scheme (settings_store.rs, kept 1:1): a sector is CLAIMED
//! by writing "KWST" (0x4b57_5354) at its base; 8-byte `[word, !word]`
//! records are appended after the claim; the scan walks claims
//! OLDEST-first and the later record wins (so the newest claim's
//! records override); a nearly-full sector is padded with FILLER (0, 0)
//! pairs before the store moves to the next candidate; only the newest
//! claimed sector ever has room.
//!
//! Claim direction (r220 fix): kws-x1's SECTORS list is high-address
//! first and candidates() iterates it REVERSED — their first claim is
//! the region's LOWEST sector (0x72000), advancing upward, opposite to
//! their diagnostic log which grows down from the top. My r218 port
//! inverted this (low-first list × .rev() = high-first), making the
//! first claim sector 19. Claims now advance 0 → 19, leaving the high
//! end free for a future diagnostic log — kws-x1's arrangement.
//!
//! DEVIATION (hardware-forced): kws-x1 never erases — their internal
//! flash starts blank. The W25Q128 carries the stock firmware's
//! littlefs, so a claim ERASES the sector first (flash.rs, confined to
//! the settings region). Records still never erase: a save appends
//! in-place, and a claim happens about once per 507 records.
//!
//! r365: the 18 sectors are a ring (`settings_core::ring`): the claim after
//! sector 17 is sector 0 again, erased first. Before, saving stopped for
//! good once all of them were full (about 9,200 records; a reboot to a
//! trigger page takes two).
//!
//! First setting (r218): the idle-dim timeout, 1/2/5/10 minutes or
//! Never (0) — one word in the low byte, reserved bits zero (the
//! codecs live in the host-tested `settings-core` crate).
//!
//! r221: the calibration rides the same records — one per field
//! (zero/current/voltage, the kws-x1 tag codec in `settings-core::
//! calibration`), saved beside the dim word and written as the FULL
//! record set when a new sector is claimed (kws-x1's "a newly claimed
//! sector starts with all of them").

use crate::console::{push_byte, push_bytes};
use settings_core::calibration::{Calibration, FIELDS};
use settings_core::energy_store::{self, Storage};
use settings_core::{FIRST, FILLER, RECORD};
use settings_core::{dim_minutes_to_record, scan_records};
use settings_core::{ring, settings_word, ScanState};

use crate::flash::{self, Flash};

/// The settings area: the external flash's first 20 sectors
/// (0x000000..0x014000, 80 KiB). User directive; everything beyond
/// stays the stock firmware's (untouched).
pub const SECTORS: u32 = 20;

/// r226: the energy journal's pair — the TOP of the settings area
/// (kws-x1 reserves two sectors for their journal the same way). The
/// settings claims must never reach them.
pub const ENERGY_SECTORS: [u32; 2] = [SECTORS - 2, SECTORS - 1];
const _: () = assert!(ring::SECTORS as u32 == ENERGY_SECTORS[0]);

/// The applied idle-dim timeout in minutes (0 = never) — the idle
/// logic and the Settings screen both read this.
pub static DIM_MINUTES: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(1);

/// The applied calibration's fields (atomics: the meter read path and
/// the wizard's live rows read them every 200 ms, single-core).
/// Defaults change nothing (settings-core's tested invariant).
pub static CAL_ZERO_UA: core::sync::atomic::AtomicI32 = core::sync::atomic::AtomicI32::new(0);
pub static CAL_CURRENT_PPM: core::sync::atomic::AtomicI32 = core::sync::atomic::AtomicI32::new(0);
pub static CAL_VOLTAGE_PPM: core::sync::atomic::AtomicI32 = core::sync::atomic::AtomicI32::new(0);
/// r273: the voltage zero (µV), the shorted-input bus offset.
pub static CAL_ZERO_UV: core::sync::atomic::AtomicI32 = core::sync::atomic::AtomicI32::new(0);

/// r226: the applied energy checkpoint interval, as the EnergyMemory
/// index (settings-core's ALL order: 0 = Off, then 5/10/30/60 s).
pub static ENERGY_IDX: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(0);

/// r239: the applied REC interval, as the REC_INTERVALS index
/// (0 = 1 s .. 7 = 60 s). The interval a FRESH recording starts with;
/// a resumed log keeps its own (the rec meta's stored value).
pub static REC_IDX: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(0);

/// r239: the recording interval choices (seconds), by REC_IDX.
pub use settings_core::REC_INTERVALS;

/// r233: the applied PD passthrough flag (default off; ON removes the
/// FUSB302's CC pull-downs after boot and starts the receive-only
/// sniffer instead of the sink session).
pub static PASSTHROUGH: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// r283: the stored one-shot boot target (settings-core's boot field,
/// 0 = none). Armed by a PD page's OK while the boot listener runs, just
/// before the Hard Reset that powers a charger-fed meter off; the next
/// boot contracts it and clears it at once (it never replays twice).
pub static BOOT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// r283: the armed boot target, `(kind, mv)` (kind 0 fixed, 1 PPS, 2 AVS).
pub fn boot_target() -> Option<(u8, u16)> {
    settings_core::boot_from_record(BOOT.load(core::sync::atomic::Ordering::Relaxed))
}

/// r289: the armed TRIGGER-page boot, `(picker row, target mV)` — the
/// PD-ACTIVE modal's OK stored it before rebooting out of the contract.
pub fn boot_trigger() -> Option<(u8, u16)> {
    settings_core::boot_trigger_from_record(BOOT.load(core::sync::atomic::Ordering::Relaxed))
}

/// r283: store `bits` (settings_core::boot_bits, or 0 to clear) with the
/// current settings — one settings record append.
pub fn save_boot(flash: &mut Flash, store: &mut Store, bits: u32) {
    use core::sync::atomic::Ordering::Relaxed;
    BOOT.store(bits, Relaxed);
    save(
        flash,
        store,
        DIM_MINUTES.load(Relaxed),
        ENERGY_IDX.load(Relaxed),
        PASSTHROUGH.load(Relaxed),
        REC_IDX.load(Relaxed),
        TONE_MUTED.load(Relaxed),
        applied(),
    );
}

/// r233: the applied passthrough flag for the pd_task's boot branch.
pub fn passthrough() -> bool {
    PASSTHROUGH.load(core::sync::atomic::Ordering::Relaxed)
}

/// r253: the applied button click — true when MUTED. The click on every
/// press (the main loop) reads this at the press, so a saved change
/// applies at once. Off by default: nothing stored means the click stays
/// on, and so does every record written before the flag existed (the
/// word's bit means muted — settings-core's tone_muted_from_record).
pub static TONE_MUTED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// r253: whether the button click is muted.
pub fn tone_muted() -> bool {
    TONE_MUTED.load(core::sync::atomic::Ordering::Relaxed)
}

/// r333: the applied motion wake, true when OFF (the word's bit means off,
/// so old records keep it on). The SET screen's OK stores it right before
/// `save`, which packs it into the word like [`BOOT`].
pub static MOTION_WAKE_OFF: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// r333: whether motion wakes the dimmed screen.
pub fn motion_wake() -> bool {
    !MOTION_WAKE_OFF.load(core::sync::atomic::Ordering::Relaxed)
}

/// r340: the applied idle screen, true = fully off, false = 20 %. Stored by
/// the SET screen's OK like [`MOTION_WAKE_OFF`].
pub static IDLE_SCREEN_OFF: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// r340: whether the idle screen goes fully dark.
pub fn idle_screen_off() -> bool {
    IDLE_SCREEN_OFF.load(core::sync::atomic::Ordering::Relaxed)
}

/// r357: the applied PC-link protocol, true = WITRN K2, false = FNB58. Stored
/// by the SET screen's OK like [`MOTION_WAKE_OFF`]; [`crate::pc_link`] follows it.
pub static PC_LINK_K2: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// r357: whether the PC link speaks the WITRN K2's protocol.
pub fn pc_link_k2() -> bool {
    PC_LINK_K2.load(core::sync::atomic::Ordering::Relaxed)
}

/// The settings word's fields that `save` takes from their statics: the
/// boot target (r283), the motion-wake flag (r333), the idle-screen flag
/// (r340) and the PC-link flag (r357).
fn extra_bits() -> u32 {
    let wake = if motion_wake() { 0 } else { settings_core::MOTION_WAKE_OFF };
    let idle = if idle_screen_off() { settings_core::IDLE_SCREEN_OFF } else { 0 };
    let link = if pc_link_k2() { settings_core::PC_LINK_K2 } else { 0 };
    BOOT.load(core::sync::atomic::Ordering::Relaxed) | wake | idle | link
}

/// r226: the applied interval in seconds, `None` = Off (the main
/// loop's checkpoint cadence reads this).
pub fn energy_interval() -> Option<u64> {
    let idx = ENERGY_IDX.load(core::sync::atomic::Ordering::Relaxed);
    settings_core::EnergyMemory::ALL
        .get(idx)
        .and_then(|&m| m.seconds())
}

/// r226: the journal's two-sector view of the board flash — a fresh
/// borrow per operation (the store keeps only cursor state, so the
/// flash stays shareable with the settings save and the console).
pub struct EnergyFlash<'a>(pub &'a mut Flash);

impl Storage for EnergyFlash<'_> {
    fn read(&mut self, sector: usize, offset: usize) -> u32 {
        let addr = ENERGY_SECTORS[sector] * flash::SECTOR_SIZE as u32 + offset as u32;
        // An error reads as non-blank garbage: the scan skips it, the
        // blank() checks fail, and nothing is ever written over it.
        self.0.read_u32le(addr).unwrap_or(0)
    }
    fn write(&mut self, sector: usize, offset: usize, words: &[u32]) -> bool {
        let addr = ENERGY_SECTORS[sector] * flash::SECTOR_SIZE as u32 + offset as u32;
        // One word per page-program call: every word address is 4-aligned
        // (record offsets are 60 B steps from 8), so no 4-byte program
        // ever crosses the W25Q's 256-B page wrap.
        for (i, word) in words.iter().enumerate() {
            let b = word.to_le_bytes();
            if self.0.page_program(addr + (i * 4) as u32, &b).is_err() {
                return false;
            }
        }
        true
    }
    fn erase(&mut self, sector: usize) -> bool {
        self.0.erase_sector(ENERGY_SECTORS[sector]).is_ok()
    }
}

/// r365: the settings ring's view of the board flash (sectors 0..17).
struct RingFlash<'a> {
    flash: &'a mut Flash,
    /// A read failed: what was read must not decide about an erase.
    failed: bool,
}

impl<'a> RingFlash<'a> {
    fn new(flash: &'a mut Flash) -> Self {
        Self { flash, failed: false }
    }
}

impl Storage for RingFlash<'_> {
    fn read(&mut self, sector: usize, offset: usize) -> u32 {
        let addr = sector as u32 * flash::SECTOR_SIZE as u32 + offset as u32;
        self.flash.read_u32le(addr).unwrap_or_else(|()| {
            self.failed = true;
            0
        })
    }
    fn write(&mut self, sector: usize, offset: usize, words: &[u32]) -> bool {
        let addr = sector as u32 * flash::SECTOR_SIZE as u32 + offset as u32;
        // 4-aligned words never cross a 256-byte page.
        !self.failed
            && words.iter().enumerate().all(|(i, word)| {
                self.flash.page_program(addr + (i * 4) as u32, &word.to_le_bytes()).is_ok()
            })
    }
    fn erase(&mut self, sector: usize) -> bool {
        !self.failed && self.flash.erase_sector(sector as u32).is_ok()
    }
}

/// r226: prepare the journal pair (before any protocol task runs).
pub fn prepare_energy(flash: &mut Flash) -> energy_store::Preparation {
    energy_store::prepare(&mut EnergyFlash(flash))
}

/// r226: recover the journal's cursor state (read-only).
pub fn open_energy(flash: &mut Flash) -> Option<energy_store::Store> {
    energy_store::Store::open(&mut EnergyFlash(flash))
}

/// The calibration the meter readings currently go through.
pub fn applied() -> Calibration {
    use core::sync::atomic::Ordering::Relaxed;
    Calibration {
        zero_ua: CAL_ZERO_UA.load(Relaxed),
        current_ppm: CAL_CURRENT_PPM.load(Relaxed),
        voltage_ppm: CAL_VOLTAGE_PPM.load(Relaxed),
        zero_uv: CAL_ZERO_UV.load(Relaxed),
    }
}

/// Make `cal` the calibration the meter readings go through.
pub fn store_cal(cal: Calibration) {
    use core::sync::atomic::Ordering::Relaxed;
    CAL_ZERO_UA.store(cal.zero_ua, Relaxed);
    CAL_CURRENT_PPM.store(cal.current_ppm, Relaxed);
    CAL_VOLTAGE_PPM.store(cal.voltage_ppm, Relaxed);
    CAL_ZERO_UV.store(cal.zero_uv, Relaxed);
}

/// The Settings screen's cycle order (r218: 1-2-5-10-Never, user spec).
pub const DIM_CHOICES: [u32; 5] = [1, 2, 5, 10, 0];

/// The DIM_CHOICES index of a stored minutes value (unknown → the
/// default's index, 1 minute).
pub fn sel_of(minutes: u32) -> usize {
    DIM_CHOICES
        .iter()
        .position(|&m| m == minutes)
        .unwrap_or(0)
}

/// Where the next record goes (sector index, byte offset in the
/// sector), `None` when no claimed sector has room, plus what the last
/// attempted save wrote (kws-x1's `saved`: updated before the write —
/// one attempt per change, a failed write is not retried, the values
/// stay applied in RAM).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Store {
    next: Option<(u32, usize)>,
    /// r365: the sector claimed last, `None` = empty store.
    newest: Option<usize>,
    /// r365: open() read the flash. Without that a save could take the store
    /// for empty and erase good settings, so it is refused.
    ready: bool,
    /// The stored dim word (0xFF = nothing stored yet — never a valid
    /// dim record) and the stored calibration.
    saved: (u32, Calibration),
}

fn log(line: &[u8]) {
    crate::pd_log(line);
}

/// Scan one claimed sector's records (one 4 KiB read, ~3 ms). Returns
/// the updated scan state (later records win, kws-x1's fold) and the
/// sector's first free slot, or `Err` when the flash could not be read.
fn scan(
    flash: &mut Flash,
    sector: u32,
    state: ScanState,
) -> Result<(ScanState, Option<(u32, usize)>), ()> {
    let mut buf = [0u8; flash::SECTOR_SIZE];
    flash.read_sector(sector, &mut buf)?;
    let words = buf
        .as_chunks::<8>().0.iter()
        .map(|pair| {
            (
                u32::from_le_bytes(pair[..4].try_into().unwrap()),
                u32::from_le_bytes(pair[4..].try_into().unwrap()),
            )
        })
        .skip(FIRST / 8);
    let end = FIRST + (flash::SECTOR_SIZE - FIRST) / RECORD * RECORD;
    let (state, slot) = scan_records(words, state, end);
    Ok((state, slot.map(|slot| (sector, slot))))
}

/// Open the store: JEDEC-gated, candidates scanned oldest-claimed
/// first (r365: the ring order, `settings_core::ring`). Applies the
/// loaded settings to their statics. Returns the store and the loaded dim value, `None` =
/// nothing stored.
pub fn open(flash: &mut Flash) -> (Store, Option<u32>) {
    let mut store = Store {
        next: None,
        newest: None,
        ready: false,
        saved: (0xFF, Calibration::default()),
    };
    match flash.read_jedec_id() {
        Ok(id) if id == flash::JEDEC_W25Q128 => {}
        _ => {
            log(b"[set] flash JEDEC FAIL\r\n");
            return (store, None);
        }
    }
    let mut view = RingFlash::new(flash);
    let claims = ring::claims(&mut view);
    if view.failed {
        log(b"[set] flash read FAIL\r\n");
        return (store, None);
    }
    store.newest = ring::newest(&claims);
    store.ready = true;
    // Only the newest sector takes records, so the last scan's slot counts.
    let mut state = ScanState::default();
    for sector in ring::oldest_first(&claims) {
        match scan(flash, sector as u32, state) {
            Ok(found) => (state, store.next) = found,
            Err(()) => {
                log(b"[set] flash read FAIL\r\n");
                store.ready = false;
            }
        }
    }
    let ScanState {
        dim,
        energy,
        passthrough,
        rec,
        tone_muted,
        boot,
        motion_wake_off,
        idle_screen_off,
        pc_link_k2,
        cal,
    } = state;
    BOOT.store(boot, core::sync::atomic::Ordering::Relaxed);
    MOTION_WAKE_OFF.store(motion_wake_off, core::sync::atomic::Ordering::Relaxed);
    IDLE_SCREEN_OFF.store(idle_screen_off, core::sync::atomic::Ordering::Relaxed);
    PC_LINK_K2.store(pc_link_k2, core::sync::atomic::Ordering::Relaxed);
    match dim {
        Some(minutes) => {
            DIM_MINUTES.store(minutes, core::sync::atomic::Ordering::Relaxed);
            if let Some(idx) = energy {
                ENERGY_IDX.store(idx, core::sync::atomic::Ordering::Relaxed);
            }
            PASSTHROUGH.store(passthrough, core::sync::atomic::Ordering::Relaxed);
            REC_IDX.store(rec.unwrap_or(0), core::sync::atomic::Ordering::Relaxed);
            TONE_MUTED.store(tone_muted, core::sync::atomic::Ordering::Relaxed);
            store_cal(cal.calibration());
            let mut d = [0u8; 40];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[set] stored dim=");
            n = crate::push_dec(&mut d, n, minutes);
            n = push_bytes(&mut d, n, b" min\r\n");
            log(&d[..n]);
            log_energy();
            log_passthrough();
            log_rec();
            log_tone();
            log_cal(b"[set] stored cal", cal.calibration());
            (
                Store {
                    saved: (
                        settings_word(
                            minutes,
                            energy.unwrap_or(0),
                            passthrough,
                            rec.unwrap_or(0),
                            tone_muted,
                        ) | extra_bits(),
                        cal.calibration(),
                    ),
                    ..store
                },
                Some(minutes),
            )
        }
        None => {
            // No dim record (kws-x1's scan folds every field
            // independently, so a calibration-only find still loads —
            // ours cannot exist today, save() always writes the dim
            // word, but the fold is honored anyway).
            log(b"[set] no stored settings (default dim=1)\r\n");
            if let Some(idx) = energy {
                ENERGY_IDX.store(idx, core::sync::atomic::Ordering::Relaxed);
                log_energy();
            }
            PASSTHROUGH.store(passthrough, core::sync::atomic::Ordering::Relaxed);
            REC_IDX.store(rec.unwrap_or(0), core::sync::atomic::Ordering::Relaxed);
            TONE_MUTED.store(tone_muted, core::sync::atomic::Ordering::Relaxed);
            log_passthrough();
            log_rec();
            log_tone();
            if cal.any() {
                store_cal(cal.calibration());
                log_cal(b"[set] stored cal", cal.calibration());
            }
            (
                Store {
                    saved: (0xFF, cal.calibration()),
                    ..store
                },
                None,
            )
        }
    }
}

/// r233: log the applied passthrough flag (the boot evidence — without
/// it a passthrough boot is indistinguishable from a dead sniffer).
fn log_passthrough() {
    let on = PASSTHROUGH.load(core::sync::atomic::Ordering::Relaxed);
    let mut d = [0u8; 32];
    let mut n = 0;
    n = push_bytes(&mut d, n, b"[set] pd pass=");
    let label: &[u8] = if on { b"ON" } else { b"OFF" };
    n = push_bytes(&mut d, n, label);
    for &b in b"
" {
        n = push_byte(&mut d, n, b);
    }
    log(&d[..n]);
}

/// r253: log the applied button click (the boot evidence — the row's
/// saved value is otherwise invisible in the log). Pub(crate): the
/// main loop's console 'bt' arm reports its save through it.
pub(crate) fn log_tone() {
    let muted = TONE_MUTED.load(core::sync::atomic::Ordering::Relaxed);
    let mut d = [0u8; 32];
    let mut n = 0;
    n = push_bytes(&mut d, n, b"[set] button tone=");
    let label: &[u8] = if muted { b"OFF" } else { b"ON" };
    n = push_bytes(&mut d, n, label);
    n = push_bytes(&mut d, n, b"\r\n");
    log(&d[..n]);
}

/// r239: log the applied REC interval (the boot evidence — without it
/// a fresh recording's interval choice is invisible in the log).
fn log_rec() {
    let idx = REC_IDX.load(core::sync::atomic::Ordering::Relaxed);
    let seconds = settings_core::REC_INTERVALS.get(idx).copied().unwrap_or(1);
    let mut d = [0u8; 32];
    let mut n = 0;
    n = push_bytes(&mut d, n, b"[set] rec int=");
    n = crate::push_dec(&mut d, n, seconds);
    for &b in b"s
" {
        n = push_byte(&mut d, n, b);
    }
    log(&d[..n]);
}

/// r226: log the applied energy checkpoint interval.
fn log_energy() {
    let idx = ENERGY_IDX.load(core::sync::atomic::Ordering::Relaxed);
    let label = settings_core::EnergyMemory::ALL
        .get(idx)
        .map(|&m| m.label())
        .unwrap_or("OFF");
    let mut d = [0u8; 32];
    let mut n = 0;
    n = push_bytes(&mut d, n, b"[set] energy ");
    n = push_bytes(&mut d, n, label.as_bytes());
    n = push_bytes(&mut d, n, b"\r\n");
    log(&d[..n]);
}

/// Log a calibration's fields after `prefix` (b"[set] stored cal" /
/// b"[cal] applied"): z= µA, c=/v= ppm. Every field logs — a zero
/// field is a real zero, not a missing one.
fn log_cal(prefix: &[u8], cal: Calibration) {
    let mut d = [0u8; 64];
    let mut n = 0;
    n = push_bytes(&mut d, n, prefix);
    for (label, value) in [
        (&b" z="[..], i64::from(cal.zero_ua)),
        (&b" c="[..], i64::from(cal.current_ppm)),
        (&b" v="[..], i64::from(cal.voltage_ppm)),
        (&b" zv="[..], i64::from(cal.zero_uv)),
    ] {
        n = push_bytes(&mut d, n, label);
        if value < 0 {
            n = push_byte(&mut d, n, b'-');
        }
        n = crate::push_dec(&mut d, n, value.unsigned_abs() as u32);
    }
    n = push_bytes(&mut d, n, b"\r\n");
    log(&d[..n]);
}

/// The store's full record set: the settings word (every flag and
/// field, r253 included), then the calibration's one record per field
/// (kws-x1's records[..] shape — a newly claimed sector starts with all
/// of them, so it never depends on older ones).
fn record_set(
    minutes: u32,
    energy_idx: usize,
    passthrough: bool,
    rec_idx: usize,
    tone_muted: bool,
    cal: Calibration,
) -> [u32; 1 + FIELDS] {
    let mut records = [0u32; 1 + FIELDS];
    records[0] = settings_word(minutes, energy_idx, passthrough, rec_idx, tone_muted)
        | extra_bits();
    records[1..].copy_from_slice(&cal.records());
    records
}

/// Save the settings word (every flag and field) and the calibration
/// (append only the changed records unless the store is full — then a
/// new sector is claimed with the FULL record set, kws-x1's save).
/// Every outcome logs — no silent failure branches. The values are
/// applied to their statics BEFORE the write (kws-x1: one attempt per
/// change, a failed write is not retried, the values stay in RAM).
pub fn save(
    flash: &mut Flash,
    store: &mut Store,
    minutes: u32,
    energy_idx: usize,
    passthrough: bool,
    rec_idx: usize,
    tone_muted: bool,
    cal: Calibration,
) {
    // Validation only: the record itself is built by settings_word below.
    if dim_minutes_to_record(minutes).is_none() {
        log(b"[set] save refused (bad value)\r\n");
        return;
    }
    let word = settings_word(minutes, energy_idx, passthrough, rec_idx, tone_muted)
        | extra_bits();
    if word == store.saved.0 && cal == store.saved.1 {
        return;
    }
    // Only the changed records append (kws-x1's `changed` fold: the
    // dim word if it changed, all FIELDS calibration records if the
    // calibration as a whole changed) — compared against the OLD saved
    // set, which updates only after the fold.
    let records = record_set(minutes, energy_idx, passthrough, rec_idx, tone_muted, cal);
    let mut changed = [0u32; 1 + FIELDS];
    let mut count = 0;
    for (record, keep) in records.iter().zip(
        [word != store.saved.0]
            .into_iter()
            .chain([cal != store.saved.1; FIELDS]),
    ) {
        if keep {
            changed[count] = *record;
            count += 1;
        }
    }
    let changed = &changed[..count];
    DIM_MINUTES.store(minutes, core::sync::atomic::Ordering::Relaxed);
    ENERGY_IDX.store(energy_idx, core::sync::atomic::Ordering::Relaxed);
    PASSTHROUGH.store(passthrough, core::sync::atomic::Ordering::Relaxed);
    REC_IDX.store(rec_idx, core::sync::atomic::Ordering::Relaxed);
    TONE_MUTED.store(tone_muted, core::sync::atomic::Ordering::Relaxed);
    store_cal(cal);
    store.saved = (word, cal);
    let result = match store.next {
        Some((sector, slot)) if store.ready && slot + RECORD * changed.len() <= flash::SECTOR_SIZE => {
            write_records(flash, sector, slot, changed).map(|slot| (sector, slot))
        }
        // A new sector, starting with the FULL record set.
        _ => claim_next(flash, store, &records),
    };
    match result {
        Ok((sector, slot)) => {
            store.next = (slot + RECORD <= flash::SECTOR_SIZE).then_some((sector, slot));
            store.newest = Some(sector as usize);
            let mut d = [0u8; 56];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[set] dim=");
            n = crate::push_dec(&mut d, n, minutes);
            n = push_bytes(&mut d, n, b" EN=");
            for &b in settings_core::EnergyMemory::ALL
                .get(energy_idx)
                .map(|&m| m.label())
                .unwrap_or("OFF")
                .as_bytes()
            {
                n = push_byte(&mut d, n, b);
            }
            n = push_bytes(&mut d, n, b" saved s=");
            n = crate::push_dec(&mut d, n, sector);
            n = push_bytes(&mut d, n, b"\r\n");
            log(&d[..n]);
            log_cal(b"[set] cal", cal);
        }
        Err(()) => {
            log(b"[set] save FAIL (claim or write)\r\n");
        }
    }
}

/// Write `[word, !word]` pairs from `records` starting at `slot`;
/// returns the slot past the last record. A failed write stops the
/// sequence (the slot still advances past a partly-programmed pair on
/// the next claim — kws-x1's note).
fn write_records(
    flash: &mut Flash,
    sector: u32,
    slot: usize,
    records: &[u32],
) -> Result<usize, ()> {
    let mut slot = slot;
    for &record in records {
        let mut pair = [0u8; RECORD];
        pair[..4].copy_from_slice(&record.to_le_bytes());
        pair[4..].copy_from_slice(&(!record).to_le_bytes());
        flash.page_program(sector * flash::SECTOR_SIZE as u32 + slot as u32, &pair)?;
        slot += RECORD;
    }
    Ok(slot)
}

/// Fill the current claimed sector's tail with FILLER pairs (kws-x1's
/// invariant: only the newest claimed sector has room; older builds rely on
/// it), then claim the ring's next sector with `records` in it. Returns the
/// new (sector, next slot).
fn claim_next(
    flash: &mut Flash,
    store: &mut Store,
    records: &[u32],
) -> Result<(u32, usize), ()> {
    if !store.ready {
        return Err(());
    }
    if let Some((sector, mut slot)) = store.next {
        // The FILLER pair (0, 0): the check word is not the complement.
        while slot + RECORD <= flash::SECTOR_SIZE {
            let addr = sector * flash::SECTOR_SIZE as u32 + slot as u32;
            flash.page_program(addr, &[FILLER as u8; RECORD])?;
            slot += RECORD;
        }
    }
    let (sector, slot) =
        ring::claim(&mut RingFlash::new(flash), store.newest, records).ok_or(())?;
    Ok((sector as u32, slot))
}
