//! QC trigger task (r189 QC2.0, r196 QC3.0 continuous): drives the data
//! lines through the DAC board layer (dac.rs), verifies the driven
//! levels with the PA2/PA3 ADC taps, and follows the output on the
//! TPA626 bus voltage the main loop publishes. The protocol state
//! machines are the vendored qc-protocol crate (pure logic,
//! host-tested); this file is the board layer.
//!
//! kws-x1 parity: firmware/src/qc_drive.rs is the reference consumer —
//! the state shapes mirror its Off/Releasing/Entering/Active/Stepping
//! flow minus the capability probe. Entry is guarded the same way: only
//! from a measured ~5 V output with the PD stack idle. Every transition
//! logs a [qc] line — no silent branches.
//!
//! Two screens share this task: the QC2 screen commits Fixed voltages,
//! the QC3 screen commits a Continuous target (mV). The mode rides with
//! the commit (MODE stored before COMMIT), and a commit from the other
//! screen switches flows mid-session — Fixed→Continuous enters stepping
//! from the current output; Continuous→Fixed drives the 5 V pair held
//! (which exits continuous mode) and re-requests after the settle.
//!
//! Coordination (the pd_task convention): atomics + the executor only.
//! No I2C here — the main loop's meter read publishes VBUS_MV.

use crate::console::{push_bytes, push_crlf};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicU16, Ordering};
use embassy_time::{block_for, Duration, Instant, Timer};
use qc_protocol::detect::{Follow, Outcome};
use qc_protocol::qc2::{Failure, Handshake, Level, Progress, Session, Voltage, REQUEST_SETTLE_MS};
use qc_protocol::qc3::{self, Continuous, Step, Verdict, Verify};
use single_wire_protocols::afc::{self, Voltage as AfcVoltage};
use trigger_core::single_wire::{self as sw, Failure as SwFailure, Kind as SwKind, Phase as SwPhase};

use crate::adc;
use crate::afc_phy::DmWire;
use crate::dac::{self, Line};

/// r314: the UFCS trigger's board flow (handshake, UART, session).
mod ufcs;
/// r367: the DETECTION screen's run.
pub mod detect;

// --- UI-facing state (atomics only) ---

/// Selected QC2 target: an index into Voltage::ALL (0 = V5 .. 3 = V20).
/// Default 9 V — the reason the QC2 screen exists.
pub static TARGET: AtomicU8 = AtomicU8::new(1);
/// r336: the QC2 level the charger holds (mV), valid in STATE 3. Apart from
/// TARGET, which LEFT/RIGHT move before OK: the QC2 page's ACTIVE badge and
/// the overview's badge read this. r338: the output's level, so a request
/// the charger ignores is not shown as held.
pub static QC2_SET_MV: AtomicU16 = AtomicU16::new(0);
/// r337: the target a live QC3 session works toward (mV), valid in STATE 5.
/// Apart from M3_TARGET, which LEFT/RIGHT move before OK.
pub static QC3_REQ_MV: AtomicU16 = AtomicU16::new(0);
/// Selected QC3 target in mV (the QC3 screen cycles it in 200 mV steps,
/// clamped to qc3::MIN_MV..=20000).
pub static M3_TARGET: AtomicU16 = AtomicU16::new(9000);
/// r198: the AFC screen's PENDING request in mV — one of AFC_TARGETS_MV
/// (r252: 5000, 9000 or 12000; 5 V is the stop/restore).
pub static AFC_TARGET: AtomicU16 = AtomicU16::new(9000);
/// r252: the output a live AFC session is HOLDING (mV; 0 = none).
/// Published apart from the pending request because LEFT/RIGHT may move the
/// pending one while the session holds its own; the AFC screen's ACTIVE
/// badge and the overview's badge read this. r339: the output's level, so a
/// request the charger ignores is not shown as held.
pub static AFC_SET_MV: AtomicU16 = AtomicU16::new(0);
/// r257: the highest D− level (mV) the last AFC detection exchange saw
/// in its receive windows (0 = no exchange yet). The AFC screen prints it
/// on a FAIL row, so a failure is diagnosable without the console.
pub static AFC_RX_PEAK_MV: AtomicU16 = AtomicU16::new(0);
pub static COMMIT: AtomicBool = AtomicBool::new(false);
/// TPA626 bus voltage in mV, published by the main loop's meter read.
pub static VBUS_MV: AtomicU16 = AtomicU16::new(0);
/// r221: the last meter read's RAW registers (Bus Voltage, Current) and
/// whether the read succeeded — the calibration screen's live rows read
/// them (calibration applies at draw time, the wizard's pending one).
/// The protocol paths (VBUS_MV here, pd_phy) stay RAW: kws-x1's
/// calibration is display-path only.
pub static METER_BUS_RAW: AtomicU16 = AtomicU16::new(0);
pub static METER_CUR_RAW: AtomicU16 = AtomicU16::new(0);
pub static METER_FRESH: AtomicBool = AtomicBool::new(false);
/// Measured line taps in mV (PA3 = D+, PA2 = D−), for the QC screens.
pub static DP_MV: AtomicU16 = AtomicU16::new(0);
pub static DM_MV: AtomicU16 = AtomicU16::new(0);
/// 0 Off, 1 Releasing, 2 Entering, 3 Active (fixed), 4 Failed,
/// 5 Stepping (continuous), 6 Exiting (leaving continuous).
pub static STATE: AtomicU8 = AtomicU8::new(0);
/// 0 none, 1 Waiting, 2 Followed, 3 Ignored.
pub static OUTCOME: AtomicU8 = AtomicU8::new(0);
/// 0 none, 1 NotDcp, 2 NoEntry, 3 AFC silent, 4 AFC wire damage,
/// 5 no VBUS in the entry window, 6 a PD session owns the lines (r257),
/// 7 AFC refused; r269 FCP/SCP: 8 not FCP, 9 neither SCP nor FCP, 10 the
/// FCP level is not offered, 11 protection/watchdog, 12 readback, 13 no
/// valid setpoint.
pub static FAILURE: AtomicU8 = AtomicU8::new(0);
/// The continuous-mode set point in mV (the crate's own count), for the
/// QC3 screen.
pub static SET_MV: AtomicU16 = AtomicU16::new(0);

// --- r269: Huawei FCP / SCP (trigger_core::single_wire on the AFC PHY) ---

/// The FCP screen's pending request in mV: one of FCP_TARGETS_MV (5 V is
/// the stop/restore). Matched to the adapter's listed levels within
/// trigger_core::single_wire::FCP_MATCH_MV (a 5.2 V level serves 5 V).
pub static FCP_TARGET: AtomicU16 = AtomicU16::new(9000);
/// The SCP screen's pending setpoint in mV (100 mV steps on the screen;
/// the adapter's own step snaps it). 5000 is the stop/restore.
pub static SCP_TARGET: AtomicU16 = AtomicU16::new(9000);
/// The voltage a live FCP/SCP session holds (0 = no verdict yet) and, for
/// SCP, the requested current limit (0 for FCP). r339: the voltage is the
/// output's, so a request the adapter ignores is not shown as held.
pub static SW_SET_MV: AtomicU16 = AtomicU16::new(0);
pub static SW_SET_MA: AtomicU16 = AtomicU16::new(0);
/// The live SCP request fell back to FCP (an FCP-only adapter, or SCP
/// without usable ratings).
pub static SW_FELL_BACK: AtomicBool = AtomicBool::new(false);
/// The setpoint's writes are done (keepalive phase) vs. still queued.
pub static SW_WRITTEN: AtomicBool = AtomicBool::new(false);
/// The last FCP detection: listed levels (mV, 0 = none) and rated power.
pub static FCP_LEVELS: [AtomicU16; 3] = [AtomicU16::new(0), AtomicU16::new(0), AtomicU16::new(0)];
pub static FCP_POWER_MW: AtomicU32 = AtomicU32::new(0);
/// The last SCP detection's usable range (0 = unknown): min/max mV, the
/// voltage step and the rated maximum current.
pub static SCP_MIN_MV: AtomicU16 = AtomicU16::new(0);
pub static SCP_MAX_MV: AtomicU16 = AtomicU16::new(0);
pub static SCP_STEP_MV: AtomicU16 = AtomicU16::new(0);
pub static SCP_MAX_MA: AtomicU16 = AtomicU16::new(0);
/// r269 bench experiment (console `Fd` toggles): hold D+ at the draft
/// standard's VDP_SRC_SCP (2.8 V, kws-x1's SCP/FCP level) during the
/// FCP/SCP exchange instead of Huawei sc8545's BC1.2 0.6 V. Off by
/// default; for an adapter that stays SILENT at 0.6 V.
pub static SW_DP_SCP: AtomicBool = AtomicBool::new(false);
/// r270: the SCP detection line was logged for this run.
static SW_SCP_LOGGED: AtomicBool = AtomicBool::new(false);
/// r270: this run's previous tick (ms, 0 = none) and longest tick gap.
static SW_LAST_TICK: AtomicU32 = AtomicU32::new(0);
pub static SW_MAX_GAP: AtomicU32 = AtomicU32::new(0);
// --- r314: UFCS (trigger_core::ufcs over USART2 on the D+/D- taps) ---

/// The UFCS screen's pending target in mV (100 mV steps on the screen; the
/// mode's own step snaps the request). 0 = stop (Exit_UFCS_Mode).
pub static UFCS_TARGET: AtomicU16 = AtomicU16::new(9000);
/// The last session's capabilities: mode count, overall voltage range
/// and highest current (0 = not read yet).
pub static UFCS_MODES: AtomicU8 = AtomicU8::new(0);
pub static UFCS_MIN_MV: AtomicU16 = AtomicU16::new(0);
pub static UFCS_MAX_MV: AtomicU16 = AtomicU16::new(0);
pub static UFCS_MAX_MA: AtomicU16 = AtomicU16::new(0);
/// The voltage held (0 = no verdict yet; r339: the output's, as SW_SET_MV)
/// and the current the source confirmed with Power_Ready.
pub static UFCS_SET_MV: AtomicU16 = AtomicU16::new(0);
pub static UFCS_SET_MA: AtomicU16 = AtomicU16::new(0);
/// The last request's other outcome: 0 none, 1 refused (reason in
/// UFCS_REASON), 2 not offered (outside every mode).
pub static UFCS_NOTE: AtomicU8 = AtomicU8::new(0);
/// r314: a UFCS exchange is in flight (ufcs::Ufcs::exchanging): the main
/// loop holds its blocking LCD draws until it clears. Bench: with the UFCS
/// page on screen its redraws starved this task, our ACK of Accept came
/// too late, the charger resent Accept and soft-reset (FAIL NO PWR RDY).
pub static UFCS_EXCHANGE: AtomicBool = AtomicBool::new(false);
pub static UFCS_REASON: AtomicU8 = AtomicU8::new(0);
/// Bench knob (console `Um<n>`): the mode number Requests carry (0 = the
/// target's own mode).
pub static UFCS_MODE_OVERRIDE: AtomicU8 = AtomicU8::new(0);
/// The UFCS screen's step.
pub const UFCS_UI_STEP_MV: u16 = 100;
/// The UFCS screen's range before a source's capabilities are known
/// (T/TAF 083's 5 V..20 V tiers: 3.4-21 V).
pub const UFCS_UI_MIN_MV: u16 = 3_400;
pub const UFCS_UI_MAX_MV: u16 = 21_000;
/// STATE value of a live UFCS session (ufcs.rs; 10 = detecting).
pub const STATE_UFCS: u8 = ufcs::STATE_UFCS;

/// The FCP rows (5 V = the stop/restore).
pub const FCP_TARGETS_MV: [u16; 3] = [5000, 9000, 12000];
/// The SCP screen's target range and step before an adapter's ratings
/// are known (trigger_core's envelope).
pub const SCP_UI_STEP_MV: u16 = 100;

const STATE_OFF: u8 = 0;
const STATE_RELEASING: u8 = 1;
const STATE_ENTERING: u8 = 2;
const STATE_ACTIVE: u8 = 3;
const STATE_FAILED: u8 = 4;
const STATE_STEPPING: u8 = 5;
/// r198: AFC states — the wire detection exchange, then the session.
const STATE_AFC_DETECT: u8 = 6;
const STATE_AFC: u8 = 7;
/// r269: FCP/SCP states - the entry settle and register detection, then
/// a session (setting or holding, with keepalive refreshes).
const STATE_SW_DETECT: u8 = 8;
const STATE_SW: u8 = 9;

/// The selectable QC2 targets in cycle order (5 V = the stop/restore).
pub const TARGETS_MV: [u16; 4] = [5000, 9000, 12000, 20000];
/// The selectable AFC requests in cycle order (5 V = the stop/restore).
/// r252: 12 V is an fnb58 EXTENSION — the reference driver, kws-x1 and the
/// pinned crate revision carry only 5 V and 9 V. Its byte is derived from
/// the AFC V_I_Byte layout (vendor/single-wire-protocols src/afc.rs, the
/// module docs). r291: the byte is 0x79 (12 V / 2.1 A) — the only 12 V
/// byte a bench Samsung AFC adapter answered (console 'ar' scan,
/// 2026-12-06); the earlier 0x75 got silence after the slave ping. A
/// 9 V-only adapter fails NOT OFFERED (it lists) or REFUSED (silence).
pub const AFC_TARGETS_MV: [u16; 3] = [5000, 9000, 12000];
/// The QC3 target range (the crate floors stepping at qc3::MIN_MV).
pub const M3_MIN_MV: u16 = 3600;
pub const M3_MAX_MV: u16 = 20_000;

/// Cycle [`TARGET`] one step in `dir` (+1 right / −1 left), wraparound.
/// Returns the new target in mV for the console line.
pub fn cycle_target(dir: i16) -> u16 {
    let current = TARGET.load(Ordering::Relaxed) as usize % TARGETS_MV.len();
    let next = (current as i16 + dir).rem_euclid(TARGETS_MV.len() as i16) as usize;
    TARGET.store(next as u8, Ordering::Relaxed);
    TARGETS_MV[next]
}

/// Cycle the QC3 target by one 200 mV step in `dir`, clamped to the
/// range. Returns the new target in mV for the console line.
pub fn cycle_m3_target(dir: i16) -> u16 {
    let step = i32::from(qc_protocol::qc3::STEP_MV) * i32::from(dir);
    let next = (i32::from(M3_TARGET.load(Ordering::Relaxed)) + step)
        .clamp(i32::from(M3_MIN_MV), i32::from(M3_MAX_MV));
    let next = next as u16;
    M3_TARGET.store(next, Ordering::Relaxed);
    next
}

/// The QC2 screen's OK in selection mode: a fixed-voltage request.
pub fn commit_fixed() {
    MODE.store(MODE_FIXED, Ordering::Relaxed);
    COMMIT.store(true, Ordering::Relaxed);
}

/// The QC3 screen's OK in selection mode: a continuous-mode target.
pub fn commit_continuous() {
    MODE.store(MODE_CONTINUOUS, Ordering::Relaxed);
    COMMIT.store(true, Ordering::Relaxed);
}

/// r198: the AFC screen's target cycle. r252: one step in `dir` through
/// AFC_TARGETS_MV with wraparound (QC2's cycle_target — the two-request
/// toggle ignored the direction). Returns the new target in mV for the
/// console line.
pub fn cycle_afc_target(dir: i16) -> u16 {
    let current = AFC_TARGET.load(Ordering::Relaxed);
    let index = AFC_TARGETS_MV
        .iter()
        .position(|&mv| mv == current)
        .unwrap_or(1);
    let next = (index as i16 + dir).rem_euclid(AFC_TARGETS_MV.len() as i16) as usize;
    let next = AFC_TARGETS_MV[next];
    AFC_TARGET.store(next, Ordering::Relaxed);
    next
}

/// r211: direct AFC entry — skip the QC2 DCP handshake (plain D+ 0.6 V,
/// the Samsung reference phone's BC1.2-shaped start). A QC+AFC combo
/// charger parked in HVDCP-listen by our handshake may never look at
/// AFC pings; this is the A/B experiment.
pub static AFC_DIRECT: AtomicBool = AtomicBool::new(false);

/// r214: console 'ap' — after the next DCP entry, sweep master-ping
/// widths on D− and report whether the adapter ever answers (afc_phy's
/// ping_sweep). The request rides a normal AFC commit.
pub static PING_SWEEP: AtomicBool = AtomicBool::new(false);

/// r291 diagnostic (console 'ar', then an AFC commit such as A12): the
/// commit runs afc::probe instead of the request - the target's byte, all
/// 16 bytes with its voltage nibble, then 0x46 for comparison - each
/// logging every D- edge for 50 ms after the post-request master ping
/// (`[afc] probe 0x79 stage=2 n=15 start=H edges: -8 +499 ...`, µs; an
/// answered byte shows the slave ping, the reply data and the closing
/// ping). Single exchanges: the output stays at 5 V.
pub static AFC_PROBE: AtomicBool = AtomicBool::new(false);

fn afc_probe(byte: u8) {
    let mut list = [0u8; 18];
    list[0] = byte;
    for (i, slot) in list[1..17].iter_mut().enumerate() {
        *slot = (byte & 0xf0) + i as u8;
    }
    list[17] = 0x46;
    for &b in &list {
        let mut edges = [0u32; 160];
        let mut phy = DmWire::new();
        let r = crate::afc_phy::masked(|| afc::probe(&mut phy, b, 50_000, &mut edges));
        let mut d = [0u8; 1400];
        let mut n = 0;
        let put = |d: &mut [u8; 1400], n: &mut usize, s: &[u8]| {
            *n = push_bytes(d, *n, s);
        };
        put(&mut d, &mut n, b"[afc] probe 0x");
        n = crate::push_hex8(&mut d, n, u32::from(b));
        match r {
            Ok((stage, count, first)) => {
                put(&mut d, &mut n, b" stage=");
                n = crate::push_dec(&mut d, n, u32::from(stage));
                put(&mut d, &mut n, b" n=");
                n = crate::push_dec(&mut d, n, count as u32);
                put(&mut d, &mut n, if first { b" start=H" } else { b" start=L" });
                put(&mut d, &mut n, b" edges:");
                let mut level = first;
                for &e in edges.iter().take(count.min(edges.len())) {
                    level = !level;
                    put(&mut d, &mut n, if level { b" +" } else { b" -" });
                    n = crate::push_dec(&mut d, n, e);
                }
            }
            Err(e) => {
                put(&mut d, &mut n, b" err=");
                n = crate::push_dec(&mut d, n, u32::from(failure_code(e)));
            }
        }
        put(&mut d, &mut n, b"\r\n");
        log(&d[..n]);
        // Let the adapter finish and settle before the next probe.
        let t = crate::afc_phy::now_cycles();
        while crate::afc_phy::now_cycles().wrapping_sub(t) < 192 * 100_000 {}
    }
}

/// The AFC screen's OK in selection mode: a single-wire AFC request.
pub fn commit_afc() {
    MODE.store(MODE_AFC, Ordering::Relaxed);
    COMMIT.store(true, Ordering::Relaxed);
}

/// r211: the direct-entry variant (console 'ad', and the automatic
/// one-shot retry after a handshake-path SILENT).
pub fn commit_afc_direct() {
    AFC_DIRECT.store(true, Ordering::Relaxed);
    commit_afc();
}

/// r269: the FCP screen's row cycle (AFC's shape).
pub fn cycle_fcp_target(dir: i16) -> u16 {
    let current = FCP_TARGET.load(Ordering::Relaxed);
    let index = FCP_TARGETS_MV
        .iter()
        .position(|&mv| mv == current)
        .unwrap_or(1);
    let next = (index as i16 + dir).rem_euclid(FCP_TARGETS_MV.len() as i16) as usize;
    let next = FCP_TARGETS_MV[next];
    FCP_TARGET.store(next, Ordering::Relaxed);
    next
}

/// r269: the SCP screen's target, one SCP_UI_STEP_MV step in `dir`,
/// clamped to the detected range (or the tester's envelope before one).
pub fn cycle_scp_target(dir: i16) -> u16 {
    let (lo, hi) = scp_ui_range();
    let next = (i32::from(SCP_TARGET.load(Ordering::Relaxed))
        + i32::from(SCP_UI_STEP_MV) * i32::from(dir))
    .clamp(i32::from(lo), i32::from(hi)) as u16;
    SCP_TARGET.store(next, Ordering::Relaxed);
    next
}

/// r269: the SCP screen's selectable range: the detected adapter's range
/// when known, else trigger_core's envelope.
pub fn scp_ui_range() -> (u16, u16) {
    let lo = SCP_MIN_MV.load(Ordering::Relaxed);
    let hi = SCP_MAX_MV.load(Ordering::Relaxed);
    if lo != 0 && hi >= lo {
        // 5000 (the stop) stays reachable below a higher adapter floor.
        (lo.min(5000), hi)
    } else {
        (sw::SCP_MIN_MV, sw::SCP_MAX_MV)
    }
}

/// r314: the UFCS screen's selectable range: the source's when known.
pub fn ufcs_ui_range() -> (u16, u16) {
    let lo = UFCS_MIN_MV.load(Ordering::Relaxed);
    let hi = UFCS_MAX_MV.load(Ordering::Relaxed);
    if lo != 0 && hi >= lo {
        (lo, hi)
    } else {
        (UFCS_UI_MIN_MV, UFCS_UI_MAX_MV)
    }
}

/// r314: the UFCS screen's target, one UFCS_UI_STEP_MV step in `dir`,
/// clamped to the range; one step below the range is 0 = STOP.
pub fn cycle_ufcs_target(dir: i16) -> u16 {
    let (lo, hi) = ufcs_ui_range();
    let cur = UFCS_TARGET.load(Ordering::Relaxed);
    let next = if cur == 0 {
        if dir > 0 { lo } else { 0 }
    } else {
        let v = i32::from(cur) + i32::from(UFCS_UI_STEP_MV) * i32::from(dir);
        if v < i32::from(lo) {
            if cur > lo { lo } else { 0 }
        } else {
            v.min(i32::from(hi)) as u16
        }
    };
    UFCS_TARGET.store(next, Ordering::Relaxed);
    next
}

/// r314: the UFCS screen's OK.
pub fn commit_ufcs() {
    MODE.store(MODE_UFCS, Ordering::Relaxed);
    COMMIT.store(true, Ordering::Relaxed);
}

/// r269: the FCP screen's OK.
pub fn commit_fcp() {
    MODE.store(MODE_FCP, Ordering::Relaxed);
    COMMIT.store(true, Ordering::Relaxed);
}

/// r269: the SCP screen's OK.
pub fn commit_scp() {
    MODE.store(MODE_SCP, Ordering::Relaxed);
    COMMIT.store(true, Ordering::Relaxed);
}

fn log(line: &[u8]) {
    crate::pd_log(line);
}

/// kws-x1's DEFAULT_VBUS_MV guard (single_wire_drive/status.rs): QC is
/// only entered from a measured plain-5 V output.
const ENTRY_VBUS_WINDOW: core::ops::RangeInclusive<u32> = 4500..=5500;
/// Release settle before the handshake starts (kws-x1 RELEASE_MS).
const RELEASE_MS: u64 = 100;
/// r314: State::Rearming — the least time the lines stay released after a
/// QC session before a new entry, and the longest wait for VBUS to come
/// back into ENTRY_VBUS_WINDOW.
const REARM_MIN_MS: u64 = 300;
const REARM_MAX_MS: u64 = 2_000;
/// r198: kws-x1's DP_SETTLE_MS — the charger needs D+ stable at the AFC
/// data level before the wire exchange.
const DP_SETTLE_MS: u64 = 80;
/// r336: longest wait (ms) for a settled output when QC3 starts from a QC2
/// level; then the last reading counts.
const COUNT_MAX_MS: u64 = 3_000;
/// r338: how far the output may read from a QC2 level and still be at it.
const LEVEL_TOLERANCE_MV: u16 = 1_000;

fn now_ms() -> u64 {
    Instant::now().as_millis()
}

/// Lines released (the charger's own dividers own the lines again).
fn release_lines() {
    dac::drive(Line::Dp, None);
    dac::drive(Line::Dm, None);
}

fn release_lines_logged() {
    release_lines();
    log(b"[qc] lines released\r\n");
}

fn log_dec(prefix: &[u8], values: &[u32], infixes: &[&[u8]]) {
    let mut d = [0u8; 96];
    let mut n = 0;
    n = push_bytes(&mut d, n, prefix);
    for (i, v) in values.iter().enumerate() {
        n = crate::push_dec(&mut d, n, *v);
        n = push_bytes(&mut d, n, infixes[i]);
    }
    log(&d[..n]);
}

// --- commit plumbing (mode rides with the commit) ---

const MODE_FIXED: u8 = 0;
const MODE_CONTINUOUS: u8 = 1;
const MODE_AFC: u8 = 2;
/// r269: Huawei FCP / SCP.
pub const MODE_FCP: u8 = 3;
pub const MODE_SCP: u8 = 4;
/// r314: UFCS.
pub const MODE_UFCS: u8 = 5;
/// r224: which trigger owns the protocol-strip badge while a QC/AFC
/// session is live (the overview reads it when STATE is Active/
/// Stepping). Stored by every commit path before COMMIT.
pub static MODE: AtomicU8 = AtomicU8::new(MODE_FIXED);

/// r224: session peaks (kws-x1's meter.peaks — the overview's MAX
/// card). Millivolts / milliamps / milliwatts, the last two as
/// magnitudes: the meter works in either direction (r355: power too).
pub static PEAK_MV: AtomicU32 = AtomicU32::new(0);
pub static PEAK_UA: AtomicU32 = AtomicU32::new(0);
pub static PEAK_MW: AtomicU32 = AtomicU32::new(0);

/// Fold one calibrated meter sample into the peaks.
pub fn observe_peak(mv: u32, ua: i32, mw: i32) {
    let mva = ua.unsigned_abs();
    if mv > PEAK_MV.load(Ordering::Relaxed) {
        PEAK_MV.store(mv, Ordering::Relaxed);
    }
    if mva > PEAK_UA.load(Ordering::Relaxed) {
        PEAK_UA.store(mva, Ordering::Relaxed);
    }
    let mwa = mw.unsigned_abs();
    if mwa > PEAK_MW.load(Ordering::Relaxed) {
        PEAK_MW.store(mwa, Ordering::Relaxed);
    }
}

/// Reset the peaks (kws-x1's long-OK reset; the FNB58's plain OK on
/// the overview screen).
pub fn reset_peaks() {
    PEAK_MV.store(0, Ordering::Relaxed);
    PEAK_UA.store(0, Ordering::Relaxed);
    PEAK_MW.store(0, Ordering::Relaxed);
}

/// What the handshake is FOR, captured at the starting commit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Request {
    Fixed(Voltage),
    Continuous(u16),
    /// r198: an AFC single-wire request (one of AFC_TARGETS_MV).
    Afc(u16),
    /// r269: a Huawei FCP request (one of FCP_TARGETS_MV) and an SCP
    /// setpoint (mV); 5000 is each one's stop/restore.
    Fcp(u16),
    Scp(u16),
    /// r314: a UFCS target (mV); 0 = Exit_UFCS_Mode.
    Ufcs(u16),
}

fn request_from_statics() -> Request {
    match MODE.load(Ordering::Relaxed) {
        MODE_CONTINUOUS => Request::Continuous(M3_TARGET.load(Ordering::Relaxed)),
        MODE_AFC => Request::Afc(AFC_TARGET.load(Ordering::Relaxed)),
        MODE_FCP => Request::Fcp(FCP_TARGET.load(Ordering::Relaxed)),
        MODE_SCP => Request::Scp(SCP_TARGET.load(Ordering::Relaxed)),
        MODE_UFCS => Request::Ufcs(UFCS_TARGET.load(Ordering::Relaxed)),
        _ => Request::Fixed(
            Voltage::ALL[TARGET.load(Ordering::Relaxed) as usize % Voltage::ALL.len()],
        ),
    }
}

fn request_mv(request: Request) -> u32 {
    match request {
        Request::Fixed(v) => u32::from(v.millivolts()),
        Request::Continuous(t)
        | Request::Afc(t)
        | Request::Fcp(t)
        | Request::Scp(t)
        | Request::Ufcs(t) => u32::from(t),
    }
}

#[embassy_executor::task]
pub async fn run() {
    dac::init();
    // r198: the DWT cycle counter for the single-wire µs clock.
    crate::afc_phy::init();
    log(b"[qc] task up\r\n");
    let mut state = State::Off;
    let mut detector = trigger_core::detect::Detector::new();
    let mut written = detector.revision();
    loop {
        let now = now_ms();
        // PA3 = D+ tap, PA2 = D− tap (user trace: 1 kΩ series each).
        // r314: not while USART2 owns the taps (a UFCS session).
        let (dp_mv, dm_mv) = if crate::ufcs_phy::claimed() {
            (None, None)
        } else {
            (adc::read_line_mv(3), adc::read_line_mv(2))
        };
        if let Some(v) = dp_mv {
            DP_MV.store(v, Ordering::Relaxed);
        }
        if let Some(v) = dm_mv {
            DM_MV.store(v, Ordering::Relaxed);
        }
        let vbus_mv = u32::from(VBUS_MV.load(Ordering::Relaxed));

        // r319: a device negotiates PD through the meter (passthrough): a
        // running legacy trigger lets go of D+/D- at once.
        if !matches!(state, State::Off) && crate::pd_task::external_pd() {
            if crate::ufcs_phy::claimed() {
                crate::ufcs_phy::release();
            }
            release_lines_logged();
            FAILURE.store(6, Ordering::Relaxed); // PD BUSY
            STATE.store(STATE_FAILED, Ordering::Relaxed);
            state = State::Off;
        }
        // r367: a detection run makes the requests itself. A page's commit ends
        // it and waits until it has.
        let was_running = detector.running();
        let action = detect::step(
            &mut detector,
            now,
            vbus_mv,
            matches!(state, State::Off),
            (dp_mv, dm_mv),
            COMMIT.load(Ordering::Relaxed),
        );
        if was_running && !detector.running() {
            detect::clear();
        }
        let (request, commit) = match (action, detector.asking()) {
            (trigger_core::detect::Action::Start(probe), _) => {
                detect::prepare(probe);
                (detect::request(probe, detector.target_mv()), true)
            }
            (action, Some(probe)) => (
                detect::request(probe, detector.target_mv()),
                matches!(action, trigger_core::detect::Action::Raise(_)),
            ),
            _ if detector.running() => (request_from_statics(), false),
            _ => (request_from_statics(), COMMIT.swap(false, Ordering::Relaxed)),
        };
        // r330: a PD request takes the port.
        // r367: during a run also set by a charger that seems unplugged: the
        // detector ends its own requests, for a PD session (blocks_legacy) too.
        let leaving = crate::pd_task::LEGACY_LEAVE.swap(false, Ordering::Relaxed);
        let leaving = action == trigger_core::detect::Action::Stop
            || leaving && !detector.running();
        state = if leaving && !matches!(state, State::Off) {
            leave(state, now, vbus_mv)
        } else {
            update(state, now, request, commit, dp_mv, dm_mv, vbus_mv)
        };
        if matches!(state, State::Off)
            && crate::pd_task::LEGACY_FORGET.swap(false, Ordering::Relaxed)
        {
            forget_charger();
            detector.forget();
        }
        detect::publish(&detector, now, &mut written);
        // r370: in the pause after a restart the PD listener still listens.
        crate::pd_task::LEGACY_ACTIVE.store(
            !matches!(state, State::Off) || detector.running() && !detector.resuming(),
            Ordering::Relaxed,
        );
        UFCS_EXCHANGE.store(
            matches!(&state, State::Ufcs(u) if u.exchanging()),
            Ordering::Relaxed,
        );
        // r314: a UFCS run ticks every ms (ACKs are due within 10 ms).
        let fast = matches!(&state, State::Ufcs(u) if u.fast());
        Timer::after_millis(if fast { 1 } else { 50 }).await;
    }
}

enum State {
    Off,
    Releasing(u64),
    /// The handshake plus the request entry is FOR (captured at the
    /// starting commit; a later commit retargets it).
    Entering(Handshake, Request),
    /// The fixed-voltage flow: a request held and its output followed.
    Active {
        session: Session,
        voltage: Voltage,
        follow: Option<Follow>,
        decided: bool,
    },
    /// The continuous flow: the mode was taken, steps run toward the
    /// target one pulse per settle window.
    Stepping {
        session: Session,
        continuous: Continuous,
        target: u16,
        /// Earliest time (ms) of the next pulse: ENTRY_SETTLE_MS after the
        /// mode request (r296), REQUEST_SETTLE_MS after a pulse.
        next_pulse: u64,
        /// r296: earliest time (ms) the settled output may be judged.
        verify_at: u64,
        /// r296: the output check of the current target.
        verify: Verify,
        /// r336: entered from a raised QC2 output: no pulse until the
        /// settled output has set the count, or this time (ms) passes.
        count_by: Option<u64>,
    },
    /// The 5 V pair is held — it exits continuous mode (sustained levels
    /// are not a pulse) and requests 5 V — while the next request
    /// settles behind it.
    Exiting {
        since: u64,
        session: Session,
        request: Request,
    },
    /// A 5 V stop request settles before the lines release.
    Stopping(u64),
    /// r314: a commit from a QC2/QC3 session to a wire protocol (AFC,
    /// FCP, SCP, UFCS). The QC 5 V request settles, the lines release so
    /// the charger leaves QC mode and returns to its idle DCP state, then
    /// the run restarts from Releasing (the same path as from Off).
    Rearming { since: u64, released: bool },
    /// r198 (kws-x1's Promoting): D+ settled at the AFC data level
    /// (Mid) after the DCP entry, the 80 ms settle before the wire
    /// detection exchange, with the line levels verified.
    AfcPromoting {
        since: u64,
        target: u16,
        /// r211: entered directly (no QC2 handshake) — the D− idle may
        /// legitimately sit at the charger's Apple divider, so the
        /// promote verify does not gate on it.
        direct: bool,
    },
    /// The AFC identification exchange runs (one blocking exchange).
    AfcDetecting { target: u16, direct: bool },
    /// An AFC session: requests sent, output followed on VBUS.
    AfcActive {
        session: afc::Session,
        target: u16,
        follow: Option<Follow>,
        decided: bool,
        /// r257: request exchanges sent for `target` so far (repeated
        /// until VBUS follows, up to AFC_SENDS_MAX).
        sends: u8,
    },
    /// r269: FCP/SCP - D+ settled at 0.6 V after the DCP entry (Huawei's
    /// sc8545 entry: BC1.2 VDP_SRC, the HVDCP wait, D- below 0.325 V -
    /// the QC handshake above already waited for D- low), the 80 ms
    /// settle before the first ping, the line levels verified.
    SwPromoting {
        since: u64,
        kind: SwKind,
        target: u16,
    },
    /// r269: an FCP/SCP run - detection, the session, its keepalive and
    /// its stop, one register transaction per tick.
    SwActive {
        trigger: sw::Trigger,
        /// The setpoint the follow verdict is judging (0 = none yet).
        judged_mv: u16,
        /// r270: when that setpoint's writes completed (the verdict's
        /// clock; `trigger_core::single_wire::output_reached` judges).
        follow: Option<u64>,
        decided: bool,
        /// A commit for another trigger stopped this one: go to Off
        /// (re-commit to enter) instead of the 5 V settle.
        switching: bool,
    },
    /// r314: a UFCS run (qc_task/ufcs.rs).
    Ufcs(ufcs::Ufcs),
}

/// r332: the charger is gone: its levels, ranges and last failure with it.
fn forget_charger() {
    sw_clear_published();
    AFC_SET_MV.store(0, Ordering::Relaxed);
    AFC_RX_PEAK_MV.store(0, Ordering::Relaxed);
    UFCS_MODES.store(0, Ordering::Relaxed);
    UFCS_NOTE.store(0, Ordering::Relaxed);
    for slot in [&UFCS_MIN_MV, &UFCS_MAX_MV, &UFCS_MAX_MA, &UFCS_SET_MV, &UFCS_SET_MA] {
        slot.store(0, Ordering::Relaxed);
    }
    STATE.store(STATE_OFF, Ordering::Relaxed);
}

/// r330: stop whatever runs, for a PD request: each protocol its own way down to
/// 5 V, then the lines released. A run still entering has raised nothing yet.
fn leave(state: State, now: u64, vbus_mv: u32) -> State {
    let stop = match &state {
        State::Active { session, .. }
        | State::Stepping { session, .. }
        | State::Exiting { session, .. } => {
            // The 5 V pair, held for its settle time, also ends continuous mode.
            let (dp, dm) = session.request(Voltage::V5);
            drive_request(dp, dm);
            log(b"[qc] pd request: 5v, then release\r\n");
            STATE.store(STATE_OFF, Ordering::Relaxed);
            return State::Stopping(now);
        }
        State::Stopping(_) => return state,
        State::AfcActive { .. } => Request::Afc(5000),
        State::SwActive { trigger, .. } => match trigger.requested() {
            SwKind::Fcp => Request::Fcp(5000),
            SwKind::Scp => Request::Scp(5000),
        },
        State::Ufcs(ufcs::Ufcs::Active(_) | ufcs::Ufcs::ExitCheck { .. }) => Request::Ufcs(0),
        _ => {
            if crate::ufcs_phy::claimed() {
                crate::ufcs_phy::release();
            }
            release_lines_logged();
            STATE.store(STATE_OFF, Ordering::Relaxed);
            return State::Off;
        }
    };
    let commit = !matches!(state, State::Ufcs(ufcs::Ufcs::ExitCheck { .. }));
    update(state, now, stop, commit, None, None, vbus_mv)
}

fn update(
    state: State,
    now: u64,
    request: Request,
    commit: bool,
    dp_mv: Option<u16>,
    dm_mv: Option<u16>,
    vbus_mv: u32,
) -> State {
    match state {
        State::Off => {
            if !commit {
                return State::Off;
            }
            if matches!(
                request,
                Request::Fixed(Voltage::V5)
                    | Request::Afc(5000)
                    | Request::Fcp(5000)
                    | Request::Scp(5000)
                    | Request::Ufcs(0)
            ) {
                // 5 V is the restore request; with the lines released
                // there is nothing to drive.
                log(b"[qc] off: released (5v default)\r\n");
                return State::Off;
            }
            let in_window = ENTRY_VBUS_WINDOW.contains(&vbus_mv);
            // r289: the same gate the UI checks before it offers the
            // PD-ACTIVE reboot instead of a commit (pd_task::blocks_legacy).
            let pd_idle = !crate::pd_task::blocks_legacy();
            if !in_window || !pd_idle {
                // Loud, with the reason: no silent refusal.
                log_dec(
                    b"[qc] blocked vbus=",
                    &[vbus_mv, u32::from(pd_idle)],
                    &[b"mV pd_idle=", b"\r\n"],
                );
                // r257: and on the screen — this refusal used to leave
                // the AFC/QC screens at OFF with no reason shown.
                FAILURE.store(if in_window { 6 } else { 5 }, Ordering::Relaxed);
                STATE.store(STATE_FAILED, Ordering::Relaxed);
                return State::Off;
            }
            log(b"[qc] releasing lines\r\n");
            release_lines();
            STATE.store(STATE_RELEASING, Ordering::Relaxed);
            State::Releasing(now)
        }
        State::Releasing(since) => {
            if now.saturating_sub(since) < RELEASE_MS {
                return State::Releasing(since);
            }
            // r314: UFCS starts from the charger's BC1.2 DCP state (the
            // lines released, D+/D- shorted): its own handshake, no QC
            // entry.
            if let Request::Ufcs(target) = request {
                return State::Ufcs(ufcs::start(now, target, dp_mv, dm_mv));
            }
            // r211: the direct AFC path skips the QC2 handshake —
            // D+ at 0.6 V and straight to the promoting settle (the
            // Samsung reference phone's charger-IC does plain BC1.2
            // before afc_communication; a combo charger parked in
            // QC-listen by our handshake may ignore AFC pings).
            if AFC_DIRECT.swap(false, Ordering::Relaxed)
                && matches!(request, Request::Afc(_))
            {
                let Request::Afc(target) = request else {
                    unreachable!("matched above");
                };
                dac::drive(Line::Dp, Some(Level::Mid));
                dac::drive(Line::Dm, None);
                log(b"[afc] direct entry (no qc handshake)\r\n");
                STATE.store(STATE_AFC_DETECT, Ordering::Relaxed);
                FAILURE.store(0, Ordering::Relaxed);
                return State::AfcPromoting {
                    since: now,
                    target,
                    direct: true,
                };
            }
            // D+ held at 0.6 V, D− released — the charger drives it now
            // (shorts it to 0.6 V, then pulls it low after entry).
            dac::drive(Line::Dp, Some(Level::Mid));
            dac::drive(Line::Dm, None);
            // r190: the t= stamp makes the entry→fail elapsed visible in
            // the console (NotDcp cannot legally fire before 1000 ms).
            log_dec(
                b"[qc] t=",
                &[now as u32 % 100_000],
                &[b" entering dp=600mV dm=release\r\n"],
            );
            STATE.store(STATE_ENTERING, Ordering::Relaxed);
            FAILURE.store(0, Ordering::Relaxed);
            State::Entering(Handshake::start(now), request)
        }
        State::Entering(handshake, entry_request) => {
            // A commit during entry retargets it (the handshake itself is
            // level-only: D+ mid, D− released — retargeting is free).
            let entry_request = if commit && request != entry_request {
                log_dec(
                    b"[qc] entry retarget ",
                    &[request_mv(request)],
                    &[b"mV\r\n"],
                );
                request
            } else {
                entry_request
            };
            // A failed scan keeps waiting (kws-x1: same). D− readings of
            // 0 mV are VALID here — D− going low is the entry signal.
            let Some(dm) = dm_mv else {
                return State::Entering(handshake, entry_request);
            };
            match handshake.poll(now, dm) {
                Progress::Waiting(handshake) => State::Entering(handshake, entry_request),
                Progress::Ready(session) => {
                    log(b"[qc] entry ready\r\n");
                    // r214: the ping-width sweep diverts here — the QC
                    // session is discarded like the AFC takeover's.
                    if PING_SWEEP.swap(false, Ordering::Relaxed) {
                        drop(session);
                        crate::afc_phy::ping_sweep(&mut |line| log(line));
                        release_lines();
                        STATE.store(STATE_OFF, Ordering::Relaxed);
                        return State::Off;
                    }
                    match entry_request {
                        // r198: the AFC wire flow takes over HERE (kws-x1
                        // discards the QC session the same way) — D+ stays
                        // at Mid (the AFC data level), D− stays released.
                        Request::Afc(target) => {
                            log_dec(
                                b"[afc] promoting target=",
                                &[u32::from(target)],
                                &[b"mV\r\n"],
                            );
                            STATE.store(STATE_AFC_DETECT, Ordering::Relaxed);
                            State::AfcPromoting {
                                since: now,
                                target,
                                direct: false,
                            }
                        }
                        // r269: FCP/SCP take over the same way (the QC session
                        // is discarded; D+ stays at 0.6 V, D- released).
                        Request::Fcp(target) | Request::Scp(target) => {
                            let kind = if matches!(entry_request, Request::Scp(_)) {
                                SwKind::Scp
                            } else {
                                SwKind::Fcp
                            };
                            drop(session);
                            log_dec(
                                if kind == SwKind::Scp {
                                    b"[scp] promoting target="
                                } else {
                                    b"[fcp] promoting target="
                                },
                                &[u32::from(target)],
                                &[b"mV\r\n"],
                            );
                            if SW_DP_SCP.load(Ordering::Relaxed) {
                                dac::drive_mv(Line::Dp, 2800);
                                log(b"[sw] dp=2800mV (VDP_SRC_SCP experiment)\r\n");
                            }
                            STATE.store(STATE_SW_DETECT, Ordering::Relaxed);
                            State::SwPromoting {
                                since: now,
                                kind,
                                target,
                            }
                        }
                        _ => dispatch(session, entry_request, Voltage::V5, now, vbus_mv),
                    }
                }
                Progress::Failed(failure) => {
                    let name: &[u8] = match failure {
                        Failure::NotDcp => b"NODCP",
                        Failure::NoEntry => b"NOENTRY",
                    };
                    // r190: t= (elapsed since entering is now - its stamp)
                    // plus the last D− reading — NODCP means D− never
                    // showed the charger's 0.6 V short.
                    let mut d = [0u8; 80];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, b"[qc] t=");
                    n = crate::push_dec(&mut d, n, (now % 100_000) as u32);
                    n = push_bytes(&mut d, n, b" fail ");
                    n = push_bytes(&mut d, n, name);
                    n = push_bytes(&mut d, n, b" dm=");
                    n = crate::push_dec(&mut d, n, u32::from(dm));
                    n = push_bytes(&mut d, n, b"mV\r\n");
                    log(&d[..n]);
                    FAILURE.store(
                        match failure {
                            Failure::NotDcp => 1,
                            Failure::NoEntry => 2,
                        },
                        Ordering::Relaxed,
                    );
                    STATE.store(STATE_FAILED, Ordering::Relaxed);
                    release_lines();
                    State::Off
                }
            }
        }
        State::Active {
            session,
            voltage,
            follow,
            decided,
        } => {
            // A commit retargets — or stops, with the 5 V restore request.
            // The vendored Session moves by value, so re-requests rebuild
            // the Active state through begin().
            if commit {
                if request == Request::Fixed(Voltage::V5) && voltage != Voltage::V5 {
                    let (dp, dm) = session.request(Voltage::V5);
                    let (dp_mv, dm_mv) = drive_request(dp, dm);
                    log_dec(
                        b"[qc] stop: req 5v dp=",
                        &[dp_mv, dm_mv],
                        &[b"mV dm=", b"mV settle\r\n"],
                    );
                    STATE.store(STATE_OFF, Ordering::Relaxed);
                    return State::Stopping(now);
                }
                if request != Request::Fixed(voltage) {
                    return dispatch(session, request, voltage, now, vbus_mv);
                }
            }
            // Follow the output until it decides (midpoint crossing or
            // the 610 ms timeout); decided outcomes stay latched.
            let (follow, decided) = if let (Some(f), false) = (follow, decided) {
                match f.poll(now, u16::try_from(vbus_mv).unwrap_or(u16::MAX)) {
                    Outcome::Waiting => (Some(f), false),
                    Outcome::Followed => {
                        log(b"[qc] follow: output followed\r\n");
                        QC2_SET_MV.store(voltage.millivolts(), Ordering::Relaxed);
                        OUTCOME.store(2, Ordering::Relaxed);
                        (None, true)
                    }
                    Outcome::Ignored => {
                        log(b"[qc] follow: output ignored\r\n");
                        OUTCOME.store(3, Ordering::Relaxed);
                        (None, true)
                    }
                }
            } else {
                (follow, decided)
            };
            // r338: an ignored request leaves the output where the charger
            // wants it (the old level, or a slow fall to 5 V): track it. A
            // late arrival at the requested level counts as followed.
            if decided && OUTCOME.load(Ordering::Relaxed) == 3 {
                if let Some(level) = output_level(vbus_mv) {
                    QC2_SET_MV.store(level.millivolts(), Ordering::Relaxed);
                    if level == voltage {
                        log(b"[qc] follow: output followed late\r\n");
                        OUTCOME.store(2, Ordering::Relaxed);
                    }
                }
            }
            STATE.store(STATE_ACTIVE, Ordering::Relaxed);
            State::Active {
                session,
                voltage,
                follow,
                decided,
            }
        }
        State::Stepping {
            session,
            mut continuous,
            mut target,
            next_pulse,
            verify_at,
            mut verify,
            mut count_by,
        } => {
            // A commit retargets the stepping, switches the flow, or
            // stops (5 V).
            if commit {
                match request {
                    Request::Continuous(t) if t != target => {
                        log_dec(b"[qc] step retarget ", &[u32::from(t)], &[b"mV\r\n"]);
                        QC3_REQ_MV.store(t, Ordering::Relaxed);
                        return State::Stepping {
                            session,
                            continuous,
                            target: t,
                            next_pulse,
                            verify_at,
                            // r298: keep the charger offset learned so far.
                            verify: verify.next_target(),
                            count_by,
                        };
                    }
                    Request::Continuous(_) => {}
                    other => {
                        // Leave continuous the crate's way: the 5 V pair
                        // held (a sustained pair is not a pulse) requests
                        // 5 V and ends continuous mode.
                        return exit_continuous(session, other, now);
                    }
                }
            }
            // One pulse per settle window toward the target.
            let mut next_pulse = next_pulse;
            let mut verify_at = verify_at;
            if let Some(deadline) = count_by {
                // r336: chargers may keep the QC2 level in continuous mode
                // or fall back to 5 V: count from the output itself.
                let measured = u16::try_from(vbus_mv).unwrap_or(u16::MAX);
                if now >= next_pulse
                    && ((vbus_mv != 0 && verify.settled(now, measured)) || now >= deadline)
                {
                    // Without a reading the QC2 level stays the count.
                    if vbus_mv != 0 {
                        SET_MV.store(continuous.count_from(measured), Ordering::Relaxed);
                    }
                    log_dec(
                        b"[qc3] start vbus=",
                        &[vbus_mv, u32::from(continuous.set_mv())],
                        &[b"mV set=", b"mV\r\n"],
                    );
                    count_by = None;
                    verify = Verify::new();
                }
            } else if now >= next_pulse {
                if let Some(pulse) = continuous.step_toward(target) {
                    send_pulse(&continuous, pulse);
                    SET_MV.store(continuous.set_mv(), Ordering::Relaxed);
                    // No per-pulse log: a ramp fires one pulse per settle
                    // window and would flood the ring — the QC3 screen's
                    // SET row shows the progress live.
                    next_pulse = now + REQUEST_SETTLE_MS;
                    verify_at = now + qc3::VERIFY_SETTLE_MS;
                } else if !verify.done()
                    && now >= verify_at
                    && vbus_mv != 0
                    && verify.settled(now, u16::try_from(vbus_mv).unwrap_or(u16::MAX))
                {
                    // r296: the count is done; judge the settled output
                    // (two meter readings >= 250 ms apart agreeing) once
                    // per target and correct a lost pulse (bench r295: a
                    // step lost at entry and at some reversals).
                    let measured = u16::try_from(vbus_mv).unwrap_or(u16::MAX);
                    let verdict = verify.judge(target, measured);
                    match verdict {
                        Verdict::Correct(step) => {
                            send_pulse(&continuous, continuous.pulse(step));
                            log_dec(
                                match step {
                                    Step::Up => b"[qc3] correct +1 vbus=",
                                    Step::Down => b"[qc3] correct -1 vbus=",
                                },
                                &[vbus_mv, u32::from(target), u32::from(verify.corrections())],
                                &[b"mV target=", b"mV n=", b"\r\n"],
                            );
                            next_pulse = now + REQUEST_SETTLE_MS;
                            verify_at = now + qc3::VERIFY_SETTLE_MS;
                        }
                        verdict => log_dec(
                            match verdict {
                                Verdict::OnTarget => b"[qc3] verify ok vbus=",
                                Verdict::Limit => b"[qc3] verify limit vbus=",
                                _ => b"[qc3] verify exhausted vbus=",
                            },
                            // r298: with the learned charger offset.
                            &[
                                vbus_mv,
                                u32::from(target),
                                u32::from(verify.corrections()),
                                u32::from(verify.bias_mv().unsigned_abs()),
                            ],
                            &[
                                b"mV target=",
                                b"mV n=",
                                if verify.bias_mv() < 0 { &b" bias=-"[..] } else { &b" bias="[..] },
                                b"mV\r\n",
                            ],
                        ),
                    }
                    // r300: the output did not reach the target (a charger
                    // at its class maximum or floor, or pulses lost past
                    // the correction bound): re-count from the measured
                    // output and hold there, so the next target steps from
                    // where the charger really is (r298 bench: 20 V counted
                    // at 12.04 V, then 9 V -> 3.58 V).
                    if matches!(verdict, Verdict::Limit | Verdict::Exhausted) {
                        let set = continuous.resync(measured, verify.bias_mv());
                        target = set;
                        SET_MV.store(set, Ordering::Relaxed);
                        log_dec(b"[qc3] resync set=", &[u32::from(set)], &[b"mV\r\n"]);
                    }
                }
            }
            QC3_REQ_MV.store(target, Ordering::Relaxed);
            STATE.store(STATE_STEPPING, Ordering::Relaxed);
            State::Stepping {
                session,
                continuous,
                target,
                next_pulse,
                verify_at,
                verify,
                count_by,
            }
        }
        State::Exiting { since, session, request } => {
            if now.saturating_sub(since) < REQUEST_SETTLE_MS {
                return State::Exiting { since, session, request };
            }
            dispatch(session, request, Voltage::V5, now, vbus_mv)
        }
        State::Rearming { since, released } => {
            let elapsed = now.saturating_sub(since);
            if !released {
                if elapsed < REQUEST_SETTLE_MS {
                    return State::Rearming { since, released };
                }
                release_lines_logged();
                return State::Rearming {
                    since: now,
                    released: true,
                };
            }
            // A 5 V restore commit while re-arming: just stay released.
            if matches!(
                request,
                Request::Fixed(Voltage::V5)
                    | Request::Afc(5000)
                    | Request::Fcp(5000)
                    | Request::Scp(5000)
                    | Request::Ufcs(0)
            ) {
                log(b"[qc] off: released (5v default)\r\n");
                STATE.store(STATE_OFF, Ordering::Relaxed);
                return State::Off;
            }
            // The charger needs a moment out of QC mode (D+ released) and
            // VBUS back at 5 V before a fresh entry.
            let in_window = ENTRY_VBUS_WINDOW.contains(&vbus_mv);
            if elapsed < REARM_MIN_MS || (!in_window && elapsed < REARM_MAX_MS) {
                return State::Rearming { since, released };
            }
            if !in_window {
                log_dec(b"[qc] rearm: vbus not back at 5 V, vbus=", &[vbus_mv], &[b"mV\r\n"]);
                FAILURE.store(5, Ordering::Relaxed);
                STATE.store(STATE_FAILED, Ordering::Relaxed);
                return State::Off;
            }
            log_dec(b"[qc] rearm: vbus=", &[vbus_mv], &[b"mV, restarting\r\n"]);
            STATE.store(STATE_RELEASING, Ordering::Relaxed);
            State::Releasing(now)
        }
        State::Stopping(since) => {
            if now.saturating_sub(since) < REQUEST_SETTLE_MS {
                return State::Stopping(since);
            }
            release_lines_logged();
            STATE.store(STATE_OFF, Ordering::Relaxed);
            State::Off
        }
        // --- r198: the AFC wire flow (kws-x1's Promoting/Detecting/Output) ---
        State::AfcPromoting {
            since,
            target,
            direct,
        } => {
            // kws-x1's DP_SETTLE_MS: the charger needs D+ stable at the
            // data level before the wire exchange.
            if now.saturating_sub(since) < DP_SETTLE_MS {
                return State::AfcPromoting {
                    since,
                    target,
                    direct,
                };
            }
            // Verify like kws-x1: D+ in the AFC window, D− idle-low, and
            // the output still at its default 5 V. The DIRECT path does
            // not gate on D−: without the handshake the charger's idle
            // divider may hold it at its Apple level.
            let dp_ok = dp_mv.is_some_and(|v| (500..=700).contains(&v));
            let dm_ok = direct || dm_mv.is_some_and(|v| v <= 600);
            let in_window = ENTRY_VBUS_WINDOW.contains(&vbus_mv);
            if !dp_ok || !dm_ok || !in_window {
                log_dec(
                    b"[afc] promote fail dp=",
                    &[u32::from(dp_mv.unwrap_or(0)), u32::from(dm_mv.unwrap_or(0)), vbus_mv],
                    &[b" dm=", b" vbus=", b"\r\n"],
                );
                FAILURE.store(4, Ordering::Relaxed);
                STATE.store(STATE_FAILED, Ordering::Relaxed);
                release_lines();
                return State::Off;
            }
            if direct {
                log(b"[afc] direct: dp settled, exchanging\r\n");
            }
            STATE.store(STATE_AFC_DETECT, Ordering::Relaxed);
            State::AfcDetecting { target, direct }
        }
        State::AfcDetecting { target, direct } if AFC_PROBE.swap(false, Ordering::Relaxed) => {
            let _ = direct;
            afc_probe(afc_voltage(target).byte());
            release_lines();
            STATE.store(STATE_OFF, Ordering::Relaxed);
            State::Off
        }
        State::AfcDetecting { target, direct } => {
            // One identification exchange (blocking; the crate's retry
            // policy bounds it, ~60 ms worst case).
            let mut phy = DmWire::new();
            // r290: the reply is decoded; a list without the echo re-sends
            // the adapter's own byte for the target (afc_follow_reply).
            let sent = afc_voltage(target).byte();
            let result = afc::request_byte(&mut phy, sent)
                .map_err(failure_code)
                .and_then(|reply| afc_follow_reply(&mut phy, target, sent, &reply));
            match result {
                Ok((byte, extra)) => {
                    // r213: receive envelope split from the ping sample.
                    let (samples, min, max, ping) = crate::afc_phy::take_envelope();
                    publish_rx_peak(max, samples);
                    log_dec(
                        b"[afc] wire ping= rx_lo= rx_hi= n=",
                        &[u32::from(ping), u32::from(min), u32::from(max), samples],
                        &[b" ", b" ", b" ", b" "],
                    );
                    log_dec(b"[afc] adapter answered, req ", &[u32::from(target / 1000)], &[b"v sent\r\n"]);
                    let session =
                        afc::Session::sent_byte(afc::Adapter, afc_voltage(target), byte);
                    STATE.store(STATE_AFC, Ordering::Relaxed);
                    // r339: 5 V until the output follows.
                    AFC_SET_MV.store(if vbus_mv == 0 { target } else { 5000 }, Ordering::Relaxed);
                    OUTCOME.store(1, Ordering::Relaxed);
                    State::AfcActive {
                        session,
                        target,
                        follow: Some(Follow::start(
                            now,
                            u16::try_from(vbus_mv).unwrap_or(u16::MAX),
                            target,
                        )),
                        decided: false,
                        sends: 1 + extra,
                    }
                }
                Err(failure) => {
                    let (samples, min, max, ping) = crate::afc_phy::take_envelope();
                    publish_rx_peak(max, samples);
                    log_dec(
                        b"[afc] wire ping= rx_lo= rx_hi= n=",
                        &[u32::from(ping), u32::from(min), u32::from(max), samples],
                        &[b" ", b" ", b" ", b" "],
                    );
                    // Timeout without ever answering = a silent (non-AFC)
                    // adapter; anything else is wire damage.
                    // r257: answered but not completed = the adapter
                    // refused this request (failure_code). r290: or its
                    // decoded list has no byte for the target (NOT
                    // OFFERED, afc_follow_reply).
                    let silent = failure == 3;
                    let name = failure_name(failure);
                    let mut d = [0u8; 64];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, b"[afc] fail ");
                    n = push_bytes(&mut d, n, name);
                    n = push_bytes(&mut d, n, b"\r\n");
                    log(&d[..n]);
                    // r257: the r211 automatic SILENT -> direct-entry retry
                    // is gone. It chased a combo-charger hypothesis that the
                    // broken us delay made look plausible; direct entry
                    // leaves D- shorted to D+ (r213), so it can never be
                    // answered, and its 0.6 V envelope overwrote the real
                    // attempt's peak on the screen. Console 'ad' remains.
                    let _ = (silent, direct);
                    FAILURE.store(failure, Ordering::Relaxed);
                    STATE.store(STATE_FAILED, Ordering::Relaxed);
                    release_lines();
                    State::Off
                }
            }
        }
        State::AfcActive {
            mut session,
            target,
            mut follow,
            mut decided,
            mut sends,
        } => {
            if commit {
                match request {
                    Request::Afc(5000) => {
                        // Stop (also the way down from 9 V / 12 V): queue
                        // + send the 5 V request, then the crate's 100-UI
                        // reset pulse, then release.
                        session.stop();
                        let mut phy = DmWire::new();
                        let _ = session.poll(&mut phy);
                        let _ = afc::reset(&mut phy);
                        release_lines();
                        log(b"[afc] stop: 5v + reset\r\n");
                        AFC_SET_MV.store(0, Ordering::Relaxed);
                        STATE.store(STATE_OFF, Ordering::Relaxed);
                        return State::Stopping(now);
                    }
                    Request::Afc(t) if t != target => {
                        // A retarget (9 V <-> 12 V): queue it behind the
                        // request already sent. r252: a retarget landing
                        // in the first tick after the detection finds that
                        // first request still queued, and Session::set
                        // refuses (Busy). The refusal is LOGGED, not
                        // swallowed — the old `let _ =` went on to log
                        // "req <new>v sent" while sending the OLD request.
                        match session.set(afc_voltage(t)) {
                            Ok(()) => {
                                log_dec(b"[afc] req ", &[u32::from(t / 1000)], &[b"v\r\n"]);
                                if vbus_mv == 0 {
                                    AFC_SET_MV.store(t, Ordering::Relaxed);
                                }
                                STATE.store(STATE_AFC, Ordering::Relaxed);
                                return State::AfcActive {
                                    session,
                                    target: t,
                                    follow: None,
                                    decided: false,
                                    sends: 0,
                                };
                            }
                            Err(_) => {
                                log(b"[afc] retarget refused: request queued - ok again\r\n");
                            }
                        }
                    }
                    Request::Afc(_) => {
                        // The request already in force (a second OK): a
                        // no-op, as QC2's same-request commit is. r252:
                        // this used to fall into the arm below, which
                        // STOPPED the live session with a reset pulse.
                        log(b"[afc] same target: held\r\n");
                    }
                    _ => {
                        // A commit from another screen: stop AFC first
                        // (a fresh entry is needed for any QC flow — the
                        // QC session was consumed at the wire takeover).
                        let mut phy = DmWire::new();
                        let _ = afc::reset(&mut phy);
                        release_lines();
                        log(b"[afc] switch: stopped (re-commit to enter QC)\r\n");
                        AFC_SET_MV.store(0, Ordering::Relaxed);
                        STATE.store(STATE_OFF, Ordering::Relaxed);
                        return State::Off;
                    }
                }
            }
            // Send the pending request (the initial one or a retarget's).
            if session.busy() {
                let mut phy = DmWire::new();
                let sent = session.byte();
                let result = match session.poll(&mut phy) {
                    Ok(Some(reply)) => afc_follow_reply(&mut phy, target, sent, &reply),
                    Ok(None) => Ok((sent, 0)),
                    Err(single_wire_protocols::control::ControlError::Wire(e)) => {
                        Err(failure_code(e))
                    }
                    Err(_) => Err(4),
                };
                match result {
                    Ok((byte, extra)) => {
                        // r290: an offered byte re-sent for this target is
                        // what the repeats below send.
                        session.applied(byte);
                        log_dec(
                            b"[afc] req ",
                            &[u32::from(target / 1000)],
                            &[b"v sent\r\n"],
                        );
                        sends = 1 + extra;
                        if vbus_mv != 0 {
                            OUTCOME.store(1, Ordering::Relaxed);
                            follow = Some(Follow::start(
                                now,
                                u16::try_from(vbus_mv).unwrap_or(u16::MAX),
                                target,
                            ));
                            decided = false;
                        }
                    }
                    Err(failure) => {
                        log_failure(b"[afc] fail ", failure);
                        FAILURE.store(failure, Ordering::Relaxed);
                        STATE.store(STATE_FAILED, Ordering::Relaxed);
                        AFC_SET_MV.store(0, Ordering::Relaxed);
                        release_lines();
                        return State::Off;
                    }
                }
            }
            // r257: repeat the request until the output follows. A single
            // exchange is answered and echoed but NOT applied by the
            // EP-TA200: bench, 2026-12-02 — 1 or 2 exchanges leave VBUS at
            // 5 V, 3 or more (≈40 ms apart) raise it to 8.96 V. Samsung's
            // own driver loops the same way (afc_set_ta_vchr: exchange,
            // 38 ms, check VBUS, retry). One exchange per 50 ms tick, while
            // VBUS is more than 1 V from the target and the follow verdict
            // is still open.
            if !decided
                && sends > 0
                && sends < AFC_SENDS_MAX
                && !session.busy()
                && vbus_mv.abs_diff(u32::from(target)) > 1000
            {
                let mut phy = DmWire::new();
                let sent = session.byte();
                let result = afc::request_byte(&mut phy, sent)
                    .map_err(failure_code)
                    .and_then(|reply| afc_follow_reply(&mut phy, target, sent, &reply));
                match result {
                    Ok((byte, extra)) => {
                        session.applied(byte);
                        sends += 1 + extra;
                        log_dec(
                            b"[afc] req ",
                            &[u32::from(target / 1000), u32::from(sends)],
                            &[b"v repeat #", b"\r\n"],
                        );
                    }
                    Err(failure) => {
                        log_failure(b"[afc] fail (repeat) ", failure);
                        FAILURE.store(failure, Ordering::Relaxed);
                        STATE.store(STATE_FAILED, Ordering::Relaxed);
                        AFC_SET_MV.store(0, Ordering::Relaxed);
                        release_lines();
                        return State::Off;
                    }
                }
            }
            // Follow the output (same verdicts as the QC Active flow).
            let (follow, decided) = if let (Some(f), false) = (follow, decided) {
                match f.poll(now, u16::try_from(vbus_mv).unwrap_or(u16::MAX)) {
                    Outcome::Waiting => (Some(f), false),
                    Outcome::Followed => {
                        log(b"[afc] follow: output followed\r\n");
                        AFC_SET_MV.store(target, Ordering::Relaxed);
                        OUTCOME.store(2, Ordering::Relaxed);
                        (None, true)
                    }
                    Outcome::Ignored => {
                        log(b"[afc] follow: output ignored\r\n");
                        OUTCOME.store(3, Ordering::Relaxed);
                        (None, true)
                    }
                }
            } else {
                (follow, decided)
            };
            if decided
                && let Some((held, _)) = track_ignored(&AFC_SET_MV, Some(&AFC_TARGETS_MV), vbus_mv)
                && held == target
            {
                OUTCOME.store(2, Ordering::Relaxed);
                log(b"[afc] follow: output followed late\r\n");
            }
            STATE.store(STATE_AFC, Ordering::Relaxed);
            State::AfcActive {
                session,
                target,
                follow,
                decided,
                sends,
            }
        }
        State::Ufcs(u) => match ufcs::step(u, now, request, commit, vbus_mv) {
            Some(u) => State::Ufcs(u),
            None => State::Off,
        },
        State::SwPromoting { since, kind, target } => {
            let dp_scp = SW_DP_SCP.load(Ordering::Relaxed);
            if now.saturating_sub(since) < DP_SETTLE_MS {
                return State::SwPromoting { since, kind, target };
            }
            // The AFC promote checks: D+ at the 0.6 V source (or the
            // experiment's 2.6-3.0 V), D- idle-low (the charger opened the
            // BC1.2 short) and VBUS still 5 V.
            let dp_window = if dp_scp { 2600..=3000 } else { 500..=700 };
            let dp_ok = dp_mv.is_some_and(|v| dp_window.contains(&v));
            let dm_ok = dm_mv.is_some_and(|v| v <= 600);
            if !dp_ok || !dm_ok || !ENTRY_VBUS_WINDOW.contains(&vbus_mv) {
                log_dec(
                    b"[sw] promote fail dp=",
                    &[u32::from(dp_mv.unwrap_or(0)), u32::from(dm_mv.unwrap_or(0)), vbus_mv],
                    &[b" dm=", b" vbus=", b"\r\n"],
                );
                FAILURE.store(4, Ordering::Relaxed);
                STATE.store(STATE_FAILED, Ordering::Relaxed);
                release_lines();
                return State::Off;
            }
            sw_clear_published();
            let _ = crate::afc_phy::take_envelope();
            STATE.store(STATE_SW_DETECT, Ordering::Relaxed);
            State::SwActive {
                trigger: sw::Trigger::new(kind, target, sw::SCP_DEFAULT_MA, now),
                judged_mv: 0,
                follow: None,
                decided: false,
                switching: false,
            }
        }
        State::SwActive {
            mut trigger,
            mut judged_mv,
            mut follow,
            mut decided,
            mut switching,
        } => {
            let tag = sw_tag(&trigger);
            if commit {
                let own = match (trigger.requested(), request) {
                    (SwKind::Fcp, Request::Fcp(t)) | (SwKind::Scp, Request::Scp(t)) => Some(t),
                    _ => None,
                };
                match own {
                    Some(5000) => {
                        log_tagged(tag, b" stop requested\r\n");
                        trigger.stop();
                    }
                    Some(t) => match trigger.retarget(t) {
                        Ok(mv) if trigger.retarget_pending() => {
                            // r318: the queue is busy (keepalive / last
                            // setpoint): applied as soon as it drains.
                            log_tagged_mv(tag, b" retarget queued ", u32::from(mv));
                        }
                        Ok(mv) => {
                            log_tagged_mv(tag, b" retarget ", u32::from(mv));
                        }
                        Err(_) => log_tagged(tag, b" retarget refused (busy/not offered) - ok again\r\n"),
                    },
                    None => {
                        log_tagged(tag, b" switch: stopping (re-commit to enter)\r\n");
                        trigger.stop();
                        switching = true;
                    }
                }
            }
            let mut phy = DmWire::new();
            // r270: the longest gap between two ticks of this run (ms) -
            // a gap near SCP's 2 s watchdog would let the adapter reset.
            let last_tick = SW_LAST_TICK.swap(now as u32, Ordering::Relaxed);
            if last_tick != 0 {
                SW_MAX_GAP.fetch_max((now as u32).wrapping_sub(last_tick), Ordering::Relaxed);
            }
            // r270: one transaction (with its read retries) with interrupts
            // masked. Bench, 2026-12-03: an interrupt landing inside a
            // ¼-UI sync stretched it past the wire layer's 10% guard
            // (`err=TIMING`), and writes are never retried, so a session
            // died on its voltage write. A transaction is ~10-15 ms (up
            // to ~70 ms with three read attempts); USB and the DMA'd ADC
            // ride it out, the executor's timers catch up. r306: masked()
            // gives the time driver back the SysTick ticks the window
            // swallowed (it lost all but one before).
            let phase = crate::afc_phy::masked(|| trigger.poll(&mut phy, now));
            let (samples, min, max, ping) = crate::afc_phy::take_envelope();
            if matches!(phase, SwPhase::Detecting | SwPhase::Failed(_)) && samples > 0 {
                publish_rx_peak(max, samples);
            }
            sw_publish(&trigger);
            match phase {
                SwPhase::Failed(failure) => {
                    let code = sw_failure_code(failure);
                    // r270: one line - the failure, the wire error behind it,
                    // the transactions that had completed and the last
                    // exchange's D- envelope (raw counts).
                    let mut d = [0u8; 160];
                    let mut n = 0;
                    let put = |d: &mut [u8; 160], n: &mut usize, b: &[u8]| {
                        *n = push_bytes(d, *n, b);
                    };
                    put(&mut d, &mut n, tag);
                    put(&mut d, &mut n, b" fail ");
                    put(&mut d, &mut n, sw_failure_name(code));
                    put(&mut d, &mut n, b" err=");
                    put(&mut d, &mut n, trigger.last_error().unwrap_or("-").as_bytes());
                    put(&mut d, &mut n, b" ok=");
                    n = crate::push_dec(&mut d, n, trigger.transactions());
                    put(&mut d, &mut n, b" gap=");
                    n = crate::push_dec(&mut d, n, SW_MAX_GAP.load(Ordering::Relaxed));
                    put(&mut d, &mut n, b" st=");
                    n = crate::push_dec(&mut d, n, u32::from(trigger.fcp_status()));
                    put(&mut d, &mut n, b" ping=");
                    n = crate::push_dec(&mut d, n, u32::from(ping));
                    put(&mut d, &mut n, b" rx_lo=");
                    n = crate::push_dec(&mut d, n, u32::from(min));
                    put(&mut d, &mut n, b" rx_hi=");
                    n = crate::push_dec(&mut d, n, u32::from(max));
                    put(&mut d, &mut n, b" n=");
                    n = crate::push_dec(&mut d, n, samples);
                    // r318: which readback failed (register, written, read).
                    if let Some((reg, want, got)) = trigger.readback() {
                        put(&mut d, &mut n, b" rb=");
                        n = crate::console::push_hex8(&mut d, n, u32::from(reg));
                        put(&mut d, &mut n, b"/");
                        n = crate::console::push_hex8(&mut d, n, u32::from(want));
                        put(&mut d, &mut n, b"/");
                        n = crate::console::push_hex8(&mut d, n, u32::from(got));
                    }
                    put(&mut d, &mut n, b"\r\n");
                    log(&d[..n]);
                    FAILURE.store(code, Ordering::Relaxed);
                    STATE.store(STATE_FAILED, Ordering::Relaxed);
                    SW_SET_MV.store(0, Ordering::Relaxed);
                    release_lines();
                    return State::Off;
                }
                SwPhase::Stopped => {
                    SW_SET_MV.store(0, Ordering::Relaxed);
                    STATE.store(STATE_OFF, Ordering::Relaxed);
                    if switching {
                        release_lines_logged();
                        return State::Off;
                    }
                    // r270: with the longest tick gap of the run (ms), to
                    // see how close keep-alives came to the 2 s watchdog.
                    let mut d = [0u8; 64];
                    let mut n = push_bytes(&mut d, 0, &tag[..tag.len().min(16)]);
                    let infix: &[u8] = b" stopped, settling gap=";
                    n = push_bytes(&mut d, n, infix);
                    n = crate::push_dec(&mut d, n, SW_MAX_GAP.load(Ordering::Relaxed));
                    n = push_bytes(&mut d, n, b"ms\r\n");
                    log(&d[..n]);
                    return State::Stopping(now);
                }
                SwPhase::Detecting => {
                    STATE.store(STATE_SW_DETECT, Ordering::Relaxed);
                }
                SwPhase::Setting | SwPhase::Holding | SwPhase::Stopping => {
                    STATE.store(STATE_SW, Ordering::Relaxed);
                }
            }
            // A newly written setpoint: log it once and judge VBUS.
            if phase == SwPhase::Holding
                && let Some((mv, ma)) = trigger.setpoint()
                && mv != judged_mv
            {
                judged_mv = mv;
                let prefix: &[u8] = match (trigger.in_use(), trigger.fell_back()) {
                    (SwKind::Scp, _) => b"[scp] set mV=",
                    (SwKind::Fcp, true) => b"[scp->fcp] set mV=",
                    (SwKind::Fcp, false) => b"[fcp] set mV=",
                };
                log_dec(
                    prefix,
                    &[u32::from(mv), u32::from(ma.unwrap_or(0))],
                    &[b" mA=", b"\r\n"],
                );
                OUTCOME.store(1, Ordering::Relaxed);
                if vbus_mv == 0 {
                    SW_SET_MV.store(mv, Ordering::Relaxed);
                }
                follow = Some(now);
                decided = false;
            }
            // r270: the verdict is the measured VBUS near the setpoint, not
            // QC's halfway crossing from the output at the final write:
            // bench, an SCP adapter had already ramped to 8.91 V by then,
            // so the halfway mark (8.96 V) was never crossed and every
            // working request read IGNORED.
            if let (Some(since), false, Some((mv, _))) = (follow, decided, trigger.setpoint()) {
                let verdict = if sw::output_reached(mv, u16::try_from(vbus_mv).unwrap_or(u16::MAX)) {
                    Outcome::Followed
                } else if now.saturating_sub(since) > sw::OUTPUT_SETTLE_MS {
                    Outcome::Ignored
                } else {
                    Outcome::Waiting
                };
                match verdict {
                    Outcome::Waiting => {}
                    Outcome::Followed => {
                        log_tagged(tag, b" follow: output followed\r\n");
                        SW_SET_MV.store(mv, Ordering::Relaxed);
                        OUTCOME.store(2, Ordering::Relaxed);
                        follow = None;
                        decided = true;
                    }
                    Outcome::Ignored => {
                        log_tagged(tag, b" follow: output ignored\r\n");
                        OUTCOME.store(3, Ordering::Relaxed);
                        follow = None;
                        decided = true;
                    }
                }
            }
            // r339: `judged_mv` is the setpoint the verdict is about.
            if decided && phase == SwPhase::Holding {
                let adapter = trigger.fcp_adapter().filter(|_| trigger.in_use() == SwKind::Fcp);
                let levels = adapter.as_ref().map(|a| a.levels());
                if let Some((_, vbus)) = track_ignored(&SW_SET_MV, levels, vbus_mv)
                    && sw::output_reached(judged_mv, vbus)
                {
                    SW_SET_MV.store(judged_mv, Ordering::Relaxed);
                    OUTCOME.store(2, Ordering::Relaxed);
                    log_tagged(tag, b" follow: output followed late\r\n");
                }
            }
            State::SwActive {
                trigger,
                judged_mv,
                follow,
                decided,
                switching,
            }
        }
    }
}

/// r339: after an ignored request (OUTCOME 3) the held voltage follows the
/// measured output. Returns the held and the measured mV; None when there
/// is no such verdict or no reading.
fn track_ignored(slot: &AtomicU16, levels: Option<&[u16]>, vbus_mv: u32) -> Option<(u16, u16)> {
    if OUTCOME.load(Ordering::Relaxed) != 3 || vbus_mv == 0 {
        return None;
    }
    let vbus = u16::try_from(vbus_mv).unwrap_or(u16::MAX);
    let held = sw::held_after_ignored(levels, slot.load(Ordering::Relaxed), vbus);
    slot.store(held, Ordering::Relaxed);
    Some((held, vbus))
}

/// r269: the console tag of a single-wire run (the protocol in use).
fn sw_tag(trigger: &sw::Trigger) -> &'static [u8] {
    match trigger.in_use() {
        SwKind::Scp => b"[scp]",
        SwKind::Fcp if trigger.fell_back() => b"[scp->fcp]",
        SwKind::Fcp => b"[fcp]",
    }
}

fn log_tagged(tag: &[u8], rest: &[u8]) {
    let mut d = [0u8; 80];
    let n = push_bytes(&mut d, 0, &tag[..tag.len().min(16)]);
    let n = push_bytes(&mut d, n, rest);
    log(&d[..n]);
}

fn log_tagged_mv(tag: &[u8], infix: &[u8], mv: u32) {
    let mut d = [0u8; 64];
    let mut n = push_bytes(&mut d, 0, &tag[..tag.len().min(16)]);
    n = push_bytes(&mut d, n, infix);
    n = crate::push_dec(&mut d, n, mv);
    n = push_bytes(&mut d, n, b"mV\r\n");
    log(&d[..n]);
}

/// r269: clear the published detection facts before a new run.
fn sw_clear_published() {
    for level in &FCP_LEVELS {
        level.store(0, Ordering::Relaxed);
    }
    FCP_POWER_MW.store(0, Ordering::Relaxed);
    SCP_MIN_MV.store(0, Ordering::Relaxed);
    SCP_MAX_MV.store(0, Ordering::Relaxed);
    SCP_STEP_MV.store(0, Ordering::Relaxed);
    SCP_MAX_MA.store(0, Ordering::Relaxed);
    SW_SET_MV.store(0, Ordering::Relaxed);
    SW_SET_MA.store(0, Ordering::Relaxed);
    SW_FELL_BACK.store(false, Ordering::Relaxed);
    SW_WRITTEN.store(false, Ordering::Relaxed);
    SW_SCP_LOGGED.store(false, Ordering::Relaxed);
    SW_LAST_TICK.store(0, Ordering::Relaxed);
    SW_MAX_GAP.store(0, Ordering::Relaxed);
    OUTCOME.store(0, Ordering::Relaxed);
    FAILURE.store(0, Ordering::Relaxed);
}

/// r269: publish what the run knows for the FCP/SCP screens.
fn sw_publish(trigger: &sw::Trigger) {
    // r270: one console line per detection fact, the first time it shows.
    if trigger.fell_back() && !SW_FELL_BACK.load(Ordering::Relaxed) {
        let mut d = [0u8; 64];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"[scp] no SCP (");
        let why: &[u8] = if trigger.scp_adapter().is_some() {
            b"no ratings"
        } else {
            trigger.last_error().unwrap_or("?").as_bytes()
        };
        n = push_bytes(&mut d, n, why);
        n = push_bytes(&mut d, n, b") - trying FCP\r\n");
        log(&d[..n]);
    }
    if let (Some(adapter), 0) = (trigger.fcp_adapter(), FCP_LEVELS[0].load(Ordering::Relaxed)) {
        let l = adapter.levels();
        log_dec(
            b"[fcp] listed mV=",
            &[
                u32::from(l[0]),
                u32::from(l.get(1).copied().unwrap_or(0)),
                u32::from(l.get(2).copied().unwrap_or(0)),
                adapter.max_power_mw.unwrap_or(0),
            ],
            &[b" ", b" ", b" max mW=", b"\r\n"],
        );
    }
    if let (Some(adapter), false) = (trigger.scp_adapter(), SW_SCP_LOGGED.swap(trigger.scp_adapter().is_some(), Ordering::Relaxed)) {
        let c = adapter.capabilities;
        log_dec(
            b"[scp] type0=",
            &[
                u32::from(adapter.type0.unwrap_or(0)),
                u32::from(adapter.type1.unwrap_or(0)),
                u32::from(c.map_or(0, |c| c.min_mv)),
                u32::from(c.map_or(0, |c| c.max_mv)),
                u32::from(c.map_or(0, |c| c.min_ma)),
                u32::from(c.map_or(0, |c| c.max_ma)),
                u32::from(c.and_then(|c| c.vstep_mv).unwrap_or(0)),
                u32::from(c.and_then(|c| c.istep_ma).unwrap_or(0)),
                u32::from(c.and_then(|c| c.max_power_dw).unwrap_or(0)),
            ],
            // r318: the current range and step too (the minimum current
            // is the start's first current write).
            &[b" type1=", b" mV=", b"-", b" mA=", b"-", if trigger.scp_steps_defaulted() { b" step(default)=" } else { b" step=" }, b"/", b" dW=", b"\r\n"],
        );
    }
    if let Some(adapter) = trigger.fcp_adapter() {
        for (i, slot) in FCP_LEVELS.iter().enumerate() {
            slot.store(adapter.levels().get(i).copied().unwrap_or(0), Ordering::Relaxed);
        }
        FCP_POWER_MW.store(adapter.max_power_mw.unwrap_or(0), Ordering::Relaxed);
    }
    if let Some((lo, hi, step)) = trigger.scp_adapter().and_then(sw::scp_range) {
        SCP_MIN_MV.store(lo, Ordering::Relaxed);
        SCP_MAX_MV.store(hi, Ordering::Relaxed);
        SCP_STEP_MV.store(step, Ordering::Relaxed);
        let ma = trigger
            .scp_adapter()
            .and_then(|a| a.capabilities)
            .map_or(0, |c| c.max_ma);
        SCP_MAX_MA.store(ma, Ordering::Relaxed);
    }
    SW_FELL_BACK.store(trigger.fell_back(), Ordering::Relaxed);
    SW_WRITTEN.store(trigger.phase() == SwPhase::Holding, Ordering::Relaxed);
    if let Some((_, ma)) = trigger.setpoint() {
        SW_SET_MA.store(ma.unwrap_or(0), Ordering::Relaxed);
    }
}

/// r269: FAILURE codes for the single-wire failures (STATE_FAILED).
fn sw_failure_code(failure: SwFailure) -> u8 {
    match failure {
        SwFailure::Silent => 3,
        SwFailure::Wire => 4,
        SwFailure::NotFcp => 8,
        SwFailure::NotScp => 9,
        SwFailure::NotOffered => 10,
        SwFailure::Protection => 11,
        SwFailure::Readback => 12,
        SwFailure::Request => 13,
    }
}

/// r269: the screens' and console's name of a FAILURE code (the font has
/// no lower case and an unusable X).
pub fn sw_failure_name(code: u8) -> &'static [u8] {
    match code {
        1 => b"NODCP",
        2 => b"NOENTRY",
        3 => b"SILENT",
        4 => b"WIRE",
        5 => b"NO VBUS",
        6 => b"PD BUSY",
        8 => b"NOT FCP",
        9 => b"NO SCP/FCP",
        10 => b"NOT OFFERED",
        11 => b"PROTECT",
        12 => b"READBACK",
        13 => b"NO SETPOINT",
        // r314: UFCS (qc_task/ufcs.rs).
        20 => b"NO HANDSHAKE",
        21 => b"SHORTED",
        22 => b"NO ACK",
        23 => b"NO CAPS",
        24 => b"NO ACCEPT",
        25 => b"NO PWR RDY",
        26 => b"WIRE",
        27 => b"SRC EXIT",
        _ => b"",
    }
}

/// r257: the FAILURE code of a failed AFC request exchange: 3 SILENT (no
/// slave ping ever), 7 REFUSED (the adapter answered the first ping but
/// did not complete the exchange; the EP-TA200, a 9 V adapter, does that
/// to the 12 V request), 4 WIRE (timing or other damage). r290: that
/// "refusal" was most likely the adapter's multi-byte reply list running
/// past the old 2 ms skip; the reply is decoded now (afc_follow_reply),
/// and a list without the target's voltage is AFC_NOT_OFFERED.
fn failure_code<E>(error: single_wire_protocols::Error<E>) -> u8 {
    match error {
        single_wire_protocols::Error::Timeout => 3,
        single_wire_protocols::Error::Framing => 7,
        _ => 4,
    }
}

/// One console line: `prefix` + the failure's name.
fn log_failure(prefix: &[u8], failure: u8) {
    let name = failure_name(failure);
    let mut d = [0u8; 48];
    let mut n = push_bytes(&mut d, 0, prefix);
    n = push_bytes(&mut d, n, name);
    n = push_crlf(&mut d, n);
    log(&d[..n]);
}

fn failure_name(failure: u8) -> &'static [u8] {
    match failure {
        3 => b"SILENT",
        7 => b"REFUSED",
        AFC_NOT_OFFERED => b"NOT OFFERED",
        _ => b"WIRE",
    }
}

/// r290: the AFC FAILURE code for an adapter whose reply list holds no
/// byte with the target's voltage code (the same code and name as the
/// FCP/SCP NotOffered, sw_failure_code).
const AFC_NOT_OFFERED: u8 = 10;

/// r290: log the adapter's reply to an AFC request: `[afc] rx 08 46 79`
/// when it decoded, else what was captured — the partial bytes, the edge
/// count, the closing ping's offset and the raw edge deltas in µs (the
/// first from the capture start; the line starts low and toggles).
fn log_afc_reply(reply: &afc::Reply) {
    const DELTAS_MAX: usize = 64;
    let mut d = [0u8; 512];
    let mut n = 0;
    let put = |d: &mut [u8; 512], n: &mut usize, s: &[u8]| {
        *n = push_bytes(d, *n, s);
    };
    if reply.decoded() {
        put(&mut d, &mut n, b"[afc] rx");
        for &byte in reply.bytes() {
            put(&mut d, &mut n, b" ");
            n = crate::push_hex8(&mut d, n, u32::from(byte));
        }
    } else if reply.edges().is_empty() {
        put(&mut d, &mut n, b"[afc] rx none (no reply data)");
    } else {
        put(&mut d, &mut n, b"[afc] rx undecoded bytes=");
        for &byte in reply.bytes() {
            n = crate::push_hex8(&mut d, n, u32::from(byte));
            put(&mut d, &mut n, b" ");
        }
        put(&mut d, &mut n, b"edges=");
        n = crate::push_dec(&mut d, n, reply.edges().len() as u32);
        if reply.overflow() {
            put(&mut d, &mut n, b"+");
        }
        put(&mut d, &mut n, b" ping=");
        n = crate::push_dec(&mut d, n, u32::from(reply.ping_at()));
        put(&mut d, &mut n, b" d:");
        let mut prev = 0u16;
        for &edge in reply.edges().iter().take(DELTAS_MAX) {
            put(&mut d, &mut n, b" ");
            n = crate::push_dec(&mut d, n, u32::from(edge - prev));
            prev = edge;
        }
        if reply.edges().len() > DELTAS_MAX {
            put(&mut d, &mut n, b" ..");
        }
    }
    put(&mut d, &mut n, b"\r\n");
    log(&d[..n]);
}

/// r290: judge the adapter's reply to the request byte `sent` for
/// `target` (Samsung's set_afc_charger_handshaking, afc.rs module docs).
/// An echo — or a reply that did not decode (the pre-r290 behaviour
/// accepted any reply) — keeps `sent`. A decoded list without the echo
/// is the adapter's supported list: its entry with the target's voltage
/// code is re-sent once and becomes the request in force; no such entry
/// is NOT OFFERED. Returns the byte in force and the extra exchanges
/// sent, or a FAILURE code.
fn afc_follow_reply(
    phy: &mut DmWire,
    target: u16,
    sent: u8,
    reply: &afc::Reply,
) -> Result<(u8, u8), u8> {
    log_afc_reply(reply);
    if !reply.decoded() || reply.accepted(sent) {
        return Ok((sent, 0));
    }
    let Some(offer) = reply.find_voltage_code(afc_voltage(target).code()) else {
        log_dec(
            b"[afc] adapter offers no ",
            &[u32::from(target / 1000)],
            &[b"v byte\r\n"],
        );
        return Err(AFC_NOT_OFFERED);
    };
    let mut d = [0u8; 48];
    let mut n = 0;
    n = push_bytes(&mut d, n, b"[afc] adapter offers 0x");
    n = crate::push_hex8(&mut d, n, u32::from(offer));
    let tail = b", re-sending\r\n";
    n = push_bytes(&mut d, n, tail);
    log(&d[..n]);
    let again = afc::request_byte(phy, offer).map_err(failure_code)?;
    log_afc_reply(&again);
    if again.decoded() && !again.accepted(offer) {
        log(b"[afc] offered byte not echoed\r\n");
        return Err(7);
    }
    Ok((offer, 1))
}

/// r257: the most request exchanges sent per target (the first plus the
/// repeats while VBUS has not followed — see the AfcActive arm).
const AFC_SENDS_MAX: u8 = 10;

/// r257: the receive envelope's peak in mV for the AFC screen.
fn publish_rx_peak(max_raw: u16, samples: u32) {
    let mv = if samples == 0 {
        0
    } else {
        let vdda = adc::vdda_mv().unwrap_or(3300);
        (u32::from(max_raw) * vdda / 4095).min(u32::from(u16::MAX)) as u16
    };
    AFC_RX_PEAK_MV.store(mv, Ordering::Relaxed);
}

/// The AFC voltage for a mV target (AFC_TARGETS_MV). 12 V is the fnb58
/// extension — AFC_TARGETS_MV's doc.
fn afc_voltage(target_mv: u16) -> AfcVoltage {
    match target_mv {
        9000 => AfcVoltage::V9,
        12000 => AfcVoltage::V12,
        _ => AfcVoltage::V5,
    }
}

/// Route a settled session to its request: fixed voltages drive and
/// follow; a continuous target takes the mode (from the current output)
/// and steps toward it. `from` is the fixed voltage the session holds.
fn dispatch(
    session: Session,
    request: Request,
    from: Voltage,
    now: u64,
    vbus_mv: u32,
) -> State {
    match request {
        // r314: a wire protocol picked while a QC2/QC3 session runs (the
        // entry handshake routes wire requests itself, so only a commit
        // from an active session gets here). Up to r313 this logged
        // "internal: single-wire in dispatch" and stopped. Now: request
        // QC 5 V, release, and start over (State::Rearming).
        Request::Afc(_) | Request::Fcp(_) | Request::Scp(_) | Request::Ufcs(_) => {
            let (dp, dm) = session.request(Voltage::V5);
            let (dp_mv, dm_mv) = drive_request(dp, dm);
            log_dec(
                b"[qc] switch to wire protocol: req 5v dp=",
                &[dp_mv, dm_mv],
                &[b"mV dm=", b"mV settle\r\n"],
            );
            STATE.store(STATE_RELEASING, Ordering::Relaxed);
            State::Rearming {
                since: now,
                released: false,
            }
        }
        Request::Fixed(Voltage::V5) => {
            let (dp, dm) = session.request(Voltage::V5);
            let (dp_mv, dm_mv) = drive_request(dp, dm);
            log_dec(
                b"[qc] 5v dp=",
                &[dp_mv, dm_mv],
                &[b"mV dm=", b"mV release\r\n"],
            );
            release_lines();
            STATE.store(STATE_OFF, Ordering::Relaxed);
            State::Off
        }
        Request::Fixed(voltage) => {
            if from == Voltage::V5 {
                // r338: no level from an older session survives.
                QC2_SET_MV.store(Voltage::V5.millivolts(), Ordering::Relaxed);
            }
            begin(session, voltage, now, vbus_mv)
        }
        Request::Continuous(target) => {
            // The output is wherever the last request left it; continuous
            // mode starts from there (kws-x1 resets to 5 V first — ours
            // starts from the honest current set point). r336: `from` was
            // always 5 V, so 9 V QC2 -> 9 V QC3 sent 20 up pulses to the
            // 12 V maximum and the 5 corrections ended at 11 V.
            let (continuous, hold) = Continuous::request(&session, from);
            let (dp_mv, dm_mv) = drive_request(hold.0, hold.1);
            SET_MV.store(continuous.set_mv(), Ordering::Relaxed);
            log_dec(
                b"[qc] continuous from=",
                &[u32::from(from.millivolts()), u32::from(target)],
                &[b"mV target=", b"mV\r\n"],
            );
            let _ = (dp_mv, dm_mv);
            QC3_REQ_MV.store(target, Ordering::Relaxed);
            STATE.store(STATE_STEPPING, Ordering::Relaxed);
            State::Stepping {
                session,
                continuous,
                target,
                // r296: the first pulse waits out the mode switch.
                next_pulse: now + qc3::ENTRY_SETTLE_MS,
                verify_at: now + qc3::ENTRY_SETTLE_MS,
                verify: Verify::new(),
                count_by: (from != Voltage::V5).then_some(now + COUNT_MAX_MS),
            }
        }
    }
}

/// One Quick Charge 3.0 pulse: `pulse` for PULSE_US, then the hold levels.
fn send_pulse(continuous: &Continuous, pulse: (Level, Level)) {
    let hold = continuous.hold();
    let _ = drive_request(pulse.0, pulse.1);
    block_for(Duration::from_micros(u64::from(qc3::PULSE_US)));
    let _ = drive_request(hold.0, hold.1);
}

/// Leave continuous mode: the 5 V pair held (a sustained pair outlasts
/// the pulse filter, so the charger reads it as a fixed request and ends
/// continuous mode), then settle behind it.
fn exit_continuous(session: Session, request: Request, now: u64) -> State {
    let (dp, dm) = session.request(Voltage::V5);
    let (dp_mv, dm_mv) = drive_request(dp, dm);
    log_dec(
        b"[qc] exit continuous dp=",
        &[dp_mv, dm_mv],
        &[b"mV dm=", b"mV settle\r\n"],
    );
    STATE.store(STATE_OFF, Ordering::Relaxed);
    match request {
        Request::Fixed(Voltage::V5) => State::Stopping(now),
        other => State::Exiting {
            since: now,
            session,
            request: other,
        },
    }
}

/// The QC2 level a measured output is at; None between levels or without a
/// reading.
fn output_level(vbus_mv: u32) -> Option<Voltage> {
    Voltage::nearest(u16::try_from(vbus_mv).unwrap_or(u16::MAX), LEVEL_TOLERANCE_MV)
}

/// Request `voltage` from `session`, drive the returned levels, and arm
/// the output follow from the last known VBUS.
fn begin(session: Session, voltage: Voltage, now: u64, vbus_mv: u32) -> State {
    let (dp, dm) = session.request(voltage);
    let (dp_mv, dm_mv) = drive_request(dp, dm);
    log_dec(
        b"[qc] req ",
        &[
            u32::from(voltage.millivolts() / 1000),
            dp_mv,
            dm_mv,
        ],
        &[b"v dp=", b"mV dm=", b"mV\r\n"],
    );
    let follow = if vbus_mv != 0 {
        OUTCOME.store(1, Ordering::Relaxed);
        Some(Follow::start(
            now,
            u16::try_from(vbus_mv).unwrap_or(u16::MAX),
            voltage.millivolts(),
        ))
    } else {
        // No output measurement to judge from — outcome stays none
        // (kws-x1 carries Option<Outcome> for exactly this case).
        OUTCOME.store(0, Ordering::Relaxed);
        None
    };
    // r338: the present level stands until the output follows. Without a
    // reading the request is all there is to show.
    if vbus_mv == 0 {
        QC2_SET_MV.store(voltage.millivolts(), Ordering::Relaxed);
    } else if let Some(level) = output_level(vbus_mv) {
        QC2_SET_MV.store(level.millivolts(), Ordering::Relaxed);
    }
    STATE.store(STATE_ACTIVE, Ordering::Relaxed);
    State::Active {
        session,
        voltage,
        follow,
        decided: false,
    }
}

/// Drive both lines to the requested levels; returns the applied mV pair
/// for the log line.
fn drive_request(dp: Level, dm: Level) -> (u32, u32) {
    let dp_mv = dac::drive(Line::Dp, Some(dp));
    let dm_mv = dac::drive(Line::Dm, Some(dm));
    (dp_mv, dm_mv)
}
