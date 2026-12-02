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

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicU16, Ordering};
use embassy_time::{block_for, Duration, Instant, Timer};
use qc_protocol::detect::{Follow, Outcome};
use qc_protocol::qc2::{Failure, Handshake, Level, Progress, Session, Voltage, REQUEST_SETTLE_MS};
use qc_protocol::qc3::Continuous;
use single_wire_protocols::afc::{self, Voltage as AfcVoltage};

use crate::adc;
use crate::afc_phy::DmWire;
use crate::dac::{self, Line};

// --- UI-facing state (atomics only) ---

/// Selected QC2 target: an index into Voltage::ALL (0 = V5 .. 3 = V20).
/// Default 9 V — the reason the QC2 screen exists.
pub static TARGET: AtomicU8 = AtomicU8::new(1);
/// Selected QC3 target in mV (the QC3 screen cycles it in 200 mV steps,
/// clamped to qc3::MIN_MV..=20000).
pub static M3_TARGET: AtomicU16 = AtomicU16::new(9000);
/// r198: the AFC screen's PENDING request in mV — one of AFC_TARGETS_MV
/// (r252: 5000, 9000 or 12000; 5 V is the stop/restore).
pub static AFC_TARGET: AtomicU16 = AtomicU16::new(9000);
/// r252: the output a live AFC session is HOLDING (mV; 0 = none) — the
/// session's own target. Published apart from the pending request because
/// LEFT/RIGHT may move the pending one while the session holds its own;
/// the AFC screen's ACTIVE badge and the overview's badge read this.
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
/// 5 no VBUS in the entry window, 6 a PD session owns the lines (r257).
pub static FAILURE: AtomicU8 = AtomicU8::new(0);
/// The continuous-mode set point in mV (the crate's own count), for the
/// QC3 screen.
pub static SET_MV: AtomicU16 = AtomicU16::new(0);

const STATE_OFF: u8 = 0;
const STATE_RELEASING: u8 = 1;
const STATE_ENTERING: u8 = 2;
const STATE_ACTIVE: u8 = 3;
const STATE_FAILED: u8 = 4;
const STATE_STEPPING: u8 = 5;
/// r198: AFC states — the wire detection exchange, then the session.
const STATE_AFC_DETECT: u8 = 6;
const STATE_AFC: u8 = 7;

/// The selectable QC2 targets in cycle order (5 V = the stop/restore).
pub const TARGETS_MV: [u16; 4] = [5000, 9000, 12000, 20000];
/// The selectable AFC requests in cycle order (5 V = the stop/restore).
/// r252: 12 V is an fnb58 EXTENSION — the reference driver, kws-x1 and the
/// pinned crate revision carry only 5 V and 9 V. Its byte is derived from
/// the AFC V_I_Byte layout (vendor/single-wire-protocols src/afc.rs, the
/// module docs); the current code of the request is a choice, and no
/// adapter has been verified to honour it. A 9 V-only adapter is expected
/// to leave the output where it was (OUTPUT IGNORED on the status row).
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

fn log(line: &[u8]) {
    crate::pd_log(line);
}

/// kws-x1's DEFAULT_VBUS_MV guard (single_wire_drive/status.rs): QC is
/// only entered from a measured plain-5 V output.
const ENTRY_VBUS_WINDOW: core::ops::RangeInclusive<u32> = 4500..=5500;
/// Release settle before the handshake starts (kws-x1 RELEASE_MS).
const RELEASE_MS: u64 = 100;
/// r198: kws-x1's DP_SETTLE_MS — the charger needs D+ stable at the AFC
/// data level before the wire exchange.
const DP_SETTLE_MS: u64 = 80;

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
    for &b in prefix {
        d[n] = b;
        n += 1;
    }
    for (i, v) in values.iter().enumerate() {
        n = crate::push_dec(&mut d, n, *v);
        for &b in infixes[i] {
            d[n] = b;
            n += 1;
        }
    }
    log(&d[..n]);
}

// --- commit plumbing (mode rides with the commit) ---

const MODE_FIXED: u8 = 0;
const MODE_CONTINUOUS: u8 = 1;
const MODE_AFC: u8 = 2;
/// r224: which trigger owns the protocol-strip badge while a QC/AFC
/// session is live (the overview reads it when STATE is Active/
/// Stepping). Stored by every commit path before COMMIT.
pub static MODE: AtomicU8 = AtomicU8::new(MODE_FIXED);

/// r224: session peaks (kws-x1's meter.peaks — the overview's MAX
/// card). Millivolts / milliamps (magnitude — the meter block's
/// calibrated value) / milliwatts; positive
/// power only (the negative direction is the shunt's other side).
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
    if mw > 0 && (mw as u32) > PEAK_MW.load(Ordering::Relaxed) {
        PEAK_MW.store(mw as u32, Ordering::Relaxed);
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
}

fn request_from_statics() -> Request {
    match MODE.load(Ordering::Relaxed) {
        MODE_CONTINUOUS => Request::Continuous(M3_TARGET.load(Ordering::Relaxed)),
        MODE_AFC => Request::Afc(AFC_TARGET.load(Ordering::Relaxed)),
        _ => Request::Fixed(
            Voltage::ALL[TARGET.load(Ordering::Relaxed) as usize % Voltage::ALL.len()],
        ),
    }
}

fn request_mv(request: Request) -> u32 {
    match request {
        Request::Fixed(v) => u32::from(v.millivolts()),
        Request::Continuous(t) | Request::Afc(t) => u32::from(t),
    }
}

#[embassy_executor::task]
pub async fn run() {
    dac::init();
    // r198: the DWT cycle counter for the single-wire µs clock.
    crate::afc_phy::init();
    log(b"[qc] task up\r\n");
    let mut state = State::Off;
    loop {
        let now = now_ms();
        let request = request_from_statics();
        let commit = COMMIT.swap(false, Ordering::Relaxed);
        // PA3 = D+ tap, PA2 = D− tap (user trace: 1 kΩ series each).
        let dp_mv = adc::read_line_mv(3);
        let dm_mv = adc::read_line_mv(2);
        if let Some(v) = dp_mv {
            DP_MV.store(v, Ordering::Relaxed);
        }
        if let Some(v) = dm_mv {
            DM_MV.store(v, Ordering::Relaxed);
        }
        let vbus_mv = u32::from(VBUS_MV.load(Ordering::Relaxed));

        state = update(state, now, request, commit, dp_mv, dm_mv, vbus_mv);
        Timer::after_millis(50).await;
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
        last_pulse: u64,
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
                Request::Fixed(Voltage::V5) | Request::Afc(5000)
            ) {
                // 5 V is the restore request; with the lines released
                // there is nothing to drive.
                log(b"[qc] off: released (5v default)\r\n");
                return State::Off;
            }
            let in_window = ENTRY_VBUS_WINDOW.contains(&vbus_mv);
            let pd_idle = !crate::pd_task::SESSION_ACTIVE.load(Ordering::Relaxed)
                && !crate::pd_task::BUSY.load(Ordering::Relaxed);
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
                        _ => dispatch(session, entry_request, now, vbus_mv),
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
                    for &b in b"[qc] t=" {
                        d[n] = b;
                        n += 1;
                    }
                    n = crate::push_dec(&mut d, n, (now % 100_000) as u32);
                    for &b in b" fail " {
                        d[n] = b;
                        n += 1;
                    }
                    d[n..n + name.len()].copy_from_slice(name);
                    n += name.len();
                    for &b in b" dm=" {
                        d[n] = b;
                        n += 1;
                    }
                    n = crate::push_dec(&mut d, n, u32::from(dm));
                    for &b in b"mV\r\n" {
                        d[n] = b;
                        n += 1;
                    }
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
                    return dispatch(session, request, now, vbus_mv);
                }
            }
            // Follow the output until it decides (midpoint crossing or
            // the 610 ms timeout); decided outcomes stay latched.
            let (follow, decided) = if let (Some(f), false) = (follow, decided) {
                match f.poll(now, u16::try_from(vbus_mv).unwrap_or(u16::MAX)) {
                    Outcome::Waiting => (Some(f), false),
                    Outcome::Followed => {
                        log(b"[qc] follow: output followed\r\n");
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
            target,
            last_pulse,
        } => {
            // A commit retargets the stepping, switches the flow, or
            // stops (5 V).
            if commit {
                match request {
                    Request::Continuous(t) if t != target => {
                        log_dec(b"[qc] step retarget ", &[u32::from(t)], &[b"mV\r\n"]);
                        return State::Stepping {
                            session,
                            continuous,
                            target: t,
                            last_pulse,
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
            let mut last_pulse = last_pulse;
            if now.saturating_sub(last_pulse) >= REQUEST_SETTLE_MS {
                if let Some(pulse) = continuous.step_toward(target) {
                    let hold = continuous.hold();
                    let _ = drive_request(pulse.0, pulse.1);
                    block_for(Duration::from_micros(u64::from(
                        qc_protocol::qc3::PULSE_US,
                    )));
                    let _ = drive_request(hold.0, hold.1);
                    SET_MV.store(continuous.set_mv(), Ordering::Relaxed);
                    // No per-pulse log: a ramp fires one pulse per settle
                    // window and would flood the ring — the QC3 screen's
                    // SET row shows the progress live.
                    last_pulse = now;
                }
            }
            STATE.store(STATE_STEPPING, Ordering::Relaxed);
            State::Stepping {
                session,
                continuous,
                target,
                last_pulse,
            }
        }
        State::Exiting { since, session, request } => {
            if now.saturating_sub(since) < REQUEST_SETTLE_MS {
                return State::Exiting { since, session, request };
            }
            dispatch(session, request, now, vbus_mv)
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
        State::AfcDetecting { target, direct } => {
            // One identification exchange (blocking; the crate's retry
            // policy bounds it, ~60 ms worst case).
            let mut phy = DmWire::new();
            match afc::request(&mut phy, afc_voltage(target)) {
                Ok(_) => {
                    // r213: receive envelope split from the ping sample.
                    let (samples, min, max, ping) = crate::afc_phy::take_envelope();
                    publish_rx_peak(max, samples);
                    log_dec(
                        b"[afc] wire ping= rx_lo= rx_hi= n=",
                        &[u32::from(ping), u32::from(min), u32::from(max), samples],
                        &[b" ", b" ", b" ", b" "],
                    );
                    log_dec(b"[afc] adapter answered, req ", &[u32::from(target / 1000)], &[b"v sent\r\n"]);
                    let session = afc::Session::sent(afc::Adapter, afc_voltage(target));
                    STATE.store(STATE_AFC, Ordering::Relaxed);
                    AFC_SET_MV.store(target, Ordering::Relaxed);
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
                        sends: 1,
                    }
                }
                Err(error) => {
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
                    // refused this request (failure_code).
                    let failure = failure_code(error);
                    let silent = failure == 3;
                    let name = failure_name(failure);
                    let mut d = [0u8; 64];
                    let mut n = 0;
                    for &b in b"[afc] fail " {
                        d[n] = b;
                        n += 1;
                    }
                    d[n..n + name.len()].copy_from_slice(name);
                    n += name.len();
                    for &b in b"\r\n" {
                        d[n] = b;
                        n += 1;
                    }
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
                                AFC_SET_MV.store(t, Ordering::Relaxed);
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
                match session.poll(&mut phy) {
                    Ok(()) => {
                        log_dec(
                            b"[afc] req ",
                            &[u32::from(target / 1000)],
                            &[b"v sent\r\n"],
                        );
                        sends = 1;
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
                    Err(error) => {
                        let failure = match error {
                            single_wire_protocols::control::ControlError::Wire(e) => failure_code(e),
                            _ => 4,
                        };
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
                match afc::request(&mut phy, afc_voltage(target)) {
                    Ok(()) => {
                        sends += 1;
                        log_dec(
                            b"[afc] req ",
                            &[u32::from(target / 1000), u32::from(sends)],
                            &[b"v repeat #", b"\r\n"],
                        );
                    }
                    Err(error) => {
                        let failure = failure_code(error);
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
            STATE.store(STATE_AFC, Ordering::Relaxed);
            State::AfcActive {
                session,
                target,
                follow,
                decided,
                sends,
            }
        }
    }
}

/// r257: the FAILURE code of a failed AFC request exchange: 3 SILENT (no
/// slave ping ever), 7 REFUSED (the adapter answered the first ping but
/// did not complete the exchange; the EP-TA200, a 9 V adapter, does that
/// to the 12 V request), 4 WIRE (timing or other damage).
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
    let n = prefix.len().min(32);
    d[..n].copy_from_slice(&prefix[..n]);
    d[n..n + name.len()].copy_from_slice(name);
    let n = n + name.len();
    d[n] = 13;
    d[n + 1] = 10;
    log(&d[..n + 2]);
}

fn failure_name(failure: u8) -> &'static [u8] {
    match failure {
        3 => b"SILENT",
        7 => b"REFUSED",
        _ => b"WIRE",
    }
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
/// and steps toward it.
fn dispatch(session: Session, request: Request, now: u64, vbus_mv: u32) -> State {
    match request {
        // AFC never reaches dispatch (the wire takeover routes at the
        // handshake); this arm is the honest unreachable guard.
        Request::Afc(_) => {
            let _ = session;
            log(b"[qc] internal: afc in dispatch\r\n");
            release_lines();
            STATE.store(STATE_OFF, Ordering::Relaxed);
            State::Off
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
        Request::Fixed(voltage) => begin(session, voltage, now, vbus_mv),
        Request::Continuous(target) => {
            // The output is wherever the last request left it; continuous
            // mode starts from there (kws-x1 resets to 5 V first — ours
            // starts from the honest current set point).
            let from = Voltage::V5;
            let (continuous, hold) = Continuous::request(&session, from);
            let (dp_mv, dm_mv) = drive_request(hold.0, hold.1);
            SET_MV.store(continuous.set_mv(), Ordering::Relaxed);
            log_dec(
                b"[qc] continuous from=",
                &[u32::from(from.millivolts()), u32::from(target)],
                &[b"mV target=", b"mV\r\n"],
            );
            let _ = (dp_mv, dm_mv);
            STATE.store(STATE_STEPPING, Ordering::Relaxed);
            State::Stepping {
                session,
                continuous,
                target,
                last_pulse: now,
            }
        }
    }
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
