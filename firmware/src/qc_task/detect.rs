//! r367: the DETECTION screen's run (trigger_core::detect, pure and
//! host-tested) on this task's trigger machine: the same entries, exchanges
//! and exits as the protocol pages, whose own targets stay as they are.

use super::{
    FAILURE, FCP_LEVELS, FCP_POWER_MW, METER_CUR_RAW, MODE, MODE_AFC, MODE_CONTINUOUS, MODE_FCP,
    MODE_FIXED, MODE_SCP, MODE_UFCS, OUTCOME, Request, SCP_MAX_MA, SCP_MAX_MV, SCP_MIN_MV, STATE,
    STATE_AFC, STATE_ACTIVE, STATE_FAILED, STATE_OFF, STATE_STEPPING, STATE_SW, STATE_UFCS,
    UFCS_MAX_MA, UFCS_MAX_MV, UFCS_MIN_MV, UFCS_MODES, Voltage, log, log_dec, sw_clear_published,
};
use crate::console::{push_bytes, push_crlf};
use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use trigger_core::detect::{
    Action, Dcp, Detector, End, Info, PROBES, Probe, Seen, Session, State, Verdict, Why, apple_text,
    dcp_text, end_text, text,
};
use trigger_core::single_wire::output_reached;

static START: AtomicBool = AtomicBool::new(false);
static STOP: AtomicBool = AtomicBool::new(false);

/// r370: what the main task, which has the flash, is to write for the run
/// (`trigger_core::detect_log`), its revision, and whether a new run begins.
#[derive(Clone, Copy)]
pub struct Record {
    pub state: State,
    pub revision: u32,
    pub new_run: bool,
}
static RECORD: Mutex<CriticalSectionRawMutex, Cell<Option<Record>>> = Mutex::new(Cell::new(None));
static NEW_RUN: AtomicBool = AtomicBool::new(false);
static SAVED: AtomicU32 = AtomicU32::new(0);
static SAVE_FAILED: AtomicBool = AtomicBool::new(false);
static RESTORE: Mutex<CriticalSectionRawMutex, Cell<Option<State>>> = Mutex::new(Cell::new(None));

/// The record that waits for the flash.
pub fn record() -> Option<Record> {
    RECORD.lock(Cell::take)
}

pub fn recorded(revision: u32, ok: bool) {
    if ok {
        SAVED.store(revision, Ordering::Relaxed);
    }
    SAVE_FAILED.store(!ok, Ordering::Relaxed);
}

/// After a restart of the tester: go on with this run, or show its results.
pub fn restore(state: State) {
    RESTORE.lock(|cell| cell.set(Some(state)));
}

pub fn start() {
    STOP.store(false, Ordering::Relaxed);
    START.store(true, Ordering::Relaxed);
}

pub fn stop() {
    START.store(false, Ordering::Relaxed);
    STOP.store(true, Ordering::Relaxed);
}

/// What the screen shows.
#[derive(Clone, Copy)]
pub struct Report {
    pub running: bool,
    pub step: usize,
    pub end: End,
    pub verdicts: [Verdict; PROBES],
    pub apple: Option<u8>,
    /// The lines it was read from, in mV.
    pub idle_mv: Option<(u16, u16)>,
    pub dcp: Option<Dcp>,
    /// Seconds until the run goes on after a restart; 0 = it does not wait.
    pub resumes_in: u8,
}

static REPORT: Mutex<CriticalSectionRawMutex, Cell<Report>> = Mutex::new(Cell::new(Report {
    running: false,
    step: 0,
    end: End::None,
    verdicts: [Verdict::Untested; PROBES],
    apple: None,
    idle_mv: None,
    dcp: None,
    resumes_in: 0,
}));

pub fn report() -> Report {
    REPORT.lock(Cell::get)
}

pub(super) fn publish(detector: &Detector, now_ms: u64, written: &mut u32) {
    if *written != detector.revision() {
        *written = detector.revision();
        let record = Record {
            state: detector.state(),
            revision: *written,
            // Kept while an earlier record of it still waits.
            new_run: NEW_RUN.swap(false, Ordering::Relaxed)
                | RECORD.lock(Cell::get).is_some_and(|old| old.new_run),
        };
        RECORD.lock(|cell| cell.set(Some(record)));
    }
    let new = Report {
        running: detector.running(),
        step: detector.step(),
        end: detector.end(),
        verdicts: *detector.verdicts(),
        apple: detector.apple(),
        idle_mv: detector.idle_mv(),
        dcp: detector.dcp(),
        resumes_in: detector.resumes_in(now_ms),
    };
    let old = REPORT.lock(|cell| cell.replace(new));
    if old.idle_mv != new.idle_mv
        && let Some((dp, dm)) = new.idle_mv
    {
        log_dec(
            b"[det] idle dp=",
            &[dp.into(), dm.into()],
            &[b"mV dm=", b"mV\r\n"],
        );
        line(b"APPLE", apple_text(new.apple, true).0.bytes());
    }
    if old.dcp != new.dcp && new.dcp.is_some() {
        line(b"DCP", dcp_text(new.dcp).0.bytes());
    }
    for (i, probe) in Probe::ALL.into_iter().enumerate() {
        if old.verdicts[i] != new.verdicts[i]
            && !matches!(new.verdicts[i], Verdict::Untested | Verdict::Testing)
        {
            line(probe.label(), text(probe, new.verdicts[i]).0.bytes());
        }
    }
    if new.running && !old.running {
        log(b"[det] start\r\n");
    } else if !new.running && (old.running || old.end != new.end) && new.end != End::None {
        line(b"end:", end_text(new.end).0);
    }
}

fn line(name: &[u8], text: &[u8]) {
    let mut d = [0u8; 56];
    let mut n = push_bytes(&mut d, 0, b"[det] ");
    n = push_bytes(&mut d, n, name);
    n = push_bytes(&mut d, n, b" ");
    n = push_bytes(&mut d, n, text);
    n = push_crlf(&mut d, n);
    log(&d[..n]);
}

pub(super) fn request(probe: Probe, mv: u16) -> Request {
    match probe {
        Probe::Qc2 => Request::Fixed(Voltage::nearest(mv, 0).unwrap_or(Voltage::V9)),
        Probe::Qc3 => Request::Continuous(mv),
        Probe::Afc => Request::Afc(mv),
        Probe::Fcp => Request::Fcp(mv),
        Probe::Scp => Request::Scp(mv),
        Probe::Ufcs => Request::Ufcs(mv),
    }
}

/// Before a probe's request: nothing an older session published may pass for
/// its answer. MODE names the session on the overview.
pub(super) fn prepare(probe: Probe) {
    MODE.store(
        match probe {
            Probe::Qc2 => MODE_FIXED,
            Probe::Qc3 => MODE_CONTINUOUS,
            Probe::Afc => MODE_AFC,
            Probe::Fcp => MODE_FCP,
            Probe::Scp => MODE_SCP,
            Probe::Ufcs => MODE_UFCS,
        },
        Ordering::Relaxed,
    );
    sw_clear_published();
    UFCS_MODES.store(0, Ordering::Relaxed);
    for slot in [&UFCS_MIN_MV, &UFCS_MAX_MV, &UFCS_MAX_MA] {
        slot.store(0, Ordering::Relaxed);
    }
    STATE.store(STATE_OFF, Ordering::Relaxed);
}

/// After the run: its last failure is no protocol page's.
pub(super) fn clear() {
    OUTCOME.store(0, Ordering::Relaxed);
    FAILURE.store(0, Ordering::Relaxed);
    STATE.store(STATE_OFF, Ordering::Relaxed);
}

/// The screen's buttons, and what the detector sees on this tick.
pub(super) fn step(
    detector: &mut Detector,
    now_ms: u64,
    vbus_mv: u32,
    idle: bool,
    lines: (Option<u16>, Option<u16>),
    user_commit: bool,
) -> Action {
    let vbus_mv = u16::try_from(vbus_mv).unwrap_or(u16::MAX);
    let probe = detector.asking();
    let load_ma = crate::settings::applied()
        .microamps(METER_CUR_RAW.load(Ordering::Relaxed))
        .unsigned_abs()
        / 1_000;
    let seen = Seen {
        now_ms,
        vbus_mv,
        load_ma: load_ma as u32,
        pd: crate::pd_task::blocks_legacy(),
        idle,
        session: probe.map_or(Session::Starting, |_| session(detector.target_mv(), vbus_mv)),
        info: probe.and_then(info),
        dp_mv: lines.0.unwrap_or(0),
        dm_mv: lines.1.unwrap_or(0),
        short: probe.filter(|&probe| probe == Probe::Qc2).and_then(|_| short()),
        saved: SAVED.load(Ordering::Relaxed),
        save_failed: SAVE_FAILED.load(Ordering::Relaxed),
    };
    if let Some(state) = RESTORE.lock(Cell::take) {
        detector.restore(&state, now_ms);
    }
    if START.swap(false, Ordering::Relaxed) {
        let was_running = detector.running();
        detector.start(&seen);
        if detector.running() && !was_running {
            NEW_RUN.store(true, Ordering::Relaxed);
            SAVE_FAILED.store(false, Ordering::Relaxed);
        }
    }
    // A request from a trigger page or the console ends the run; it is taken
    // once the output is back at 5 V.
    if STOP.swap(false, Ordering::Relaxed) || user_commit {
        detector.abort(now_ms);
    }
    detector.poll(&seen)
}

/// Did the Quick Charge handshake see D- follow D+, the BC1.2 short?
fn short() -> Option<bool> {
    match (STATE.load(Ordering::Relaxed), FAILURE.load(Ordering::Relaxed)) {
        (STATE_ACTIVE, _) => Some(true),
        // NOENTRY: shorted, but no Quick Charge.
        (STATE_FAILED, 2) => Some(true),
        (STATE_FAILED, 1) => Some(false),
        _ => None,
    }
}

fn session(target_mv: u16, vbus_mv: u16) -> Session {
    match STATE.load(Ordering::Relaxed) {
        STATE_FAILED => Session::Failed(why(FAILURE.load(Ordering::Relaxed))),
        // QC3 has no verdict of its own: the output is.
        STATE_STEPPING if output_reached(target_mv, vbus_mv) => Session::Followed,
        STATE_STEPPING => Session::Live,
        STATE_ACTIVE | STATE_AFC | STATE_SW | STATE_UFCS => match OUTCOME.load(Ordering::Relaxed) {
            2 => Session::Followed,
            3 => Session::Ignored,
            _ => Session::Live,
        },
        _ => Session::Starting,
    }
}

/// FAILURE's codes (its doc, and `sw_failure_name`).
fn why(code: u8) -> Why {
    match code {
        1 | 2 | 3 | 8 | 9 | 20 | 21 => Why::Silent,
        7 | 10 | 13 => Why::Refused,
        5 => Why::NoVbus,
        _ => Why::Broken,
    }
}

fn info(probe: Probe) -> Option<Info> {
    let get = |slot: &core::sync::atomic::AtomicU16| slot.load(Ordering::Relaxed);
    match probe {
        Probe::Fcp => Info::levels(
            [get(&FCP_LEVELS[0]), get(&FCP_LEVELS[1]), get(&FCP_LEVELS[2])],
            FCP_POWER_MW.load(Ordering::Relaxed),
        ),
        Probe::Scp => Info::range(get(&SCP_MIN_MV), get(&SCP_MAX_MV), get(&SCP_MAX_MA)),
        Probe::Ufcs => Info::range(get(&UFCS_MIN_MV), get(&UFCS_MAX_MV), get(&UFCS_MAX_MA)),
        _ => None,
    }
}
