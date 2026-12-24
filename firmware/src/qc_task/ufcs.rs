//! r314: the UFCS trigger's board flow inside the QC task: the D+/D-
//! handshake, the UART phase and the session (trigger_core::ufcs, pure
//! and host-tested), the closed-loop VBUS check, the exit.
//!
//! The task ticks every millisecond while a UFCS run is live (the source
//! expects an ACK within 10 ms; the 50 ms QC tick is far too slow) and
//! returns to 50 ms when it ends.
//!
//! Console lines (all prefixed `[ufcs]`): the handshake attempt's edge
//! timings, every frame sent and received in hex with its decoded name
//! (keep-alive Pings and their ACKs excepted: one summary line every
//! 10 s), the capability list, the requests, refusals and the VBUS
//! verdict of each voltage.

use super::{
    Request, FAILURE, MODE, MODE_UFCS, OUTCOME, STATE, STATE_FAILED, STATE_OFF, UFCS_MAX_MA,
    UFCS_MAX_MV, UFCS_MIN_MV, UFCS_MODES, UFCS_NOTE, UFCS_REASON, UFCS_SET_MA, UFCS_SET_MV, log,
    log_dec, release_lines, track_ignored,
};
use crate::console::push_bytes;
use crate::ufcs_phy;
use core::sync::atomic::Ordering;
use trigger_core::single_wire as sw;
use trigger_core::ufcs::{self, Event, Frame, Packet, Phase, Session};

/// STATE values (the screens' status row).
pub const STATE_UFCS_DETECT: u8 = 10;
pub const STATE_UFCS: u8 = 11;

/// FAILURE codes (qc_task::sw_failure_name names them).
pub const FAIL_NO_HANDSHAKE: u8 = 20;
pub fn failure_code(f: ufcs::Failure) -> u8 {
    match f {
        ufcs::Failure::Echo => 21,
        ufcs::Failure::NoAck => 22,
        ufcs::Failure::NoCaps => 23,
        ufcs::Failure::NoAccept => 24,
        ufcs::Failure::NoPowerReady => 25,
        ufcs::Failure::Wire => 26,
        ufcs::Failure::SourceExit => 27,
    }
}

/// UFCS_NOTE values: the last request's outcome other than Power_Ready.
pub const NOTE_REFUSED: u8 = 1;
pub const NOTE_NOT_OFFERED: u8 = 2;

/// A partial frame older than this is dropped (tFrameReceive is 0.7 ms).
const STALE_MS: u64 = 3;
/// After Exit_UFCS_Mode the source has 200 ms to return to 5 V; VBUS is
/// judged from then on.
const EXIT_CHECK_MS: u64 = 200;
/// The longest the 5 V check waits. The r314 bench charger answered some
/// exits by cutting VBUS to ~0 V and coming back at 5.2 V within ~2 s (a
/// one-shot 400 ms read logged that as NOT back).
const EXIT_SETTLE_MS: u64 = 3_000;
/// The hold summary line's period.
const REPORT_MS: u64 = 10_000;

pub(super) struct Run {
    session: Session,
    parser: ufcs::Parser,
    baud: u32,
    last_rx: u64,
    /// The held voltage being judged against VBUS and since when.
    follow: Option<(u16, u64)>,
    /// r339: the voltage of the last Power_Ready (0 = none); UFCS_SET_MV is
    /// the one the output is at.
    ready_mv: u16,
    /// A commit for another trigger: exit, then go Off.
    switching: bool,
    last_report: u64,
    started: u64,
}

pub(super) enum Ufcs {
    /// Both lines at 0 V for HS_LOW_MS before attempt `attempt`.
    Low { since: u64, attempt: u8, target: u16 },
    /// Lines released between two attempts.
    Gap { since: u64, attempt: u8, target: u16 },
    /// The UART is up; the first Ping goes out after FIRST_PING_MS.
    Open { since: u64, target: u16 },
    Active(Run),
    /// Left UFCS mode: VBUS is checked back at 5 V (`min_mv`: the lowest
    /// reading since the exit, to log a dropout).
    ExitCheck { since: u64, min_mv: u32, recommit: bool },
}

impl Ufcs {
    /// The run needs the 1 ms tick.
    pub fn fast(&self) -> bool {
        !matches!(self, Self::ExitCheck { .. })
    }

    /// An exchange with deadlines is in flight (the handshake, caps,
    /// a request up to Power_Ready, the exit): the source resends and
    /// then soft-resets when our ACK is late, so the main loop's blocking
    /// LCD draws hold off (UFCS_EXCHANGE). The idle hold is not one: its
    /// keep-alive ACKs wait in the RX ring.
    pub fn exchanging(&self) -> bool {
        match self {
            Self::Low { .. } | Self::Gap { .. } | Self::Open { .. } => true,
            Self::Active(run) => !matches!(run.session.phase(), Phase::Holding),
            Self::ExitCheck { .. } => false,
        }
    }
}

fn line(parts: &[&[u8]]) {
    let mut d = [0u8; 128];
    let mut n = 0;
    for p in parts {
        n = push_bytes(&mut d, n, p);
    }
    n = push_bytes(&mut d, n, b"\r\n");
    log(&d[..n]);
}

fn dec(v: u32) -> ([u8; 10], usize) {
    let mut d = [0u8; 10];
    let n = crate::push_dec(&mut d, 0, v);
    (d, n)
}

/// `[ufcs] <dir> aa 20 08 00 63 PING id=0` (pd_log splits long lines).
fn log_packet(dir: &[u8], bytes: &[u8], name: &str, id: u8) {
    let mut d = [0u8; 256];
    let mut n = push_bytes(&mut d, 0, b"[ufcs] ");
    n = push_bytes(&mut d, n, dir);
    for &b in bytes {
        n = push_bytes(&mut d, n, b" ");
        n = crate::push_hex8(&mut d, n, u32::from(b));
    }
    n = push_bytes(&mut d, n, b" ");
    n = push_bytes(&mut d, n, name.as_bytes());
    n = push_bytes(&mut d, n, b" id=");
    n = crate::push_dec(&mut d, n, u32::from(id));
    n = push_bytes(&mut d, n, b"\r\n");
    log(&d[..n]);
}

fn frame_name(f: &Frame) -> &'static str {
    ufcs::cmd_name(f.kind, f.cmd)
}

fn packet_info(p: &Packet) -> (&'static str, u8) {
    let b = p.bytes();
    let h = u16::from(b[1]) << 8 | u16::from(b[2]);
    (ufcs::cmd_name((h & 7) as u8, b[3]), ((h >> 9) & 0xF) as u8)
}

/// Start a run: both lines low (the handshake's 50 ms), the pre-state of
/// the lines logged (a BC1.2 DCP shows D+ = D-).
pub(super) fn start(now: u64, target: u16, dp_mv: Option<u16>, dm_mv: Option<u16>) -> Ufcs {
    log_dec(
        b"[ufcs] start target=",
        &[
            u32::from(target),
            u32::from(dp_mv.unwrap_or(0)),
            u32::from(dm_mv.unwrap_or(0)),
        ],
        &[b"mV dp=", b"mV dm=", b"mV (handshake)\r\n"],
    );
    for slot in [&UFCS_SET_MV, &UFCS_SET_MA] {
        slot.store(0, Ordering::Relaxed);
    }
    UFCS_NOTE.store(0, Ordering::Relaxed);
    OUTCOME.store(0, Ordering::Relaxed);
    FAILURE.store(0, Ordering::Relaxed);
    STATE.store(STATE_UFCS_DETECT, Ordering::Relaxed);
    ufcs_phy::lines_low();
    Ufcs::Low {
        since: now,
        attempt: 0,
        target,
    }
}

fn log_attempt(attempt: u8, a: &ufcs::HsAttempt) {
    let mut d = [0u8; 160];
    let mut n = push_bytes(&mut d, 0, b"[ufcs] hs #");
    n = crate::push_dec(&mut d, n, u32::from(attempt) + 1);
    n = push_bytes(&mut d, n, if a.pre_high { b" pre=1" } else { b" pre=0" });
    let opt = |d: &mut [u8; 160], n: usize, label: &[u8], v: Option<u32>| {
        let n = push_bytes(d, n, label);
        match v {
            Some(us) => crate::push_dec(d, n, us),
            None => push_bytes(d, n, b"-"),
        }
    };
    n = opt(&mut d, n, b" rise=", a.rise_us[0]);
    n = opt(&mut d, n, b",", a.rise_us[1]);
    n = opt(&mut d, n, b" fall=", a.fall_us[0]);
    n = opt(&mut d, n, b",", a.fall_us[1]);
    n = opt(&mut d, n, b" up=", a.up_us);
    n = push_bytes(&mut d, n, b"us");
    if a.ok {
        n = push_bytes(
            &mut d,
            n,
            if a.after_release { b" UP after D- release" } else { b" UP in 4th signal" },
        );
    } else {
        n = push_bytes(&mut d, n, b" no answer");
    }
    if a.mirrored() {
        n = push_bytes(&mut d, n, b" (edges mirrored: DCP short)");
    }
    n = push_bytes(&mut d, n, b"\r\n");
    log(&d[..n]);
}

fn fail(code: u8, why: &[u8]) -> Option<Ufcs> {
    line(&[b"[ufcs] fail ", super::sw_failure_name(code), b" ", why]);
    FAILURE.store(code, Ordering::Relaxed);
    STATE.store(STATE_FAILED, Ordering::Relaxed);
    UFCS_SET_MV.store(0, Ordering::Relaxed);
    if ufcs_phy::claimed() {
        ufcs_phy::release();
    }
    release_lines();
    None
}

/// One tick. None = the run ended (the task goes Off).
pub(super) fn step(u: Ufcs, now: u64, request: Request, commit: bool, vbus_mv: u32) -> Option<Ufcs> {
    match u {
        Ufcs::Low {
            since,
            attempt,
            target,
        } => {
            if commit && request != Request::Ufcs(target) {
                log(b"[ufcs] cancelled by a new commit (re-commit to start)\r\n");
                release_lines();
                STATE.store(STATE_OFF, Ordering::Relaxed);
                return None;
            }
            if now.saturating_sub(since) < ufcs::HS_LOW_MS {
                return Some(Ufcs::Low {
                    since,
                    attempt,
                    target,
                });
            }
            // ~27 ms busy-wait at most (the pulses are timed in us).
            let mut pins = ufcs_phy::HsLines::new();
            let a = ufcs::hs_attempt(&mut pins);
            log_attempt(attempt, &a);
            if a.ok {
                ufcs_phy::claim(ufcs::BAUDS[0]);
                log(b"[ufcs] uart up 115200 8N1 tx=D- rx=D+ (dacs off)\r\n");
                return Some(Ufcs::Open { since: now, target });
            }
            release_lines();
            if attempt + 1 >= ufcs::HS_ATTEMPTS {
                return fail(FAIL_NO_HANDSHAKE, b"(D+ never answered the D- pulses)");
            }
            Some(Ufcs::Gap {
                since: now,
                attempt: attempt + 1,
                target,
            })
        }
        Ufcs::Gap {
            since,
            attempt,
            target,
        } => {
            if now.saturating_sub(since) < ufcs::HS_GAP_MS {
                return Some(Ufcs::Gap {
                    since,
                    attempt,
                    target,
                });
            }
            ufcs_phy::lines_low();
            Some(Ufcs::Low {
                since: now,
                attempt,
                target,
            })
        }
        Ufcs::Open { since, target } => {
            if now.saturating_sub(since) < ufcs::FIRST_PING_MS {
                return Some(Ufcs::Open { since, target });
            }
            Some(Ufcs::Active(Run {
                session: Session::new(now, u32::from(target), ufcs::MODE_MAX_MA),
                parser: ufcs::Parser::new(),
                baud: ufcs::BAUDS[0],
                last_rx: now,
                follow: None,
                ready_mv: 0,
                switching: false,
                last_report: now,
                started: now,
            }))
        }
        Ufcs::Active(run) => active(run, now, request, commit, vbus_mv),
        Ufcs::ExitCheck { since, min_mv, recommit } => {
            let min_mv = min_mv.min(vbus_mv);
            let elapsed = now.saturating_sub(since);
            let ok = sw::output_reached(5000, u16::try_from(vbus_mv).unwrap_or(u16::MAX));
            // A commit during the check waits for it and is replayed after
            // (the bench charger sometimes drops VBUS to ~0 V for ~1.6 s
            // after Exit; a commit that ended the check was lost, so the
            // UI's OK did nothing).
            let recommit = recommit || commit;
            if elapsed < EXIT_CHECK_MS || (!ok && elapsed < EXIT_SETTLE_MS) {
                return Some(Ufcs::ExitCheck { since, min_mv, recommit });
            }
            // Kept under one 64-byte log entry.
            log_dec(
                b"[ufcs] after exit vbus=",
                &[vbus_mv, min_mv, elapsed as u32],
                &[b"mV min=", b"mV t=", if ok { b"ms 5V ok\r\n" } else { b"ms NOT 5V\r\n" }],
            );
            STATE.store(STATE_OFF, Ordering::Relaxed);
            if recommit {
                super::COMMIT.store(true, Ordering::Relaxed);
            }
            None
        }
    }
}

fn active(mut run: Run, now: u64, request: Request, commit: bool, vbus_mv: u32) -> Option<Ufcs> {
    if commit {
        match request {
            Request::Ufcs(0) => {
                log(b"[ufcs] stop: exit requested\r\n");
                run.session.exit();
            }
            Request::Ufcs(t) => {
                log_dec(b"[ufcs] retarget ", &[u32::from(t)], &[b"mV\r\n"]);
                UFCS_NOTE.store(0, Ordering::Relaxed);
                run.session.set_target(u32::from(t));
            }
            _ => {
                log(b"[ufcs] switch: exiting (re-commit to enter the other trigger)\r\n");
                run.session.exit();
                run.switching = true;
            }
        }
    }

    let ov = super::UFCS_MODE_OVERRIDE.load(Ordering::Relaxed);
    run.session.set_mode_override((ov != 0).then_some(ov));

    // Receive: every byte through the parser; frames to the session.
    let mut buf = [0u8; 64];
    loop {
        let n = ufcs_phy::read(&mut buf);
        if n == 0 {
            break;
        }
        run.last_rx = now;
        for &b in &buf[..n] {
            run.parser.push(b);
            while let Some(r) = run.parser.next() {
                match r {
                    Ok(f) => {
                        // A keep-alive Ping's ACK stays off the console.
                        let quiet = f.is_control(ufcs::ctrl::ACK) && run.session.keepalive_outstanding();
                        if !quiet {
                            log_packet(b"rx", f.raw.bytes(), frame_name(&f), f.id);
                        }
                        run.session.receive(now, &f);
                    }
                    Err(drop) => {
                        let why: &[u8] = match drop {
                            ufcs::Drop::NoSync => b"nosync",
                            ufcs::Drop::Type => b"type",
                            ufcs::Drop::Length => b"length",
                            ufcs::Drop::Crc => b"crc",
                            ufcs::Drop::Stale => b"stale",
                        };
                        line(&[b"[ufcs] rx drop ", why]);
                    }
                }
            }
        }
    }
    if run.parser.pending() > 0 && now.saturating_sub(run.last_rx) > STALE_MS {
        let (d, n) = dec(run.parser.pending() as u32);
        run.parser.reset();
        line(&[b"[ufcs] rx drop stale partial frame bytes=", &d[..n]]);
    }

    // Transmit.
    if let Some(pkt) = run.session.poll(now) {
        // tACKtransmit: at least 100 us after the last received byte.
        ufcs_phy::spin_us(150);
        let ok = ufcs_phy::write(pkt.bytes());
        let (name, id) = packet_info(&pkt);
        if !(run.session.keepalive_outstanding() && name == "PING") {
            log_packet(b"tx", pkt.bytes(), name, id);
        }
        if !ok {
            log(b"[ufcs] tx stalled\r\n");
        }
    }

    // Events.
    while let Some(e) = run.session.take_event() {
        event(&mut run, e, now, vbus_mv);
    }
    if run.session.baud() != run.baud {
        run.baud = run.session.baud();
        ufcs_phy::set_baud(run.baud);
    }

    // Closed loop: the held voltage against VBUS.
    if let Some((mv, since)) = run.follow {
        let vbus = u16::try_from(vbus_mv).unwrap_or(u16::MAX);
        let elapsed = now.saturating_sub(since);
        // Give the meter a fresh reading after Power_Ready first.
        if elapsed >= 300 && sw::output_reached(mv, vbus) {
            log_dec(b"[ufcs] verify set=", &[u32::from(mv), vbus_mv], &[b"mV vbus=", b"mV ok\r\n"]);
            UFCS_SET_MV.store(mv, Ordering::Relaxed);
            OUTCOME.store(2, Ordering::Relaxed);
            run.follow = None;
        } else if elapsed > sw::OUTPUT_SETTLE_MS {
            log_dec(
                b"[ufcs] verify set=",
                &[u32::from(mv), vbus_mv],
                &[b"mV vbus=", b"mV MISMATCH\r\n"],
            );
            OUTCOME.store(3, Ordering::Relaxed);
            run.follow = None;
        }
    }

    if run.follow.is_none()
        && run.ready_mv != 0
        && run.session.phase() == Phase::Holding
        && let Some((_, vbus)) = track_ignored(&UFCS_SET_MV, None, vbus_mv)
        && sw::output_reached(run.ready_mv, vbus)
    {
        UFCS_SET_MV.store(run.ready_mv, Ordering::Relaxed);
        OUTCOME.store(2, Ordering::Relaxed);
        log(b"[ufcs] verify: output reached late\r\n");
    }

    match run.session.phase() {
        Phase::Ping | Phase::Caps => STATE.store(STATE_UFCS_DETECT, Ordering::Relaxed),
        Phase::Holding | Phase::Request | Phase::PowerReady | Phase::Exiting => {
            STATE.store(STATE_UFCS, Ordering::Relaxed);
            if run.session.phase() == Phase::Holding && now.saturating_sub(run.last_report) >= REPORT_MS {
                run.last_report = now;
                log_dec(
                    b"[ufcs] hold set=",
                    &[
                        u32::from(run.ready_mv),
                        vbus_mv,
                        run.session.pings(),
                        ufcs_phy::RX_ERRORS.load(Ordering::Relaxed),
                        ((now - run.started) / 1000) as u32,
                    ],
                    &[b"mV vbus=", b"mV pings=", b" rxerr=", b" t=", b"s\r\n"],
                );
            }
        }
        Phase::Exited { acked } => {
            ufcs_phy::release();
            release_lines();
            UFCS_SET_MV.store(0, Ordering::Relaxed);
            UFCS_SET_MA.store(0, Ordering::Relaxed);
            log(if acked {
                b"[ufcs] exit acked, lines released\r\n"
            } else {
                b"[ufcs] exit unanswered, lines released\r\n"
            });
            STATE.store(STATE_OFF, Ordering::Relaxed);
            if run.switching {
                return None;
            }
            return Some(Ufcs::ExitCheck {
                since: now,
                min_mv: vbus_mv,
                recommit: false,
            });
        }
        Phase::Failed(f) => {
            // After the link was up, the source's 1 s watchdog would cut
            // VBUS when we fall silent: tell it to leave UFCS mode first.
            if !matches!(f, ufcs::Failure::NoAck | ufcs::Failure::Echo | ufcs::Failure::SourceExit) {
                ufcs_phy::spin_us(3_000);
                let _ = ufcs_phy::write(Packet::control(ufcs::ADDR_SOURCE, 0, ufcs::ctrl::EXIT).bytes());
                ufcs_phy::spin_us(3_000);
                log(b"[ufcs] sent Exit_UFCS_Mode before releasing\r\n");
            }
            return fail(failure_code(f), f.name().as_bytes());
        }
    }
    Some(Ufcs::Active(run))
}

fn event(run: &mut Run, e: Event, now: u64, vbus_mv: u32) {
    match e {
        Event::Acked { .. } => {}
        Event::AckId { got, want } => {
            log_dec(b"[ufcs] ack id=", &[u32::from(got), u32::from(want)], &[b" want=", b"\r\n"]);
        }
        Event::Nck => log(b"[ufcs] NCK: resending\r\n"),
        Event::Retry { kind, cmd, try_no } => {
            let (d, n) = dec(u32::from(try_no));
            line(&[b"[ufcs] no ack: resend ", ufcs::cmd_name(kind, cmd).as_bytes(), b" #", &d[..n]]);
        }
        Event::Baud(b) => {
            log_dec(b"[ufcs] no ack at this rate: trying ", &[b], &[b" baud\r\n"]);
        }
        Event::Caps(count) => {
            let modes = run.session.modes();
            let (mut lo, mut hi, mut ma) = (u32::MAX, 0, 0);
            for m in modes {
                log_dec(
                    b"[ufcs] cap ",
                    &[
                        u32::from(m.number),
                        m.min_mv,
                        m.max_mv,
                        m.min_ma,
                        m.max_ma,
                        m.step_mv,
                        m.step_ma,
                    ],
                    &[b": ", b"-", b"mV ", b"-", b"mA step ", b"mV/", b"mA\r\n"],
                );
                lo = lo.min(m.min_mv);
                hi = hi.max(m.max_mv);
                ma = ma.max(m.max_ma);
            }
            log_dec(b"[ufcs] caps: ", &[u32::from(count)], &[b" mode(s)\r\n"]);
            UFCS_MODES.store(count, Ordering::Relaxed);
            UFCS_MIN_MV.store(lo.min(65_535) as u16, Ordering::Relaxed);
            UFCS_MAX_MV.store(hi.min(65_535) as u16, Ordering::Relaxed);
            UFCS_MAX_MA.store(ma.min(65_535) as u16, Ordering::Relaxed);
        }
        Event::Requesting(p) => {
            log_dec(
                b"[ufcs] request mode=",
                &[u32::from(p.mode), u32::from(p.number), p.mv, p.ma],
                &[b" (listed ", b") ", b"mV ", b"mA\r\n"],
            );
        }
        Event::ModeRetry { from, to } => {
            log_dec(
                b"[ufcs] refused as mode ",
                &[u32::from(from), u32::from(to)],
                &[b": retrying as the listed mode ", b"\r\n"],
            );
        }
        Event::NotOffered(mv) => {
            log_dec(b"[ufcs] not offered: ", &[mv], &[b"mV is outside every mode\r\n"]);
            UFCS_NOTE.store(NOTE_NOT_OFFERED, Ordering::Relaxed);
        }
        Event::Accepted => log(b"[ufcs] accepted\r\n"),
        Event::Refused(r) => {
            let (d, n) = dec(u32::from(r.reason));
            line(&[
                b"[ufcs] refused ",
                ufcs::cmd_name(r.kind, r.cmd).as_bytes(),
                b": ",
                ufcs::reason_name(r.reason).as_bytes(),
                b" (",
                &d[..n],
                b")",
            ]);
            UFCS_NOTE.store(NOTE_REFUSED, Ordering::Relaxed);
            UFCS_REASON.store(r.reason, Ordering::Relaxed);
        }
        Event::PowerReady(p) => {
            log_dec(
                b"[ufcs] power ready ",
                &[p.mv, p.ma, vbus_mv],
                &[b"mV ", b"mA vbus(now)=", b"mV\r\n"],
            );
            run.ready_mv = p.mv.min(65_535) as u16;
            if vbus_mv == 0 {
                UFCS_SET_MV.store(run.ready_mv, Ordering::Relaxed);
            }
            UFCS_SET_MA.store(p.ma.min(65_535) as u16, Ordering::Relaxed);
            MODE.store(MODE_UFCS, Ordering::Relaxed);
            OUTCOME.store(1, Ordering::Relaxed);
            run.follow = Some((run.ready_mv, now));
        }
        Event::SourceMsg { kind, cmd, refused } => {
            line(&[
                b"[ufcs] source sent ",
                ufcs::cmd_name(kind, cmd).as_bytes(),
                if refused { b": ACK + Refuse(unsupported)" } else { b": ACK" },
            ]);
        }
        Event::SourceInfo { mv, ma } => {
            log_dec(b"[ufcs] source info ", &[mv, ma], &[b"mV ", b"mA\r\n"]);
        }
        Event::SoftReset { ours } => log(if ours {
            b"[ufcs] retries exhausted: Soft_Reset sent\r\n"
        } else {
            b"[ufcs] source sent Soft_Reset\r\n"
        }),
        Event::Echo => log(b"[ufcs] echo: our own frame came back - D+/D- still shorted, no UFCS source\r\n"),
        Event::Failed(_) | Event::Exited { .. } => {}
    }
}
