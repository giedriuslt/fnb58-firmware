//! r269: Huawei FCP and SCP triggers over the shared D- single-wire link.
//!
//! The wire layer (160 us UI, pings, 1/4-UI syncs, MSB-first bytes with
//! odd parity, CRC-8/0x39, ACK/NACK replies, three attempts per read) and
//! the register maps live in the vendored `single-wire-protocols` crate
//! (vendor/single-wire-protocols: `wire.rs`, `fcp.rs`, `scp.rs`,
//! `scp/control.rs`), which cites its sources:
//!
//! - the public draft "移动通信终端快速充电技术要求和测试方法", Appendix B
//!   (B.2-B.5 framing and timing, B.9 command tables, Tables B.10-B.27);
//! - Huawei's kernel drivers at Huawei-Dev/android_kernel_huawei_kirin970
//!   f99bc558: `adapter_protocol_fcp.c` (FCP registers 0x21/0x22/0x28/
//!   0x2b/0x2c/0x30+), `adapter_protocol_scp.c/.h` (SCP type and rating
//!   registers 0x7e/0x80/0x81/0x90-0x9c) and `sc8545_protocol.c/.h`
//!   (reply framing, three retries, and the entry: "transmit vdp_src_BC1.2
//!   signal" = D+ 0.6 V, wait ~1 s for the HVDCP window, wait for
//!   D- < 0.325 V, then ping).
//!
//! This module is the trigger on top: which protocol to detect, the SCP ->
//! FCP fallback, choosing a setpoint the adapter can take, the keepalive
//! cadence that keeps SCP's 2 s watchdog (and FCP's status) fed, and the
//! stop. It runs AT MOST ONE wire transaction per [`Trigger::poll`] so the
//! firmware's 50 ms task tick stays responsive. Electrical entry (BC1.2
//! DCP short, D- release), line ownership and VBUS checks stay with the
//! caller (firmware/src/qc_task.rs).

use single_wire_protocols::control::{ControlError, RequestError};
use single_wire_protocols::{Error, Transport, fcp, scp};

/// Communication refresh period in ms while an output is held. SCP's
/// session programs a 2 s watchdog (`scp::control`, WATCHDOG = 4 x 0.5 s);
/// one refresh queues three reads, run one per 50 ms tick, so a 500 ms
/// period keeps every gap well under 2 s (kws-x1's REFRESH_MS). FCP has no
/// documented watchdog; the same status poll proves the adapter listens.
pub const REFRESH_MS: u64 = 500;
/// The tester's SCP setpoint envelope (adapter ratings only narrow it).
pub const SCP_MIN_MV: u16 = 3_000;
pub const SCP_MAX_MV: u16 = 20_000;
pub const SCP_MAX_MA: u16 = 5_000;
/// The current limit an SCP request asks for unless the adapter offers
/// less (a limit, not a load: the tester draws nothing itself).
pub const SCP_DEFAULT_MA: u16 = 2_000;
/// r270: the steps assumed when an SCP adapter reports none. Bench,
/// 2026-12-03: a Huawei 22.5 W SuperCharge adapter (Type0 0xb8, 3.3-10 V,
/// 5 A, 23 W) answers VStep (0x96) with 0 = "not reported" (Table B.19).
/// Its setpoint registers are plain mV / mA (0xb8/0xba, two bytes), so a
/// coarse grid that every usual step (10/20/50/100) divides is safe:
/// 100 mV from the reported minimum, 50 mA from the minimum current.
pub const SCP_FALLBACK_VSTEP_MV: u16 = 100;
pub const SCP_FALLBACK_ISTEP_MA: u16 = 50;
/// An FCP request matches a listed level within this many mV: adapters
/// list e.g. 5.2 V for the 5 V row (draft Table B.11).
pub const FCP_MATCH_MV: u16 = 600;
/// r270: how long a written setpoint may take to show on VBUS before the
/// verdict is IGNORED (kws-x1's OUTPUT_SETTLE_MS).
pub const OUTPUT_SETTLE_MS: u64 = 2_000;

/// r270: VBUS shows the setpoint: within 5% or 300 mV, whichever is
/// wider (cable and shunt drop under load; bench: SCP 9 V read 8.91 V,
/// 10 V read 9.91 V, 5.5 V read 5.47 V).
pub fn output_reached(setpoint_mv: u16, vbus_mv: u16) -> bool {
    let tolerance = (u32::from(setpoint_mv) * 5 / 100).max(300);
    u32::from(setpoint_mv.abs_diff(vbus_mv)) <= tolerance
}

/// r339: how far the output may read from a level and still be at it.
const LEVEL_TOLERANCE_MV: u16 = 1_000;
/// r339: a measured held voltage is shown in these steps.
const HELD_STEP_MV: u16 = 100;

/// r339: the voltage to show as held after an ignored request, from the
/// measured output. With `levels` the nearest one within 1 V, else the last
/// `held_mv`. Without (a continuous range) the reading rounded to 100 mV,
/// moved only by a change of 100 mV or more, so the page does not jitter.
pub fn held_after_ignored(levels: Option<&[u16]>, held_mv: u16, vbus_mv: u16) -> u16 {
    match levels {
        Some(levels) => levels
            .iter()
            .copied()
            .filter(|mv| mv.abs_diff(vbus_mv) <= LEVEL_TOLERANCE_MV)
            .min_by_key(|mv| mv.abs_diff(vbus_mv))
            .unwrap_or(held_mv),
        None if held_mv.abs_diff(vbus_mv) >= HELD_STEP_MV => {
            vbus_mv.saturating_add(HELD_STEP_MV / 2) / HELD_STEP_MV * HELD_STEP_MV
        }
        None => held_mv,
    }
}

/// SCP low-voltage (LVC) adapters take one-byte setpoints up to 5.5 V.
const LVC_MAX_MV: u16 = 5_500;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Fcp,
    Scp,
}

/// Why a trigger ended without an output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// No answer to the first register read (after its retries).
    Silent,
    /// The adapter answered but lists no usable FCP voltages.
    NotFcp,
    /// The adapter answered but is neither programmable SCP nor FCP.
    NotScp,
    /// FCP: the requested voltage is not among the listed ones.
    NotOffered,
    /// Damaged, unanswered or rejected traffic after detection began.
    Wire,
    /// A write did not read back as written.
    Readback,
    /// Fault flags, a watchdog reset or the adapter leaving SCP mode.
    Protection,
    /// No valid setpoint from the adapter's ratings.
    Request,
}

/// What the trigger is doing, for the screen and the console.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Detecting,
    /// A setpoint's writes are still queued.
    Setting,
    /// The last setpoint is written; keepalive refreshes run.
    Holding,
    Stopping,
    Stopped,
    Failed(Failure),
}

/// The wire error's name, for the console (r270 bench diagnostics).
pub fn error_name<E>(error: &Error<E>) -> &'static str {
    match error {
        Error::Transport(_) => "TRANSPORT",
        Error::Timing => "TIMING",
        Error::Timeout => "TIMEOUT",
        Error::Framing => "FRAMING",
        Error::Parity => "PARITY",
        Error::Crc => "CRC",
        Error::Nack => "NACK",
        Error::Ack => "ACK",
        Error::NotScp => "NOTSCP",
        Error::NotFcp => "NOTFCP",
    }
}

fn wire<E>(error: Error<E>) -> Failure {
    match error {
        Error::NotFcp => Failure::NotFcp,
        Error::NotScp => Failure::NotScp,
        _ => Failure::Wire,
    }
}

fn control<E>(error: ControlError<E>) -> Failure {
    match error {
        ControlError::Wire(e) => wire(e),
        ControlError::Request(_) => Failure::Request,
        ControlError::Readback => Failure::Readback,
        ControlError::Protection => Failure::Protection,
    }
}

/// The listed FCP level closest to `target_mv`, within [`FCP_MATCH_MV`].
pub fn fcp_level(levels: &[u16], target_mv: u16) -> Option<u16> {
    levels
        .iter()
        .copied()
        .filter(|mv| mv.abs_diff(target_mv) <= FCP_MATCH_MV)
        .min_by_key(|mv| mv.abs_diff(target_mv))
}

/// The SCP -> FCP fallback's level: the highest listed level not above
/// the target (with the match tolerance), else the lowest.
pub fn fcp_fallback_level(levels: &[u16], target_mv: u16) -> Option<u16> {
    levels
        .iter()
        .copied()
        .filter(|mv| *mv <= target_mv.saturating_add(FCP_MATCH_MV))
        .max()
        .or_else(|| levels.first().copied())
}

/// `adapter` with [`SCP_FALLBACK_VSTEP_MV`] / [`SCP_FALLBACK_ISTEP_MA`]
/// filled in where its ratings report no step (r270). Other missing
/// ratings stay missing.
pub fn scp_with_default_steps(mut adapter: scp::Adapter) -> scp::Adapter {
    if let Some(cap) = adapter.capabilities.as_mut() {
        cap.vstep_mv = cap.vstep_mv.filter(|s| *s > 0).or(Some(SCP_FALLBACK_VSTEP_MV));
        cap.istep_ma = cap.istep_ma.filter(|s| *s > 0).or(Some(SCP_FALLBACK_ISTEP_MA));
    }
    adapter
}

/// The SCP voltage range the tester can request from `adapter`:
/// `(min_mv, max_mv, step_mv)`, or `None` without complete ratings.
pub fn scp_range(adapter: scp::Adapter) -> Option<(u16, u16, u16)> {
    let cap = adapter.capabilities?;
    let step = cap.vstep_mv.filter(|s| *s > 0)?;
    cap.istep_ma.filter(|s| *s > 0)?;
    cap.max_power_dw?;
    let mut hi = cap.max_mv.min(SCP_MAX_MV);
    if adapter.modes == scp::Modes::LowVoltage {
        hi = hi.min(LVC_MAX_MV);
    }
    // The lowest whole step at or above the tester's floor.
    let mut lo = cap.min_mv;
    while lo < SCP_MIN_MV {
        lo = lo.checked_add(step)?;
    }
    (lo <= hi).then_some((lo, hi, step))
}

/// A setpoint `adapter` accepts for `target_mv`: the voltage clamped to
/// [`scp_range`] and snapped down to the advertised step, the current
/// limit `preferred_ma` capped by the ratings and the rated power, both in
/// whole steps. Unrepresentable voltages (the LVC one-byte encoding) are
/// skipped downward, then upward.
pub fn scp_output(
    adapter: scp::Adapter,
    target_mv: u16,
    preferred_ma: u16,
) -> Option<scp::control::Output> {
    let (lo, hi, step) = scp_range(adapter)?;
    let target = target_mv.clamp(lo, hi);
    let snapped = lo + (target - lo) / step * step;
    let mut mv = snapped;
    loop {
        if let Some(output) = scp_at(adapter, mv, preferred_ma) {
            return Some(output);
        }
        if mv < lo + step {
            break;
        }
        mv -= step;
    }
    let mut mv = snapped;
    while let Some(next) = mv.checked_add(step).filter(|v| *v <= hi) {
        mv = next;
        if let Some(output) = scp_at(adapter, mv, preferred_ma) {
            return Some(output);
        }
    }
    None
}

fn scp_at(adapter: scp::Adapter, mv: u16, preferred_ma: u16) -> Option<scp::control::Output> {
    let cap = adapter.capabilities?;
    let step = cap.istep_ma.filter(|s| *s > 0)?;
    let power_ma = u32::from(cap.max_power_dw?) * 100_000 / u32::from(mv.max(1));
    let max = cap
        .max_ma
        .min(SCP_MAX_MA)
        .min(u16::try_from(power_ma).unwrap_or(u16::MAX));
    let preferred = preferred_ma.min(max);
    if preferred < cap.min_ma {
        return None;
    }
    let mut ma = preferred - (preferred - cap.min_ma) % step;
    while ma > 0 && ma >= cap.min_ma {
        if let Ok(output) = scp::control::Output::new(adapter, mv, ma) {
            return Some(output);
        }
        ma = ma.checked_sub(step)?;
    }
    None
}

enum State {
    DetectScp(scp::Detection),
    DetectFcp(fcp::Detection),
    Scp(scp::control::Session),
    Fcp(fcp::Session),
    /// The stop's transactions (SCP: leave protocol mode; FCP: write the
    /// lowest level), one per poll.
    ClosingScp(scp::control::Session),
    ClosingFcp(fcp::Session),
    Stopped,
    Failed(Failure),
}

/// One FCP or SCP trigger run, from detection (after the caller's DCP
/// entry) to a held output and its stop.
pub struct Trigger {
    requested: Kind,
    target_mv: u16,
    preferred_ma: u16,
    state: State,
    fell_back: bool,
    fcp: Option<fcp::Adapter>,
    scp: Option<scp::Adapter>,
    /// The last transaction's time (the keepalive reference).
    last_ms: u64,
    /// The current setpoint's writes have all completed.
    written: bool,
    /// r270: the last wire error's name (detection or session), for the
    /// console line of a failure.
    last_error: Option<&'static str>,
    /// r270: wire transactions completed (successful polls).
    transactions: u32,
    /// r270: the FCP session's last ADAPTER_STATUS byte.
    fcp_status: u8,
    /// r270: the SCP adapter reported no voltage or current step and the
    /// fallback steps are in use.
    scp_steps_defaulted: bool,
    /// r318: a retarget that arrived while the session's queue was busy
    /// (a keepalive or the previous setpoint's writes); applied as soon as
    /// the queue drains, so no press is lost. Only the latest is kept.
    pending: Option<u16>,
    /// r318: the SCP readback that failed: (register, written, read).
    readback: Option<(u8, u8, u8)>,
}

impl Trigger {
    /// Start detection for `requested`. SCP requests fall back to FCP
    /// when the adapter is not programmable SCP or lacks ratings.
    pub fn new(requested: Kind, target_mv: u16, preferred_ma: u16, now_ms: u64) -> Self {
        Self {
            requested,
            target_mv,
            preferred_ma,
            state: match requested {
                Kind::Scp => State::DetectScp(scp::Detection::new()),
                Kind::Fcp => State::DetectFcp(fcp::Detection::new()),
            },
            fell_back: false,
            fcp: None,
            scp: None,
            last_ms: now_ms,
            written: false,
            last_error: None,
            transactions: 0,
            fcp_status: 0,
            scp_steps_defaulted: false,
            pending: None,
            readback: None,
        }
    }

    /// r318: a retarget is waiting for the session's queue to drain.
    pub fn retarget_pending(&self) -> bool {
        self.pending.is_some()
    }

    /// r318: the SCP readback that ended the session, if one did:
    /// (register, written byte, read byte).
    pub fn readback(&self) -> Option<(u8, u8, u8)> {
        self.readback
    }

    pub fn requested(&self) -> Kind {
        self.requested
    }

    /// The protocol carrying the output (FCP after an SCP fallback).
    pub fn in_use(&self) -> Kind {
        if self.fell_back {
            Kind::Fcp
        } else {
            self.requested
        }
    }

    /// r270: the last wire error seen (its name), if any.
    pub fn last_error(&self) -> Option<&'static str> {
        self.last_error
    }

    /// r270: the FCP session's last ADAPTER_STATUS byte (fault flags in
    /// bits 3..0: UVP, OVP, OCP, OTP).
    pub fn fcp_status(&self) -> u8 {
        self.fcp_status
    }

    /// r270: the SCP steps are [`SCP_FALLBACK_VSTEP_MV`] /
    /// [`SCP_FALLBACK_ISTEP_MA`] because the adapter reported none.
    pub fn scp_steps_defaulted(&self) -> bool {
        self.scp_steps_defaulted
    }

    /// r270: transactions that completed so far.
    pub fn transactions(&self) -> u32 {
        self.transactions
    }

    pub fn fell_back(&self) -> bool {
        self.fell_back
    }

    pub fn fcp_adapter(&self) -> Option<fcp::Adapter> {
        self.fcp
    }

    pub fn scp_adapter(&self) -> Option<scp::Adapter> {
        self.scp
    }

    pub fn phase(&self) -> Phase {
        match &self.state {
            State::DetectScp(_) | State::DetectFcp(_) => Phase::Detecting,
            // r318: a queued retarget counts as a setpoint still being set.
            State::Scp(_) | State::Fcp(_) if !self.written || self.pending.is_some() => {
                Phase::Setting
            }
            State::Scp(_) | State::Fcp(_) => Phase::Holding,
            State::ClosingScp(_) | State::ClosingFcp(_) => Phase::Stopping,
            State::Stopped => Phase::Stopped,
            State::Failed(f) => Phase::Failed(*f),
        }
    }

    /// The setpoint requested from the adapter, `(mV, Some(mA) for SCP)`,
    /// once a session runs (written or still being written).
    pub fn setpoint(&self) -> Option<(u16, Option<u16>)> {
        match &self.state {
            // r318: no current claimed for a voltage-only adapter.
            State::Scp(s) => Some((
                s.output().millivolts(),
                s.current_control().then(|| s.output().milliamps()),
            )),
            State::Fcp(s) => Some((s.output().millivolts(), None)),
            _ => None,
        }
    }

    /// A finished run (stopped or failed): the caller releases the lines.
    pub fn done(&self) -> bool {
        matches!(self.state, State::Stopped | State::Failed(_))
    }

    /// Run at most one wire transaction. Detection reads one register per
    /// call; a session runs its queued writes, then refreshes every
    /// [`REFRESH_MS`].
    pub fn poll<T: Transport>(&mut self, phy: &mut T, now_ms: u64) -> Phase {
        let state = core::mem::replace(&mut self.state, State::Stopped);
        self.state = self.step(state, phy, now_ms);
        self.phase()
    }

    fn step<T: Transport>(&mut self, state: State, phy: &mut T, now_ms: u64) -> State {
        match state {
            State::DetectScp(mut detection) => {
                self.last_ms = now_ms;
                let result = detection.poll(phy);
                self.note(&result);
                match result {
                    Ok(None) => State::DetectScp(detection),
                    Ok(Some(adapter)) => {
                        self.scp_steps_defaulted = adapter.capabilities.is_some_and(|c| {
                            c.vstep_mv.is_none_or(|s| s == 0) || c.istep_ma.is_none_or(|s| s == 0)
                        });
                        let adapter = scp_with_default_steps(adapter);
                        self.scp = Some(adapter);
                        match scp_output(adapter, self.target_mv, self.preferred_ma)
                            .map(|output| scp::control::Session::start(adapter, output))
                        {
                            Some(Ok(session)) => {
                                self.written = false;
                                State::Scp(session)
                            }
                            // Identified but without usable ratings: many
                            // SCP adapters also speak FCP.
                            _ => self.fall_back(),
                        }
                    }
                    Err(Error::NotScp) => self.fall_back(),
                    Err(Error::Timeout) if !detection.answered() => State::Failed(Failure::Silent),
                    Err(error) => State::Failed(wire(error)),
                }
            }
            State::DetectFcp(mut detection) => {
                self.last_ms = now_ms;
                let result = detection.poll(phy);
                self.note(&result);
                match result {
                    Ok(None) => State::DetectFcp(detection),
                    Ok(Some(adapter)) => {
                        self.fcp = Some(adapter);
                        let level = if self.fell_back {
                            fcp_fallback_level(adapter.levels(), self.target_mv)
                        } else {
                            fcp_level(adapter.levels(), self.target_mv)
                        };
                        let Some(level) = level else {
                            return State::Failed(Failure::NotOffered);
                        };
                        match fcp::Output::new(adapter, level)
                            .and_then(|output| fcp::Session::start(adapter, output))
                        {
                            Ok(session) => {
                                self.written = false;
                                State::Fcp(session)
                            }
                            Err(_) => State::Failed(Failure::Request),
                        }
                    }
                    Err(Error::NotFcp) if self.fell_back => State::Failed(Failure::NotScp),
                    Err(Error::Timeout) if !detection.answered() && !self.fell_back => {
                        State::Failed(Failure::Silent)
                    }
                    Err(error) => State::Failed(wire(error)),
                }
            }
            State::Scp(mut session) => {
                // r318: a retarget that met a busy queue goes first.
                if !session.busy()
                    && let Some(target) = self.pending.take()
                    && let Some(adapter) = self.scp
                    && let Some(output) = scp_output(adapter, target, self.preferred_ma)
                    && session.set(output).is_ok()
                {
                    self.target_mv = target;
                    self.written = false;
                }
                if !session.busy() && now_ms.saturating_sub(self.last_ms) >= REFRESH_MS {
                    session.refresh();
                }
                if !session.busy() {
                    return State::Scp(session);
                }
                self.last_ms = now_ms;
                match session.poll(phy) {
                    Ok(()) => {
                        self.transactions += 1;
                        self.written |= !session.busy();
                        State::Scp(session)
                    }
                    Err(error) => {
                        if let ControlError::Wire(e) = &error {
                            self.last_error = Some(error_name(e));
                        }
                        self.readback = session.mismatch();
                        State::Failed(control(error))
                    }
                }
            }
            State::Fcp(mut session) => {
                if !session.busy()
                    && let Some(target) = self.pending.take()
                    && let Some(adapter) = self.fcp
                    && let Some(level) = if self.fell_back {
                        fcp_fallback_level(adapter.levels(), target)
                    } else {
                        fcp_level(adapter.levels(), target)
                    }
                    && let Ok(output) = session.request(level)
                    && session.set(output).is_ok()
                {
                    self.target_mv = target;
                    self.written = false;
                }
                if !session.busy() && now_ms.saturating_sub(self.last_ms) >= REFRESH_MS {
                    session.refresh();
                }
                if !session.busy() {
                    return State::Fcp(session);
                }
                self.last_ms = now_ms;
                let result = session.poll(phy);
                self.fcp_status = session.status();
                match result {
                    Ok(()) => {
                        self.transactions += 1;
                        self.written |= !session.busy();
                        State::Fcp(session)
                    }
                    Err(error) => {
                        if let ControlError::Wire(e) = &error {
                            self.last_error = Some(error_name(e));
                        }
                        State::Failed(control(error))
                    }
                }
            }
            // A failed stop transaction ends the stop: the caller releases
            // D+, and SCP's watchdog / D+ protection restore 5 V.
            State::ClosingScp(mut session) => match session.poll(phy) {
                Ok(()) if session.busy() => State::ClosingScp(session),
                _ => State::Stopped,
            },
            State::ClosingFcp(mut session) => match session.poll(phy) {
                Ok(()) if session.busy() => State::ClosingFcp(session),
                _ => State::Stopped,
            },
            done @ (State::Stopped | State::Failed(_)) => done,
        }
    }

    fn note<R, E>(&mut self, result: &Result<R, Error<E>>) {
        match result {
            Ok(_) => self.transactions += 1,
            Err(e) => self.last_error = Some(error_name(e)),
        }
    }

    fn fall_back(&mut self) -> State {
        self.fell_back = true;
        State::DetectFcp(fcp::Detection::new())
    }

    /// Request a new voltage for the running session. FCP takes a listed
    /// level ([`fcp_level`], or the fallback rule after an SCP fallback);
    /// SCP the nearest valid setpoint ([`scp_output`]). r318: while the
    /// previous procedure or a keepalive still runs the target is queued
    /// ([`Trigger::retarget_pending`]) and applied once the queue drains -
    /// it used to be refused (`Busy`), dropping the press. Refused with no
    /// session.
    pub fn retarget(&mut self, target_mv: u16) -> Result<u16, RequestError> {
        match &mut self.state {
            State::Scp(session) => {
                let adapter = self.scp.ok_or(RequestError::MissingRatings)?;
                let output = scp_output(adapter, target_mv, self.preferred_ma)
                    .ok_or(RequestError::Range)?;
                if session.busy() {
                    self.pending = Some(target_mv);
                    return Ok(output.millivolts());
                }
                self.pending = None;
                session.set(output)?;
                self.target_mv = target_mv;
                self.written = false;
                Ok(output.millivolts())
            }
            State::Fcp(session) => {
                let adapter = self.fcp.ok_or(RequestError::MissingRatings)?;
                let level = if self.fell_back {
                    fcp_fallback_level(adapter.levels(), target_mv)
                } else {
                    fcp_level(adapter.levels(), target_mv)
                }
                .ok_or(RequestError::Range)?;
                let output = session.request(level)?;
                if session.busy() {
                    self.pending = Some(target_mv);
                    return Ok(level);
                }
                self.pending = None;
                session.set(output)?;
                self.target_mv = target_mv;
                self.written = false;
                Ok(level)
            }
            // r318: during detection the new target is the one the session
            // will start at (it was refused, dropping the press).
            State::DetectScp(_) | State::DetectFcp(_) => {
                self.target_mv = target_mv;
                Ok(target_mv)
            }
            _ => Err(RequestError::Busy),
        }
    }

    /// Stop: a running session queues its protocol's stop (replacing any
    /// queued work); detection just ends. Poll until [`Trigger::done`].
    pub fn stop(&mut self) {
        self.pending = None;
        self.state = match core::mem::replace(&mut self.state, State::Stopped) {
            State::Scp(mut session) => {
                session.stop();
                State::ClosingScp(session)
            }
            State::Fcp(mut session) => {
                session.stop();
                State::ClosingFcp(session)
            }
            closing @ (State::ClosingScp(_) | State::ClosingFcp(_)) => closing,
            State::Failed(f) => State::Failed(f),
            _ => State::Stopped,
        };
    }
}
