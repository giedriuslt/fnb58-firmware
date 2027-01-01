//! r367: protocol detection. One run asks the charger for every D+/D-
//! protocol in turn, notes what it answered and goes back to 5 V in between.
//! Pure logic: the QC task feeds it what it sees ([`Seen`]) and carries out
//! its [`Action`]s with the trigger machine the protocol pages use.
//!
//! QC 2.0, QC 3.0 and AFC chargers list nothing, so those go up level by level,
//! QC to 20 V and AFC to 12 V. FCP, SCP and UFCS chargers tell their levels or range: FCP stops at
//! 9 V, the other two stay near 5 V. The PD rows need no run: they are the offer the
//! boot listener heard.

use crate::single_wire::output_reached;

/// The probed protocols, in the order of the run. AFC comes before FCP and SCP:
/// a charger was seen to take no AFC after those. UFCS is last (r370): another
/// charger cuts its output for 0.7 s on a UFCS handshake after an AFC one (8 of
/// 8), which without a PC restarts the tester. The step's second try, also after
/// that restart ([`after_restart`]), then finds a charger that has forgotten it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Probe {
    Qc2,
    Qc3,
    Afc,
    Fcp,
    Scp,
    Ufcs,
}

pub const PROBES: usize = 6;

impl Probe {
    pub const ALL: [Self; PROBES] =
        [Self::Qc2, Self::Qc3, Self::Afc, Self::Fcp, Self::Scp, Self::Ufcs];

    pub fn index(self) -> usize {
        self as usize
    }

    pub fn label(self) -> &'static [u8] {
        match self {
            Self::Qc2 => b"QC 2.0",
            Self::Qc3 => b"QC 3.0",
            Self::Afc => b"AFC",
            Self::Fcp => b"FCP",
            Self::Scp => b"SCP",
            Self::Ufcs => b"UFCS",
        }
    }

    /// The voltages the run asks for, in turn. The first one proves the
    /// protocol, the others how far it goes.
    pub fn targets_mv(self) -> &'static [u16] {
        match self {
            // 20 V last: a 12 V charger keeps its output for it.
            Self::Qc2 => &[9_000, 12_000, 20_000],
            // Five steps up: a QC 2.0 charger stays at 5 V. 14 V tells a 12 V
            // charger from a 20 V one without 40 lost steps.
            Self::Qc3 => &[6_000, 12_000, 14_000, 20_000],
            Self::Afc => &[9_000, 12_000],
            Self::Fcp => &[9_000],
            // Not 5 V: that is SCP's stop request.
            Self::Scp => &[5_500],
            Self::Ufcs => &[5_000],
        }
    }

    /// It lists nothing: the levels it went to are its answer.
    fn levels(self) -> bool {
        matches!(self, Self::Qc2 | Self::Afc)
    }

    /// The charger's own capability list is the proof, not the output.
    fn lists(self) -> bool {
        matches!(self, Self::Scp | Self::Ufcs)
    }

    fn timeout_ms(self) -> u64 {
        if self == Self::Qc3 { 8_000 } else { 12_000 }
    }
}

/// Why a request failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Why {
    /// The charger does not speak it (no handshake, silence).
    Silent,
    /// It answered, but not with this voltage.
    Refused,
    /// The exchange broke off.
    Broken,
    /// VBUS was not at 5 V when the request started.
    NoVbus,
}

/// The running request, as the trigger machine reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Session {
    Starting,
    /// Requested; no verdict on the output yet.
    Live,
    Followed,
    Ignored,
    Failed(Why),
}

/// What the QC task sees on one tick.
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    pub now_ms: u64,
    pub vbus_mv: u16,
    /// The output current's size.
    pub load_ma: u32,
    /// PD holds the port (our session, or another device's).
    pub pd: bool,
    /// The trigger machine is off, the lines released.
    pub idle: bool,
    pub session: Session,
    /// The charger's list, once read ([`Info`]).
    pub info: Option<Info>,
    pub dp_mv: u16,
    pub dm_mv: u16,
    /// The Quick Charge handshake saw D+ and D- shorted in the charger, or not.
    pub short: Option<bool>,
    /// The latest [`Detector::revision`] that is in flash.
    pub saved: u32,
    /// The flash did not take it.
    pub save_failed: bool,
}

/// What a charger lists, in 100 mV / 100 mA / W. FCP: up to three levels and
/// its power. SCP and UFCS: lowest and highest voltage, highest current, 0.
/// QC 2.0 and AFC (which list nothing): the levels above 5 V its output went to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Info(pub [u8; 4]);

impl Info {
    fn hundreds(v: u16) -> u8 {
        u8::try_from((u32::from(v) + 50) / 100).unwrap_or(u8::MAX)
    }

    pub fn levels(mv: [u16; 3], power_mw: u32) -> Option<Self> {
        let watts = u8::try_from((power_mw + 500) / 1000).unwrap_or(u8::MAX);
        (mv[0] != 0).then(|| {
            Self([Self::hundreds(mv[0]), Self::hundreds(mv[1]), Self::hundreds(mv[2]), watts])
        })
    }

    pub fn range(min_mv: u16, max_mv: u16, max_ma: u16) -> Option<Self> {
        (max_mv != 0).then(|| {
            Self([Self::hundreds(min_mv), Self::hundreds(max_mv), Self::hundreds(max_ma), 0])
        })
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Verdict {
    #[default]
    Untested,
    Testing,
    /// Proven; the highest output reached (0 = proven by its list alone).
    Found { mv: u16, info: Info },
    /// It answered, but the output did not go to the (first) voltage.
    Refused,
    No,
    /// The exchange broke off, twice.
    Broken,
    /// It cut its output, twice.
    Cut,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum End {
    /// Never run.
    #[default]
    None,
    Done,
    Stopped,
    /// No 5 V on the input at the start.
    NoInput,
    Load,
    Overvoltage,
    Pd,
    /// VBUS went away and did not come back.
    Gone,
    /// VBUS did not go back down to 5 V.
    High,
    /// The step could not be written to flash, so it was not run.
    Store,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    None,
    Start(Probe),
    /// The running request's next voltage ([`Detector::target_mv`]).
    Raise(Probe),
    /// End the running request its own way, down to 5 V, lines released.
    Stop,
}

/// VBUS counts as the 5 V default inside this (the triggers' entry window).
const DEFAULT_MV: core::ops::RangeInclusive<u16> = 4_500..=5_500;
/// Below this the charger has cut its output.
const CUT_MV: u16 = 4_000;
/// The run ends when the output is this far above the voltage asked for (9 V
/// at least): the charger does something else than it was told.
const OVER_MV: u16 = 1_500;
/// The run is for an empty output: 20 V may harm a 5 V device, and a phone's
/// own D+/D- talk would spoil the answers.
pub const LOAD_MA: u32 = 100;
const LOAD_MS: u64 = 500;
/// 5 V steady and the lines released this long before a request: the charger
/// leaves the last protocol.
const REST_MS: u64 = 1_000;
/// At the end of a stopped run a PD session may be waiting for the port.
const END_REST_MS: u64 = 300;
/// Longest wait for that (some chargers restart their output on an exit, and
/// 20 V falls slowly without a load).
const RETURN_MS: u64 = 15_000;
/// The output stays at the requested level this long to count.
const HOLD_MS: u64 = 800;
/// A late follower still counts; a list still coming may arrive.
const GRACE_MS: u64 = 1_500;
/// QC 3.0 steps follow each other in 0.1 s, a corrected one in about 0.6 s: an
/// output that has not moved for this long is at the charger's limit.
const STALL_MS: u64 = 2_500;
/// A restart of the tester goes on with the run after this pause: the charger,
/// and what is connected to it, may not be the same any more.
const RESUME_MS: u64 = 3_000;
/// The pause ends the run on more than this.
pub const RESUME_LOAD_MA: u32 = 20;
/// Tries per step, those before a restart included.
const TRIES: u8 = 2;
/// Longest wait for the flash (the recorder's move may still run at boot).
const STORE_MS: u64 = 10_000;
/// Less than half a step is no movement.
const MOVED_MV: u16 = 100;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Off,
    /// Waiting for 5 V: since when, and steady since when.
    Rest { since: u64, steady: Option<u64> },
    /// A request runs; since when its session is what it is now.
    Ask { since: u64, session: Session, at: u64 },
}

pub struct Detector {
    phase: Phase,
    /// The probe that runs or comes next; PROBES = all done.
    step: usize,
    /// How often the step was begun, the current time included.
    tries: u8,
    /// The step is begun in flash, or being written, since when.
    begun: Option<u64>,
    /// The next level, which waits for the flash, since when.
    raising: Option<(usize, u64)>,
    /// After a restart: its pause is not over.
    resuming: bool,
    /// Counts what is to be written.
    revision: u32,
    /// The running probe's place in its [`Probe::targets_mv`].
    level: usize,
    /// What it has proven so far: the highest output, and the levels.
    top_mv: u16,
    levels: [u8; 4],
    /// The same over both tries, for a step that ends in a restart.
    kept: (u16, [u8; 4]),
    /// The output when it last moved, and when.
    moved: (u16, u64),
    /// Ends the run at the next rest.
    ending: Option<End>,
    stop: bool,
    load_since: Option<u64>,
    end: End,
    verdicts: [Verdict; PROBES],
    apple: Option<u8>,
    /// D+ and D- it was read from.
    idle_mv: Option<(u16, u16)>,
    short: Option<bool>,
}

impl Default for Detector {
    fn default() -> Self {
        Self::new()
    }
}

impl Detector {
    pub const fn new() -> Self {
        Self {
            phase: Phase::Off,
            step: 0,
            tries: 0,
            begun: None,
            raising: None,
            resuming: false,
            revision: 0,
            level: 0,
            top_mv: 0,
            levels: [0; 4],
            kept: (0, [0; 4]),
            moved: (0, 0),
            ending: None,
            stop: false,
            load_since: None,
            end: End::None,
            verdicts: [Verdict::Untested; PROBES],
            apple: None,
            idle_mv: None,
            short: None,
        }
    }

    pub fn running(&self) -> bool {
        self.phase != Phase::Off
    }

    /// The probe whose request is in force.
    pub fn asking(&self) -> Option<Probe> {
        matches!(self.phase, Phase::Ask { .. }).then(|| Probe::ALL[self.step])
    }

    /// The voltage the request in force asks for.
    pub fn target_mv(&self) -> u16 {
        self.asking().map_or(0, |probe| probe.targets_mv()[self.level])
    }

    /// The probe that runs or comes next (the progress shown).
    pub fn step(&self) -> usize {
        self.step.min(PROBES - 1)
    }

    pub fn end(&self) -> End {
        self.end
    }

    pub fn verdicts(&self) -> &[Verdict; PROBES] {
        &self.verdicts
    }

    /// The idle lines' Apple divider, in 100 mA.
    pub fn apple(&self) -> Option<u8> {
        self.apple
    }

    /// The idle D+ and D- of this run, once read.
    pub fn idle_mv(&self) -> Option<(u16, u16)> {
        self.idle_mv
    }

    /// The dedicated port's sign on the data lines, as kws-x1 tells it: `None`
    /// before a run has read them.
    pub fn dcp(&self) -> Option<Dcp> {
        let (dp, dm) = self.idle_mv?;
        if BIAS_MV.contains(&dp) && BIAS_MV.contains(&dm) {
            return Some(Dcp::Bias);
        }
        self.short.map(|short| if short { Dcp::Short } else { Dcp::No })
    }

    /// Seconds until the run goes on after a restart; 0 = it does not wait.
    pub fn resumes_in(&self, now_ms: u64) -> u8 {
        let Phase::Rest { steady, .. } = self.phase else {
            return 0;
        };
        if !self.resuming {
            return 0;
        }
        let left = RESUME_MS.saturating_sub(steady.map_or(0, |from| now_ms.saturating_sub(from)));
        left.div_ceil(1_000).max(1) as u8
    }

    /// The pause after a restart: nothing is asked yet.
    pub fn resuming(&self) -> bool {
        self.resuming
    }

    /// Changes whenever [`Self::state`] is to be written. A step is begun, and a
    /// voltage raised, only after that is done ([`Seen::saved`]).
    pub fn revision(&self) -> u32 {
        self.revision
    }

    pub fn state(&self) -> State {
        State {
            running: self.running(),
            step: self.step as u8,
            tries: self.tries,
            kept: self.kept,
            end: self.end,
            verdicts: self.verdicts,
            idle_mv: self.idle_mv,
            short: self.short,
        }
    }

    /// Go on with the run a restart of the tester broke off, from what
    /// [`after_restart`] made of it, or show its results when that ended it.
    pub fn restore(&mut self, state: &State, now_ms: u64) {
        if self.running() {
            return;
        }
        *self = Self {
            step: usize::from(state.step).min(PROBES),
            tries: state.tries,
            // That try is in flash already.
            begun: state.running.then_some(now_ms),
            resuming: state.running,
            kept: state.kept,
            end: state.end,
            verdicts: state.verdicts,
            idle_mv: state.idle_mv,
            apple: state.idle_mv.and_then(|(dp, dm)| apple(dp, dm)),
            short: state.short,
            revision: self.revision,
            ..Self::new()
        };
        if state.running {
            self.phase = Phase::Rest { since: now_ms, steady: None };
        }
    }

    /// Start over. A trigger that still runs is stopped first.
    pub fn start(&mut self, seen: &Seen) {
        if self.running() {
            return;
        }
        *self = Self { revision: self.revision, ..Self::new() };
        self.end = if seen.pd {
            End::Pd
        } else if seen.load_ma > LOAD_MA {
            End::Load
        } else if seen.idle && !DEFAULT_MV.contains(&seen.vbus_mv) {
            End::NoInput
        } else {
            End::None
        };
        if self.end == End::None {
            self.stop = !seen.idle;
            self.phase = Phase::Rest { since: seen.now_ms, steady: None };
        }
    }

    /// Stop the run: back to 5 V, the results so far stay.
    pub fn abort(&mut self, now_ms: u64) {
        if self.running() {
            self.finish(End::Stopped, now_ms);
        }
    }

    /// The charger was unplugged: its results go, unless a run is on (a
    /// charger that restarts its output looks the same; [`End::Gone`]).
    pub fn forget(&mut self) {
        if !self.running() {
            *self = Self { revision: self.revision, ..Self::new() };
        }
    }

    fn finish(&mut self, end: End, now_ms: u64) {
        if self.ending.is_some() {
            return;
        }
        self.ending = Some(end);
        (self.begun, self.raising) = (None, None);
        if let Phase::Ask { .. } = self.phase {
            self.verdicts[self.step] = Verdict::Untested;
            self.stop = true;
            self.phase = Phase::Rest { since: now_ms, steady: None };
        }
    }

    fn off(&mut self, end: End) {
        self.phase = Phase::Off;
        self.end = end;
        self.resuming = false;
        self.revision += 1;
        // Ended before a second try.
        for verdict in &mut self.verdicts {
            if *verdict == Verdict::Testing {
                *verdict = Verdict::Untested;
            }
        }
    }

    /// The running probe is over: note it (or try once more) and rest.
    fn settle(&mut self, verdict: Verdict, seen: &Seen) {
        // A lone QC 3.0 miss right after a plug-in was seen on a good charger;
        // a cut or a broken exchange may be the charger's own restart.
        let retry = match verdict {
            Verdict::Cut | Verdict::Broken => true,
            Verdict::No => {
                self.step == Probe::Qc3.index()
                    && matches!(self.verdicts[Probe::Qc2.index()], Verdict::Found { .. })
            }
            _ => false,
        };
        if !retry || self.tries >= TRIES {
            self.verdicts[self.step] = verdict;
            self.step += 1;
            self.tries = 0;
            self.kept = (0, [0; 4]);
        }
        (self.begun, self.raising) = (None, None);
        self.revision += 1;
        self.stop = !seen.idle;
        self.phase = Phase::Rest { since: seen.now_ms, steady: None };
    }

    pub fn poll(&mut self, seen: &Seen) -> Action {
        if !self.running() {
            return Action::None;
        }
        let now = seen.now_ms;
        // Right after a restart the PD listener may still be busy.
        if seen.pd && !self.resuming {
            self.finish(End::Pd, now);
        }
        if seen.load_ma > if self.resuming { RESUME_LOAD_MA } else { LOAD_MA } {
            if now.saturating_sub(*self.load_since.get_or_insert(now)) >= LOAD_MS {
                self.finish(End::Load, now);
            }
        } else {
            self.load_since = None;
        }
        if self.asking().is_some() && seen.vbus_mv > self.target_mv().max(9_000) + OVER_MV {
            self.finish(End::Overvoltage, now);
        }
        if let Phase::Ask { since, session, at } = self.phase {
            match (self.raising, self.asking()) {
                (Some((level, from)), Some(probe)) => match self.stored(from, seen) {
                    Some(true) => {
                        self.raising = None;
                        self.request(level, seen);
                        return Action::Raise(probe);
                    }
                    Some(false) => self.finish(End::Store, now),
                    None => {}
                },
                _ => self.ask(since, session, at, seen),
            }
        }
        if core::mem::take(&mut self.stop) {
            return Action::Stop;
        }
        let Phase::Rest { since, steady } = self.phase else {
            return Action::None;
        };
        let busy = self.resuming && seen.pd;
        if !seen.idle || busy || !DEFAULT_MV.contains(&seen.vbus_mv) {
            self.phase = Phase::Rest { since, steady: None };
            if now.saturating_sub(since) >= RETURN_MS {
                let end = match seen.vbus_mv {
                    _ if busy => End::Pd,
                    mv if mv > *DEFAULT_MV.end() => End::High,
                    _ => End::Gone,
                };
                self.off(self.ending.unwrap_or(end));
            }
            return Action::None;
        }
        let from = steady.unwrap_or(now);
        self.phase = Phase::Rest { since, steady: Some(from) };
        let rest = match (self.ending, self.resuming) {
            (Some(_), _) => END_REST_MS,
            (None, true) => RESUME_MS,
            (None, false) => REST_MS,
        };
        if now.saturating_sub(from) < rest {
            return Action::None;
        }
        if let Some(end) = self.ending {
            self.off(end);
            return Action::None;
        }
        let Some(&probe) = Probe::ALL.get(self.step) else {
            self.off(End::Done);
            return Action::None;
        };
        if self.idle_mv.is_none() {
            self.apple = apple(seen.dp_mv, seen.dm_mv);
            self.idle_mv = Some((seen.dp_mv, seen.dm_mv));
        }
        self.verdicts[self.step] = Verdict::Testing;
        // First into flash: should the tester restart, it knows what it did.
        // After a restart that is done already ([`after_restart`]).
        if !core::mem::take(&mut self.resuming) {
            let Some(from) = self.begun else {
                self.tries += 1;
                self.revision += 1;
                self.begun = Some(now);
                return Action::None;
            };
            match self.stored(from, seen) {
                Some(true) => {}
                Some(false) => {
                    self.finish(End::Store, now);
                    return Action::None;
                }
                None => return Action::None,
            }
        }
        (self.top_mv, self.levels) = (0, [0; 4]);
        self.request(0, seen);
        Action::Start(probe)
    }

    /// The latest revision, waited for since `from`, is in flash (false: it will
    /// not be).
    fn stored(&self, from: u64, seen: &Seen) -> Option<bool> {
        if seen.saved == self.revision {
            return Some(true);
        }
        (seen.save_failed || seen.now_ms.saturating_sub(from) >= STORE_MS).then_some(false)
    }

    fn request(&mut self, level: usize, seen: &Seen) {
        self.level = level;
        self.moved = (seen.vbus_mv, seen.now_ms);
        self.phase =
            Phase::Ask { since: seen.now_ms, session: Session::Starting, at: seen.now_ms };
    }

    /// The running request's voltage was reached, or not (`miss`): ask for the
    /// next one, or note the result.
    fn leveled(&mut self, probe: Probe, miss: Option<Verdict>, seen: &Seen) {
        let next = self.level + 1;
        let more = next < probe.targets_mv().len();
        match miss {
            None => {
                self.top_mv = seen.vbus_mv;
                if probe.levels() {
                    self.levels[self.level] = Info::hundreds(self.target_mv());
                }
                self.kept.0 = self.kept.0.max(self.top_mv);
                for (kept, level) in self.kept.1.iter_mut().zip(self.levels) {
                    *kept = level.max(*kept);
                }
            }
            Some(verdict) if self.level == 0 => return self.settle(verdict, seen),
            // The steps ended at the charger's limit.
            Some(Verdict::No) => self.top_mv = self.top_mv.max(seen.vbus_mv),
            Some(_) => {}
        }
        // A QC 2.0 charger without 12 V may still have 20 V.
        if more && (miss.is_none() || probe == Probe::Qc2 && miss == Some(Verdict::Refused)) {
            self.raising = Some((next, seen.now_ms));
            self.revision += 1;
            return;
        }
        let info = if probe.levels() {
            Info(self.levels)
        } else {
            seen.info.unwrap_or_default()
        };
        self.settle(Verdict::Found { mv: self.top_mv, info }, seen);
    }

    fn ask(&mut self, since: u64, session: Session, at: u64, seen: &Seen) {
        let probe = Probe::ALL[self.step];
        let now = seen.now_ms;
        if probe == Probe::Qc2 {
            self.short = seen.short.or(self.short);
        }
        let at = if session == seen.session { at } else { now };
        self.phase = Phase::Ask { since, session: seen.session, at };
        let held = now.saturating_sub(at);
        let late = now.saturating_sub(since) >= probe.timeout_ms();
        if seen.vbus_mv.abs_diff(self.moved.0) >= MOVED_MV || seen.session == Session::Starting {
            self.moved = (seen.vbus_mv, now);
        }
        if seen.vbus_mv < CUT_MV {
            return self.leveled(probe, Some(Verdict::Cut), seen);
        }
        if probe.lists() {
            let over = match seen.session {
                Session::Starting => late,
                Session::Live => late || held >= GRACE_MS && seen.info.is_some(),
                Session::Followed | Session::Ignored | Session::Failed(_) => true,
            };
            if !over {
                return;
            }
            let verdict = match (seen.info, seen.session) {
                (Some(info), _) => Verdict::Found { mv: 0, info },
                (None, Session::Failed(Why::Broken)) => Verdict::Broken,
                (None, Session::Failed(Why::NoVbus)) => Verdict::Cut,
                // SCP that fell back to FCP is no SCP.
                (None, _) => Verdict::No,
            };
            return self.settle(verdict, seen);
        }
        let verdict = match seen.session {
            Session::Followed => {
                let reached = output_reached(self.target_mv(), seen.vbus_mv);
                if reached && held >= HOLD_MS {
                    self.leveled(probe, None, seen);
                } else if late {
                    self.leveled(probe, Some(Verdict::Refused), seen);
                }
                return;
            }
            Session::Ignored if held < GRACE_MS => return,
            Session::Ignored | Session::Failed(Why::Refused) => Verdict::Refused,
            Session::Failed(Why::Silent) => Verdict::No,
            Session::Failed(Why::Broken) => Verdict::Broken,
            Session::Failed(Why::NoVbus) => Verdict::Cut,
            Session::Live
                if probe == Probe::Qc3 && now.saturating_sub(self.moved.1) >= STALL_MS =>
            {
                Verdict::No
            }
            Session::Starting | Session::Live if !late => return,
            // The steps had no effect: no QC 3.0.
            _ if probe == Probe::Qc3 => Verdict::No,
            _ => Verdict::Broken,
        };
        self.leveled(probe, Some(verdict), seen);
    }
}

/// A run as it is kept in flash ([`crate::detect_log`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    pub running: bool,
    /// The step that runs or comes next, and how often it was begun.
    pub step: u8,
    pub tries: u8,
    /// What the step has proven so far: the highest output, and the levels.
    pub kept: (u16, [u8; 4]),
    pub end: End,
    pub verdicts: [Verdict; PROBES],
    pub idle_mv: Option<(u16, u16)>,
    pub short: Option<bool>,
}

/// What is left of a run that a restart of the tester broke off. To be written
/// before anything else is done with it: every restart then uses up one try, so
/// there are at most [`TRIES`] x [`PROBES`] of them.
pub fn after_restart(mut state: State) -> State {
    let step = usize::from(state.step);
    if !state.running || step >= PROBES {
        return State { running: false, end: End::Done, ..state };
    }
    if state.tries < TRIES {
        state.tries += 1;
        return state;
    }
    let (mv, levels) = state.kept;
    state.verdicts[step] = if mv == 0 {
        Verdict::Cut
    } else {
        let info = if Probe::ALL[step].levels() { Info(levels) } else { Info::default() };
        Verdict::Found { mv, info }
    };
    state.step += 1;
    state.tries = 1;
    state.kept = (0, [0; 4]);
    if usize::from(state.step) == PROBES {
        (state.running, state.end, state.tries) = (false, End::Done, 0);
    }
    state
}

/// A dedicated charging port's sign on D+ and D-.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dcp {
    No,
    /// BC1.2: the two are shorted.
    Short,
    /// 1.2 V on both, which some tablet chargers use.
    Bias,
}

/// kws-x1's range: TI TPS2514 datasheet, VDP_1.2V / VDM_1.2V 1.12-1.28 V, 3 %
/// wider for the reading.
const BIAS_MV: core::ops::RangeInclusive<u16> = 1_086..=1_318;

/// The charging current an Apple divider on the idle lines stands for, in
/// 100 mA: 2.7 V or 2.0 V on each line. Plain ports divide VBUS with resistors,
/// so the levels follow it over 4.5-5.5 V.
pub fn apple(dp_mv: u16, dm_mv: u16) -> Option<u8> {
    let level = |mv: u16| match mv {
        1_750..=2_250 => Some(false),
        2_400..=3_000 => Some(true),
        _ => None,
    };
    Some(match (level(dp_mv)?, level(dm_mv)?) {
        (false, false) => 5,
        (false, true) => 10,
        (true, false) => 21,
        (true, true) => 24,
    })
}

// --- what the page shows ---------------------------------------------------

/// A row's right-hand text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Text {
    buf: [u8; 24],
    len: usize,
}

impl Text {
    pub const fn new() -> Self {
        Self { buf: [0; 24], len: 0 }
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    pub fn push(&mut self, s: &[u8]) {
        for &b in s {
            if self.len < self.buf.len() {
                self.buf[self.len] = b;
                self.len += 1;
            }
        }
    }

    pub fn dec(&mut self, v: u32) {
        let mut div = 1;
        while v / div >= 10 {
            div *= 10;
        }
        while div > 0 {
            self.push(&[b'0' + (v / div % 10) as u8]);
            div /= 10;
        }
    }

    /// Tenths, without a trailing ".0".
    pub fn tenths(&mut self, v: u32) {
        self.dec(v / 10);
        if v % 10 != 0 {
            self.push(b".");
            self.dec(v % 10);
        }
    }

    /// "3.3-21V 5A".
    pub fn range(&mut self, min: u32, max: u32, amps: u32) {
        self.tenths(min);
        self.push(b"-");
        self.tenths(max);
        self.push(b"V");
        if amps != 0 {
            self.push(b" ");
            self.tenths(amps);
            self.push(b"A");
        }
    }
}

impl Default for Text {
    fn default() -> Self {
        Self::new()
    }
}

/// How a row's text is meant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tone {
    Yes,
    No,
    Busy,
    Warn,
}

pub fn text(probe: Probe, verdict: Verdict) -> (Text, Tone) {
    let mut t = Text::new();
    let tone = match verdict {
        Verdict::Untested => {
            t.push(b"-");
            Tone::No
        }
        Verdict::Testing => {
            t.push(b"TESTING");
            Tone::Busy
        }
        Verdict::No => {
            t.push(b"NO");
            Tone::No
        }
        Verdict::Refused => {
            t.push(b"NO ");
            t.tenths(u32::from(probe.targets_mv()[0] / 100));
            t.push(b"V");
            Tone::Warn
        }
        Verdict::Broken => {
            t.push(b"ERROR");
            Tone::Warn
        }
        Verdict::Cut => {
            t.push(b"OUTPUT CUT");
            Tone::Warn
        }
        Verdict::Found { mv, info: Info([a, b, c, w]) } => {
            if probe.lists() {
                t.range(a.into(), b.into(), c.into());
            } else if probe == Probe::Fcp && a != 0 {
                for (i, level) in [a, b, c].into_iter().filter(|&v| v != 0).enumerate() {
                    if i > 0 {
                        t.push(b"/");
                    }
                    t.tenths(level.into());
                }
                t.push(b"V");
                if w != 0 {
                    t.push(b" ");
                    t.dec(w.into());
                    t.push(b"W");
                }
            } else if probe.levels() {
                // Every charger has 5 V.
                t.push(b"5");
                for level in [a, b, c].into_iter().filter(|&v| v != 0) {
                    t.push(b"/");
                    t.tenths(level.into());
                }
                t.push(b"V");
            } else if probe == Probe::Qc3 {
                // Its steps are always 0.2 V; the top depends on the charger.
                t.push(b"UP TO ");
                let top = [9_000, 12_000, 20_000]
                    .into_iter()
                    .find(|&level| output_reached(level, mv))
                    .unwrap_or(mv);
                t.tenths((u32::from(top) + 50) / 100);
                t.push(b"V");
            } else {
                t.push(b"YES");
            }
            Tone::Yes
        }
    };
    (t, tone)
}

/// The APPLE row: the current the idle lines' divider stands for, once a run
/// has `read` it.
pub fn apple_text(amps: Option<u8>, read: bool) -> (Text, Tone) {
    let mut t = Text::new();
    if let Some(amps) = amps {
        t.tenths(amps.into());
        t.push(b"A");
        return (t, Tone::Yes);
    }
    t.push(if read { b"NO" } else { b"-" });
    (t, Tone::No)
}

/// The DCP row.
pub fn dcp_text(dcp: Option<Dcp>) -> (Text, Tone) {
    let mut t = Text::new();
    let (s, tone): (&[u8], _) = match dcp {
        None => (b"-", Tone::No),
        Some(Dcp::No) => (b"NO", Tone::No),
        Some(Dcp::Short) => (b"BC1.2 SHORT", Tone::Yes),
        Some(Dcp::Bias) => (b"1.2V", Tone::Yes),
    };
    t.push(s);
    (t, tone)
}

/// The PD PROFILES row: "5/9/12/15/20V 100W" (mV, mA per profile).
pub fn fixed_text(profiles: impl Iterator<Item = (u16, u16)>) -> Text {
    let mut t = Text::new();
    let mut power = 0;
    for (i, (mv, ma)) in profiles.enumerate() {
        if i > 0 {
            t.push(b"/");
        }
        t.tenths(u32::from(mv) / 100);
        power = power.max(u32::from(mv) * u32::from(ma) / 1_000);
    }
    t.push(b"V ");
    t.dec((power + 500) / 1_000);
    t.push(b"W");
    t
}

pub fn end_text(end: End) -> (&'static [u8], Tone) {
    match end {
        End::None => (b"TESTS UP TO 20V, NO LOAD", Tone::No),
        End::Done => (b"DONE", Tone::Yes),
        End::Stopped => (b"STOPPED", Tone::Warn),
        End::NoInput => (b"NO 5V ON THE INPUT", Tone::Warn),
        End::Load => (b"REMOVE THE LOAD FIRST", Tone::Warn),
        End::Overvoltage => (b"STOPPED: VOLTAGE HIGH", Tone::Warn),
        End::Pd => (b"STOPPED: PD ACTIVE", Tone::Warn),
        End::Gone => (b"CHARGER GONE", Tone::Warn),
        End::High => (b"NOT BACK AT 5V", Tone::Warn),
        End::Store => (b"STOPPED: FLASH ERROR", Tone::Warn),
    }
}
