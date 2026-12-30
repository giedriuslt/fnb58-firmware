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

/// The probed protocols, in the order of the run. UFCS comes before AFC: a
/// charger was seen to cut its output for 0.7 s on every UFCS handshake after an
/// AFC one, until it restarts (8 of 8; 0 of 15 without AFC), and without a PC
/// that restarts the tester. AFC comes before FCP and SCP: another charger takes
/// no AFC after those.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Probe {
    Qc2,
    Qc3,
    Ufcs,
    Afc,
    Fcp,
    Scp,
}

pub const PROBES: usize = 6;

impl Probe {
    pub const ALL: [Self; PROBES] =
        [Self::Qc2, Self::Qc3, Self::Ufcs, Self::Afc, Self::Fcp, Self::Scp];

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
    /// This charger has seen an AFC request since it was powered.
    pub afc_used: bool,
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
    /// UFCS, not tried because AFC was used: see [`Probe`].
    Replug,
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
    /// The running probe's second try.
    again: bool,
    /// The running probe's place in its [`Probe::targets_mv`].
    level: usize,
    /// What it has proven so far: the highest output, and the levels.
    top_mv: u16,
    levels: [u8; 4],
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
    /// This charger's UFCS answer, for the runs after AFC was used.
    ufcs: Option<Verdict>,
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
            again: false,
            level: 0,
            top_mv: 0,
            levels: [0; 4],
            moved: (0, 0),
            ending: None,
            stop: false,
            load_since: None,
            end: End::None,
            verdicts: [Verdict::Untested; PROBES],
            apple: None,
            idle_mv: None,
            ufcs: None,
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

    /// Start over. A trigger that still runs is stopped first.
    pub fn start(&mut self, seen: &Seen) {
        if self.running() {
            return;
        }
        *self = Self { ufcs: self.ufcs.filter(|_| seen.afc_used), ..Self::new() };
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
            *self = Self::new();
        }
    }

    fn finish(&mut self, end: End, now_ms: u64) {
        if self.ending.is_some() {
            return;
        }
        self.ending = Some(end);
        if let Phase::Ask { .. } = self.phase {
            self.verdicts[self.step] = Verdict::Untested;
            self.stop = true;
            self.phase = Phase::Rest { since: now_ms, steady: None };
        }
    }

    fn off(&mut self, end: End) {
        self.phase = Phase::Off;
        self.end = end;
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
        if retry && !self.again {
            self.again = true;
        } else {
            if self.step == Probe::Ufcs.index()
                && matches!(verdict, Verdict::Found { .. } | Verdict::No)
            {
                self.ufcs = Some(verdict);
            }
            self.verdicts[self.step] = verdict;
            self.step += 1;
            self.again = false;
        }
        self.stop = !seen.idle;
        self.phase = Phase::Rest { since: seen.now_ms, steady: None };
    }

    pub fn poll(&mut self, seen: &Seen) -> Action {
        if !self.running() {
            if !seen.afc_used {
                self.ufcs = None;
            }
            return Action::None;
        }
        let now = seen.now_ms;
        if seen.pd {
            self.finish(End::Pd, now);
        }
        if seen.load_ma > LOAD_MA {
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
            let level = self.level;
            self.ask(since, session, at, seen);
            if let Some(probe) = self.asking()
                && self.level != level
            {
                return Action::Raise(probe);
            }
        }
        if core::mem::take(&mut self.stop) {
            return Action::Stop;
        }
        let Phase::Rest { since, steady } = self.phase else {
            return Action::None;
        };
        if !seen.idle || !DEFAULT_MV.contains(&seen.vbus_mv) {
            self.phase = Phase::Rest { since, steady: None };
            if now.saturating_sub(since) >= RETURN_MS {
                let end = if seen.vbus_mv > *DEFAULT_MV.end() { End::High } else { End::Gone };
                self.off(self.ending.unwrap_or(end));
            }
            return Action::None;
        }
        let from = steady.unwrap_or(now);
        self.phase = Phase::Rest { since, steady: Some(from) };
        let rest = if self.ending.is_some() { END_REST_MS } else { REST_MS };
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
        if self.step == 0 && !self.again {
            self.apple = apple(seen.dp_mv, seen.dm_mv);
            self.idle_mv = Some((seen.dp_mv, seen.dm_mv));
        }
        if probe == Probe::Ufcs && seen.afc_used {
            self.verdicts[self.step] = self.ufcs.unwrap_or(Verdict::Replug);
            self.step += 1;
            self.again = false;
            return Action::None;
        }
        self.verdicts[self.step] = Verdict::Testing;
        (self.top_mv, self.levels) = (0, [0; 4]);
        self.request(0, seen);
        Action::Start(probe)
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
            }
            Some(verdict) if self.level == 0 => return self.settle(verdict, seen),
            // The steps ended at the charger's limit.
            Some(Verdict::No) => self.top_mv = self.top_mv.max(seen.vbus_mv),
            Some(_) => {}
        }
        // A QC 2.0 charger without 12 V may still have 20 V.
        if more && (miss.is_none() || probe == Probe::Qc2 && miss == Some(Verdict::Refused)) {
            return self.request(next, seen);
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
        Verdict::Replug => {
            t.push(b"REPLUG CHARGER");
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
    }
}
