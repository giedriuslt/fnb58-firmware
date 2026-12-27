//! FUSB302 CC sampling for the passthrough sniffer, from STATUS0 reads the
//! caller made. The message log and its text are the library's, re-exported here.

pub use pd_protocol::pd_sniff::*;

use crate::header;
use crate::pd_rx::Sop;
use crate::register::status0::{ACTIVITY, BC_LVL, COMP};

/// Rp level from one STATUS0 sample with the sniffing port's own Rd removed.
/// BC_LVL thresholds 0.2/0.66/1.23 V separate the Type-C default/1.5 A/3 A vRd
/// ranges. `None` while BMC activity or COMP (line above the MDAC level, e.g.
/// open Rp) makes the sample unusable, or when BC_LVL reads below 0.2 V.
pub fn rp(status0: u8) -> Option<Rp> {
    if status0 & (ACTIVITY | COMP) != 0 {
        return None;
    }
    match status0 & BC_LVL {
        1 => Some(Rp::Default),
        2 => Some(Rp::Current1A5),
        3 => Some(Rp::Current3A0),
        _ => None,
    }
}

/// No BMC activity during the sample: BC_LVL/COMP describe the line (even
/// when `rp` is `None`, e.g. an open Rp after the sink detached).
pub fn quiet(status0: u8) -> bool {
    status0 & ACTIVITY == 0
}

/// fnb58 r319: a message a power Sink sent to the Source (SOP, Port Power Role
/// 0). A listener that never transmits hears one only when another device is on
/// the line: usually the GoodCRC answering Source_Capabilities, then the
/// Request. SOP'/SOP'' are excluded (header bit 8 is Cable Plug there), and so
/// is a Source_Capabilities whose sender claims the Sink role.
pub fn from_sink(sop: Sop, header: u16) -> bool {
    let source_caps = header & header::EXTENDED == 0
        && header & header::OBJECT_COUNT != 0
        && header & header::MESSAGE_TYPE == header::data::SOURCE_CAPABILITIES;
    sop == Sop::Partner && header & header::POWER_ROLE == 0 && !source_caps
}

/// fnb58 r319: what hangs on the measured CC with the sniffing port's own Rd
/// removed (MDAC at 2.1 V).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Load {
    /// Another port's Rd loads the Rp: 0.2 V < CC <= 2.1 V.
    Rd,
    /// The Rp alone pulls the line above 2.1 V: no device.
    Open,
    /// Below 0.2 V: no Rp, so no source.
    NoSource,
}

/// `None` while BMC activity makes the sample unusable.
pub fn load(status0: u8) -> Option<Load> {
    if !quiet(status0) {
        None
    } else if status0 & COMP != 0 {
        Some(Load::Open)
    } else if status0 & BC_LVL == 0 {
        Some(Load::NoSource)
    } else {
        Some(Load::Rd)
    }
}

/// fnb58 r323: whether a loaded CC, sampled with the port's own Rd off
/// (`after`), carries exactly one Rd; a cable's Ra (or a bad contact) also
/// counts as [`Load::Rd`]. `before`: the last sample with Rd on. `alone`: the
/// level the own Rd gave before the device came, if known. One Rd gives that
/// level again, and more than two in parallel gave. An Ra under a 3 A Rp reads
/// 1 (~0.33 V, an Rd 1.7 V) either way. Level 1 with `alone` unknown may also
/// be an Rd under the default Rp: not taken as a device.
pub fn one_rd(alone: Option<u8>, before: u8, after: u8) -> bool {
    let (before, after) = (before & BC_LVL, after & BC_LVL);
    alone == Some(after) || after >= 2 && after > before
}

/// fnb58 r324: an Rp on both CCs at once (STATUS0 of each, Rd on). A charger's
/// plug carries one; the other is then a device feeding VBUS itself, e.g. a
/// phone, whose plug is the other way round. `None` while BMC activity hides a
/// line: that device's own PD messages, which no charger answers.
pub fn two_sources(status0: [u8; 2]) -> Option<bool> {
    let [a, b] = status0.map(load);
    Some(a? == Load::Rd && b? == Load::Rd)
}

/// fnb58 r351: what hangs on the CC that does not carry the charger's Rp. The
/// FUSB302 sees both CC contacts of the output, so a flipped plug's device
/// shows up here even when its cable has no Ra (no e-marker).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtherCc {
    /// Nothing: no device, or one plugged in the right way round.
    Open,
    /// An e-marked cable's Ra. A device's Rd in parallel would not show.
    Ra,
    /// A device's Rd: its plug is the other way round.
    Rd,
    /// A device's own Rp (a phone taking the meter's Rd for a sink): flipped too.
    Source,
}
impl OtherCc {
    pub fn flipped(self) -> bool {
        matches!(self, Self::Rd | Self::Source)
    }
    /// From two quiet STATUS0 samples of that CC: with the meter's Rd on it,
    /// then with the default Rp (80 uA) there instead. Under that an Ra reads
    /// ~0.08 V (0), an Rd ~0.41 V (1), an unpowered device's clamp up to ~1.2 V
    /// (2), an open line goes above 2.1 V.
    pub fn from_levels(with_rd: u8, pulled_up: u8) -> Self {
        if load(with_rd) == Some(Load::Rd) {
            return Self::Source;
        }
        match pulled_up & (COMP | BC_LVL) {
            0 => Self::Ra,
            1 | 2 => Self::Rd,
            _ => Self::Open,
        }
    }
}

/// fnb58 r351: what a quiet reading of the charger's CC (`rp`) says about the
/// flipped-plug hint. `other`: the other CC's last reading; while it says
/// flipped its own samples feed the hint. A default Rp may be a cable's Ra under
/// a stronger one, so it ends only a hint the other CC gave (`by_other`).
pub fn plug_out(rp: Rp, other: Option<OtherCc>, by_other: bool) -> Option<bool> {
    if other.is_some_and(OtherCc::flipped) || rp == Rp::Default && !by_other {
        None
    } else {
        Some(false)
    }
}

/// The time between two looks at the other CC, and from the attach to the first.
pub const OTHER_CC_MS: u64 = 500;
/// No look at the other CC this soon after a message: more may follow.
pub const OTHER_CC_QUIET_MS: u64 = 50;

/// The flipped-plug hint changes only after this long of one reading.
pub const FLIP_HOLD_MS: u64 = 250;

/// fnb58 r325: the flipped-plug hint, held until the plug is really gone.
#[derive(Debug, Default)]
pub struct FlipHint {
    shown: bool,
    since: Option<u64>,
}

impl FlipHint {
    pub const fn new() -> Self {
        Self { shown: false, since: None }
    }
    pub fn shown(&self) -> bool {
        self.shown
    }
    /// Certain already: the level drop, or PD heard between both ends.
    pub fn set(&mut self, flipped: bool) {
        self.shown = flipped;
        self.since = None;
    }
    /// One reading; `None` (undecided) changes nothing. `true`: the hint just
    /// changed.
    pub fn sample(&mut self, flipped: Option<bool>, now_ms: u64) -> bool {
        let Some(flipped) = flipped else {
            return false;
        };
        if flipped == self.shown {
            self.since = None;
            return false;
        }
        if now_ms.saturating_sub(*self.since.get_or_insert(now_ms)) < FLIP_HOLD_MS {
            return false;
        }
        self.set(flipped);
        true
    }
}

/// VBUS above this carries somebody's raised contract.
pub const VBUS_DEFAULT_MAX_MV: u32 = 5_500;

/// fnb58 r320: what to do once the port's own Rd is off and the CC was sampled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfterRelease {
    /// A device's Rd holds the line: stay off (passthrough).
    Keep,
    /// Put Rd back at once.
    Restore,
    /// Stay off long enough for the charger to end a contract nobody holds.
    Detach,
}

/// `device_heard`: a device's message caused the release. Its open CC under a
/// raised (or unknown) VBUS is that device leaving. After a mere probe an open
/// CC says nothing new, so Rd always comes back. `one_rd`: [`one_rd`]; a
/// heard device needs no such proof.
pub fn after_release(
    load: Option<Load>,
    one_rd: bool,
    device_heard: bool,
    vbus_mv: Option<u32>,
) -> AfterRelease {
    match load {
        Some(Load::Rd) if one_rd || device_heard => AfterRelease::Keep,
        Some(Load::Open)
            if device_heard && vbus_mv.is_none_or(|mv| mv > VBUS_DEFAULT_MAX_MV) =>
        {
            AfterRelease::Detach
        }
        _ => AfterRelease::Restore,
    }
}

/// A lower CC level lasting this long is a drop.
pub const DROP_MS: u64 = 50;
/// The least time between two hotplug probes, and the most of them per attach:
/// a charger that keeps changing its Rp must not cause periodic Rd releases.
pub const PROBE_GAP_MS: u64 = 2_000;
pub const PROBES_MAX: u8 = 5;

/// fnb58 r320: finds the CC level drop a second Rd causes (two in parallel
/// halve the voltage). The default Rp may read 0 then, so 0 counts as a drop
/// too: with no source at all the probe just finds nothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Drop {
    /// Take Rd off and look; the level before the drop.
    Probe(u8),
    /// Too low for a second Rd (r323): a cable's Ra on the charger's CC, as a
    /// plug the other way round puts it there. Leave Rd on.
    Low,
}

/// fnb58 r323: whether a second Rd can take the line from `alone` down to
/// `level`: 3 A 1.7 V -> 0.84 V, 1.5 A 0.92 V -> 0.46 V, default 0.41 V ->
/// 0.2 V.
const fn second_rd(alone: u8, level: u8) -> bool {
    level + 1 >= alone
}

#[derive(Debug)]
pub struct LevelDrop {
    level: u8,
    candidate: Option<(u8, u64)>,
    last_probe: Option<u64>,
    probes: u8,
}

impl LevelDrop {
    /// `status0`: the listened CC when the attach began, with Rd on.
    pub const fn new(status0: u8) -> Self {
        Self {
            level: status0 & BC_LVL,
            candidate: None,
            last_probe: None,
            probes: 0,
        }
    }
    /// One STATUS0 sample with Rd on; `Some` once for this drop. A
    /// [`Drop::Low`] costs no probe. r327: without `pc_power` there is never a
    /// [`Drop::Probe`]: the drop may be the charger changing its own Rp, and an
    /// open CC then costs the meter its supply. It waits as well. A drop inside [`PROBE_GAP_MS`] waits for its end (if it lasts), one past
    /// [`PROBES_MAX`] is ignored.
    pub fn sample(&mut self, status0: u8, now_ms: u64, pc_power: bool) -> Option<Drop> {
        if status0 & (ACTIVITY | COMP) != 0 {
            return None;
        }
        let level = status0 & BC_LVL;
        if level == self.level {
            self.candidate = None;
            return None;
        }
        let since = match self.candidate {
            Some((candidate, since)) if candidate == level => since,
            _ => {
                self.candidate = Some((level, now_ms));
                return None;
            }
        };
        if now_ms.saturating_sub(since) < DROP_MS {
            return None;
        }
        if !second_rd(self.level, level) {
            self.level = level;
            self.candidate = None;
            return Some(Drop::Low);
        }
        let probe = level < self.level && self.probes < PROBES_MAX;
        if probe
            && (!pc_power
                || self
                    .last_probe
                    .is_some_and(|at| now_ms.saturating_sub(at) < PROBE_GAP_MS))
        {
            return None;
        }
        let alone = core::mem::replace(&mut self.level, level);
        self.candidate = None;
        if probe {
            self.last_probe = Some(now_ms);
            self.probes += 1;
        }
        probe.then_some(Drop::Probe(alone))
    }
}

/// fnb58 r323: a passthrough with VBUS below [`VBUS_ABSENT_MV`] all of this
/// time, and nothing heard, serves no device. A Hard Reset keeps VBUS off for
/// at most 1.3 s (tSrcRecover + tSrcTurnOn).
pub const NO_POWER_MS: u64 = 2_000;
pub const VBUS_ABSENT_MV: u32 = 2_500;

#[derive(Debug, Default)]
pub struct NoPower(Option<u64>);

impl NoPower {
    pub const fn new() -> Self {
        Self(None)
    }
    /// One VBUS reading; an unknown one starts over. `true`: give up.
    pub fn sample(&mut self, vbus_mv: Option<u32>, now_ms: u64) -> bool {
        if vbus_mv.is_none_or(|mv| mv >= VBUS_ABSENT_MV) {
            self.0 = None;
            return false;
        }
        now_ms.saturating_sub(*self.0.get_or_insert(now_ms)) >= NO_POWER_MS
    }
}

/// An open CC lasting this long: the device left.
pub const OPEN_MS: u64 = 30;
/// No Rp for this long: the source left.
pub const NO_SOURCE_MS: u64 = 300;

/// fnb58 r319: debounces the end of a passthrough from the CC samples.
#[derive(Debug, Default)]
pub struct Departure(Option<(Load, u64)>);

impl Departure {
    pub const fn new() -> Self {
        Self(None)
    }
    /// One STATUS0 sample at `now_ms`; `Some` ([`Load::Open`] or
    /// [`Load::NoSource`]) once that state has lasted its time. At least two
    /// samples are needed; a loaded one starts over, one with BMC activity
    /// is ignored.
    pub fn sample(&mut self, status0: u8, now_ms: u64) -> Option<Load> {
        let load = load(status0)?;
        let limit = match load {
            Load::Rd => {
                self.0 = None;
                return None;
            }
            Load::Open => OPEN_MS,
            Load::NoSource => NO_SOURCE_MS,
        };
        match self.0 {
            Some((since_load, since)) if since_load == load => {
                (now_ms.saturating_sub(since) >= limit).then_some(load)
            }
            _ => {
                self.0 = Some((load, now_ms));
                None
            }
        }
    }
}

/// fnb58 r332: a source gone this long takes its offer off the screens.
pub const SOURCE_HIDE_MS: u64 = 1_000;
/// A contract's target outlives an interruption this long; then the session ends.
pub const SOURCE_KEEP_MS: u64 = 10_000;
/// A source back on the line without an offer for this long gets the listener.
pub const SOURCE_BACK_MS: u64 = 2_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SourceLoss {
    /// Forget what it offered; the contract may still come back.
    Hide,
    /// End the session.
    Left,
}

/// Whether one reading says that no source is there: no Rp, and no raised VBUS
/// (which a PC feeding 5 V cannot explain). `None`: BMC activity, undecided.
pub fn no_source(status0: u8, vbus_mv: u32) -> Option<bool> {
    Some(load(status0)? == Load::NoSource && vbus_mv <= VBUS_DEFAULT_MAX_MV)
}

/// fnb58 r332: the charger's unplug during a contract, from STATUS0 samples of
/// the contract's CC. An idle contract notices nothing by itself on PC power.
#[derive(Debug, Default)]
pub struct SourceWatch {
    gone: Option<u64>,
    back: Option<u64>,
    hidden: bool,
}

impl SourceWatch {
    pub const fn new() -> Self {
        Self { gone: None, back: None, hidden: false }
    }
    /// `offered`: a message arrived since [`SourceLoss::Hide`].
    pub fn sample(
        &mut self,
        status0: u8,
        vbus_mv: u32,
        offered: bool,
        now_ms: u64,
    ) -> Option<SourceLoss> {
        if self.hidden && offered {
            *self = Self::new();
        }
        if !no_source(status0, vbus_mv)? {
            if !self.hidden {
                self.gone = None;
                return None;
            }
            let back = *self.back.get_or_insert(now_ms);
            return (now_ms.saturating_sub(back) >= SOURCE_BACK_MS).then_some(SourceLoss::Left);
        }
        self.back = None;
        let gone = now_ms.saturating_sub(*self.gone.get_or_insert(now_ms));
        if gone >= SOURCE_KEEP_MS {
            Some(SourceLoss::Left)
        } else if gone >= SOURCE_HIDE_MS && !self.hidden {
            self.hidden = true;
            Some(SourceLoss::Hide)
        } else {
            None
        }
    }
}

/// Active CC (1 or 2) from one quiet STATUS0 sample per pin, measured with the
/// MDAC at 2.1 V and no Rd of the sniffing port. Active: Rd-loaded Rp, 0.2 V < CC <= 2.1 V.
/// The other pin must be quiet and either open Rp (COMP) or below 0.2 V.
/// Anything else, including activity on either pin, is ambiguous.
pub fn orientation(status0: [u8; 2]) -> Option<u8> {
    let active = |s: u8| s & (ACTIVITY | COMP) == 0 && s & BC_LVL != 0;
    let idle = |s: u8| s & ACTIVITY == 0 && (s & COMP != 0 || s & BC_LVL == 0);
    match (active(status0[0]), active(status0[1])) {
        (true, false) if idle(status0[1]) => Some(1),
        (false, true) if idle(status0[0]) => Some(2),
        _ => None,
    }
}

/// fnb58 r326: the contract a device made with the charger, from the messages
/// heard: its Request, then the source's Accept and PS_RDY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Contract {
    /// `Raw`: a contract whose Request was not heard or not decoded.
    pub supply: Supply,
    /// The source's PD revision, 1..=3.
    pub revision: u8,
}

#[derive(Debug, Default)]
pub struct ContractTracker {
    requested: Option<Supply>,
    accepted: bool,
    current: Option<Contract>,
}

impl ContractTracker {
    pub const fn new() -> Self {
        Self { requested: None, accepted: false, current: None }
    }
    pub fn current(&self) -> Option<Contract> {
        self.current
    }
    /// A Hard Reset, or the device or the source left.
    pub fn clear(&mut self) {
        *self = Self::new();
    }
    /// One SOP message, decoded.
    pub fn message(&mut self, entry: &Entry) {
        use crate::header::control;
        let header = entry.header;
        if let Some(supply) = entry.supply {
            self.requested = Some(supply);
            self.accepted = false;
            return;
        }
        if header & (header::EXTENDED | header::OBJECT_COUNT) != 0
            || header & header::POWER_ROLE == 0
        {
            return;
        }
        match header & header::MESSAGE_TYPE {
            control::ACCEPT => self.accepted = true,
            control::REJECT | control::WAIT | control::SOFT_RESET => {
                self.requested = None;
                self.accepted = false;
            }
            control::PS_RDY if core::mem::take(&mut self.accepted) => {
                // Without a Request: one that was missed, unless a contract
                // is known (then e.g. a VCONN swap).
                let supply = match (self.requested.take(), self.current) {
                    (Some(supply), _) => supply,
                    (None, None) => Supply::Raw,
                    (None, Some(_)) => return,
                };
                let revision = (header >> 6 & 3) as u8 + 1;
                self.current = Some(Contract { supply, revision: revision.min(3) });
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_other_cc_tells_a_flipped_device_from_a_cable_and_nothing() {
        for (with_rd, pulled_up, expected, flipped) in [
            (0x00, 0x23, OtherCc::Open, false),
            (0x00, 0x03, OtherCc::Open, false),
            (0x00, 0x00, OtherCc::Ra, false),
            (0x00, 0x01, OtherCc::Rd, true),
            (0x00, 0x11, OtherCc::Rd, true),
            (0x00, 0x02, OtherCc::Rd, true),
            (0x01, 0x23, OtherCc::Source, true),
            (0x03, 0x23, OtherCc::Source, true),
            (0x23, 0x23, OtherCc::Open, false), // above any vRd: no Rp
        ] {
            let other = OtherCc::from_levels(with_rd, pulled_up);
            assert_eq!(other, expected, "{with_rd:02x} {pulled_up:02x}");
            assert_eq!(other.flipped(), flipped);
        }
    }

    #[test]
    fn a_flip_without_ra_is_shown_after_two_looks_and_goes_with_the_plug() {
        let mut hint = FlipHint::new();
        // The charger's CC reads one Rd throughout: it says "no flip" in between.
        for other in [None, Some(OtherCc::Open), Some(OtherCc::Ra)] {
            assert_eq!(plug_out(Rp::Current3A0, other, false), Some(false));
        }
        assert!(!hint.sample(Some(true), 500));
        for now in (510..1_000).step_by(10) {
            assert!(!hint.sample(plug_out(Rp::Current3A0, Some(OtherCc::Rd), true), now));
        }
        assert!(hint.sample(Some(true), 1_000));
        let mut cleared = None;
        for now in (1_500..2_000).step_by(10) {
            if hint.sample(plug_out(Rp::Current3A0, Some(OtherCc::Open), true), now) {
                cleared.get_or_insert(now);
            }
        }
        assert_eq!(cleared, Some(1_500 + FLIP_HOLD_MS));
        // A default Rp: only the other CC's own hint ends that way.
        assert_eq!(plug_out(Rp::Default, Some(OtherCc::Open), true), Some(false));
        assert_eq!(plug_out(Rp::Default, Some(OtherCc::Ra), false), None);
    }

    /// The bench charger's offer: 5/9/15/20 V and PPS 5-11 V 3 A.
    const OFFER: [u32; 5] = [
        100 << 10 | 300,
        180 << 10 | 300,
        300 << 10 | 200,
        400 << 10 | 150,
        0xc8dc_323c,
    ];
    /// Headers as in the r322/r325 bench logs.
    fn request(tracker: &mut ContractTracker, rdo: u32, caps: &[u32]) {
        tracker.message(&Entry::classify(0x1082, &rdo.to_le_bytes(), caps));
    }
    fn control(tracker: &mut ContractTracker, header: u16) {
        tracker.message(&Entry::classify(header, &[], &OFFER));
    }
    const ACCEPT: u16 = 0x07a3;
    const PS_RDY: u16 = 0x09a6;
    const FIXED_20V: u32 = 4 << 28 | 150 << 10 | 150;
    fn pps(mv: u32) -> u32 {
        5 << 28 | (mv / 20) << 9 | 60
    }

    #[test]
    fn an_unplugged_source_is_hidden_then_left() {
        let mut watch = SourceWatch::new();
        assert_eq!(watch.sample(0x02, 9_000, false, 0), None);
        // VBUS still up without Rp: not an unplug.
        assert_eq!(watch.sample(0x00, 9_000, false, 200), None);
        assert_eq!(watch.sample(0x00, 5_100, false, 400), None);
        assert_eq!(watch.sample(0x00, 5_100, false, 1_399), None);
        assert_eq!(watch.sample(0x00, 5_100, false, 1_400), Some(SourceLoss::Hide));
        assert_eq!(watch.sample(0x00, 5_100, false, 10_399), None); // hidden once
        assert_eq!(watch.sample(0x00, 5_100, false, 10_400), Some(SourceLoss::Left));
    }
    #[test]
    fn a_short_interruption_keeps_the_contract() {
        // Shorter than the hide time: nothing at all, and the count starts over.
        let mut watch = SourceWatch::new();
        assert_eq!(watch.sample(0x00, 5_100, false, 0), None);
        assert_eq!(watch.sample(0x02, 5_100, false, 900), None);
        assert_eq!(watch.sample(0x00, 5_100, false, 1_000), None);
        assert_eq!(watch.sample(0x40, 5_100, false, 1_500), None); // activity
        assert_eq!(watch.sample(0x00, 5_100, false, 2_000), Some(SourceLoss::Hide));
        // Back at 9 s, its offer 0.4 s later: the session goes on.
        assert_eq!(watch.sample(0x02, 5_100, false, 11_000), None);
        assert_eq!(watch.sample(0x02, 5_100, true, 11_400), None);
        assert_eq!(watch.sample(0x02, 9_000, false, 60_000), None);
        // Gone again: a full count again.
        assert_eq!(watch.sample(0x00, 5_100, false, 61_000), None);
        assert_eq!(watch.sample(0x00, 5_100, false, 62_000), Some(SourceLoss::Hide));
        // Back without an offer (no PD): given up after a while.
        assert_eq!(watch.sample(0x01, 5_100, false, 63_000), None);
        assert_eq!(watch.sample(0x01, 5_100, false, 65_000), Some(SourceLoss::Left));
    }
    #[test]
    fn a_contract_needs_request_accept_and_ps_rdy() {
        let mut tracker = ContractTracker::new();
        request(&mut tracker, FIXED_20V, &OFFER);
        assert_eq!(tracker.current(), None);
        control(&mut tracker, 0x0041); // GoodCRC in between
        control(&mut tracker, ACCEPT);
        assert_eq!(tracker.current(), None);
        control(&mut tracker, PS_RDY);
        let fixed = Some(Contract { supply: Supply::Fixed { mv: 20_000, ma: 1_500 }, revision: 3 });
        assert_eq!(tracker.current(), fixed);
        // Rejected, told to wait, or not answered yet: the old one holds.
        for answer in [0x07a4, 0x07ac] {
            request(&mut tracker, pps(11_000), &OFFER);
            assert_eq!(tracker.current(), fixed);
            control(&mut tracker, answer);
            control(&mut tracker, PS_RDY);
            assert_eq!(tracker.current(), fixed);
        }
        // The iron's PPS, then the phone's steps.
        for mv in [11_000, 8_460, 8_480] {
            request(&mut tracker, pps(mv), &OFFER);
            control(&mut tracker, ACCEPT);
            control(&mut tracker, PS_RDY);
            assert_eq!(tracker.current().unwrap().supply, Supply::Pps { mv, ma: 3_000 });
        }
        tracker.clear();
        assert_eq!(tracker.current(), None);
        control(&mut tracker, PS_RDY);
        assert_eq!(tracker.current(), None);
    }

    #[test]
    fn a_contract_without_its_request_has_no_numbers() {
        // The Request was missed (r322 log, 20:16:46), or the offer was.
        let raw = Some(Contract { supply: Supply::Raw, revision: 3 });
        let mut tracker = ContractTracker::new();
        control(&mut tracker, ACCEPT);
        control(&mut tracker, PS_RDY);
        assert_eq!(tracker.current(), raw);
        let mut tracker = ContractTracker::new();
        request(&mut tracker, FIXED_20V, &[]);
        control(&mut tracker, ACCEPT);
        control(&mut tracker, PS_RDY);
        assert_eq!(tracker.current(), raw);
        // An Accept and PS_RDY for something else keep a known contract.
        request(&mut tracker, FIXED_20V, &OFFER);
        control(&mut tracker, ACCEPT);
        control(&mut tracker, PS_RDY);
        let known = tracker.current();
        assert_ne!(known, raw);
        control(&mut tracker, ACCEPT);
        control(&mut tracker, PS_RDY);
        assert_eq!(tracker.current(), known);
        // The device's own Accept / PS_RDY are not the source's.
        let mut tracker = ContractTracker::new();
        control(&mut tracker, ACCEPT & !0x100);
        control(&mut tracker, PS_RDY & !0x100);
        assert_eq!(tracker.current(), None);
    }

    #[test]
    fn only_sop_frames_of_a_power_sink_prove_a_device() {
        // GoodCRC and Request, sink role (bit 8 clear), any revision and ID.
        for header in [0x0041, 0x0a01, 0x00c1, 0x1042, 0x1682] {
            assert!(from_sink(Sop::Partner, header), "{header:04x}");
        }
        // The source's own: Source_Capabilities, GoodCRC, Accept, PS_RDY.
        for header in [0x61a1, 0x0141, 0x03a3, 0x0946] {
            assert!(!from_sink(Sop::Partner, header), "{header:04x}");
        }
        // A cable e-marker, and a Source_Capabilities with a wrong role bit.
        for sop in [Sop::Cable, Sop::CableDoublePrime, Sop::Debug, Sop::DebugDoublePrime] {
            assert!(!from_sink(sop, 0x0041));
        }
        assert!(!from_sink(Sop::Partner, 0x60a1));
    }

    #[test]
    fn cc_load_from_status0() {
        for level in 1..=3 {
            assert_eq!(load(level), Some(Load::Rd));
        }
        assert_eq!(load(COMP | 3), Some(Load::Open));
        assert_eq!(load(0), Some(Load::NoSource));
        for busy in [ACTIVITY, ACTIVITY | 3, ACTIVITY | COMP | 3] {
            assert_eq!(load(busy), None);
        }
    }

    #[test]
    fn departure_is_debounced() {
        let open = COMP | 3;
        let mut gone = Departure::new();
        assert_eq!(gone.sample(open, 1_000), None);
        assert_eq!(gone.sample(open, 1_000 + OPEN_MS - 1), None);
        // Activity neither counts nor resets; a loaded sample resets.
        assert_eq!(gone.sample(ACTIVITY, 1_000 + OPEN_MS), None);
        assert_eq!(gone.sample(open, 1_000 + OPEN_MS), Some(Load::Open));
        assert_eq!(gone.sample(2, 1_040), None);
        assert_eq!(gone.sample(open, 1_050), None);
        // A different state starts its own time.
        assert_eq!(gone.sample(0, 1_100), None);
        assert_eq!(gone.sample(0, 1_100 + NO_SOURCE_MS - 1), None);
        assert_eq!(gone.sample(0, 1_100 + NO_SOURCE_MS), Some(Load::NoSource));
    }

    #[test]
    fn a_probe_only_keeps_rd_off_for_a_device() {
        use AfterRelease::*;
        for heard in [false, true] {
            for vbus in [None, Some(5_000), Some(20_000)] {
                assert_eq!(after_release(Some(Load::Rd), true, heard, vbus), Keep);
                // Not one Rd: only a heard device keeps Rd off.
                let other = if heard { Keep } else { Restore };
                assert_eq!(after_release(Some(Load::Rd), false, heard, vbus), other);
                assert_eq!(after_release(Some(Load::NoSource), false, heard, vbus), Restore);
                assert_eq!(after_release(None, false, heard, vbus), Restore);
            }
        }
        // Open: a heard device left its raised contract behind; a probe
        // always restores.
        assert_eq!(after_release(Some(Load::Open), false, true, Some(5_000)), Restore);
        assert_eq!(after_release(Some(Load::Open), false, true, Some(20_000)), Detach);
        assert_eq!(after_release(Some(Load::Open), false, true, None), Detach);
        for vbus in [None, Some(5_000), Some(20_000)] {
            assert_eq!(after_release(Some(Load::Open), false, false, vbus), Restore);
        }
    }

    /// STATUS0 before and after the release, from the r320/r322 bench logs
    /// (3 A Rp, 0x10 is CRC_CHK).
    #[test]
    fn the_logged_devices_are_kept_and_the_dead_outputs_are_not() {
        let after = |alone, before, after| {
            after_release(load(after), one_rd(alone, before, after), false, Some(5_090))
        };
        // The iron and the phone (11 V PPS, 20 V, the Hard Reset): hotplug,
        // and already there at the attach.
        for before in [0x02, 0x12] {
            assert_eq!(after(Some(3), before, before | 3), AfterRelease::Keep);
            assert_eq!(after(None, before, before | 3), AfterRelease::Keep);
        }
        // The three plug-ins that left the output without power.
        for status0 in [0x01, 0x11] {
            assert_eq!(after(Some(3), status0, status0), AfterRelease::Restore);
            assert_eq!(after(None, status0, status0), AfterRelease::Restore);
        }
        // No device: open.
        assert_eq!(after(None, 0x13, 0x23), AfterRelease::Restore);
    }

    #[test]
    fn one_rd_at_the_lower_rp_levels() {
        // 1.5 A: 0.46 V under two Rd, 0.92 V under one; an Ra reads 0.
        assert!(one_rd(Some(2), 1, 2));
        assert!(one_rd(None, 1, 2));
        assert!(!one_rd(Some(2), 0, 0));
        // Default: 0.2 V, then 0.41 V. Without the level before the device,
        // that could be an Ra under 3 A.
        assert!(one_rd(Some(1), 0, 1));
        assert!(!one_rd(None, 0, 1));
        assert!(!one_rd(None, 1, 1));
    }

    #[test]
    fn an_rp_on_both_ccs_is_a_flipped_device() {
        // The start with a flipped plug and no PC, bench log r323.
        assert_eq!(two_sources([0x01, 0x01]), Some(true));
        assert_eq!(two_sources([0x01, 0x11]), Some(true)); // r324
        // One line hidden by a message.
        assert_eq!(two_sources([0x01, 0x41]), None);
        assert_eq!(two_sources([0x41, 0x10]), None);
        // No source and a source just coming (bench logs), a charger alone, a
        // charger with a device on the same CC, open lines.
        for cc in [
            [0x10, 0x10],
            [0x00, 0x00],
            [0x13, 0x00],
            [0x00, 0x13],
            [0x12, 0x00],
            [0x11, 0x00],
            [0x23, 0x23],
        ] {
            assert_eq!(two_sources(cc), Some(false), "{cc:02x?}");
        }
    }

    #[test]
    fn the_flip_hint_holds_through_messages_and_short_changes() {
        let mut hint = FlipHint::new();
        let mut now = 0;
        let mut feed = |hint: &mut FlipHint, cc: [u8; 2], times: usize| {
            for _ in 0..times {
                now += 100;
                hint.sample(two_sources(cc), now);
            }
            hint.shown()
        };
        // A plug just going in is not enough.
        assert!(!feed(&mut hint, [0x01, 0x01], 2));
        assert!(!feed(&mut hint, [0x10, 0x10], 1));
        assert!(feed(&mut hint, [0x01, 0x01], 4));
        // The phone's own messages, however long, and a short dropout.
        assert!(feed(&mut hint, [0x01, 0x41], 50));
        assert!(feed(&mut hint, [0x01, 0x00], 2));
        assert!(feed(&mut hint, [0x01, 0x11], 1));
        assert!(feed(&mut hint, [0x01, 0x00], 2));
        // Unplugged.
        assert!(!feed(&mut hint, [0x00, 0x00], 4));
        // The level drop shows it at once, PD from both ends ends it at once.
        hint.set(true);
        assert!(hint.shown());
        assert!(feed(&mut hint, [0x10, 0x10], 2));
        hint.set(false);
        assert!(!hint.shown());
    }

    #[test]
    fn a_passthrough_without_vbus_ends() {
        let mut power = NoPower::new();
        assert!(!power.sample(Some(17), 1_000));
        assert!(!power.sample(Some(12), 1_000 + NO_POWER_MS - 1));
        // Power back, or an unknown reading: from the start.
        for reset in [Some(5_090), None] {
            assert!(!power.sample(reset, 3_000));
            assert!(!power.sample(Some(0), 3_100));
            assert!(!power.sample(Some(0), 3_100 + NO_POWER_MS - 1));
        }
        assert!(power.sample(Some(0), 3_100 + NO_POWER_MS));
    }

    /// Feeds `status0` every 10 ms over `ms`; the times a probe was asked for.
    fn feed(drop: &mut LevelDrop, status0: u8, ms: core::ops::Range<u64>) -> usize {
        ms.step_by(10)
            .filter(|now| matches!(drop.sample(status0, *now, true), Some(Drop::Probe(_))))
            .count()
    }

    #[test]
    fn a_lasting_level_drop_asks_for_one_probe() {
        let mut drop = LevelDrop::new(3);
        assert_eq!(feed(&mut drop, 3, 0..500), 0);
        // Too short, or only BMC activity / an open line: nothing.
        assert_eq!(feed(&mut drop, 2, 500..540), 0);
        assert_eq!(feed(&mut drop, 3, 540..600), 0);
        assert_eq!(feed(&mut drop, ACTIVITY, 600..700), 0);
        assert_eq!(feed(&mut drop, COMP | 3, 700..800), 0);
        // One probe, however long it stays low; a rise asks for none.
        assert_eq!(feed(&mut drop, 2, 1_000..9_000), 1);
        assert_eq!(feed(&mut drop, 3, 9_000..10_000), 0);
        // The default Rp under two Rd may read 0.
        let mut drop = LevelDrop::new(1);
        assert_eq!(feed(&mut drop, 0, 12_000..13_000), 1);
        // The level before the drop comes with it.
        let mut drop = LevelDrop::new(0x13);
        assert_eq!(drop.sample(0x12, 0, true), None);
        assert_eq!(drop.sample(0x12, DROP_MS, true), Some(Drop::Probe(3)));
    }

    #[test]
    fn a_flipped_plug_is_never_probed_and_uses_up_nothing() {
        let mut drop = LevelDrop::new(0x13);
        for round in 0..u64::from(PROBES_MAX) + 3 {
            let at = round * 1_000;
            assert_eq!(drop.sample(0x11, at, true), None);
            assert_eq!(drop.sample(0x11, at + DROP_MS, true), Some(Drop::Low));
            // Once, however long it stays.
            for ms in (at + DROP_MS + 10..at + 900).step_by(10) {
                assert_eq!(drop.sample(0x11, ms, true), None);
            }
            assert_eq!(feed(&mut drop, 0x13, at + 900..at + 990), 0);
        }
        // The plug the right way round.
        assert_eq!(feed(&mut drop, 0x12, 20_000..20_200), 1);
        for (alone, level, second) in
            [(3, 2, true), (3, 1, false), (3, 0, false), (2, 1, true), (2, 0, false), (1, 0, true)]
        {
            assert_eq!(second_rd(alone, level), second);
        }
    }

    /// r327: v0.9.2 restarted for ever on one charger, most likely cut off when
    /// the CC opened. On its power alone no change of the level may open it.
    #[test]
    fn on_charger_power_alone_no_level_asks_for_a_release() {
        for start in 0..=3u8 {
            let mut drop = LevelDrop::new(start);
            let (mut now, mut random) = (0, 0x2F6E_2B1Du32 ^ u32::from(start));
            for _ in 0..20_000 {
                random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let status0 = (random >> 24) as u8;
                // Quiet most of the time, for 0-630 ms.
                let status0 = if random >> 22 & 3 == 0 { status0 } else { status0 & BC_LVL };
                for _ in 0..random >> 16 & 63 {
                    now += 10;
                    let asked = drop.sample(status0, now, false);
                    assert!(!matches!(asked, Some(Drop::Probe(_))));
                }
            }
        }
        // The flipped plug is still told, it needs no release.
        let mut drop = LevelDrop::new(3);
        assert_eq!(drop.sample(1, 0, false), None);
        assert_eq!(drop.sample(1, DROP_MS, false), Some(Drop::Low));
        // A load still there when the PC comes is looked at then.
        let mut drop = LevelDrop::new(3);
        for now in 0..5_000 {
            assert_eq!(drop.sample(2, now, false), None);
        }
        assert_eq!(drop.sample(2, 5_000, true), Some(Drop::Probe(3)));
        assert_eq!(feed(&mut drop, 2, 5_001..9_000), 0);
    }

    #[test]
    fn hotplug_probes_are_spaced_and_limited() {
        let mut drop = LevelDrop::new(3);
        assert_eq!(feed(&mut drop, 2, 0..200), 1);
        assert_eq!(feed(&mut drop, 3, 200..400), 0);
        // Inside the gap: held back, then asked for once.
        assert_eq!(feed(&mut drop, 2, 400..2_000), 0);
        assert_eq!(feed(&mut drop, 2, 2_000..4_000), 1);
        let mut probes = 2;
        for round in 1..20 {
            let at = round * 10_000;
            feed(&mut drop, 3, at..at + 200);
            probes += feed(&mut drop, 2, at + 200..at + 400);
        }
        assert_eq!(probes, usize::from(PROBES_MAX));
    }
}
