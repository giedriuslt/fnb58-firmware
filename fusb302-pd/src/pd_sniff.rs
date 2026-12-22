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
/// CC says nothing new, so Rd always comes back.
pub fn after_release(
    load: Option<Load>,
    device_heard: bool,
    vbus_mv: Option<u32>,
) -> AfterRelease {
    match load {
        Some(Load::Rd) => AfterRelease::Keep,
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
    /// One STATUS0 sample with Rd on; `true`: probe now, once for this drop. A
    /// drop inside [`PROBE_GAP_MS`] waits for its end (if it lasts), one past
    /// [`PROBES_MAX`] is ignored.
    pub fn sample(&mut self, status0: u8, now_ms: u64) -> bool {
        if status0 & (ACTIVITY | COMP) != 0 {
            return false;
        }
        let level = status0 & BC_LVL;
        if level == self.level {
            self.candidate = None;
            return false;
        }
        let since = match self.candidate {
            Some((candidate, since)) if candidate == level => since,
            _ => {
                self.candidate = Some((level, now_ms));
                return false;
            }
        };
        if now_ms.saturating_sub(since) < DROP_MS {
            return false;
        }
        let probe = level < self.level && self.probes < PROBES_MAX;
        if probe
            && self
                .last_probe
                .is_some_and(|at| now_ms.saturating_sub(at) < PROBE_GAP_MS)
        {
            return false;
        }
        self.level = level;
        self.candidate = None;
        if probe {
            self.last_probe = Some(now_ms);
            self.probes += 1;
        }
        probe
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

#[cfg(test)]
mod tests {
    use super::*;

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
                assert_eq!(after_release(Some(Load::Rd), heard, vbus), Keep);
                assert_eq!(after_release(Some(Load::NoSource), heard, vbus), Restore);
                assert_eq!(after_release(None, heard, vbus), Restore);
            }
        }
        // Open: a heard device left its raised contract behind; a probe
        // always restores.
        assert_eq!(after_release(Some(Load::Open), true, Some(5_000)), Restore);
        assert_eq!(after_release(Some(Load::Open), true, Some(20_000)), Detach);
        assert_eq!(after_release(Some(Load::Open), true, None), Detach);
        for vbus in [None, Some(5_000), Some(20_000)] {
            assert_eq!(after_release(Some(Load::Open), false, vbus), Restore);
        }
    }

    /// Feeds `status0` every 10 ms over `ms`; the times a probe was asked for.
    fn feed(drop: &mut LevelDrop, status0: u8, ms: core::ops::Range<u64>) -> usize {
        ms.step_by(10).filter(|now| drop.sample(status0, *now)).count()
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
        assert_eq!(feed(&mut drop, 0, 12_000..13_000), 1);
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
