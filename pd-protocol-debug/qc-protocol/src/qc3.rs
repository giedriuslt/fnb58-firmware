//! Quick Charge 3.0 continuous mode, sink (portable device) side.
//!
//! Qualcomm does not publish the specification. Values come from:
//! - NCP4371: onsemi NCP4371 datasheet Rev. 0, March 2017, a Quick Charge 3.0
//!   charger controller ("HVDCP"): Table 4 and "HVDCP Mode – Continuous
//!   Mode".
//! - CHY103: Power Integrations CHY103 datasheet Rev. G, June 2016, a Quick
//!   Charge 3.0 charger interface IC: Table 1 and the electrical
//!   characteristics.
//!
//! From an entered Quick Charge session the device holds D+ at 0.6 V and D−
//! at 3.3 V. The charger then raises its output one step on each rising edge
//! of D+ (a pulse to 3.3 V) and lowers it one step on each falling edge of D−
//! (a pulse to 0.6 V), staying between [`MIN_MV`] and its class maximum
//! (NCP4371). A Quick Charge 2.0 charger does not take steps.

use crate::qc2::{Level, Session, Voltage};

/// Output change per pulse, in mV (NCP4371; CHY103 Table 1).
pub const STEP_MV: u16 = 200;
/// Lowest continuous mode output, in mV (NCP4371 Figure 17; CHY103).
pub const MIN_MV: u16 = 3_600;
/// Width of a pulse and of the hold after it, in µs. The datasheets name the
/// device's times (NCP4371 TACTIVE and TINACTIVE) without values, so this is
/// five times the 200 µs maximum Continuous Mode Glitch Filter Time
/// TGLITCH(CONT)CHANGE, which the charger must see through, and a twentieth of
/// the 20 ms minimum TGLITCH(V)CHANGE (CHY103): a pulse's levels also code a
/// fixed request (3.3 V/3.3 V is 20 V, 0.6 V/0.6 V is 12 V), which must not
/// be read as one.
pub const PULSE_US: u32 = 1_000;

/// One step of the output voltage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Up,
    Down,
}

/// How far a fixed output may read from its nominal level and still be it,
/// in mV: a step and a half, for the charger's offset and the cable drop.
pub const FIXED_TOLERANCE_MV: u16 = STEP_MV * 3 / 2;

/// Levels between pulses (NCP4371 Table 4; CHY103 Table 1).
pub(crate) const HOLD: (Level, Level) = (Level::Mid, Level::High);

/// Proof continuous mode was requested in an entered session, so steps can
/// be sent, and the output they have set.
#[derive(Debug, PartialEq, Eq)]
pub struct Continuous {
    set_mv: u16,
}

impl Continuous {
    /// `(D+, D−)` levels requesting continuous mode in `session`, whose
    /// output was set to `from`: the charger steps from there. It filters
    /// the request like a fixed one, so steps may follow once
    /// [`crate::qc2::REQUEST_SETTLE_MS`] has passed (NCP4371).
    pub fn request(_session: &Session, from: Voltage) -> (Self, (Level, Level)) {
        let continuous = Self {
            set_mv: from.millivolts(),
        };
        (continuous, HOLD)
    }

    /// The output the steps sent so far set, in mV. A charger stops at its
    /// class maximum, which the caller keeps targets under.
    pub fn set_mv(&self) -> u16 {
        self.set_mv
    }

    /// `(D+, D−)` levels for the [`Self::pulse`] moving the output one step
    /// toward `target_mv` (no lower than [`MIN_MV`]), counted as sent;
    /// `None` within a step of it.
    pub fn step_toward(&mut self, target_mv: u16) -> Option<(Level, Level)> {
        let target_mv = target_mv.max(MIN_MV);
        let (step, set_mv) = if target_mv >= self.set_mv.saturating_add(STEP_MV) {
            (Step::Up, self.set_mv + STEP_MV)
        } else if target_mv.saturating_add(STEP_MV) <= self.set_mv {
            (Step::Down, self.set_mv - STEP_MV)
        } else {
            return None;
        };
        self.set_mv = set_mv;
        Some(self.pulse(step))
    }

    /// Re-count the output from a settled reading: `measured_mv` less the
    /// charger's offset `bias_mv`, rounded to the nearest step and no lower
    /// than [`MIN_MV`]. Returns the new [`Self::set_mv`]. Without it the
    /// count runs ahead of a charger that stops at its class maximum: on the
    /// bench (fnb58 r298, a 12 V class charger) a 20 V target left the count
    /// at 20 V with the output at 12.04 V, and the next 9 V target sent 55
    /// down pulses, taking the output to its 3.58 V floor.
    pub fn resync(&mut self, measured_mv: u16, bias_mv: i16) -> u16 {
        let nominal = (i32::from(measured_mv) - i32::from(bias_mv)).max(0);
        let step = i32::from(STEP_MV);
        let rounded = (nominal + step / 2) / step * step;
        self.set_mv = (rounded.clamp(i32::from(MIN_MV), i32::from(u16::MAX))) as u16;
        self.set_mv
    }

    /// Set the count from the settled output `measured_mv` when continuous
    /// mode starts from a raised fixed output. A reading within
    /// [`FIXED_TOLERANCE_MV`] of a fixed level counts as that level (5.12 V
    /// is 5 V, not 5.2 V); any other as [`Self::resync`] rounds it. Returns
    /// the new [`Self::set_mv`].
    pub fn count_from(&mut self, measured_mv: u16) -> u16 {
        let fixed = Voltage::ALL
            .into_iter()
            .map(Voltage::millivolts)
            .find(|mv| mv.abs_diff(measured_mv) <= FIXED_TOLERANCE_MV);
        match fixed {
            Some(mv) => {
                self.set_mv = mv;
                mv
            }
            None => self.resync(measured_mv, 0),
        }
    }

    /// `(D+, D−)` levels to hold between pulses.
    pub fn hold(&self) -> (Level, Level) {
        HOLD
    }

    /// `(D+, D−)` levels to drive for [`PULSE_US`] for one `step`, then
    /// return to [`Self::hold`] for at least as long.
    pub fn pulse(&self, step: Step) -> (Level, Level) {
        match step {
            Step::Up => (Level::High, Level::High),
            Step::Down => (Level::Mid, Level::Mid),
        }
    }
}

/// Wait after the continuous-mode request before the first pulse, in ms.
/// The request is filtered like a fixed one, up to the 60 ms maximum
/// TGLITCH(V)CHANGE (CHY100), and a charger still switching modes misses an
/// edge sent near that bound: on the bench (fnb58 r295, first pulse ~100 ms
/// after the request) the first step was lost in 2 of 3 entries.
pub const ENTRY_SETTLE_MS: u64 = 200;
/// Wait after a pulse before the output is compared with the target, in ms.
pub const VERIFY_SETTLE_MS: u64 = 300;
/// Output error from which a pulse counts as lost, in mV (three quarters of
/// a step), measured from the target plus the charger's learned offset
/// ([`Verify::bias_mv`]).
pub const CORRECT_THRESHOLD_MV: u16 = STEP_MV * 3 / 4;
/// Largest learned charger offset, in mV (half a step): an offset is learned
/// from an on-target reading, which may itself be up to the threshold off,
/// so a cap keeps a lost step from ever being learned as offset. Bench
/// offsets (2026-12-06): one charger -45..-55 mV at 5-12 V and -122 mV at
/// 20 V; another 0..+5 mV at 9-12 V. A session starts at 0: the fixed 5 V
/// level it enters from (5.12 V on the bench) is not a stepped level.
pub const MAX_BIAS_MV: i16 = (STEP_MV / 2) as i16;
/// Most corrective pulses for one target.
pub const MAX_CORRECTIONS: u8 = 5;
/// Least time between the two output readings that must agree before one
/// is judged, in ms: longer than a meter refresh (fnb58: 200 ms), so the
/// two are different conversions.
pub const SAMPLE_GAP_MS: u64 = 250;
/// Two readings closer than this (a quarter step, as the detection's) mean
/// the output has settled, in mV: a large step down still falling 300 ms
/// after its last pulse (bench r296: 9.03 V read, 8.95 V settled) must not
/// be judged.
pub const SETTLED_MV: u16 = STEP_MV / 4;

/// What one settled output reading means for the steps sent toward a target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// The output is a step or more off: send one pulse this way. It does
    /// not count toward [`Continuous::set_mv`], which already holds the
    /// target.
    Correct(Step),
    /// Within [`CORRECT_THRESHOLD_MV`] of the target.
    OnTarget,
    /// The last corrective pulse moved the output less than half a step: the
    /// charger is at a limit (its class maximum or its floor).
    Limit,
    /// [`MAX_CORRECTIONS`] pulses were sent and the output is still off.
    Exhausted,
}

/// Output-verified stepping: once the counted pulses for a target are sent,
/// compares the settled output with the target and asks for corrective
/// pulses, a bounded number, until a final verdict. One check per target: a
/// later sag under load must not add steps.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Verify {
    corrections: u8,
    last: Option<(Step, u16)>,
    done: bool,
    sample: Option<(u64, u16)>,
    bias_mv: i16,
}

impl Verify {
    /// A fresh check for a new target.
    pub const fn new() -> Self {
        Self {
            corrections: 0,
            last: None,
            done: false,
            sample: None,
            bias_mv: 0,
        }
    }

    /// The check of the next target, keeping the charger offset this one
    /// learned (or carried, when it ended without an on-target reading).
    pub fn next_target(&self) -> Self {
        Self {
            bias_mv: self.bias_mv,
            ..Self::new()
        }
    }

    /// The charger's offset from the nominal stepped level, in mV: learned
    /// from the last on-target reading, capped at [`MAX_BIAS_MV`].
    pub fn bias_mv(&self) -> i16 {
        self.bias_mv
    }

    /// Feed one output reading at `now_ms`; true when it agrees within
    /// [`SETTLED_MV`] with the previous kept reading, taken at least
    /// [`SAMPLE_GAP_MS`] earlier: only then may [`Self::judge`] use it.
    pub fn settled(&mut self, now_ms: u64, measured_mv: u16) -> bool {
        match self.sample {
            Some((at, _)) if now_ms.saturating_sub(at) < SAMPLE_GAP_MS => false,
            previous => {
                self.sample = Some((now_ms, measured_mv));
                previous.is_some_and(|(_, mv)| mv.abs_diff(measured_mv) < SETTLED_MV)
            }
        }
    }

    /// Whether this target's check reached a final verdict (anything but
    /// [`Verdict::Correct`]).
    pub fn done(&self) -> bool {
        self.done
    }

    /// Corrective pulses asked so far for this target.
    pub fn corrections(&self) -> u8 {
        self.corrections
    }

    /// Judge `measured_mv`, read at least [`VERIFY_SETTLE_MS`] after the last
    /// pulse, against `target_mv` (raised to [`MIN_MV`] as the steps are)
    /// plus the learned offset. A [`Verdict::Correct`] counts as sent; an
    /// [`Verdict::OnTarget`] learns the offset for the next target.
    pub fn judge(&mut self, target_mv: u16, measured_mv: u16) -> Verdict {
        let target_mv = target_mv.max(MIN_MV);
        let error = i32::from(measured_mv) - i32::from(target_mv);
        let off = error - i32::from(self.bias_mv);
        let stuck = self.last.is_some_and(|(step, before)| {
            let moved = match step {
                Step::Up => measured_mv.saturating_sub(before),
                Step::Down => before.saturating_sub(measured_mv),
            };
            moved < STEP_MV / 2
        });
        let verdict = if off.unsigned_abs() < u32::from(CORRECT_THRESHOLD_MV) {
            let cap = i32::from(MAX_BIAS_MV);
            self.bias_mv = error.clamp(-cap, cap) as i16;
            Verdict::OnTarget
        } else if stuck {
            Verdict::Limit
        } else if self.corrections >= MAX_CORRECTIONS {
            Verdict::Exhausted
        } else {
            let step = if off < 0 {
                Step::Up
            } else {
                Step::Down
            };
            self.corrections += 1;
            self.last = Some((step, measured_mv));
            // The pulse moves the output: settle afresh.
            self.sample = None;
            return Verdict::Correct(step);
        };
        self.done = true;
        verdict
    }
}
