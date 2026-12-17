//! The AVS page: the Source's SPR AVS ranges and the voltage editor.
//!
//! An AVS Request names a voltage only; the operating current follows from
//! the APDO's current for that voltage (Table 6.22), at most this sink's
//! limits — the engine's own [`pd_protocol::pd_spr::avs_request_ma`]. So
//! the page has one editor (volts) where PPS has two.
//!
//! Voltage steps: the AVS RDO carries the voltage in 25 mV units with the
//! two low bits zero (Table 6.22), i.e. 100 mV steps; the engine refuses
//! anything else. Presses step 100 mV, a held button 500 mV (kws-x1's
//! AVS_MV_STEP / AVS_MV_REPEAT).
//!
//! Only SPR AVS ranges are listed: this firmware does not enter EPR Mode
//! (the tester's emulated e-marker is a 20 V cable), so EPR AVS objects
//! never reach the engine and could not be requested.

use crate::apdo::{Apdo, SPR_AVS_15V_MV, SPR_AVS_MIN_MV};
use crate::limits::FnbLimits;

/// One voltage press.
pub const STEP_MV: u16 = 100;
/// One held-button repeat.
pub const REPEAT_MV: u16 = 500;
/// At most this many AVS ranges are kept (a PD3 Source advertises one SPR
/// AVS APDO; the room is for odd Sources).
pub const MAX_RANGES: usize = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AvsRange {
    /// The object position (1..=7), the engine's `Supply::Avs` argument.
    pub object: u8,
    pub min_mv: u16,
    pub max_mv: u16,
    pub ma_15v: u16,
    pub ma_20v: u16,
}

impl AvsRange {
    /// The SPR AVS range of the object at `object` (1-based), capped at
    /// `ceiling_mv`; `None` for any other object or a range the ceiling
    /// leaves empty.
    pub fn from_raw(object: u8, raw: u32, ceiling_mv: u16) -> Option<Self> {
        let Apdo::SprAvs {
            max_mv,
            ma_15v,
            ma_20v,
        } = Apdo::decode(raw)
        else {
            return None;
        };
        let max_mv = max_mv.min(ceiling_mv);
        (max_mv >= SPR_AVS_MIN_MV).then_some(Self {
            object,
            min_mv: SPR_AVS_MIN_MV,
            max_mv,
            ma_15v,
            ma_20v,
        })
    }

    pub fn contains(&self, mv: u16) -> bool {
        (self.min_mv..=self.max_mv).contains(&mv) && mv.is_multiple_of(STEP_MV)
    }

    /// The APDO's Maximum Current at `mv` (the 9-15 V current up to and
    /// including 15 V, the 15-20 V current above).
    pub fn apdo_ma(&self, mv: u16) -> u16 {
        if mv <= SPR_AVS_15V_MV {
            self.ma_15v
        } else {
            self.ma_20v
        }
    }

    /// The operating current an AVS Request at `mv` asks for: the engine's
    /// rule for this sink's limits.
    pub fn request_ma(&self, mv: u16) -> u16 {
        pd_protocol::pd_spr::avs_request_ma::<FnbLimits>(self.apdo_ma(mv), mv)
    }
}

/// The SPR AVS ranges among `raws` (Source_Capabilities object words in
/// position order), capped at the sink's AVS ceiling. Returns the count.
pub fn collect(raws: &[u32], out: &mut [AvsRange; MAX_RANGES]) -> usize {
    let ceiling = crate::limits::avs_ceiling_mv();
    let mut n = 0;
    for (i, &raw) in raws.iter().enumerate().take(7) {
        if n == MAX_RANGES {
            break;
        }
        if let Some(range) = AvsRange::from_raw(i as u8 + 1, raw, ceiling) {
            out[n] = range;
            n += 1;
        }
    }
    n
}

/// The first range that holds `mv` on its 100 mV step.
pub fn range_for(mv: u16, ranges: &[AvsRange]) -> Option<&AvsRange> {
    ranges.iter().find(|range| range.contains(mv))
}

/// Where the page opens: the established AVS voltage when one is in force
/// and still offered, else the bottom of the first range (9 V).
pub fn seed(ranges: &[AvsRange], established_mv: Option<u16>) -> Option<u16> {
    let first = ranges.first()?;
    Some(
        established_mv
            .filter(|&mv| range_for(mv, ranges).is_some())
            .unwrap_or(first.min_mv),
    )
}

/// Step the edited voltage by `delta_mv`, clamped to the union of the
/// ranges and snapped onto the 100 mV grid. A step that lands between two
/// ranges jumps to the edge of the next range in the step's direction.
pub fn step(mv: u16, delta_mv: i32, ranges: &[AvsRange]) -> u16 {
    let Some(low) = ranges.iter().map(|r| r.min_mv).min() else {
        return mv;
    };
    let high = ranges.iter().map(|r| r.max_mv).max().unwrap_or(low);
    let mut next = (i32::from(mv) + delta_mv).clamp(i32::from(low), i32::from(high)) as u16;
    next -= next % STEP_MV;
    if range_for(next, ranges).is_some() {
        return next;
    }
    if delta_mv >= 0 {
        ranges
            .iter()
            .map(|r| r.min_mv)
            .filter(|&m| m > next)
            .min()
            .unwrap_or(high)
    } else {
        ranges
            .iter()
            .map(|r| r.max_mv - r.max_mv % STEP_MV)
            .filter(|&m| m < next)
            .max()
            .unwrap_or(low)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AVS_20V: u32 = 0xe000_0000 | (300 << 10) | 225;
    const AVS_15V: u32 = 0xe000_0000 | (500 << 10);
    const FIXED_5V: u32 = (100 << 10) | 300;
    const PPS: u32 = 0xc000_0000 | (210 << 17) | (33 << 8) | 60;

    fn ranges(raws: &[u32]) -> ([AvsRange; MAX_RANGES], usize) {
        let mut out = [AvsRange::default(); MAX_RANGES];
        let n = collect(raws, &mut out);
        (out, n)
    }

    #[test]
    fn collects_spr_avs_objects_with_their_positions() {
        let (out, n) = ranges(&[FIXED_5V, PPS, AVS_20V]);
        assert_eq!(n, 1);
        assert_eq!(
            out[0],
            AvsRange {
                object: 3,
                min_mv: 9_000,
                max_mv: 20_000,
                ma_15v: 3_000,
                ma_20v: 2_250
            }
        );
        assert_eq!(ranges(&[FIXED_5V, PPS]).1, 0, "no AVS offered");
    }

    #[test]
    fn the_bench_charger_offer_decodes_as_9_to_20v_3a() {
        // r313 bench charger: 5/9/15/20 V fixed, SPR AVS at object 5
        // (its low 30 bits copy the fixed 15 V 3 A PDO), then two PPS.
        let offer = [
            0x0a01_912c,
            0x0002_d12c,
            0x0004_b12c,
            0x0006_412c,
            0xe004_b12c,
            0xc8dc_215a,
            0xc990_323c,
        ];
        let (out, n) = ranges(&offer);
        assert_eq!(n, 1);
        assert_eq!(
            out[0],
            AvsRange {
                object: 5,
                min_mv: 9_000,
                max_mv: 20_000,
                ma_15v: 3_000,
                ma_20v: 3_000
            }
        );
        assert_eq!(out[0].request_ma(9_000), 3_000);
    }

    #[test]
    fn current_follows_the_voltage_range() {
        let (out, _) = ranges(&[FIXED_5V, AVS_20V]);
        let r = out[0];
        assert_eq!(r.apdo_ma(9_000), 3_000);
        assert_eq!(r.apdo_ma(15_000), 3_000, "15 V is in the low range");
        assert_eq!(r.apdo_ma(15_100), 2_250);
        // The request asks for the APDO current (below the 100 W PDP).
        assert_eq!(r.request_ma(15_000), 3_000);
        assert_eq!(r.request_ma(20_000), 2_250);
        // A 5 A 20 V range is capped by the 100 W Sink Maximum PDP, which
        // already allows 5 A at 20 V: no cut.
        let full = AvsRange::from_raw(2, 0xe000_0000 | (500 << 10) | 500, 20_000).unwrap();
        assert_eq!(full.request_ma(20_000), 5_000);
    }

    #[test]
    fn a_15v_range_and_the_ceiling() {
        let r = AvsRange::from_raw(2, AVS_15V, 20_000).unwrap();
        assert_eq!(r.max_mv, 15_000);
        assert!(r.contains(15_000));
        assert!(!r.contains(15_100));
        assert!(!r.contains(9_050), "off the 100 mV step");
        assert!(!r.contains(8_900));
        // A ceiling below 9 V leaves nothing.
        assert!(AvsRange::from_raw(2, AVS_20V, 5_000).is_none());
        assert!(AvsRange::from_raw(2, PPS, 20_000).is_none());
    }

    #[test]
    fn editor_steps_and_clamps() {
        let (out, n) = ranges(&[FIXED_5V, AVS_20V]);
        let rs = &out[..n];
        assert_eq!(step(9_000, 100, rs), 9_100);
        assert_eq!(step(9_000, -100, rs), 9_000, "floor 9 V");
        assert_eq!(step(19_800, 500, rs), 20_000, "ceiling 20 V");
        assert_eq!(step(12_340, 0, rs), 12_300, "snaps onto the grid");
        // A 15 V range clamps there.
        let (out15, n15) = ranges(&[FIXED_5V, AVS_15V]);
        assert_eq!(step(14_800, 500, &out15[..n15]), 15_000);
        // No ranges: unchanged.
        assert_eq!(step(12_000, 100, &[]), 12_000);
    }

    #[test]
    fn editor_jumps_gaps_between_ranges() {
        let a = AvsRange {
            object: 2,
            min_mv: 9_000,
            max_mv: 12_000,
            ma_15v: 3_000,
            ma_20v: 0,
        };
        let b = AvsRange {
            object: 3,
            min_mv: 15_000,
            max_mv: 20_000,
            ma_15v: 3_000,
            ma_20v: 3_000,
        };
        assert_eq!(step(12_000, 100, &[a, b]), 15_000);
        assert_eq!(step(15_000, -100, &[a, b]), 12_000);
        assert_eq!(range_for(16_000, &[a, b]).map(|r| r.object), Some(3));
    }

    #[test]
    fn seeds_from_the_contract_or_9v() {
        let (out, n) = ranges(&[FIXED_5V, AVS_20V]);
        let rs = &out[..n];
        assert_eq!(seed(rs, None), Some(9_000));
        assert_eq!(seed(rs, Some(16_400)), Some(16_400));
        assert_eq!(seed(rs, Some(5_000)), Some(9_000), "a fixed 5 V contract");
        assert_eq!(seed(&[], Some(12_000)), None);
    }
}
