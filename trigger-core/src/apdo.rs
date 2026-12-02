//! One Source_Capabilities power data object, decoded for display.
//!
//! Bit layouts (USB PD 3.2):
//! - Fixed (Table 6.9): bits 31..30 = 00, voltage 19..10 in 50 mV, maximum
//!   current 9..0 in 10 mA.
//! - SPR PPS APDO (Table 6.13): 31..28 = 1100, maximum voltage 24..17 and
//!   minimum voltage 15..8 in 100 mV, maximum current 6..0 in 50 mA.
//! - SPR AVS APDO (Table 6.15): 31..28 = 1110, maximum current for 9-15 V
//!   in 19..10 and for 15-20 V in 9..0, both in 10 mA. A zero 15-20 V
//!   current means the range ends at 15 V (Table 4.3: a Source under
//!   27 W PDP has no 20 V range); the range always starts at 9 V.
//! - EPR AVS APDO (Table 6.16): 31..28 = 1101, maximum voltage 25..17 and
//!   minimum voltage 15..8 in 100 mV, PDP 7..0 in 1 W. EPR objects only
//!   arrive in EPR_Source_Capabilities (positions 8..11).

/// SPR AVS always starts at 9 V (Table 4.3).
pub const SPR_AVS_MIN_MV: u16 = 9_000;
/// The end of the SPR AVS 9-15 V current range.
pub const SPR_AVS_15V_MV: u16 = 15_000;
/// The SPR AVS ceiling when the Source fills the 15-20 V current.
pub const SPR_AVS_20V_MV: u16 = 20_000;
/// A valid APDO current never exceeds 5 A (the engine refuses more).
pub const APDO_MAX_MA: u16 = 5_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Apdo {
    Fixed {
        mv: u16,
        ma: u16,
    },
    Pps {
        min_mv: u16,
        max_mv: u16,
        max_ma: u16,
    },
    /// SPR AVS: 9 V to `max_mv`, `ma_15v` up to 15 V and `ma_20v` above.
    SprAvs {
        max_mv: u16,
        ma_15v: u16,
        ma_20v: u16,
    },
    EprAvs {
        min_mv: u16,
        max_mv: u16,
        pdp_w: u16,
    },
    /// Battery, variable, a reserved APDO kind, or an empty slot.
    Other,
}

impl Apdo {
    pub fn decode(raw: u32) -> Self {
        match raw >> 28 {
            0b0000..=0b0011 if raw != 0 => Self::Fixed {
                mv: ((raw >> 10) & 0x3ff) as u16 * 50,
                ma: (raw & 0x3ff) as u16 * 10,
            },
            0b1100 => Self::Pps {
                min_mv: ((raw >> 8) & 0xff) as u16 * 100,
                max_mv: ((raw >> 17) & 0xff) as u16 * 100,
                max_ma: (raw & 0x7f) as u16 * 50,
            },
            0b1110 => {
                let ma_15v = ((raw >> 10) & 0x3ff) as u16 * 10;
                let ma_20v = (raw & 0x3ff) as u16 * 10;
                // An Invalid object (no 9-15 V current, or above 5 A) is
                // not an AVS range: the engine lists none for it either.
                if ma_15v == 0 || ma_15v > APDO_MAX_MA || ma_20v > APDO_MAX_MA {
                    return Self::Other;
                }
                Self::SprAvs {
                    max_mv: if ma_20v == 0 {
                        SPR_AVS_15V_MV
                    } else {
                        SPR_AVS_20V_MV
                    },
                    ma_15v,
                    ma_20v,
                }
            }
            0b1101 => Self::EprAvs {
                min_mv: ((raw >> 8) & 0xff) as u16 * 100,
                max_mv: ((raw >> 17) & 0x1ff) as u16 * 100,
                pdp_w: (raw & 0xff) as u16,
            },
            _ => Self::Other,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_pps_and_other_objects() {
        // 5 V 3 A fixed, with the Dual-Role/EPR flag bits above it.
        assert_eq!(
            Apdo::decode(0x0801_912c),
            Apdo::Fixed { mv: 5_000, ma: 3_000 }
        );
        // PPS 3.3-21 V 3 A (kws-x1's describe_pdo layout).
        let pps = 0xc000_0000 | (210 << 17) | (33 << 8) | 60;
        assert_eq!(
            Apdo::decode(pps),
            Apdo::Pps {
                min_mv: 3_300,
                max_mv: 21_000,
                max_ma: 3_000
            }
        );
        assert_eq!(Apdo::decode(0), Apdo::Other, "an empty slot");
        // Battery (01) and variable (10) supplies.
        assert_eq!(Apdo::decode(0x4000_0000 | 1), Apdo::Other);
        assert_eq!(Apdo::decode(0x8000_0000 | 1), Apdo::Other);
        assert_eq!(Apdo::decode(0xf000_0000), Apdo::Other, "reserved APDO kind");
    }

    #[test]
    fn spr_avs_ranges_follow_table_6_15() {
        // 3 A from 9 to 15 V, 2.25 A from 15 to 20 V: a 20 V range.
        let avs = 0xe000_0000 | (300 << 10) | 225;
        assert_eq!(
            Apdo::decode(avs),
            Apdo::SprAvs {
                max_mv: 20_000,
                ma_15v: 3_000,
                ma_20v: 2_250
            }
        );
        // No 15-20 V current: the range ends at 15 V.
        assert_eq!(
            Apdo::decode(0xe000_0000 | (300 << 10)),
            Apdo::SprAvs {
                max_mv: 15_000,
                ma_15v: 3_000,
                ma_20v: 0
            }
        );
        // Peak current bits (27..26) do not change the range.
        assert_eq!(
            Apdo::decode(avs | 0b11 << 26),
            Apdo::decode(avs)
        );
        // Invalid: no 9-15 V current, or a current above 5 A.
        assert_eq!(Apdo::decode(0xe000_0000 | 225), Apdo::Other);
        assert_eq!(Apdo::decode(0xe000_0000 | (501 << 10) | 225), Apdo::Other);
        assert_eq!(Apdo::decode(0xe000_0000 | (300 << 10) | 501), Apdo::Other);
    }

    #[test]
    fn epr_avs_follows_table_6_16() {
        // 15-48 V, 140 W.
        let epr = 0xd000_0000 | (480 << 17) | (150 << 8) | 140;
        assert_eq!(
            Apdo::decode(epr),
            Apdo::EprAvs {
                min_mv: 15_000,
                max_mv: 48_000,
                pdp_w: 140
            }
        );
    }
}
