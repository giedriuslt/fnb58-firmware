//! r341: which way the current flows, as the arrow beside OVERVIEW's
//! CURRENT value. Pure logic; ui.rs draws the arrow.

/// Which way positive current (the sign of [`crate::calibration::Calibration::milliamps`])
/// runs on the panel in its normal, not rotated position: `true` = left to
/// right. If the arrow points the wrong way on the bench, change this one.
///
/// - The board's silkscreen puts V_IN at the USB-A plug and V_OUT at the
///   USB-A receptacle; seen from the screen side with the buttons at the
///   top, the plug is on the left.
/// - A charger powering a device reads as positive power (the POWER peak,
///   which counts positive power only, follows the load).
pub const POSITIVE_IS_RIGHT: bool = true;

/// The arrow as the panel shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arrow {
    Left,
    Right,
}

/// The arrow for `ma`, the signed current whose magnitude is printed as
/// "0.000A": `None` exactly when that text reads zero. `rotated` = the panel
/// is turned 180 degrees, which swaps its left and right against the body.
pub const fn arrow(ma: i32, rotated: bool) -> Option<Arrow> {
    if ma == 0 {
        return None;
    }
    if ((ma > 0) == POSITIVE_IS_RIGHT) != rotated {
        Some(Arrow::Right)
    } else {
        Some(Arrow::Left)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calibration::Calibration;

    /// The arrow for a raw Current register (250 uA per count).
    fn from_raw(raw: i16, rotated: bool) -> (i32, Option<Arrow>) {
        let ma = Calibration::default().milliamps(raw as u16);
        (ma, arrow(ma, rotated))
    }

    #[test]
    fn sign_and_rotation_each_turn_the_arrow() {
        let (with, against) = if POSITIVE_IS_RIGHT {
            (Arrow::Right, Arrow::Left)
        } else {
            (Arrow::Left, Arrow::Right)
        };
        for ma in [1, 1_244, 8_191, i32::MAX] {
            assert_eq!(arrow(ma, false), Some(with));
            assert_eq!(arrow(-ma, false), Some(against));
            assert_eq!(arrow(ma, true), Some(against));
            assert_eq!(arrow(-ma, true), Some(with));
        }
        assert_eq!(arrow(i32::MIN, false), Some(against));
    }

    #[test]
    fn no_arrow_when_the_text_reads_zero() {
        for rotated in [false, true] {
            assert_eq!(arrow(0, rotated), None);
            for raw in -40..=40 {
                let (ma, shown) = from_raw(raw, rotated);
                assert_eq!(shown.is_none(), ma.unsigned_abs() == 0, "raw {raw}");
            }
        }
    }

    #[test]
    fn the_rounding_edge_is_the_displays() {
        // The last count that prints 0.000 and the first that prints 0.001,
        // found from the display's own conversion, in both signs.
        for sign in [1i16, -1] {
            let first = (1..40).find(|&n| from_raw(sign * n, false).0 != 0).unwrap();
            assert_eq!(from_raw(sign * (first - 1), false), (0, None));
            let (ma, shown) = from_raw(sign * first, false);
            assert_eq!(ma, i32::from(sign));
            assert_eq!(shown, arrow(i32::from(sign), false));
            assert!(shown.is_some());
        }
    }
}
