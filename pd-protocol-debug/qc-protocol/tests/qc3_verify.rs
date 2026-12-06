//! Output-verified Quick Charge 3.0 stepping: a lost pulse is found from the
//! settled output and corrected, a bounded number of times, without chasing a
//! charger at its limit. Readings are the fnb58 bench's (2026-12-06).

use qc_protocol::qc3::{
    CORRECT_THRESHOLD_MV, MAX_CORRECTIONS, MIN_MV, SAMPLE_GAP_MS, STEP_MV, Step, Verdict, Verify,
};

#[test]
fn on_target_reading_needs_no_pulse() {
    let mut verify = Verify::new();
    assert_eq!(verify.judge(12_000, 12_003), Verdict::OnTarget);
    assert!(verify.done());
    assert_eq!(verify.corrections(), 0);
}

#[test]
fn charger_5v_offset_is_not_a_lost_step() {
    // The bench charger sits at 5.12 V when stepped to 5 V.
    assert_eq!(Verify::new().judge(5_000, 5_126), Verdict::OnTarget);
}

#[test]
fn lost_up_pulse_is_corrected_once() {
    // r295: C12000 from 5 V landed at 11.80 V.
    let mut verify = Verify::new();
    assert_eq!(verify.judge(12_000, 11_802), Verdict::Correct(Step::Up));
    assert!(!verify.done());
    assert_eq!(verify.judge(12_000, 12_001), Verdict::OnTarget);
    assert!(verify.done());
    assert_eq!(verify.corrections(), 1);
}

#[test]
fn lost_down_pulse_is_corrected() {
    // r295: C9000 from 12 V landed at 9.205 V.
    let mut verify = Verify::new();
    assert_eq!(verify.judge(9_000, 9_205), Verdict::Correct(Step::Down));
    assert_eq!(verify.judge(9_000, 9_004), Verdict::OnTarget);
}

#[test]
fn two_lost_pulses_take_two_corrections() {
    let mut verify = Verify::new();
    assert_eq!(verify.judge(9_000, 8_600), Verdict::Correct(Step::Up));
    assert_eq!(verify.judge(9_000, 8_802), Verdict::Correct(Step::Up));
    assert_eq!(verify.judge(9_000, 9_003), Verdict::OnTarget);
    assert_eq!(verify.corrections(), 2);
}

#[test]
fn charger_at_its_maximum_stops_after_one_try() {
    // A 12 V class charger asked for 20 V: the correction does not move it.
    let mut verify = Verify::new();
    assert_eq!(verify.judge(20_000, 12_002), Verdict::Correct(Step::Up));
    assert_eq!(verify.judge(20_000, 12_004), Verdict::Limit);
    assert!(verify.done());
}

#[test]
fn charger_floor_stops_after_one_try() {
    let mut verify = Verify::new();
    assert_eq!(verify.judge(MIN_MV, 5_120), Verdict::Correct(Step::Down));
    assert_eq!(verify.judge(MIN_MV, 5_118), Verdict::Limit);
}

#[test]
fn corrections_are_bounded() {
    // A charger that moves, but each pulse only partly (never on target).
    let mut verify = Verify::new();
    let mut mv = 7_000;
    for _ in 0..MAX_CORRECTIONS {
        assert_eq!(verify.judge(12_000, mv), Verdict::Correct(Step::Up));
        mv += STEP_MV;
    }
    assert_eq!(verify.judge(12_000, mv), Verdict::Exhausted);
    assert!(verify.done());
    assert_eq!(verify.corrections(), MAX_CORRECTIONS);
}

#[test]
fn threshold_is_three_quarters_of_a_step() {
    assert_eq!(
        Verify::new().judge(9_000, 9_000 + CORRECT_THRESHOLD_MV - 1),
        Verdict::OnTarget
    );
    assert_eq!(
        Verify::new().judge(9_000, 9_000 + CORRECT_THRESHOLD_MV),
        Verdict::Correct(Step::Down)
    );
}

#[test]
fn target_below_minimum_is_judged_at_minimum() {
    assert_eq!(Verify::new().judge(3_000, MIN_MV + 10), Verdict::OnTarget);
}

#[test]
fn falling_output_is_not_settled() {
    // r296 bench: 20 V -> 9 V still falling at the first check.
    let mut verify = Verify::new();
    assert!(!verify.settled(0, 9_300));
    assert!(!verify.settled(SAMPLE_GAP_MS, 9_030));
    assert!(!verify.settled(2 * SAMPLE_GAP_MS, 8_952));
    assert!(verify.settled(3 * SAMPLE_GAP_MS, 8_950));
}

#[test]
fn readings_closer_than_the_gap_are_ignored() {
    let mut verify = Verify::new();
    assert!(!verify.settled(0, 9_000));
    assert!(!verify.settled(SAMPLE_GAP_MS - 1, 9_000));
    assert!(verify.settled(SAMPLE_GAP_MS, 9_001));
}

#[test]
fn a_correction_restarts_settling() {
    let mut verify = Verify::new();
    assert!(!verify.settled(0, 11_800));
    assert!(verify.settled(SAMPLE_GAP_MS, 11_801));
    assert_eq!(verify.judge(12_000, 11_801), Verdict::Correct(Step::Up));
    assert!(!verify.settled(2 * SAMPLE_GAP_MS, 12_000));
    assert!(verify.settled(3 * SAMPLE_GAP_MS, 12_001));
}
