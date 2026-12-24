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

#[test]
fn learned_offset_catches_a_step_the_threshold_alone_misses() {
    // r297 bench, second charger: 20 V settles at 19.878 V (-122 mV), then a
    // ramp to 9 V lands at 9.136 V where 8.952 V is its level (one down
    // pulse lost, +136 mV from nominal: under the threshold alone).
    let mut at_20v = Verify::new();
    assert_eq!(at_20v.judge(20_000, 19_878), Verdict::OnTarget);
    assert_eq!(at_20v.bias_mv(), -100); // capped at half a step
    let mut at_9v = at_20v.next_target();
    assert_eq!(at_9v.judge(9_000, 9_136), Verdict::Correct(Step::Down));
    assert_eq!(at_9v.judge(9_000, 8_952), Verdict::OnTarget);
    assert_eq!(at_9v.bias_mv(), -48);
}

#[test]
fn offset_is_carried_when_a_target_ends_off_target() {
    let mut first = Verify::new();
    assert_eq!(first.judge(12_000, 11_945), Verdict::OnTarget);
    let mut second = first.next_target();
    assert_eq!(second.judge(20_000, 12_000), Verdict::Correct(Step::Up));
    assert_eq!(second.judge(20_000, 12_001), Verdict::Limit);
    assert_eq!(second.next_target().bias_mv(), -55);
}

#[test]
fn first_target_has_no_offset() {
    assert_eq!(Verify::new().bias_mv(), 0);
    assert_eq!(Verify::default(), Verify::new());
}

mod resync {
    use qc_protocol::qc2::{Handshake, Progress, Voltage};
    use qc_protocol::qc3::{Continuous, MIN_MV};

    /// A continuous session counted to `set_mv` (the handshake is driven
    /// through its synthetic Quick Charge D- trace).
    fn counted_to(set_mv: u16) -> Continuous {
        let mut handshake = Handshake::start(0);
        let mut now = 0;
        let session = loop {
            // A Quick Charge charger: D- shorted to D+ (0.6 V), released
            // and pulled low inside the 1 to 1.5 s entry filter.
            match handshake.poll(now, if now < 1_250 { 600 } else { 0 }) {
                Progress::Waiting(next) => {
                    handshake = next;
                    now += 100;
                }
                Progress::Ready(session) => break session,
                other => panic!("no session: {other:?}"),
            }
        };
        let (mut continuous, _) = Continuous::request(&session, Voltage::V5);
        while continuous.step_toward(set_mv).is_some() {}
        continuous
    }

    #[test]
    fn count_follows_a_charger_stuck_at_its_maximum() {
        // r298 bench: 20 V counted, a 12 V class charger at 12.043 V.
        let mut continuous = counted_to(20_000);
        assert_eq!(continuous.set_mv(), 20_000);
        assert_eq!(continuous.resync(12_043, -37), 12_000);
        // The next 9 V target is 15 steps down from there, not 55.
        let mut downs = 0;
        while continuous.step_toward(9_000).is_some() {
            downs += 1;
        }
        assert_eq!(downs, 15);
    }

    #[test]
    fn count_rounds_to_the_nearest_step() {
        let mut continuous = counted_to(9_000);
        assert_eq!(continuous.resync(4_595, -37), 4_600);
        assert_eq!(continuous.resync(19_878, -100), 20_000);
        assert_eq!(continuous.resync(9_099, 0), 9_000);
        assert_eq!(continuous.resync(9_101, 0), 9_200);
    }

    fn pulses_to(continuous: &mut Continuous, target_mv: u16) -> usize {
        std::iter::from_fn(|| continuous.step_toward(target_mv)).count()
    }

    #[test]
    fn continuous_from_a_held_9v_needs_no_pulse_to_9v() {
        // r335 bench: counted from 5 V, 9 V QC2 -> 9 V QC3 ended at 11 V.
        let mut continuous = counted_to(5_000);
        assert_eq!(continuous.count_from(9_110), 9_000);
        assert_eq!(pulses_to(&mut continuous, 9_000), 0);
        assert_eq!(pulses_to(&mut continuous, 9_400), 2);
    }

    #[test]
    fn continuous_from_a_charger_back_at_5v_steps_up_from_5v() {
        let mut continuous = counted_to(9_000);
        assert_eq!(continuous.count_from(5_126), 5_000);
        assert_eq!(pulses_to(&mut continuous, 9_000), 20);
    }

    #[test]
    fn continuous_from_an_odd_output_counts_the_nearest_step() {
        let mut continuous = counted_to(5_000);
        assert_eq!(continuous.count_from(7_090), 7_000);
    }

    #[test]
    fn count_never_goes_below_the_minimum() {
        let mut continuous = counted_to(9_000);
        assert_eq!(continuous.resync(0, 100), MIN_MV);
        assert_eq!(continuous.resync(3_000, 0), MIN_MV);
    }
}
