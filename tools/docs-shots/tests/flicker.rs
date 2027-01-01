//! r331: the trigger pages redraw in place. After any change the panel must
//! show exactly what a fresh paint of the same state shows (nothing stale),
//! and no pixel may blink on the way (cleared, then drawn again).
//! One test: the stand-in modules are process-wide statics.
use docs_shots::lcd::Lcd;
use docs_shots::ui::{PpsFocus, Screen, Ui};
use docs_shots::{block_on, pd_task as pd, qc_task as qc};
use std::sync::atomic::Ordering::Relaxed;
use trigger_core::menu::Protocol;

const PAGES: [Screen; 11] = [
    Screen::Trigger, Screen::Profiles, Screen::Pd, Screen::Avs, Screen::Qc,
    Screen::Qc3, Screen::Afc, Screen::Fcp, Screen::Scp, Screen::Ufcs, Screen::Detect,
];

/// Pixels allowed to blink in one update: a card's top edge crosses its own
/// label when the outline changes colour, and a badge or a value that swaps
/// for another is cleared first. A cleared body is 57,000.
const BLINK_LIMIT: usize = 160;

struct Rng(u64);
impl Rng {
    fn below(&mut self, n: u32) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 20) as u32) % n
    }
    fn pick<T: Copy>(&mut self, from: &[T]) -> T {
        from[self.below(from.len() as u32) as usize]
    }
}

fn draw(ui: &mut Ui, lcd: &mut Lcd, screen: Screen) {
    block_on(async {
        match screen {
            Screen::Trigger => ui.draw_trigger(lcd).await,
            Screen::Profiles => ui.draw_profiles(lcd).await,
            Screen::Pd => ui.draw_pd(lcd, &pd::VIEW).await,
            Screen::Avs => ui.draw_avs(lcd, &pd::VIEW).await,
            Screen::Qc => ui.draw_qc(lcd).await,
            Screen::Qc3 => ui.draw_qc3(lcd).await,
            Screen::Afc => ui.draw_afc(lcd).await,
            Screen::Fcp => ui.draw_fcp(lcd).await,
            Screen::Scp => ui.draw_scp(lcd).await,
            Screen::Ufcs => ui.draw_ufcs(lcd).await,
            Screen::Detect => ui.draw_detect(lcd).await,
            _ => unreachable!(),
        }
        ui.draw_hint(lcd).await;
    });
}

/// 5/9/20 V fixed, two PPS ranges and one SPR AVS range.
fn charger(present: bool) {
    let fixed = [(5000, 3000), (9000, 3000), (20000, 5000)];
    for (i, (mv, ma)) in fixed.into_iter().enumerate() {
        pd::CAPS_MV[i].store(mv, Relaxed);
        pd::CAPS_MA[i].store(ma, Relaxed);
    }
    for (i, (max, ma)) in [(11000, 5000), (21000, 3250)].into_iter().enumerate() {
        pd::PPS_MIN_MV[i].store(3300, Relaxed);
        pd::PPS_MAX_MV[i].store(max, Relaxed);
        pd::PPS_MAX_MA[i].store(ma, Relaxed);
    }
    // Fixed 5 V 3 A, then SPR AVS (APDO type 11, subtype 10): 3 A / 2.25 A.
    let raws = [(5000 / 50) << 10 | 300, 0xE000_0000 | 300 << 10 | 225];
    for (slot, raw) in pd::CAPS_RAW.iter().zip(raws) {
        slot.store(raw, Relaxed);
    }
    pd::CAPS_N.store(if present { 3 } else { 0 }, Relaxed);
    pd::PPS_N.store(if present { 2 } else { 0 }, Relaxed);
    pd::CAPS_COUNT.store(if present { 2 } else { 0 }, Relaxed);
}

/// Change one thing: a button step or the charger's side.
fn change(rng: &mut Rng, ui: &mut Ui) {
    match rng.below(16) {
        14 | 15 => {
            use trigger_core::detect::{Dcp, End, Info, Verdict};
            let ends = [
                End::None, End::Done, End::Stopped, End::NoInput, End::Load, End::Overvoltage,
                End::Pd, End::Gone, End::High, End::Store,
            ];
            let infos = [[0; 4], [50, 90, 120, 18], [90, 120, 200, 0], [34, 200, 50, 0]];
            let found = Verdict::Found { mv: 8_970, info: Info(rng.pick(&infos)) };
            let verdicts = [
                Verdict::Untested, Verdict::Testing, found, Verdict::Refused, Verdict::No,
                Verdict::Broken, Verdict::Cut,
            ];
            let mut report = qc::detect::REPORT.lock().unwrap();
            report.verdicts[rng.below(6) as usize] = rng.pick(&verdicts);
            report.running = rng.below(2) == 0;
            report.step = rng.below(6) as usize;
            report.end = rng.pick(&ends);
            report.apple = rng.pick(&[None, Some(24), Some(5)]);
            report.dcp = rng.pick(&[None, Some(Dcp::No), Some(Dcp::Short), Some(Dcp::Bias)]);
            report.resumes_in = rng.pick(&[0, 0, 1, 3]);
            report.idle_mv = rng.pick(&[None, Some((0, 0))]);
            ui.detect_ask = rng.below(3) == 0;
        }
        0 => {
            ui.selecting = !ui.selecting;
            ui.trig_pick = ui.selecting;
            ui.profiles_edit = ui.selecting;
            ui.avs_focus = ui.selecting;
            ui.pps_focus = rng.pick(&[None, Some(PpsFocus::Volts), Some(PpsFocus::Amps)]);
        }
        1 | 2 => {
            ui.trig_sel = rng.pick(&Protocol::ALL);
            ui.profiles_sel = rng.below(3) as usize;
            qc::TARGET.store(rng.below(4) as u8, Relaxed);
            qc::AFC_TARGET.store(rng.pick(&qc::AFC_TARGETS_MV), Relaxed);
            qc::FCP_TARGET.store(rng.pick(&qc::FCP_TARGETS_MV), Relaxed);
        }
        3 | 4 => {
            let mv = rng.pick(&[3600, 8800, 9000, 9900, 10000, 20000]);
            ui.pps_mv = mv;
            ui.avs_mv = mv.max(9000);
            ui.pps_ma = rng.pick(&[500, 3000, 5000]);
            qc::M3_TARGET.store(mv, Relaxed);
            qc::SCP_TARGET.store(mv, Relaxed);
            qc::UFCS_TARGET.store(rng.pick(&[0, mv]), Relaxed);
        }
        5 | 6 => {
            qc::STATE.store(rng.below(12) as u8, Relaxed);
            qc::MODE.store(rng.below(6) as u8, Relaxed);
        }
        7 => {
            qc::OUTCOME.store(rng.below(4) as u8, Relaxed);
            qc::FAILURE.store(rng.below(14) as u8, Relaxed);
            qc::UFCS_NOTE.store(rng.below(3) as u8, Relaxed);
            qc::SW_WRITTEN.store(rng.below(2) == 0, Relaxed);
            qc::SW_FELL_BACK.store(rng.below(2) == 0, Relaxed);
            qc::AFC_RX_PEAK_MV.store(rng.pick(&[0, 88, 1104]), Relaxed);
        }
        8 => {
            let held = rng.pick(&[0, 5000, 5200, 9000, 12000]);
            qc::AFC_SET_MV.store(held, Relaxed);
            qc::QC2_SET_MV.store(held, Relaxed);
            qc::SW_SET_MV.store(held, Relaxed);
            qc::UFCS_SET_MV.store(held, Relaxed);
            qc::SET_MV.store(held, Relaxed);
            qc::QC3_REQ_MV.store(rng.pick(&[held, 9000]), Relaxed);
            qc::SW_SET_MA.store(rng.pick(&[0, 3000]), Relaxed);
            qc::UFCS_SET_MA.store(3000, Relaxed);
        }
        9 => {
            qc::METER_FRESH.store(rng.below(4) != 0, Relaxed);
            qc::METER_BUS_RAW.store(rng.pick(&[0, 4010, 7200, 16000]), Relaxed);
            qc::VBUS_MV.store(rng.pick(&[5012, 9004, 15000]), Relaxed);
            qc::DP_MV.store(rng.below(3400) as u16, Relaxed);
            qc::DM_MV.store(rng.below(3400) as u16, Relaxed);
        }
        10 => {
            let on = rng.below(2) == 0;
            pd::VIEW.contract.store(on, Relaxed);
            pd::VIEW.phase.store(if on { 11 } else { 8 }, Relaxed);
            pd::REQUEST_DECLINED.store(rng.below(3) == 0, Relaxed);
        }
        11 => {
            pd::VIEW.selected_mv.store(rng.pick(&[5000, 9000, 20000]), Relaxed);
            pd::VIEW.selected_ma.store(rng.pick(&[500, 3000]), Relaxed);
            pd::CONTRACT_KIND.store(rng.below(3) as u8, Relaxed);
        }
        12 => {
            let levels = rng.pick(&[[0, 0, 0], [5200, 9000, 0], [5000, 9000, 12000]]);
            for (slot, mv) in qc::FCP_LEVELS.iter().zip(levels) {
                slot.store(mv, Relaxed);
            }
            qc::FCP_POWER_MW.store(rng.pick(&[0, 18000]), Relaxed);
            let known = rng.below(2) == 0;
            for (slot, value) in [
                (&qc::SCP_MIN_MV, 3000), (&qc::SCP_MAX_MV, 20000), (&qc::SCP_MAX_MA, 3200),
                (&qc::UFCS_MIN_MV, 3400), (&qc::UFCS_MAX_MV, 21000), (&qc::UFCS_MAX_MA, 5000),
            ] {
                slot.store(if known { value } else { 0 }, Relaxed);
            }
            qc::UFCS_MODES.store(3, Relaxed);
        }
        _ => {
            charger(rng.below(4) != 0);
            pd::SNIFFING.store(rng.below(8) == 0, Relaxed);
        }
    }
}

/// r336: ACTIVE stays on the row the charger holds while LEFT/RIGHT move
/// the selection.
fn qc2_badge_stays_on_the_held_row() {
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    qc::STATE.store(3, Relaxed);
    qc::QC2_SET_MV.store(9000, Relaxed);
    ui.selecting = true;
    block_on(ui.enter(&mut lcd, Screen::Qc));
    for selected in [1, 2, 3, 0, 1] {
        qc::TARGET.store(selected, Relaxed);
        draw(&mut ui, &mut lcd, Screen::Qc);
        // The badge's left edge, x 258, on each row (40 + 34 i).
        let badged = [0, 1, 2, 3].map(|i| lcd.fb[(40 + 34 * i + 7) * 320 + 258] == 0x07E0);
        assert_eq!(badged, [false, true, false, false], "selected row {selected}");
    }
    // r338: 20 V requested, ignored by a charger that stays at 12 V.
    qc::TARGET.store(3, Relaxed);
    qc::QC2_SET_MV.store(12000, Relaxed);
    qc::OUTCOME.store(3, Relaxed);
    draw(&mut ui, &mut lcd, Screen::Qc);
    let badged = [0, 1, 2, 3].map(|i| lcd.fb[(40 + 34 * i + 7) * 320 + 258] == 0x07E0);
    assert_eq!(badged, [false, false, true, false], "20 V ignored at 12 V");
    qc::OUTCOME.store(0, Relaxed);
    qc::STATE.store(0, Relaxed);
}

/// r337: moving the QC3 selection shows TARGET, not STEPPING; STEPPING is
/// only a ramp under way.
fn qc3_pill_tells_a_selection_from_a_ramp() {
    const ACTIVE: u16 = 0x07E0;
    const STEPPING: u16 = 0xF9E0;
    const TARGET: u16 = 0x07FF;
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    qc::STATE.store(5, Relaxed);
    ui.selecting = true;
    block_on(ui.enter(&mut lcd, Screen::Qc3));
    // (selected, requested, stepped to) -> the pill's outline colour.
    for (selected, requested, set, pill) in [
        (9000, 9000, 9000, ACTIVE),
        (9200, 9000, 9000, TARGET),
        (9000, 9000, 9000, ACTIVE),
        (9200, 9000, 8800, STEPPING),
        (9200, 9200, 9000, STEPPING),
        (9400, 9200, 9000, STEPPING),
        (9400, 9200, 9200, TARGET),
        (9200, 9200, 9200, ACTIVE),
    ] {
        qc::M3_TARGET.store(selected, Relaxed);
        qc::QC3_REQ_MV.store(requested, Relaxed);
        qc::SET_MV.store(set, Relaxed);
        draw(&mut ui, &mut lcd, Screen::Qc3);
        // The pill's left edge.
        assert_eq!(lcd.fb[169 * 320 + 258], pill, "{selected} {requested} {set}");
    }
    qc::STATE.store(0, Relaxed);
}

/// r339: a request the charger ignores: AFC and FCP keep ACTIVE on the
/// level the output is at, SCP and UFCS show that voltage as HELD.
fn other_triggers_show_the_held_output() {
    qc::OUTCOME.store(3, Relaxed);
    qc::SW_WRITTEN.store(true, Relaxed);
    for (slot, mv) in qc::FCP_LEVELS.iter().zip([5000, 9000, 12000]) {
        slot.store(mv, Relaxed);
    }
    let page = |screen, state, mode, target: u16, held: u16| {
        let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
        qc::STATE.store(state, Relaxed);
        qc::MODE.store(mode, Relaxed);
        for slot in [&qc::AFC_TARGET, &qc::FCP_TARGET, &qc::SCP_TARGET, &qc::UFCS_TARGET] {
            slot.store(target, Relaxed);
        }
        for slot in [&qc::AFC_SET_MV, &qc::SW_SET_MV, &qc::UFCS_SET_MV] {
            slot.store(held, Relaxed);
        }
        block_on(ui.enter(&mut lcd, screen));
        draw(&mut ui, &mut lcd, screen);
        lcd.fb
    };
    for (screen, state, mode) in [(Screen::Afc, 7, 2), (Screen::Fcp, 9, qc::MODE_FCP)] {
        let fb = page(screen, state, mode, 12000, 9000);
        let badged = [0, 1, 2].map(|i| fb[(40 + 34 * i + 7) * 320 + 258] == 0x07E0);
        assert_eq!(badged, [false, true, false], "12 V ignored at 9 V, mode {mode}");
    }
    for (screen, state, mode) in
        [(Screen::Scp, 9, qc::MODE_SCP), (Screen::Ufcs, qc::STATE_UFCS, qc::MODE_UFCS)]
    {
        // The inside of the HELD card.
        let card = |target, held| {
            let fb = page(screen, state, mode, target, held);
            (90..145).flat_map(|y| fb[y * 320 + 170..y * 320 + 310].to_vec()).collect::<Vec<_>>()
        };
        assert!(card(12000, 9000) == card(9000, 9000), "HELD follows the target, mode {mode}");
        assert!(card(12000, 9000) != card(12000, 12000), "HELD ignores the output, mode {mode}");
    }
    for slot in &qc::FCP_LEVELS {
        slot.store(0, Relaxed);
    }
    qc::SW_WRITTEN.store(false, Relaxed);
    qc::OUTCOME.store(0, Relaxed);
    qc::STATE.store(0, Relaxed);
    qc::MODE.store(0, Relaxed);
}

#[test]
fn trigger_pages_redraw_in_place() {
    other_triggers_show_the_held_output();
    qc2_badge_stays_on_the_held_row();
    qc3_pill_tells_a_selection_from_a_ramp();
    for (p, screen) in PAGES.into_iter().enumerate() {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15 + p as u64);
        charger(true);
        pd::SNIFFING.store(false, Relaxed);
        let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
        block_on(ui.enter(&mut lcd, screen));
        draw(&mut ui, &mut lcd, screen);
        let mut worst = 0;
        for step in 0..1500 {
            // A new offer is a new layout: that one may clear the page.
            let offer = || {
                (pd::CAPS_N.load(Relaxed), pd::PPS_N.load(Relaxed), pd::SNIFFING.load(Relaxed))
            };
            let before = offer();
            change(&mut rng, &mut ui);
            lcd.watch_flashes();
            draw(&mut ui, &mut lcd, screen);
            if before == offer() {
                worst = worst.max(lcd.flashes());
                assert!(lcd.flashes() <= BLINK_LIMIT, "page {p} step {step}: {} px blink", lcd.flashes());
            }
            let kept = lcd.fb.clone();
            let mut fresh = Lcd::new();
            ui.force_repaint();
            draw(&mut ui, &mut fresh, screen);
            // Below the title bar, which the pages do not draw.
            if let Some(i) = (30 * 320..kept.len()).find(|&i| kept[i] != fresh.fb[i]) {
                panic!("page {p} step {step}: stale pixel at {},{}", i % 320, i / 320);
            }
            // Back to the panel's own history: the caches match both.
            let stats = lcd.reset_stats();
            assert!(stats.unknown_glyphs.is_empty(), "page {p}: {:?}", stats.unknown_glyphs);
            assert_eq!(stats.oob_pixels, 0, "page {p} step {step}: {:?}", stats.first_oob);
        }
        println!("page {p}: at most {worst} px blink");
    }
}
