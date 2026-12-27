//! r335: the SETTINGS screen redraws in place (the trigger pages' rule, see
//! flicker.rs): after any press the panel shows exactly what a fresh paint
//! shows, and nothing is cleared and drawn again on the way.
use docs_shots::block_on;
use docs_shots::lcd::Lcd;
use docs_shots::settings::{DIM_CHOICES, REC_INTERVALS};
use docs_shots::ui::{
    SET_DIM, SET_ENERGY, SET_IDLE, SET_LINK, SET_PASS, SET_REC, SET_ROWS, SET_TONE, SET_WAKE, Screen,
    SetMode, Ui,
};

/// The top edge of two cards crosses their labels when the cursor moves.
const BLINK_LIMIT: usize = 160;

fn draw(ui: &mut Ui, lcd: &mut Lcd) {
    block_on(async {
        ui.draw_settings(lcd).await;
        ui.draw_hint(lcd).await;
    });
}

fn check(ui: &mut Ui, lcd: &mut Lcd, what: &str) -> usize {
    lcd.watch_flashes();
    draw(ui, lcd);
    let blink = lcd.flashes();
    assert!(blink <= BLINK_LIMIT, "{what}: {blink} px blink");
    let mut fresh = Lcd::new();
    ui.force_repaint();
    draw(ui, &mut fresh);
    // Below the title bar, which draw_settings does not draw.
    if let Some(i) = (30 * 320..lcd.fb.len()).find(|&i| lcd.fb[i] != fresh.fb[i]) {
        panic!("{what}: stale pixel at {},{}", i % 320, i / 320);
    }
    let stats = fresh.reset_stats();
    assert!(stats.unknown_glyphs.is_empty(), "{what}: {:?}", stats.unknown_glyphs);
    assert_eq!(stats.oob_pixels, 0, "{what}: {:?}", stats.first_oob);
    blink
}

#[test]
fn settings_redraw_in_place() {
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut lcd, Screen::Settings));
    draw(&mut ui, &mut lcd);
    let mut worst = 0;
    // The cursor over every row, both ways round, in and out of Edit.
    for row in (0..SET_ROWS).chain((0..SET_ROWS).rev()) {
        ui.set_mode = SetMode::Row;
        ui.set_row = row;
        worst = worst.max(check(&mut ui, &mut lcd, &format!("cursor on {row}")));
        ui.set_mode = SetMode::Edit;
        worst = worst.max(check(&mut ui, &mut lcd, &format!("edit {row}")));
        for step in 0..8 {
            match row {
                SET_DIM => ui.set_sel = (ui.set_sel + 1) % DIM_CHOICES.len(),
                SET_IDLE => ui.set_idle_off = !ui.set_idle_off,
                SET_WAKE => ui.set_wake_off = !ui.set_wake_off,
                SET_TONE => ui.set_tone_muted = !ui.set_tone_muted,
                SET_ENERGY => {
                    ui.set_energy = (ui.set_energy + 1) % settings_core::EnergyMemory::ALL.len();
                }
                SET_REC => ui.set_rec = (ui.set_rec + 1) % REC_INTERVALS.len(),
                SET_PASS => ui.set_passthrough = !ui.set_passthrough,
                SET_LINK => ui.set_link_k2 = !ui.set_link_k2,
                _ => unreachable!(),
            }
            worst = worst.max(check(&mut ui, &mut lcd, &format!("row {row} value {step}")));
        }
    }
    ui.set_mode = SetMode::Idle;
    worst = worst.max(check(&mut ui, &mut lcd, "cursor off"));
    // The footer's temperature: every length, and gone outside Idle.
    // Rounded, and held until 0.7 C away from the shown degree.
    let steps =
        [(314, 31), (316, 31), (317, 32), (314, 32), (313, 31), (9, 1), (-4, 0), (-106, -11), (1002, 100)];
    for (deci, shown) in steps {
        block_on(ui.set_temperature(&mut lcd, deci));
        assert_eq!(ui.temp_c, Some(shown), "{deci}");
        worst = worst.max(check(&mut ui, &mut lcd, &format!("temperature {deci}")));
    }
    for mode in [SetMode::Row, SetMode::Edit, SetMode::Idle] {
        ui.set_mode = mode;
        worst = worst.max(check(&mut ui, &mut lcd, "temperature, mode"));
    }
    println!("SET: at most {worst} px blink");
}
