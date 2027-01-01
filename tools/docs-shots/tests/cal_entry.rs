//! r371: the calibration entry moves ten times a second while a button is
//! held. Each step must redraw the value alone, without a blink, and leave
//! exactly what a fresh paint shows.
use docs_shots::lcd::Lcd;
use docs_shots::ui::{Screen, Ui};
use docs_shots::{block_on, qc_task as qc};
use settings_core::calibration::{Calibration, Mean, Quantity, Wizard};
use std::sync::atomic::Ordering::Relaxed;

fn paint(ui: &mut Ui, lcd: &mut Lcd) {
    block_on(ui.draw_cal(lcd));
}

#[test]
fn a_held_entry_redraws_in_place() {
    for quantity in [Quantity::Voltage, Quantity::Current] {
        let new_ui = || {
            let mut ui = Ui::new();
            ui.screen = Screen::Cal;
            ui.cal_active = true;
            ui
        };
        let (mut ui, mut lcd) = (new_ui(), Lcd::new());
        ui.cal_wizard = Wizard::new(Calibration::default(), quantity);
        ui.cal_wizard.skip(Some(Mean { uv: 0, ua: 0 }));
        qc::METER_FRESH.store(true, Relaxed);
        paint(&mut ui, &mut lcd);
        // Up past 10.000, back down to 0; the live row moves now and then.
        for step in 0..300u32 {
            ui.cal_wizard.step(step < 130, step % 150);
            if step % 3 == 0 {
                qc::METER_BUS_RAW.store(4_000 + (step % 7) as u16, Relaxed);
                qc::METER_CUR_RAW.store(8_000 + (step % 5) as u16, Relaxed);
            }
            lcd.reset_stats();
            lcd.watch_flashes();
            paint(&mut ui, &mut lcd);
            assert_eq!(lcd.flashes(), 0, "step {step} blinks");
            assert!(lcd.stats.blits <= 24, "step {step}: {:?}", lcd.stats.log);
            assert_eq!(lcd.stats.oob_pixels, 0);
            let (mut fresh_ui, mut fresh) = (new_ui(), Lcd::new());
            fresh_ui.cal_wizard = ui.cal_wizard;
            paint(&mut fresh_ui, &mut fresh);
            assert!(lcd.fb == fresh.fb, "step {step}: stale pixels");
        }
        assert_eq!(ui.cal_wizard.step.entered(), Some(0));
    }
}
