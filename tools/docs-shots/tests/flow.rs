//! r341: the arrow beside OVERVIEW's CURRENT value: right direction, gone at
//! 0.000 A, no ghost, no blink, clear of the value and the MAX column.
use docs_shots::block_on;
use docs_shots::lcd::Lcd;
use docs_shots::ui::{Screen, Ui};

/// The gap between the value's last glyph (..175) and the peaks (226..),
/// inside the CURRENT card (86..130).
const GAP: (usize, usize, usize, usize) = (176, 90, 225, 128);

fn draw(ui: &mut Ui, lcd: &mut Lcd, ma: i32) {
    block_on(ui.draw_power(lcd, 5_000, ma, 5 * ma));
}

/// -1 left, 1 right, 0 none: the tip is the end whose column is one pixel.
fn seen(lcd: &Lcd) -> i32 {
    let (x0, y0, x1, y1) = GAP;
    let lit = |x: usize| (y0..=y1).filter(|y| lcd.fb[y * 320 + x] != 0).count();
    let columns: Vec<usize> = (x0..=x1).filter(|&x| lit(x) > 0).collect();
    let (Some(&a), Some(&b)) = (columns.first(), columns.last()) else {
        return 0;
    };
    assert!(a > x0 + 4 && b < x1 - 4, "arrow at {a}..{b} touches its neighbours");
    match (lit(a), lit(b)) {
        (1, n) if n > 1 => -1,
        (n, 1) if n > 1 => 1,
        ends => panic!("no single tip: {ends:?}"),
    }
}

#[test]
fn arrow_follows_sign_and_rotation_in_place() {
    // Positive runs from the plug (left, upright) to the receptacle.
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut lcd, Screen::Power));
    let steps = [0, 1, 0, -1, 1, 12_000, -12_000, 12_000, 0, -1_244, -1_245, 0];
    for rotated in [false, true, false] {
        // As main.rs does it on a rotation.
        ui.rotated = rotated;
        block_on(ui.enter(&mut lcd, Screen::Power));
        // The cards' own labels cross their outlines on the first draw.
        draw(&mut ui, &mut lcd, 0);
        for ma in steps {
            lcd.watch_flashes();
            draw(&mut ui, &mut lcd, ma);
            assert_eq!(lcd.flashes(), 0, "{ma} mA blinks");
            assert_eq!(seen(&lcd), if rotated { -ma.signum() } else { ma.signum() }, "{ma} mA, rotated {rotated}");
            let mut fresh = Lcd::new();
            block_on(ui.enter(&mut fresh, Screen::Power));
            draw(&mut ui, &mut fresh, ma);
            assert!(lcd.fb == fresh.fb, "{ma} mA leaves something behind");
            assert_eq!(lcd.reset_stats().oob_pixels, 0);
        }
    }
    // An unchanged arrow is not drawn again.
    draw(&mut ui, &mut lcd, 500);
    lcd.reset_stats();
    draw(&mut ui, &mut lcd, 501);
    let arrow_columns = lcd.reset_stats().log.iter().filter(|l| l.starts_with("184,")).count();
    assert_eq!(arrow_columns, 0);
}
