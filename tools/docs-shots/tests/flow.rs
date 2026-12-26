//! r341: the current's arrow in OVERVIEW's PROTOCOL strip (r342): right
//! direction, gone at 0.000 A, no ghost, no blink, clear of the badge text
//! and the heartbeat square, its glint moving from the tail to the tip.
use docs_shots::block_on;
use docs_shots::lcd::Lcd;
use docs_shots::pd_task as pd;
use docs_shots::ui::{Screen, Ui};

/// The badge's state is a process-wide static: one test at a time.
static BADGE: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Between the badge text (..150) and the square (300..), inside the strip's
/// outline (194..216).
const GAP: (usize, usize, usize, usize) = (152, 195, 298, 215);
const WHITE: u16 = 0xFFFF;

fn draw(ui: &mut Ui, lcd: &mut Lcd, ma: i32) {
    block_on(ui.draw_power(lcd, 5_000, ma, 5 * ma));
}

fn same_as_fresh(ui: &mut Ui, lcd: &Lcd, ma: i32) {
    let mut fresh = Lcd::new();
    block_on(ui.enter(&mut fresh, Screen::Power));
    draw(ui, &mut fresh, ma);
    if let Some(i) = (0..lcd.fb.len()).find(|&i| lcd.fb[i] != fresh.fb[i]) {
        panic!("{ma} mA: stale pixel at {},{}", i % 320, i / 320);
    }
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
    for x in a..=b {
        assert!(lcd.fb[y0 * 320 + x] == 0 && lcd.fb[y1 * 320 + x] == 0, "touches the outline");
    }
    match (lit(a), lit(b)) {
        (1, n) if n > 1 => -1,
        (n, 1) if n > 1 => 1,
        ends => panic!("no single tip: {ends:?}"),
    }
}

/// The glint's mean x on the arrow's middle row.
fn glint(lcd: &Lcd) -> Option<usize> {
    let xs: Vec<usize> = (GAP.0..=GAP.2).filter(|x| lcd.fb[205 * 320 + x] == WHITE).collect();
    (!xs.is_empty()).then(|| xs.iter().sum::<usize>() / xs.len())
}

#[test]
fn arrow_follows_sign_and_rotation_in_place() {
    let _alone = BADGE.lock().unwrap();
    // Positive runs from the plug (left, upright) to the receptacle.
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    let steps = [0, 1, 0, -1, 1, 8_191, -8_191, 8_191, 0, -1_244, -1_245, 0];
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
            let expected = if rotated { -ma.signum() } else { ma.signum() };
            assert_eq!(seen(&lcd), expected, "{ma} mA, rotated {rotated}");
            same_as_fresh(&mut ui, &lcd, ma);
            assert_eq!(lcd.reset_stats().oob_pixels, 0);
        }
    }
}

#[test]
fn the_glint_runs_with_the_current() {
    let _alone = BADGE.lock().unwrap();
    for (ma, rotated) in [(1_000, false), (-1_000, false), (1_000, true), (-1_000, true)] {
        let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
        ui.rotated = rotated;
        block_on(ui.enter(&mut lcd, Screen::Power));
        draw(&mut ui, &mut lcd, ma);
        let mut run = Vec::new();
        for step in 0..16 {
            block_on(ui.animate_flow(&mut lcd, step * 250));
            run.push(glint(&lcd));
        }
        assert_eq!(run[..8], run[8..], "the run repeats");
        let forward = |a: usize, b: usize| if (ma > 0) != rotated { b > a } else { b < a };
        let moves = run.windows(2).filter_map(|w| Some((w[0]?, w[1]?)));
        assert!(moves.clone().count() >= 8);
        assert!(moves.clone().all(|(a, b)| forward(a, b)), "{ma} mA, rotated {rotated}: {run:?}");
    }
}

/// Readings, badges and time in random order: always a fresh paint's picture,
/// and a glint step writes only a few of the arrow's own columns.
#[test]
fn any_sequence_equals_a_fresh_paint() {
    let _alone = BADGE.lock().unwrap();
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut below = |n: u64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 20) % n
    };
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut lcd, Screen::Power));
    draw(&mut ui, &mut lcd, 0);
    let (mut now, mut ma, mut most) = (0u32, 0, 0);
    for _ in 0..400 {
        match below(5) {
            0 => {
                ma = [0, 1, -1, 1_244, -8_191][below(5) as usize];
                draw(&mut ui, &mut lcd, ma);
            }
            1 => {
                // The shortest and the longest text (23 cells hold any).
                let supply = [None, Some((9_000, 500)), Some((48_000, 12_000))][below(3) as usize];
                pd::DEVICE.lock(|d| {
                    *d.borrow_mut() = Some(pd::DevicePd { revision: 3, supply });
                });
                draw(&mut ui, &mut lcd, ma);
            }
            _ => {
                now += below(600) as u32;
                lcd.reset_stats();
                lcd.watch_flashes();
                block_on(ui.animate_flow(&mut lcd, now));
                assert_eq!(lcd.flashes(), 0);
                let log = lcd.reset_stats().log;
                assert!(ma != 0 || log.is_empty(), "no current, but it draws");
                // The fake writes a column as 17 single pixels.
                most = most.max(log.len() / 17);
                for line in &log {
                    let x: u16 = line.split(',').next().unwrap().parse().unwrap();
                    assert!((246..290).contains(&x), "{line}");
                }
            }
        }
        assert_eq!(seen(&lcd), ma.signum());
        same_as_fresh(&mut ui, &lcd, ma);
    }
    pd::DEVICE.lock(|d| *d.borrow_mut() = None);
    println!("at most {most} of 44 columns a step");
}

#[test]
fn nothing_is_drawn_before_the_first_reading() {
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut lcd, Screen::Power));
    lcd.reset_stats();
    block_on(ui.animate_flow(&mut lcd, 1_000));
    assert!(lcd.reset_stats().log.is_empty());
}
