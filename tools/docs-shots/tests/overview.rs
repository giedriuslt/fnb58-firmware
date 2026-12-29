//! r366: OVERVIEW draws only the characters that changed: the panel always
//! shows what a fresh paint shows, and an unchanged reading draws nothing.
use core::sync::atomic::Ordering::Relaxed;
use docs_shots::block_on;
use docs_shots::lcd::Lcd;
use docs_shots::qc_task as qc;
use docs_shots::ui::{Screen, Ui};

/// The peaks and D+/D- are process-wide statics: one test at a time.
static ALONE: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[derive(Clone, Copy, PartialEq)]
struct Reading {
    mv: u32,
    ma: i32,
    peaks: [u32; 3],
    lines: [u16; 2],
}

fn draw(ui: &mut Ui, lcd: &mut Lcd, r: Reading) {
    qc::PEAK_MV.store(r.peaks[0], Relaxed);
    qc::PEAK_UA.store(r.peaks[1], Relaxed);
    qc::PEAK_MW.store(r.peaks[2], Relaxed);
    qc::DP_MV.store(r.lines[0], Relaxed);
    qc::DM_MV.store(r.lines[1], Relaxed);
    let mw = (i64::from(r.mv) * i64::from(r.ma) / 1000) as i32;
    block_on(ui.draw_power(lcd, r.mv, r.ma, mw));
}

fn same_as_fresh(lcd: &Lcd, r: Reading, what: &str) {
    let (mut ui, mut fresh) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut fresh, Screen::Power));
    draw(&mut ui, &mut fresh, r);
    if let Some(i) = (0..lcd.fb.len()).find(|&i| lcd.fb[i] != fresh.fb[i]) {
        panic!("{what}: wrong pixel at {},{}", i % 320, i / 320);
    }
}

const START: Reading = Reading { mv: 5_000, ma: 1_000, peaks: [5_100, 1_100, 5_500], lines: [600, 601] };

fn open() -> (Ui, Lcd) {
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut lcd, Screen::Power));
    draw(&mut ui, &mut lcd, START);
    lcd.reset_stats();
    (ui, lcd)
}

#[test]
fn only_changed_characters_are_drawn() {
    let _alone = ALONE.lock().unwrap();
    let (mut ui, mut lcd) = open();
    draw(&mut ui, &mut lcd, START);
    assert_eq!(lcd.reset_stats().log, Vec::<String>::new(), "nothing changed");
    // 5.000 V -> 5.001 V; the power goes 5.000 W -> 5.001 W.
    draw(&mut ui, &mut lcd, Reading { mv: 5_001, ..START });
    assert_eq!(lcd.reset_stats().log.len(), 2);
    draw(&mut ui, &mut lcd, START);
    lcd.reset_stats();
    // The three peaks, one digit each: 5.100 -> 5.200, 1.100 -> 1.200, 5.500 -> 5.600.
    draw(&mut ui, &mut lcd, Reading { peaks: [5_200, 1_200, 5_600], ..START });
    assert_eq!(lcd.reset_stats().log.len(), 3);
}

#[test]
fn any_sequence_equals_a_fresh_paint() {
    let _alone = ALONE.lock().unwrap();
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut below = |n: u64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 20) % n
    };
    let (mut ui, mut lcd) = open();
    let mut r = START;
    for step in 0..600 {
        match below(8) {
            // A meter's noise, then every length of text.
            0 | 1 => r.mv = (r.mv + below(5) as u32).saturating_sub(2),
            2 => r.mv = [0, 999, 9_999, 10_000, 20_000, 48_000][below(6) as usize],
            3 => r.ma = [0, 1, -1, 999, -3_000, 7_000, 12_000][below(7) as usize],
            4 => r.peaks = [below(48_001) as u32, below(12_001) as u32, below(336_001) as u32],
            5 => r.peaks = [0; 3],
            6 => r.lines = [below(3_301) as u16, below(3_301) as u16],
            // Everything that clears the panel under the readings.
            _ => match below(3) {
                0 => block_on(ui.enter(&mut lcd, Screen::Power)),
                1 => ui.force_repaint(),
                _ => {
                    block_on(ui.enter(&mut lcd, Screen::Energy));
                    block_on(ui.enter(&mut lcd, Screen::Power));
                }
            },
        }
        draw(&mut ui, &mut lcd, r);
        same_as_fresh(&lcd, r, &format!("step {step}"));
        let stats = lcd.reset_stats();
        assert!(stats.unknown_glyphs.is_empty(), "{:?}", stats.unknown_glyphs);
        assert_eq!(stats.oob_pixels, 0, "{:?}", stats.first_oob);
    }
}
