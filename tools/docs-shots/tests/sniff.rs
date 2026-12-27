//! r349: scrolling through the PD SNIFFER screen's messages.
//! One test: the stand-in modules are process-wide statics.
use docs_shots::lcd::Lcd;
use docs_shots::ui::{Press, Screen, Ui};
use docs_shots::{block_on, buttons, pd_task as pd};
use std::sync::atomic::Ordering::Relaxed;

fn row(log: u32, number: u32) -> [u8; 24] {
    let mut row = [b' '; 24];
    let text = format!("SRC {log} MSG {number}");
    row[..text.len()].copy_from_slice(text.as_bytes());
    row
}

fn hear(log: u32, messages: u32) {
    let rows: Vec<_> = (messages.saturating_sub(7)..messages).map(|n| row(log, n)).collect();
    pd::SNIFF_HISTORY.lock(|history| history.borrow_mut().publish(log, messages, &rows));
}

/// The rows' part of the panel only: the counters around it do change.
fn rows(lcd: &Lcd) -> Vec<u16> {
    (86..200).flat_map(|y| (0..320).map(move |x| (x, y))).map(|(x, y)| lcd.pixel(x, y)).collect()
}

/// main.rs's handling of the presses this screen gives.
fn press(ui: &mut Ui, lcd: &mut Lcd, button: usize) -> bool {
    match ui.on_press(button) {
        Press::Hint => block_on(ui.draw_hint(lcd)),
        Press::SniffScroll(dir) => ui.sniff_step(dir),
        Press::Switch(_) => return false,
        Press::None => {}
        _ => panic!("another screen's press"),
    }
    block_on(ui.draw_sniff(lcd));
    true
}

fn same_as_fresh(ui: &mut Ui, lcd: &mut Lcd, what: &str) {
    let mut fresh = Lcd::new();
    ui.force_repaint();
    block_on(ui.draw_sniff(&mut fresh));
    if let Some(i) = (30 * 320..lcd.fb.len()).find(|&i| lcd.fb[i] != fresh.fb[i]) {
        panic!("{what}: stale pixel at {},{}", i % 320, i / 320);
    }
    let stats = lcd.reset_stats();
    assert!(stats.unknown_glyphs.is_empty(), "{what}: {:?}", stats.unknown_glyphs);
    assert_eq!(stats.oob_pixels, 0, "{what}");
}

#[test]
fn the_sniffer_scrolls() {
    let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
    block_on(ui.enter(&mut lcd, Screen::Sniff));
    block_on(ui.draw_sniff(&mut lcd));

    // Nothing to scroll: no device, then one screen of messages. OK does
    // nothing, LEFT/RIGHT/BACK still change the screen.
    for messages in [None, Some(0), Some(3), Some(7)] {
        if let Some(messages) = messages {
            pd::SNIFFING.store(true, Relaxed);
            hear(1, messages);
        }
        block_on(ui.draw_sniff(&mut lcd));
        assert!(matches!(ui.on_press(buttons::OK), Press::None));
        for button in [buttons::LEFT, buttons::RIGHT, buttons::BACK] {
            assert!(matches!(ui.on_press(button), Press::Switch(_)));
        }
        same_as_fresh(&mut ui, &mut lcd, "one screen");
    }

    for messages in 8..=27 {
        hear(1, messages);
        block_on(ui.draw_sniff(&mut lcd));
    }
    let live = rows(&lcd);
    // OK opens it on the same rows, LEFT goes back, a new message changes nothing.
    assert!(press(&mut ui, &mut lcd, buttons::OK));
    assert!(rows(&lcd) == live);
    assert!(press(&mut ui, &mut lcd, buttons::RIGHT));
    assert!(rows(&lcd) == live, "newer than the newest");
    for _ in 0..5 {
        lcd.watch_flashes();
        assert!(press(&mut ui, &mut lcd, buttons::LEFT));
        assert!(lcd.flashes() < 3_000, "{} px blink", lcd.flashes());
    }
    let back = rows(&lcd);
    assert!(back != live);
    same_as_fresh(&mut ui, &mut lcd, "scrolled");
    for messages in 28..=40 {
        hear(1, messages);
        block_on(ui.draw_sniff(&mut lcd));
        assert!(rows(&lcd) == back, "moved by message {messages}");
    }
    // OK and BACK both return to the newest messages, on this screen.
    for button in [buttons::OK, buttons::BACK] {
        assert!(press(&mut ui, &mut lcd, button));
        same_as_fresh(&mut ui, &mut lcd, "live again");
        assert!(rows(&lcd) != back);
        assert!(press(&mut ui, &mut lcd, buttons::OK));
        assert!(press(&mut ui, &mut lcd, buttons::LEFT));
    }

    // Another device's log, the device leaving, and leaving the screen end it.
    hear(2, 9);
    block_on(ui.draw_sniff(&mut lcd));
    assert!(matches!(ui.on_press(buttons::LEFT), Press::Switch(_)));
    same_as_fresh(&mut ui, &mut lcd, "another log");
    assert!(press(&mut ui, &mut lcd, buttons::OK));
    pd::SNIFFING.store(false, Relaxed);
    block_on(ui.draw_sniff(&mut lcd));
    assert!(matches!(ui.on_press(buttons::LEFT), Press::Switch(_)));
    same_as_fresh(&mut ui, &mut lcd, "device gone");
    pd::SNIFFING.store(true, Relaxed);
    block_on(ui.draw_sniff(&mut lcd));
    assert!(press(&mut ui, &mut lcd, buttons::OK));
    block_on(ui.enter(&mut lcd, Screen::Cable));
    block_on(ui.enter(&mut lcd, Screen::Sniff));
    block_on(ui.draw_sniff(&mut lcd));
    assert!(matches!(ui.on_press(buttons::LEFT), Press::Switch(_)));

    // Anything in any order, past the 999 messages where it used to stop.
    let mut random = 0x2F6E_2B1Du32;
    let (mut log, mut messages) = (2, 9);
    for step in 0..3_000 {
        random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let r = random >> 16;
        match r % 16 {
            0..=6 => {
                messages += 1;
                hear(log, messages);
            }
            7 if r % 97 == 0 => {
                (log, messages) = (log + 1, r % 12);
                hear(log, messages);
            }
            8 if r % 5 == 0 => pd::SNIFFING.store(r % 3 != 0, Relaxed),
            9 if r % 7 == 0 => pd::SNIFF_STOPPED.store(r % 2 == 0, Relaxed),
            10 if r % 11 == 0 => messages += 900,
            _ => {
                press(&mut ui, &mut lcd, (r / 16 % 4) as usize);
            }
        }
        block_on(ui.draw_sniff(&mut lcd));
        same_as_fresh(&mut ui, &mut lcd, &format!("step {step}"));
    }
    pd::SNIFFING.store(false, Relaxed);
    pd::SNIFF_STOPPED.store(false, Relaxed);
}
