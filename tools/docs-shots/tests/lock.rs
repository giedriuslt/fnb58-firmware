//! r326: a device's own PD contract closes TRIGGER and the pages it opens.
//! One test: the stand-in modules are process-wide statics.
use docs_shots::ui::{Press, Screen, Ui};
use docs_shots::{block_on, buttons, pd_task as pd};
use docs_shots::lcd::Lcd;
use std::sync::atomic::Ordering::Relaxed;

const PAGES: [Screen; 11] = [
    Screen::Trigger, Screen::Profiles, Screen::Pd, Screen::Avs, Screen::Qc,
    Screen::Qc3, Screen::Afc, Screen::Fcp, Screen::Scp, Screen::Ufcs, Screen::Detect,
];

fn device(supply: Option<Option<(u16, u16)>>) {
    pd::EXTERNAL_PD.store(supply.is_some(), Relaxed);
    pd::DEVICE.lock(|d| {
        *d.borrow_mut() = supply.map(|supply| pd::DevicePd { revision: 3, supply })
    });
}

/// main.rs's order: the lock, then the open page.
fn frame(ui: &mut Ui, lcd: &mut Lcd, screen: Screen, now: u32) {
    block_on(async {
        ui.draw_lock(lcd, now).await;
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
    });
}

fn panel(lcd: &Lcd) -> Vec<u16> {
    (0..240).flat_map(|y| (0..320).map(move |x| (x, y))).map(|(x, y)| lcd.pixel(x, y)).collect()
}

fn differs(a: &[u16], b: &[u16]) -> usize {
    a.iter().zip(b).filter(|(a, b)| a != b).count()
}

#[test]
fn a_device_contract_closes_the_trigger_pages_and_gives_them_back() {
    for (i, screen) in PAGES.into_iter().enumerate() {
        device(None);
        let (mut ui, mut lcd) = (Ui::new(), Lcd::new());
        block_on(ui.enter(&mut lcd, screen));
        frame(&mut ui, &mut lcd, screen, 0);
        let open = panel(&lcd);

        // An open editor or picker does not survive the lock.
        ui.on_press(buttons::OK);
        block_on(ui.draw_hint(&mut lcd));
        frame(&mut ui, &mut lcd, screen, 0);

        // PD heard, no contract yet: untouched for the first second.
        pd::EXTERNAL_PD.store(true, Relaxed);
        let before = panel(&lcd);
        frame(&mut ui, &mut lcd, screen, 100);
        frame(&mut ui, &mut lcd, screen, 1_000);
        assert_eq!(differs(&before, &panel(&lcd)), 0, "page {i}: drawn in the negotiation");

        device(Some(Some((11_000, 3_000))));
        frame(&mut ui, &mut lcd, screen, 1_050);
        let closed = panel(&lcd);
        assert!(differs(&open, &closed) > 500, "page {i}: not closed");
        frame(&mut ui, &mut lcd, screen, 1_100);
        assert_eq!(differs(&closed, &panel(&lcd)), 0, "page {i}: redrawn");
        // A PPS step leaves no trace of the old numbers.
        device(Some(Some((8_460, 3_000))));
        frame(&mut ui, &mut lcd, screen, 1_150);
        device(Some(Some((11_000, 3_000))));
        frame(&mut ui, &mut lcd, screen, 1_200);
        assert_eq!(differs(&closed, &panel(&lcd)), 0, "page {i}: old numbers left");
        assert!(matches!(ui.on_press(buttons::OK), Press::None), "page {i}: OK");
        let stats = lcd.reset_stats();
        assert!(stats.unknown_glyphs.is_empty() && stats.oob_pixels == 0, "page {i}");

        // Unplugged, or the boot sniffer stopped: the page as first drawn.
        if i % 2 == 0 {
            device(None);
        } else {
            pd::SNIFF_STOPPED.store(true, Relaxed);
        }
        frame(&mut ui, &mut lcd, screen, 1_300);
        frame(&mut ui, &mut lcd, screen, 1_350);
        assert_eq!(differs(&open, &panel(&lcd)), 0, "page {i}: not restored");
        pd::SNIFF_STOPPED.store(false, Relaxed);

        // BACK from a closed page goes to TRIGGER, from there LEFT/RIGHT on.
        device(Some(None));
        frame(&mut ui, &mut lcd, screen, 1_400);
        let back = ui.on_press(buttons::RIGHT);
        if screen == Screen::Trigger {
            assert!(matches!(back, Press::Switch(Screen::Detect)));
        } else if screen == Screen::Detect {
            assert!(matches!(back, Press::Switch(Screen::Energy)));
        } else {
            assert!(matches!(back, Press::Switch(Screen::Trigger)), "page {i}: RIGHT");
        }
    }
}
