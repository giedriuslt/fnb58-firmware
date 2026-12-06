//! FNB58 r139: PD first, buffered boot log, stall watch. The FUSB302
//! session starts at boot on PC power — USB configured within a BOUNDED
//! 3 s (r138's ungated boot session reboot-looped charger-only power:
//! the session's auto-GoodCRCs string the source along, ITS Hard Reset
//! dips VBUS, brownout, repeat; the log itself never waits — the 4096-B
//! BootLog ring below is flushed when the host connects). A failed
//! session now restores the FUSB302 power-on baseline so the source is
//! not left waiting for a Request. r138's PC symptom (console stops
//! right after the ring flush, no heartbeat) is instrumented: pd_task
//! logs its lifecycle through PD_LOG, both tasks stamp stage atomics,
//! and the SysTick stall watch prints '[watch] main=N pd=M' from the
//! exception if the main loop stops moving; panics dump their location.
//! PC13 (FUSB302 INT_N) EXINT goes live before the PD task spawns and
//! pd_task's duplicated second CC diagnostic is gone (~640 ms earlier).
//! (History r88-r137: EXINT r102; kws flow r119; safe mode r120;
//! buzzer/accel/flash-read/console-cmds r121-r133; PC link r134/r135;
//! internal temp r136/r137; early-PD + BootLog r138. See git log.)

#![no_std]
#![no_main]

mod board;
mod adc;
mod backlight;
mod cable_page;
mod cable_summary;
mod console;
mod dac;
mod afc_phy;
mod pd_phy;
mod pd_task;
mod qc_task;
mod ripple;
mod settings;
mod buttons;
mod buzzer;
mod rec;
mod flash;
mod kxtj3;
mod lcd;
mod pin_trace;
mod ui;

// r167: the console/fault glue lives in console.rs, shared verbatim with
// the pdmin probe bin — one source of truth for the log path.
pub(crate) use console::*;

static TICK: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// r216: idle-dim state, module-level so the console 'b' toggle in
/// `run_flash_command` stays consistent with the main loop's logic.
/// Millis are boot-relative and the arithmetic wraps (the ui.rs
/// qc_dyn_at pattern); BL_LAST_ACTIVITY starts at 0 so the first minute
/// counts from boot.
static BL_LAST_ACTIVITY: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static BL_DIMMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// r223: console 'shot' armed — the main loop's consume block forces a
/// full repaint of the current screen with the LCD's capture sink on,
/// streaming the draw primitives to the host (tools/fnb58-shot.py).
static SHOT_ARMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// r225: console 'x' armed — advance one screen forward (the remote
/// navigation the screenshot workflow drives: 'x' then 'shot').
static NEXT_SCREEN: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// r261: console 'T' / 'T0'..'T5' armed - open the TRIGGER picker (0xFE)
/// or a protocol page by its picker row (0..5); 0xFF = nothing armed.
/// The screenshot workflow's way into the pages 'x' no longer reaches.
static OPEN_TRIGGER: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0xFF);
/// r253: console 'bt' armed — flip the button click (the SET screen's
/// BUTTON TONE row) and save it. Armed like 'x' because the save needs
/// the settings store, which only the main loop holds; it is how the
/// save → boot-scan path is checked on the device without the buttons.
static TONE_TOGGLE_ARMED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// r287: console 'pp' — flip the stored PD PASS flag (the SET screen's
/// PD PASS row) and save it, armed like 'bt'. It applies at the next
/// boot, as the SET row's OK does; bench checks of the passthrough boot
/// need no button presses.
static PASS_TOGGLE_ARMED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// r239d: the meter arm's last-read health, for the transition logs.
static METER_WAS_OK: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(true);



/// Build tag, carried on every [meter] console line so a paste can
/// never be mistaken for another build (the boot banner is usually lost
/// before the host opens the port).
const BUILD: &[u8] = b"r291";

use crate::ui::Press;
use crate::ui::Screen;
use crate::ui::SetMode;
use crate::ui::Ui;
use core::sync::atomic::Ordering;
use embassy_executor::Spawner;
use embassy_time::Duration;
use embassy_time::Timer;
use embassy_time::with_timeout;
// The cortex_m_rt::interrupt attribute macro expands references to the
// device's `interrupt` module — bring it into scope for the handlers.
use embassy_at32::pac::at32f403a::interrupt;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // r180: this image is linked at board::APP_BASE under the bootloader
    // (first 16 KiB of the bank since bl9). Point VTOR at the vector table before
    // anything can raise an exception — cortex-m-rt does not do it for
    // us (set-vtor feature off); the kws-x1 app performs the same write
    // first thing in main.
    unsafe {
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(board::APP_BASE);
        core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
    }

    // Crystal clock: 192 MHz PLL, USB /4.
    let Ok((clocks, _)) =
        (unsafe { embassy_at32::clocks::configure_usb(board::HEXT_HZ) })
    else {
        loop {
            cortex_m::asm::nop();
        }
    };
    unsafe { embassy_at32::init(clocks) };
    unsafe { cortex_m::interrupt::enable() };

    // --- r136: internal temperature sensor (ADC1 CH16, VREFINT-corrected;
    // see adc.rs). Mode-independent: the PC-link reports and the console
    // heartbeat both read it. ---
    adc::init();

    // --- r216: backlight PWM on PB3 (TMR2 CH2) before any screen work;
    // starts at 100% — the main loop dims on idle (console mode), the
    // PC-link mode keeps full brightness. r217: the TMR2_MUX readback
    // lands in the boot ring (0b01 = the remap stuck; the r216 build
    // wrote REMAP before the IOMUX clock was on and the backlight sat
    // dead). ---
    let bl_mux = unsafe { backlight::init(clocks.timer1_hz()) };
    {
        let mut d = [0u8; 40];
        let mut n = 0;
        for &b in b"[bl] mux=" {
            d[n] = b;
            n += 1;
        }
        const HEX: &[u8; 16] = b"0123456789abcdef";
        d[n] = HEX[usize::from(bl_mux & 0xF)];
        n += 1;
        let verdict: &[u8] = if bl_mux == 1 { b" ok\r\n" } else { b" WRONG\r\n" };
        for &b in verdict {
            d[n] = b;
            n += 1;
        }
        boot_log().push(&d[..n]);
    }

    // --- r134: PC-link mode (OpenFNB58 protocol) ---
    // r180: hold BACK while plugging in. The bootloader (first 64 KiB of
    // flash) now owns OK-held-at-boot as its update-mode trigger, so the
    // app's mode-select button moves to BACK. The device enumerates as
    // the stock FNB58 USB HID measurement interface (2E3C:5558, endpoints
    // 0x83/0x03, 64-byte reports) instead of the CDC console. The
    // console stays the default — no button, no change. BACK = PB9,
    // to-GND switch with an internal pull-up.
    let pc_link = {
        use embassy_at32::gpio::{InputPin, Port};
        let back = unsafe { InputPin::new_pull_up(Port::B, 9).expect("PB9 claim") };
        let mut held = true;
        for _ in 0..8 {
            if !back.is_low() {
                held = false;
                break;
            }
            cortex_m::asm::delay(192 * 50); // ~50 us pull-up settle
        }
        held
    };

    if pc_link {
        // I2C1 up for the TPA626 meter only — NO PD task: the OK press
        // that selected this mode must not trigger a PD session, and
        // the PC link is a data stream, not a trigger (r120 safe mode).
        {
            use embassy_at32::gpio::{AlternatePin, Drive, Port};
            use embassy_at32::i2c::{I2c, Speed};
            let _scl = unsafe { AlternatePin::new_open_drain(Port::B, 6, Drive::Moderate) };
            let _sda = unsafe { AlternatePin::new_open_drain(Port::B, 7, Drive::Moderate) };
            let i2c = unsafe { I2c::new_i2c1(clocks.pclk1_hz, Speed::Standard) };
            // r254: the I2C driver's trace — time it from the bus's
            // creation (the AFC PHY starts the same counter when its task
            // runs; twice is harmless) and apply the timing knob (console
            // 'y', kept in the battery domain). Trace builds only.
            #[cfg(feature = "i2c-trace")]
            {
                embassy_at32::i2c::trace::enable_cycle_counter();
                let delay = console::dbg_i2c_delay();
                embassy_at32::i2c::trace::set_start_delay(u32::from(delay));
                let mut d = [0u8; 40];
                let mut n = 0;
                for &b in b"[i2c] start delay=" {
                    d[n] = b;
                    n += 1;
                }
                n = push_dec(&mut d, n, u32::from(delay));
                d[n] = b'\r';
                d[n + 1] = b'\n';
                console::boot_log().push(&d[..n + 2]);
            }
            let mut guard = pd_task::BUS.lock().await;
            *guard = pd_task::BusCell(i2c.ok());
        }

        // USB as the FNB58 vendor HID device (fnb58_hid.c).
        unsafe {
            cortex_m::peripheral::NVIC::unmask(interrupt::USBFS_L_CAN1_RX0);
            cortex_m::peripheral::NVIC::unmask(interrupt::USBFS_H_CAN1_TX);
            fnb58_usb_init_hid();
        }
        for _ in 0..30 {
            if unsafe { fnb58_usb_configured() } == 1 {
                break;
            }
            Timer::after_millis(100).await;
        }

        // The mode is visible and audible on the device as well: the
        // power screen with a PC-LINK status line, a higher boot beep
        // than the console's 500 Hz.
        let mut buzzer = unsafe { buzzer::Buzzer::new() };
        let spi = unsafe {
            embassy_at32::spi::Spi::new_spi2(
                embassy_at32::spi::Mode::Mode0,
                embassy_at32::spi::Divider::Div4,
            )
        };
        let mut lcd = unsafe { lcd::Lcd::new(spi) };
        lcd.init().await;
        let mut ui = Ui::new();
        ui.enter(&mut lcd, Screen::Power).await;
        buzzer.buzz(700, 60);

        // TPA626 streaming config: no averaging, 588 us conversions —
        // every 10 ms sample is fresh (the console's power screen uses
        // AVG=64, which refreshes only ~7x/s). Same calibration.
        {
            let mut guard = pd_task::BUS.lock().await;
            if let Some(bus) = guard.0.as_mut() {
                let _ = tpa_write(bus, 0x00, 0x0337).await; // AVG=1, 588us+588us, cont
                // r221b: CAL=2048 — one current-register count = 2.5 uV of
                // shunt = 250 uA through the user-confirmed 10 mOhm (2x20
                // mOhm parallel), so the register spans +/-8.19 A = the
                // 0-7 A range (r46's CAL=10240 capped it at 1.638 A).
                let cal: u16 = (5_120_000u32 / 2500u32) as u16; // 10 mOhm, 250 uA LSB
                let _ = tpa_write(bus, 0x05, cal).await;
            }
        }

        // OpenFNB58 stream: 25 reports/s of AA 04 + 4 x 15-byte samples
        // (voltage u32/100000 V, current u32/100000 A, D+ u16/1000 V,
        // D- u16/1000 V, unknown u8, temp u16/10 C). V/A come from the
        // TPA626, temperature from the internal sensor (refreshed every
        // report); D+/D- and the unknown byte remain 0 sentinels until
        // this firmware measures them.
        let mut report = [0u8; 64];
        report[0] = 0xAA;
        report[1] = 0x04;
        // Tenths of a degree C (the report field's own unit); None reads
        // keep the previous value.
        let mut temp_deci: u16 = 0;
        let mut slot = 0usize;
        let mut lcd_tick = 0u32;
        // Command tallies, shown on the LCD status line: whether the
        // host's INIT1/INIT2/POLL reports actually reach the device.
        let (mut n_init1, mut n_init2, mut n_poll) = (0u32, 0u32, 0u32);
        let mut cmd = [0u8; 64];
        let mut ticker = embassy_time::Ticker::every(Duration::from_millis(10));
        // First paint: the mode is on screen before the host connects.
        lcd.draw_text(8, 224, b"r239 PC LINK\0", 1, 0x7BEF, 0x0000).await;
        loop {
            ticker.next().await;
            // One meter sample into the next report slot, through the
            // applied calibration at the register's native resolution
            // (r221; the display conversions truncate 1.25 mV steps to
            // 1 mV and 50 µA steps to 1 mA — the report keeps 10 µV /
            // 100 µA fields).
            let (uv, ia) = {
                let mut guard = pd_task::BUS.lock().await;
                match guard.0.as_mut() {
                    Some(bus) => match (tpa_read(bus, 0x02).await, tpa_read(bus, 0x04).await) {
                        (Ok(v), Ok(i)) => {
                            let cal = settings::applied();
                            (cal.microvolts(v), cal.microamps(i))
                        }
                        _ => (0, 0),
                    },
                    None => (0, 0),
                }
            };
            let off = 2 + slot * 15;
            report[off..off + 4].copy_from_slice(&((uv / 10) as u32).to_le_bytes()); // V * 100000
            let amps_100k = if ia > 0 { (ia / 10) as u32 } else { 0 };
            report[off + 4..off + 8].copy_from_slice(&amps_100k.to_le_bytes()); // A * 100000
            // D+ / D- (off+8..off+12) and the unknown byte (off+12):
            // 0 sentinels; the buffer starts zeroed and only the first
            // two fields are ever rewritten.
            slot += 1;
            if slot == 4 {
                slot = 0;
                // Temperature: one sensor read per report, stamped into
                // all four samples (u16 LE, tenths of a degree C).
                if let Some(t) = adc::read_temp_deci() {
                    temp_deci = t.clamp(0, 6553) as u16;
                }
                for s in 0..4 {
                    let off = 2 + s * 15;
                    report[off + 13..off + 15].copy_from_slice(&temp_deci.to_le_bytes());
                }
                // Retry for one busy cycle, then drop: at 25 Hz a lost
                // report costs 40 ms of the stream, stalling costs more.
                for _ in 0..2 {
                    if unsafe { fnb58_hid_tx(report.as_ptr()) } == 0 {
                        break;
                    }
                }
            }

            // Host commands (INIT1/INIT2/POLL/trigger). The stream runs
            // from enumeration, so every one of them finds the device
            // already doing what it asks — they are counted, not acted
            // on. CRC-8: poly 0x39, init 0x42 over bytes 1..62 vs 63.
            if unsafe { fnb58_hid_rx(cmd.as_mut_ptr()) } == 64
                && cmd[0] == 0xAA
                && crc8_fnb58(&cmd[1..63]) == cmd[63]
            {
                match cmd[1] {
                    0x81 => n_init1 += 1,
                    0x82 => n_init2 += 1,
                    0x83 => n_poll += 1,
                    _ => {}
                }
            }

            // Live LCD values, ~4 Hz, from the latest sample (the
            // protocol field scales convert straight back to mV/uA),
            // plus the PC-LINK status line: die temperature (the same
            // value the reports carry) and the host command tallies.
            // Fixed-width 31-char line (spaces then NUL at the end) at
            // scale 1 so the ~30-char worst case fits the 320px screen
            // and every overdraw erases ghosts, like ui.rs Line12::pad.
            lcd_tick += 1;
            if lcd_tick % 25 == 0 {
                // Live LCD values from the calibrated sample: mV, µA and
                // mW = mV x µA / 1e6 (the old `mv * ua / 1000` was the
                // µA-units mistake AND overflowed i32 past ~2 W —
                // display-only bug, fixed by this rewrite).
                let mv = (uv / 1000) as u32;
                let ua = ia as i32;
                let mw = ((mv as i64 * ua as i64) / 1_000_000) as i32;
                qc_task::observe_peak(mv, ua, mw);
                ui.draw_power(&mut lcd, mv, ua, mw).await;
                let mut line = [b' '; 32];
                let mut w = 0;
                for &b in b"r239 " {
                    line[w] = b;
                    w += 1;
                }
                let t = temp_deci as i32;
                if t < 0 {
                    line[w] = b'-';
                    w += 1;
                }
                let ta = if t < 0 { -t } else { t };
                w = push_dec(&mut line, w, (ta / 10) as u32);
                line[w] = b'.';
                w += 1;
                line[w] = b'0' + (ta % 10) as u8;
                w += 1;
                line[w] = b'C';
                w += 1;
                for &b in b" i1=" {
                    line[w] = b;
                    w += 1;
                }
                w = push_dec(&mut line, w, n_init1 % 1000);
                for &b in b" i2=" {
                    line[w] = b;
                    w += 1;
                }
                w = push_dec(&mut line, w, n_init2 % 1000);
                for &b in b" p=" {
                    line[w] = b;
                    w += 1;
                }
                w = push_dec(&mut line, w, n_poll % 1000);
                line[31] = 0;
                lcd.draw_text(8, 224, &line, 1, 0x7BEF, 0x0000).await;
            }
        }
    }

    // --- r138: the PD session starts AT BOOT, before USB ---
    // The charger is still announcing its capabilities for ~10 s after
    // attach; the earlier the engine's passive wait begins, the more of
    // that window it catches. PC13 (FUSB302 INT_N) EXINT goes live FIRST
    // so the whole boot session's edges are counted — kws-x1 creates its
    // ExtiInput before spawning the PD task (the fusb302-pd stack polls
    // I2C, the IRQ is evidence only). Line 13 sits in EXINT15_10; PA15
    // (line 15) joins later with its own ExtiInput setup, so this early
    // unmask cannot fire it.
    let pc13 = unsafe {
        embassy_at32::gpio::InputPin::new_pull_up(embassy_at32::gpio::Port::C, 13)
    }
    .expect("PC13 claim");
    let _pd_int = unsafe {
        embassy_at32::exti::ExtiInput::from_input(pc13, embassy_at32::exti::Trigger::Falling)
    };
    unsafe {
        cortex_m::peripheral::NVIC::unmask(interrupt::EXINT15_10);
    }
    // The I2C1 bus goes into the shared cell and the task spawns before
    // the USB bring-up (which no longer blocks: see the BootLog ring).
    {
        use embassy_at32::gpio::{AlternatePin, Drive, Port};
        use embassy_at32::i2c::{I2c, Speed};

        // r239f: clear a wedge left by the previous boot's wake-HR (a
        // MCU reset does not reset the FUSB302; only the pin dance
        // does).
        unsafe { crate::pd_task::i2c_unwedge() };
        let _scl = unsafe { AlternatePin::new_open_drain(Port::B, 6, Drive::Moderate) };
        let _sda = unsafe { AlternatePin::new_open_drain(Port::B, 7, Drive::Moderate) };
        // r129: PB14 = SPI2_MISO for the W25Q128 flash reads (the LCD
        // never needed MISO, so this pin was never muxed before).
        let _miso = unsafe { AlternatePin::new_push_pull(Port::B, 14, Drive::Moderate) };
        // r150: back to 100 kHz Standard — r148's 400 kHz made the FUSB302
        // (0x22) fail its transactions outright (start err=4 Config,
        // baseline restore FAIL, err=768 on every press; the TPA626
        // limped along) — this board's pull-ups do not support Fast mode.
        // The speed was never the issue: the real r115-era root cause was
        // the never-armed selection (r149).
        let i2c = unsafe { I2c::new_i2c1(clocks.pclk1_hz, Speed::Standard) };
        // r254: the I2C driver's trace — time it from the bus's
        // creation (the AFC PHY starts the same counter when its task
        // runs; twice is harmless) and apply the timing knob (console
        // 'y', kept in the battery domain). Trace builds only.
        #[cfg(feature = "i2c-trace")]
        {
            embassy_at32::i2c::trace::enable_cycle_counter();
            let delay = console::dbg_i2c_delay();
            embassy_at32::i2c::trace::set_start_delay(u32::from(delay));
            let mut d = [0u8; 40];
            let mut n = 0;
            for &b in b"[i2c] start delay=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(delay));
            d[n] = b'\r';
            d[n + 1] = b'\n';
            console::boot_log().push(&d[..n + 2]);
        }
        {
            let mut guard = pd_task::BUS.lock().await;
            *guard = pd_task::BusCell(i2c.ok());
        }
        // r264: the PD task spawns after settings::open (below) — here
        // the PD PASS flag was still its OFF default, so a pass=ON boot
        // always ran the sink session.
        // r189: the QC2.0 trigger task — DAC drive + ADC verify on the
        // traced data-line front end (board.rs).
        spawner.spawn(qc_task::run().expect("one qc task"));
        // r199: the ripple scope task — dedicated ADC2 + DMA1 channel 3
        // on PA6 (ripple.rs).
        spawner.spawn(ripple::run().expect("one ripple task"));
    }

    // Unmask USB interrupt lines.
    use embassy_at32::pac::at32f403a::interrupt;
    unsafe {
        cortex_m::peripheral::NVIC::unmask(interrupt::USBFS_L_CAN1_RX0);
        cortex_m::peripheral::NVIC::unmask(interrupt::USBFS_H_CAN1_TX);
    }

    // Vendor USB init (CDC class).
    unsafe {
        fnb58_usb_init();
    }

    // r138: no USB wait. Enumeration proceeds in the USB interrupts while
    // the LCD/meter/accel bring-up runs; every boot line lands in the
    // 4096-byte boot-log ring (BootLog below) and is sent once the host
    // connects (the main loop flushes it, oldest first).
    fn say(msg: &[u8]) {
        boot_log().push(msg);
    }
    say(b"[lcd] FNB58 r239: claim from sector 0\r\n");

    // (The C glue's I2C health check is gone with the vendor i2c code;
    // the Rust meter's mfr read below proves the bus the same way.)

    // --- r121: buzzer on PA8 (pin 29, user-identified) ---
    let mut buzzer = unsafe { buzzer::Buzzer::new() };

    // --- r111/r126: LCD + W25Q128 flash share SPI2 (each has its own
    // chip-select). Lcd::new() performs the SWJTAG remap (value 100: full
    // SWJ disabled — PA13/PA14 join the GPIO set; flashing is unaffected,
    // it uses the BOOT0-high USB DFU), so it must come before the flash
    // CS claim (PA13) and the button pins.
    let spi = unsafe {
        embassy_at32::spi::Spi::new_spi2(
            embassy_at32::spi::Mode::Mode0,
            embassy_at32::spi::Divider::Div4,
        )
    };
    let mut lcd = unsafe { lcd::Lcd::new(spi) };
    let mut flash = unsafe { flash::Flash::new(spi) };
    // r218: the settings store — loads the stored dim timeout (or the
    // 1-minute default) from the external flash's first 20 sectors.
    let (mut store, _stored) = settings::open(&mut flash);
    // r233/r238 FIX: the boot-chosen passthrough spawns the receive-only
    // SNIFFER instead of the sink session (the r226 settings row's own
    // contract). r264: the dispatch moved here, after settings::open —
    // before it PASSTHROUGH always read its OFF default. Holding BACK
    // while plugging in skips passthrough for this boot (the escape if
    // the sniffer ever leaves the VBUS-powered meter power-cycling).
    // r284: a sink boot for a stored target opens that target's page
    // (the page whose OK armed it), not POWER.
    let mut boot_screen: Option<(Screen, u16)> = None;
    {
        let btns = buttons::Buttons::new();
        Timer::after_millis(2).await; // internal pull-up settle
        let skip = btns.held(buttons::BACK);
        // r289: the PD-ACTIVE modal's OK stored a TRIGGER-page boot just
        // before it rebooted out of the PD contract: clear it FIRST (a
        // boot that dies comes back on POWER, never looping), restore the
        // page's target and open that page. The PD task below is the
        // plain listener (boot_target() never decodes this kind), so no
        // contract is made and the legacy trigger can run; nothing fires
        // until the user's OK.
        if let Some((row, mv)) = settings::boot_trigger() {
            settings::save_boot(&mut flash, &mut store, 0);
            if let Some(&protocol) = trigger_core::menu::Protocol::ALL.get(usize::from(row)) {
                restore_legacy_target(protocol, mv);
                boot_screen = Some((crate::ui::protocol_screen(protocol), mv));
            }
            let mut d = [0u8; 48];
            let mut n = 0;
            for &b in b"[ui] boot: trigger page row=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(row));
            for &b in b" mv=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(mv));
            for &b in b"\r\n" {
                d[n] = b;
                n += 1;
            }
            say(&d[..n]);
        }
        if settings::passthrough() && !skip {
            spawner.spawn(pd_task::sniff_task().expect("one pd sniffer task"));
            // r287: let the sniffer run NOW. A spawned task only runs at
            // main's next await, which used to be inside the LCD init
            // (~600 ms in): the CC pull-downs stayed on that long. Yield
            // until its first attempt is done (Rd released, or restored
            // on a failure), before the flash recovery and the LCD init.
            // BACK held at plug-in (above) still skips all of this.
            let wait_from = embassy_time::Instant::now();
            let mut timed_out = false;
            while !pd_task::SNIFF_FIRST.load(Ordering::Acquire) {
                if wait_from.elapsed().as_millis() >= 300 {
                    timed_out = true;
                    break;
                }
                Timer::after_millis(1).await;
            }
            let mut d = [0u8; 64];
            let mut n = 0;
            let head: &[u8] = if timed_out {
                b"[pd] sniff first attempt wait TIMEOUT t="
            } else {
                b"[pd] sniff first attempt seen t="
            };
            for &b in head {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, embassy_time::Instant::now().as_millis() as u32);
            for &b in b" waited=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, wait_from.elapsed().as_millis() as u32);
            for &b in b"\r\n" {
                d[n] = b;
                n += 1;
            }
            say(&d[..n]);
        } else {
            if settings::passthrough() {
                say(b"[pd] BACK held: passthrough skipped\r\n");
            }
            if let Some((kind, mv)) = settings::boot_target() {
                // r283: a PD page's OK stored this target just before its
                // Hard Reset powered the meter off. Contract it at boot
                // (the pre-r282 sink boot) and clear it FIRST, so a boot
                // that dies again comes back listening, never looping.
                settings::save_boot(&mut flash, &mut store, 0);
                pd_task::DESIRED_MV.store(mv, Ordering::Relaxed);
                match kind {
                    1 => {
                        // 0 mA = the PPS range's maximum.
                        pd_task::commit_pps(mv, 0);
                    }
                    2 => pd_task::commit_avs(mv),
                    _ => pd_task::commit_desired(),
                }
                let mut d = [0u8; 48];
                let mut n = 0;
                for &b in b"[pd] sink boot: stored target k=" {
                    d[n] = b;
                    n += 1;
                }
                n = push_dec(&mut d, n, u32::from(kind));
                for &b in b" mv=" {
                    d[n] = b;
                    n += 1;
                }
                n = push_dec(&mut d, n, u32::from(mv));
                for &b in b"\r\n" {
                    d[n] = b;
                    n += 1;
                }
                say(&d[..n]);
                boot_screen = Some((
                    match kind {
                        1 => Screen::Pd,
                        2 => Screen::Avs,
                        _ => Screen::Profiles,
                    },
                    mv,
                ));
                spawner.spawn(pd_task::sink_boot().expect("one pd task"));
            } else {
                spawner.spawn(pd_task::run().expect("one pd task"));
            }
        }
    }
    // r226: the energy journal — prepare the pair, recover the newest
    // checkpoint read-only, and start the tracker from it (kws-x1
    // main.rs:1052). The journal keeps only cursor state; the flash is
    // passed per save.
    // r239: the offline recorder's boot recovery — reads the rec meta,
    // scans the write cursor, auto-resumes an interrupted log.
    rec::recover(&mut flash);
    let mut energy_journal = match settings::prepare_energy(&mut flash) {
        settings_core::energy_store::Preparation::Ready => {
            say(b"[en] pair ready
");
            settings::open_energy(&mut flash)
        }
        _ => {
            say(b"[en] prepare FAIL
");
            None
        }
    };
    let mut energy = settings_core::energy::Tracker::new(
        energy_journal
            .as_ref()
            .map(|s| s.totals())
            .unwrap_or_default(),
    );
    let mut energy_save_ok = energy_journal.is_some();
    let mut next_energy_save: Option<u64> = None;
    // r239: the recorder's next-due instant (the meter block's cadence
    // drives it; None = not recording).
    let mut next_rec_at: Option<u64> = None;
    // r227: the graph's per-second history (RAM only, kws-x1
    // main.rs:1084 — no flash wear, a restart clears it).
    let mut power_history = settings_core::power_history::History::default();
    if let Some(t) = energy_journal.as_ref().map(|s| s.totals()) {
        let mut d = [0u8; 64];
        let mut n = 0;
        for &b in b"[en] loaded mah=" {
            d[n] = b;
            n += 1;
        }
        n = push_dec(&mut d, n, t.milliamp_hours() as u32);
        for &b in b" mwh=" {
            d[n] = b;
            n += 1;
        }
        n = push_dec(&mut d, n, t.milliwatt_hours() as u32);
        for &b in b"
" {
            d[n] = b;
            n += 1;
        }
        say(&d[..n]);
    }
    lcd.init().await;
    say(b"[lcd] init done, drawing bars\r\n");
    lcd.test_pattern().await;
    say(b"[lcd] pattern drawn\r\n");
    // r121: boot beep — audible confirmation of the PA8 buzzer (pin 29).
    // r138: dwell cut 1500 -> 300 ms; the loop (and so the boot-log flush)
    // starts that much sooner, and ui.enter below redraws anyway.
    buzzer.buzz(500, 30);
    Timer::after_millis(300).await;

    // --- the meter leases the shared I2C1 bus per read (r113) ---
    use embedded_hal_async::i2c::Operation;
    use embedded_hal_async::i2c::I2c as _;

    async fn tpa_write(bus: &mut embassy_at32::i2c::I2c, reg: u8, val: u16) -> Result<(), embassy_at32::i2c::Error> {
        let mut wr = [reg, (val >> 8) as u8, val as u8];
        bus.transaction(0x40, &mut [Operation::Write(&mut wr)]).await
    }
    async fn tpa_read(bus: &mut embassy_at32::i2c::I2c, reg: u8) -> Result<u16, embassy_at32::i2c::Error> {
        let mut reg_buf = [reg];
        let mut buf = [0u8; 2];
        bus.transaction(
            0x40,
            &mut [Operation::Write(&mut reg_buf), Operation::Read(&mut buf)],
        )
        .await?;
        Ok(((buf[0] as u16) << 8) | buf[1] as u16)
    }

    // Identify + configure the TPA626 (INA226 protocol).
    {
        let mut guard = pd_task::BUS.lock().await;
        if guard.0.as_mut().is_none() {
            say(b"[meter] no i2c bus\r\n");
        }
        if let Some(bus) = guard.0.as_mut() {
            match tpa_read(bus, 0xFE).await {
                Ok(0x5549) => say(b"[meter] rust i2c OK mfr=5549\r\n"),
                Ok(v) => {
                    let mut d = [0u8; 96];
                    let mut n = 0;
                    for &b in b"[meter] rust i2c mfr ODD=" {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_hex8(&mut d, n, v as u32);
                    d[n] = 13;
                    d[n + 1] = 10;
                    say(&d[..n + 2]);
                }
                Err(_) => say(b"[meter] rust i2c read FAIL\r\n"),
            }
            let _ = tpa_write(bus, 0x00, 0x4897).await; // AVG=64, cont
            // r221b: CAL=2048 — see the PC-link write above; the register
            // spans +/-8.19 A through the confirmed 10 mOhm (0-7 A range).
            let cal: u16 = (5_120_000u32 / 2500u32) as u16; // 10 mOhm, 250 uA LSB
            let _ = tpa_write(bus, 0x05, cal).await;
        }
    }
    say(b"[meter] rust tpa configured\r\n");

    // --- r123: KXTJ3 accelerometer for the screen-flip detection ---
    let accel_ok = {
        let mut guard = pd_task::BUS.lock().await;
        match guard.0.as_mut() {
            Some(bus) => kxtj3::init(bus).await,
            None => false,
        }
    };
    // Boot gravity calibration: the tester rests however it rests; a
    // 180-degree flip reverses every axis's sign against this.
    let mut gravity0 = kxtj3::Gravity { x: 0, y: 0, z: 0 };
    if accel_ok {
        let mut guard = pd_task::BUS.lock().await;
        if let Some(bus) = guard.0.as_mut() {
            for _ in 0..16 {
                if let Ok(g) = kxtj3::read(bus).await {
                    gravity0.x += g.x / 16;
                    gravity0.y += g.y / 16;
                    gravity0.z += g.z / 16;
                }
                Timer::after_millis(25).await;
            }
        }
        let mut d = [0u8; 80];
        let mut n = 0;
        for &b in b"[accel] kxtj3 ok g0=" {
            d[n] = b;
            n += 1;
        }
        for v in [gravity0.x, gravity0.y, gravity0.z] {
            let u = v as u16;
            d[n] = b' ';
            n += 1;
            n = push_hex8(&mut d, n, u32::from(u >> 8));
            n = push_hex8(&mut d, n, u32::from(u & 0xFF));
        }
        d[n] = b'\r';
        d[n + 1] = b'\n';
        n += 2;
        say(&d[..n]);
    } else {
        say(b"[accel] kxtj3 FAIL\r\n");
    }

    // --- UI: POWER + PD screens; buttons navigate (r70) ---
    // Buttons: to-GND switches, internal pull-ups latched at init
    // (README pin map: LEFT=PA15, OK=PB4, BACK=PB9, RIGHT=PB8).
    let mut btns = buttons::Buttons::new();
    let mut sender = Sender::new();
    let mut ui = Ui::new();
    // r256: show the right way up from the first frame — the orientation
    // is absolute now, so a tester powered up upside down starts flipped.
    let boot_flipped = accel_ok && gravity0.upside_down() == Some(true);
    if boot_flipped {
        lcd.set_inverted(true).await;
    }
    match boot_screen {
        Some((screen, mv)) => {
            ui.enter(&mut lcd, screen).await;
            // The page's own editor value is the stored target (enter()
            // seeds from caps, which this early boot has not heard yet).
            // r286: and the page opens in its edit state, on that value.
            match screen {
                Screen::Pd => {
                    ui.pps_mv = mv;
                    ui.pps_focus = Some(crate::ui::PpsFocus::Volts);
                }
                Screen::Avs => {
                    ui.avs_mv = mv;
                    ui.avs_focus = true;
                }
                // r289: a legacy page after the PD-ACTIVE reboot: its row
                // in the picker, the page in target selection on the
                // restored target (OK requests it; nothing auto-fires).
                Screen::Qc | Screen::Qc3 | Screen::Afc | Screen::Fcp | Screen::Scp => {
                    if let Some(protocol) = crate::ui::protocol_of(screen) {
                        ui.trig_sel = protocol;
                    }
                    ui.selecting = true;
                }
                _ => {
                    ui.profiles_edit = true;
                    ui.profiles_sel = 0;
                    ui.profiles_boot_mv = mv;
                }
            }
            ui.draw_hint(&mut lcd).await;
        }
        None => ui.enter(&mut lcd, Screen::Power).await,
    }

    // r102: EXINT lines. Buttons keep their pull-ups (Buttons::new) and
    // gain edge interrupts (both edges — the loop level-debounces as
    // before, but a press now WAKES it). PC13 = the user-traced FUSB302
    // INT_N: open-drain, so an internal pull-up, falling edge.
    let _btn_exti_left = unsafe {
        embassy_at32::exti::ExtiInput::new(
            embassy_at32::gpio::Port::A,
            15,
            embassy_at32::exti::Trigger::Both,
        )
    }
    .expect("PA15 exti");
    let _btn_exti_ok = unsafe {
        embassy_at32::exti::ExtiInput::new(
            embassy_at32::gpio::Port::B,
            4,
            embassy_at32::exti::Trigger::Both,
        )
    }
    .expect("PB4 exti");
    let _btn_exti_back = unsafe {
        embassy_at32::exti::ExtiInput::new(
            embassy_at32::gpio::Port::B,
            9,
            embassy_at32::exti::Trigger::Both,
        )
    }
    .expect("PB9 exti");
    let _btn_exti_right = unsafe {
        embassy_at32::exti::ExtiInput::new(
            embassy_at32::gpio::Port::B,
            8,
            embassy_at32::exti::Trigger::Both,
        )
    }
    .expect("PB8 exti");
    // PC13 (FUSB302 INT_N) was claimed and EXINT15_10 unmasked before the
    // PD task spawned (r138); here the button lines join their IRQs.
    unsafe {
        use embassy_at32::pac::at32f403a::interrupt;
        cortex_m::peripheral::NVIC::unmask(interrupt::EXINT4);
        cortex_m::peripheral::NVIC::unmask(interrupt::EXINT9_5);
    }

    // r113: PD runs in its own task on the vendored fusb302-pd stack.
    // The main loop only raises the START signal (OK on the PD screen),
    // keeps the pressed-button bitmask current (BACK stops the session),
    // and renders pd_task::VIEW.

    let mut tick: u32 = 0;
    // r281: the meter's next due time (boot millis). The meter used to
    // run on every 20th loop PASS, assumed to be 10 ms each; a pass is
    // 10 ms of waiting PLUS its body, so on the heavy screens (RIPPLE's
    // ~3700-fill redraws, GRAPH's ~800) 20 passes took well over a
    // second and whole seconds went without a reading — stored as gaps
    // in the graph history (the striped stretches).
    let mut next_meter_ms: u32 = 0;
    // r199: the ripple capture stream — the task publishes, this loop
    // consumes (kws-x1 main.rs:1066-1069's receiver + held reading).
    let mut ripple_updates = ripple::RIPPLE.anon_receiver();
    let mut ripple_reading: Option<ripple_core::ripple::Reading> = None;
    // r221: the calibration wizard's raw-reading window (kws-x1's
    // Average, fed by the meter read below; the wizard's OK steps take
    // its mean) and the held-button repeat state for the entry steps
    // (button bit, direction, next-repeat ms).
    let mut cal_average = settings_core::calibration::Average::default();
    let mut cal_repeat: Option<(u8, i16, u32)> = None;
    // r235: the PPS editors' held-button repeat (kws-x1's PPS_MV/A_REPEAT):
    // (button bit, dir, volts?, next-repeat ms).
    let mut pps_repeat: Option<(u8, i16, bool, u32)> = None;
    // r261: the AVS editor's held-button repeat (kws-x1's AVS_MV_REPEAT,
    // 500 mV): (button bit, dir, next-repeat ms).
    let mut avs_repeat: Option<(u8, i16, u32)> = None;
    // LEXT probe: enable the 32.768 kHz crystal oscillator on PC14/PC15
    // and wait for its stable flag. If the board has the RTC crystal
    // footprint populated, lextstblf sets within a second; with nothing
    // fitted it never does.
    let lext_ok = {
        let crm = unsafe { embassy_at32::pac::at32f403a::CRM::steal() };
        let pwc = unsafe { embassy_at32::pac::at32f403a::PWC::steal() };
        // r126: BPDC sits in the battery-backed domain — writes are
        // ignored until the PWC clock is on and PWC.CTRL.BPWEN is set
        // (vendor pwc_battery_powered_domain_access). The r86 probe
        // skipped this, so LEXTEN never actually set.
        crm.apb1en().modify(|_, w| w.pwc().bit(true));
        pwc.ctrl().modify(|_, w| w.bpwen().set_bit());
        crm.bpdc().modify(|_, w| w.lexten().set_bit());
        let mut ok = false;
        for _ in 0..2000 {
            // The stable flag lives in BPDC.LEXTSTBL (bit 1); the
            // CLKINT.LEXTSTBLF polled before is the interrupt flag and
            // only sets with its interrupt enable on — a false negative
            // in every round since r86.
            if crm.bpdc().read().lextstbl().bit() {
                ok = true;
                break;
            }
            cortex_m::asm::delay(192000); // ~1 ms at 192 MHz
        }
        ok
    };

    // Reset-cause flags (CRM CTRLSTS bits 26..=31, sticky until cleared):
    // 0x01 pin, 0x02 POR/LVR, 0x04 software, 0x08 WDT, 0x10 WWT, 0x20 LP.
    let rst_flags = {
        let crm = unsafe { embassy_at32::pac::at32f403a::CRM::steal() };
        let flags = ((crm.ctrlsts().read().bits() >> 26) & 0x3F) as u8;
        // Clear the flags so the NEXT boot reports only its own fresh
        // cause (the bits are sticky and would otherwise accumulate).
        crm.ctrlsts().write(|w| {
            w.licken().set_bit(); // keep the LSI enabled as before
            w.rstfc().set_bit()  // clear all reset-cause flags
        });
        flags
    };
    // r249: the boot-time draw_rst overlay ("rst=NN" in the title bar —
    // a reboot-loop debug aid) removed at the user's request; the same
    // value goes to the console boot log right below.
    {
        let mut d = [0u8; 64];
        let mut n = 0;
        for &b in b"[boot] rst=" {
            d[n] = b;
            n += 1;
        }
        const HEX: &[u8; 16] = b"0123456789abcdef";
        d[n] = HEX[(rst_flags >> 4) as usize];
        d[n + 1] = HEX[(rst_flags & 0xF) as usize];
        n += 2;
        for &b in b" loop start lext=" {
            d[n] = b;
            n += 1;
        }
        d[n] = b'0' + lext_ok as u8;
        n += 1;
        d[n] = b'\r';
        d[n + 1] = b'\n';
        sender.push(&d[..n + 2]);
        // r164: what the PREVIOUS boot was doing when it vanished (the
        // battery-domain stage cookie; see dbg_stage for the IDs).
        // r187: the whole BPR picture in one line — stage (DT0), the
        // counter as written AND as read back (DT1), and the raw
        // bootloader-request cookie (DT2). Which link of the handshake
        // fails is visible here in a single boot.
        let last = dbg_last_stage();
        let (boots, dt1_rb) = dbg_boot_count();
        let dt2 = dbg_dt(2);
        let mut d = [0u8; 64];
        let mut n = 0;
        for &b in b"[boot] last stage=" {
            d[n] = b;
            n += 1;
        }
        n = push_dec(&mut d, n, u32::from(last));
        for &b in b" boots=" {
            d[n] = b;
            n += 1;
        }
        n = push_dec(&mut d, n, u32::from(boots));
        for &b in b" dt1rb=" {
            d[n] = b;
            n += 1;
        }
        d[n] = HEX[((dt1_rb >> 12) & 0xF) as usize];
        d[n + 1] = HEX[((dt1_rb >> 8) & 0xF) as usize];
        d[n + 2] = HEX[((dt1_rb >> 4) & 0xF) as usize];
        d[n + 3] = HEX[(dt1_rb & 0xF) as usize];
        n += 4;
        for &b in b" dt2=" {
            d[n] = b;
            n += 1;
        }
        d[n] = HEX[((dt2 >> 12) & 0xF) as usize];
        d[n + 1] = HEX[((dt2 >> 8) & 0xF) as usize];
        d[n + 2] = HEX[((dt2 >> 4) & 0xF) as usize];
        d[n + 3] = HEX[(dt2 & 0xF) as usize];
        n += 4;
        d[n] = b'\r';
        d[n + 1] = b'\n';
        sender.push(&d[..n + 2]);
        dbg_stage(1);
    }

    // One-time ISR proof per EXINT line (the buttons double as the
    // interrupt canary; line 13 = the FUSB302 INT_N).
    let mut isr_seen = [false; 16];
    // USB command line buffer (r130): PuTTY keys arrive one packet at a
    // time; commands run on Enter (CR/LF). r185: 12 bytes fit only the
    // old one-letter commands — 'run-bootloader' is 14 and its tail was
    // silently dropped (the echo showed 'run-bootload' and the match
    // failed), so the buffer grows with it.
    let mut cmd_buf = [0u8; 24];
    let mut cmd_len = 0;
    // Screen orientation (r122): the APPLIED state and the detector's
    // settled state (r125: the hold tracks the detected state, so the
    // un-flip can fire too — r124 only ever flipped once).
    let mut flipped = boot_flipped;
    let mut last_seen = boot_flipped;
    let mut flip_hold: u32 = 0;
    // Held-button bitmask for the PD session's stop gate (persists across
    // loop iterations; r114 reset it every pass, breaking BACK-stop).
    let mut held: u8 = 0;
    // r289: set by the PD-ACTIVE modal's OK — the main loop's reboot
    // fallback deadline (boot-relative millis).
    let mut pd_reboot_at: Option<u32> = None;

    loop {
        // Wake on ANY EXTI edge (buttons, FUSB302 INT_N) or every 10 ms
        // as the fallback cadence. The ISR latches line bits and rings
        // the doorbell; nothing is lost when several edges coalesce.
        MAIN_STAGE.store(1, Ordering::Relaxed); // stall watch: doorbell
        let _ = with_timeout(Duration::from_millis(10), DOORBELL.wait()).await;
        let events = EXTI_LATCH.swap(0, Ordering::AcqRel);
        MAIN_STAGE.store(2, Ordering::Relaxed); // loop body
        MAIN_SEQ.fetch_add(1, Ordering::Relaxed);
        tick = tick.wrapping_add(1);
        // r216: this pass's boot-relative millis (idle-dim timestamping).
        let now_ms = embassy_time::Instant::now().as_millis() as u32;

        for line in [4u8, 8, 9, 13, 15] {
            if !isr_seen[line as usize] && events & (1u32 << line) != 0 {
                isr_seen[line as usize] = true;
                let mut d = [0u8; 32];
                let mut n = 0;
                for &b in b"[exti] isr line=" {
                    d[n] = b;
                    n += 1;
                }
                n = push_dec(&mut d, n, line as u32);
                for &b in b" ok\r\n" {
                    d[n] = b;
                    n += 1;
                }
                sender.push(&d[..n]);
            }
        }
        if events & (1u32 << 13) != 0 {
            INT_COUNT.fetch_add(1, Ordering::Relaxed);
        }

        // r113: the PD screen renders the engine view; the session runs
        // in its own task on the shared bus. r172: gated on BUSY, not
        // SESSION_ACTIVE — a persistent contract keeps SESSION_ACTIVE true
        // forever, which starved this screen of every redraw (the r171
        // 'PPS screen was empty'). BUSY clears at PS_RDY: the transmit
        // chain is idle from there on, so the ~230 ms draw is safe.
        if ui.screen == Screen::Pd && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_pd(&mut lcd, &pd_task::VIEW).await;
        }
        // r229: the PD PROFILES screen — same gate (the rows are cheap;
        // the identity gate inside redraws on edit/sel/caps/contract).
        if ui.screen == Screen::Profiles && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_profiles(&mut lcd).await;
        }

        // r233: the PD SNIFF screen — same gate (the rows come from the
        // pd_task's sniffer log; the identity gates the redraw).
        if ui.screen == Screen::Sniff && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_sniff(&mut lcd).await;
        }

        // r238: the CABLE screen — same gate, and it MATTERS here: the
        // BUSY flag is up for the whole SOP' inspection window (the
        // control closure arms it), so a ~230 ms draw can never stall
        // the e-marker exchanges (the r160/r176 answer-window rule).
        if ui.screen == Screen::Cable && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_cable(&mut lcd).await;
        }

        // r239: the REC screen — same gate; CLEAR's per-tick sector
        // erase also runs here, off a PD exchange (one erase per loop
        // tick keeps the UI live; a 60-400 ms erase must never land
        // inside an answer window).
        if rec::state() == rec::CLEARING
            && !pd_task::BUSY.load(Ordering::Relaxed)
        {
            rec::clear_step(&mut flash);
        }
        if ui.screen == Screen::Rec && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_rec(&mut lcd).await;
        }

        // r189: the QC screen draws under the same BUSY gate (the QC
        // task's own blocking work is microseconds-scale ADC reads).
        if ui.screen == Screen::Qc && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_qc(&mut lcd).await;
        }
        // r196: the QC3 screen — same gate (the task's blocking work is
        // µs-scale ADC reads plus 1 ms pulses).
        if ui.screen == Screen::Qc3 && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_qc3(&mut lcd).await;
        }
        // r198: the AFC screen — same gate.
        if ui.screen == Screen::Afc && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_afc(&mut lcd).await;
        }
        // r269: the Huawei FCP / SCP screens - same gate.
        if ui.screen == Screen::Fcp && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_fcp(&mut lcd).await;
        }
        if ui.screen == Screen::Scp && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_scp(&mut lcd).await;
        }
        // r261: the TRIGGER picker and the AVS page - same gate (the
        // picker's identity redraws on cursor/status change only).
        if ui.screen == Screen::Trigger && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_trigger(&mut lcd).await;
        }
        if ui.screen == Screen::Avs && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_avs(&mut lcd, &pd_task::VIEW).await;
        }
        // r199: the ripple screen — same BUSY gate (the capture itself
        // is DMA-driven and needs no executor; only the draw blocks).
        if ui.screen == Screen::Ripple && !pd_task::BUSY.load(Ordering::Relaxed) {            // kws-x1 main.rs:1282-1286: take the latest capture unless
            // held (the task stops publishing while held anyway).
            // r228: a fresh capture gates the graphical redraw (~500
            // fills at the capture rate, not per loop tick).
            let mut fresh = false;
            if let Some(update) = ripple_updates.try_changed() {
                if !ui.ripple_hold {
                    ripple_reading = update;
                    fresh = true;
                }
            }
            let reference = Some(ripple::REFERENCE.load(Ordering::Relaxed));
            ui.draw_ripple(&mut lcd, ripple_reading.as_ref(), reference, fresh)
                .await;
        }

        // r226: the energy screen — same BUSY gate (the totals come
        // from this loop's tracker).
        if ui.screen == Screen::Energy && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_energy(&mut lcd, energy.totals, energy_save_ok).await;
        }

        // r227: the graph screen — same gate (the plot redraws per
        // second-average; ~600 fills is well within the 200 ms budget).
        if ui.screen == Screen::Graph && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_graph(&mut lcd, &power_history).await;
        }

        // r218: the settings screen — same BUSY gate (only the draw
        // blocks; the save on OK does its own bounded blocking).
        if ui.screen == Screen::Settings && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_settings(&mut lcd).await;
        }

        // r221: the calibration screen — same gate (the body redraws on
        // wizard-identity change, the live rows on fresh meter reads;
        // both self-cache inside draw_cal).
        if ui.screen == Screen::Cal && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_cal(&mut lcd).await;
        }

        // r289: the PD-ACTIVE child window draws once, off a PD exchange
        // (the BUSY gate every body draw keeps); after its OK, the reboot
        // fallback: the PD task resets right after its Hard Reset, but a
        // session that never reaches it must not leave the meter waiting.
        if ui.pd_modal && !ui.pd_modal_drawn && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.pd_modal_drawn = true;
            ui.draw_pd_modal(&mut lcd).await;
            ui.draw_hint(&mut lcd).await;
        }
        if let Some(at) = pd_reboot_at
            && (now_ms.wrapping_sub(at) as i32) >= 0
        {
            send_direct(b"[ui] pd reboot fallback\r\n");
            cortex_m::asm::delay(192_000 * 50); // ~50 ms CDC drain
            cortex_m::peripheral::SCB::sys_reset();
        }

        // r225: console 'x' — advance one screen forward (the remote
        // navigation the screenshot workflow drives: 'x' then 'shot').
        if NEXT_SCREEN.swap(false, Ordering::Relaxed) {
            ui.enter(&mut lcd, crate::ui::next_screen(ui.screen, 1)).await;
            sender.push(b"[ui] advanced\r\n");
        }
        // r261: console 'T' / 'T<row>' - the picker or a protocol page.
        match OPEN_TRIGGER.swap(0xFF, Ordering::Relaxed) {
            0xFF => {}
            0xFE => {
                ui.trig_pick = false;
                ui.enter(&mut lcd, Screen::Trigger).await;
                sender.push(b"[ui] trigger\r\n");
            }
            row => {
                if let Some(&protocol) =
                    trigger_core::menu::Protocol::ALL.get(usize::from(row))
                {
                    ui.trig_sel = protocol;
                    ui.enter(&mut lcd, crate::ui::protocol_screen(protocol)).await;
                    sender.push(b"[ui] trigger page\r\n");
                }
            }
        }

        // r253: console 'bt' — flip the button click and save it: the
        // same save the SET screen's OK runs, every stored field passed
        // through unchanged so only the settings word appends. An open
        // SET screen picks the new value up.
        if TONE_TOGGLE_ARMED.swap(false, Ordering::Relaxed) {
            let muted = !settings::tone_muted();
            settings::save(
                &mut flash,
                &mut store,
                settings::DIM_MINUTES.load(Ordering::Relaxed),
                settings::ENERGY_IDX.load(Ordering::Relaxed),
                settings::PASSTHROUGH.load(Ordering::Relaxed),
                settings::REC_IDX.load(Ordering::Relaxed),
                muted,
                settings::applied(),
            );
            settings::log_tone();
            if ui.screen == Screen::Settings {
                ui.set_tone_muted = settings::tone_muted();
                ui.set_drawn = -1;
            }
        }
        // r287: console 'pp' — flip PD PASS and save (the 'bt' pattern).
        if PASS_TOGGLE_ARMED.swap(false, Ordering::Relaxed) {
            let pass = !settings::PASSTHROUGH.load(Ordering::Relaxed);
            settings::save(
                &mut flash,
                &mut store,
                settings::DIM_MINUTES.load(Ordering::Relaxed),
                settings::ENERGY_IDX.load(Ordering::Relaxed),
                pass,
                settings::REC_IDX.load(Ordering::Relaxed),
                settings::tone_muted(),
                settings::applied(),
            );
            sender.push(if settings::PASSTHROUGH.load(Ordering::Relaxed) {
                b"[set] pd pass=ON (next boot)\r\n"
            } else {
                b"[set] pd pass=OFF (next boot)\r\n"
            });
            if ui.screen == Screen::Settings {
                ui.set_passthrough = settings::PASSTHROUGH.load(Ordering::Relaxed);
                ui.set_drawn = -1;
            }
        }

        // r223: console 'shot' — force a full repaint of the CURRENT
        // screen with the LCD's capture sink armed: every draw primitive
        // streams to the console (tools/fnb58-shot.py replays them into
        // a PNG). force_repaint() resets only the draw caches, so a shot
        // never exits a selection mode or abandons the calibration
        // wizard; the chrome comes from draw_chrome. The capture runs
        // with the real SPI writes too, so the panel keeps matching the
        // captured image. Refused during a PD exchange (the draws block
        // the executor exactly like the gates allow them otherwise).
        if SHOT_ARMED.swap(false, Ordering::Relaxed) {
            if pd_task::BUSY.load(Ordering::Relaxed) {
                sender.push(b"[shot] refused: pd busy\r\n");
            } else {
                ui.force_repaint();
                lcd.capture = true;
                lcd.capture_n = 0;
                lcd.fill(0x0000).await; // BLACK (ui.rs's palette const)
                ui.draw_chrome(&mut lcd, ui.screen).await;
                match ui.screen {
                    Screen::Power => {
                        // The meter block's exact conversion (r221), from
                        // the published raw registers.
                        let cal = settings::applied();
                        let bus = qc_task::METER_BUS_RAW.load(Ordering::Relaxed);
                        let cur = qc_task::METER_CUR_RAW.load(Ordering::Relaxed);
                        let mv = cal.millivolts(bus);
                        let ua = cal.milliamps(cur);
                        let mw = ((mv as i64 * ua as i64) / 1000) as i32;
                        ui.draw_power(&mut lcd, mv, ua, mw).await;
                    }
                    Screen::Energy => ui.draw_energy(&mut lcd, energy.totals, energy_save_ok).await,
                    Screen::Graph => ui.draw_graph(&mut lcd, &power_history).await,
                    Screen::Pd => ui.draw_pd(&mut lcd, &pd_task::VIEW).await,
                    Screen::Sniff => ui.draw_sniff(&mut lcd).await,
                    Screen::Rec => ui.draw_rec(&mut lcd).await,
                    Screen::Cable => ui.draw_cable(&mut lcd).await,
                    Screen::Profiles => ui.draw_profiles(&mut lcd).await,
                    Screen::Qc => ui.draw_qc(&mut lcd).await,
                    Screen::Qc3 => ui.draw_qc3(&mut lcd).await,
                    Screen::Afc => ui.draw_afc(&mut lcd).await,
                    Screen::Fcp => ui.draw_fcp(&mut lcd).await,
                    Screen::Scp => ui.draw_scp(&mut lcd).await,
                    Screen::Trigger => ui.draw_trigger(&mut lcd).await,
                    Screen::Avs => ui.draw_avs(&mut lcd, &pd_task::VIEW).await,
                    Screen::Ripple => {
                        let reference = Some(ripple::REFERENCE.load(Ordering::Relaxed));
                        // fresh=true: the shot forces the plot redraw.
                        ui.draw_ripple(&mut lcd, ripple_reading.as_ref(), reference, true)
                            .await;
                    }
                    Screen::Settings => ui.draw_settings(&mut lcd).await,
                    Screen::Cal => ui.draw_cal(&mut lcd).await,
                }
                // r289: the PD-ACTIVE child window stays on top.
                if ui.pd_modal {
                    ui.draw_pd_modal(&mut lcd).await;
                    ui.draw_hint(&mut lcd).await;
                }
                lcd.capture = false;
                let mut d = [0u8; 32];
                let mut n = 0;
                for &b in b"[shot] done n=" {
                    d[n] = b;
                    n += 1;
                }
                n = push_dec(&mut d, n, lcd.capture_n);
                for &b in b"\r\n" {
                    d[n] = b;
                    n += 1;
                }
                sender.push(&d[..n]);
            }
        }

        // r235: the PPS editors' held-button repeat — ±100 mV / ±250 mA
        // every 150 ms after a 500 ms delay (kws-x1's repeat steps).
        if let Some((bit, dir, volts, next_ms)) = pps_repeat {
            if ui.screen != Screen::Pd || held & bit == 0 {
                pps_repeat = None;
            } else if (now_ms.wrapping_sub(next_ms) as i32) >= 0 {
                ui.pps_step(volts, dir, if volts { 100 } else { 250 });
                pps_repeat = Some((bit, dir, volts, now_ms.wrapping_add(150)));
            }
        }
        // r261: the AVS editor's held repeat - 500 mV every 150 ms after
        // a 500 ms delay.
        if let Some((bit, dir, next_ms)) = avs_repeat {
            if ui.screen != Screen::Avs || !ui.avs_focus || held & bit == 0 {
                avs_repeat = None;
            } else if (now_ms.wrapping_sub(next_ms) as i32) >= 0 {
                ui.avs_step(i32::from(dir) * i32::from(trigger_core::avs::REPEAT_MV));
                avs_repeat = Some((bit, dir, now_ms.wrapping_add(150)));
            }
        }

        // r221: the calibration entry's held-button repeat — the FNB58
        // has no button-repeat of its own, so the main loop supplies
        // kws-x1's ENTRY_REPEAT: while the adjusted button stays held,
        // ±10 (one display decade) every 150 ms after a 500 ms delay.
        if let Some((bit, dir, next_ms)) = cal_repeat {
            if ui.screen != Screen::Cal || held & bit == 0 {
                cal_repeat = None;
            } else if (now_ms.wrapping_sub(next_ms) as i32) >= 0 {
                ui.cal_wizard.step(dir > 0, true);
                cal_repeat = Some((bit, dir, now_ms.wrapping_add(150)));
            }
        }

        // Buttons: debounced active-low (50 ms at this cadence); events
        // to the console queue, presses drive the UI screens.
        while let Some((i, down)) = btns.poll() {
            let name = buttons::Buttons::name(i);
            let mut line = [0u8; 64];
            let mut w = 0;
            for &b in b"[btn] " {
                line[w] = b;
                w += 1;
            }
            if down {
                line[w..w + name.len()].copy_from_slice(name);
                w += name.len();
            }
            for &b in if down { &b" down\r\n"[..] } else { &b" up\r\n"[..] } {
                line[w] = b;
                w += 1;
            }
            sender.push(&line[..w]);

            if down {
                held |= 1 << i;
                // r216: any press is activity — wake the dimmed screen.
                BL_LAST_ACTIVITY.store(now_ms, Ordering::Relaxed);
                if BL_DIMMED.swap(false, Ordering::Relaxed) {
                    backlight::set_percent(100);
                    sender.push(b"[bl] wake\r\n");
                }
                // Click feedback: 500 Hz for 30 ms (r122, user-tuned).
                // r176: NOT while a PD exchange is in flight — the buzz is
                // a 30 ms busy-wait that blacks out the PD task's answer
                // window (the same class as the r160 draw starvation).
                // r253: off when the SET screen's BUTTON TONE row muted it.
                if !settings::tone_muted() && !pd_task::BUSY.load(Ordering::Relaxed) {
                    buzzer.buzz(500, 30);
                }
            } else {
                held &= !(1 << i);
            }
            if !down {
                continue;
            }
            // r289: the PD-ACTIVE child window owns the buttons. OK = store
            // the TRIGGER-page boot and reboot out of the contract; BACK =
            // close it, the page back exactly as before its OK (still in
            // target selection). LEFT/RIGHT do nothing; after the OK every
            // press is ignored until the reset.
            if ui.pd_modal {
                if pd_reboot_at.is_some() {
                    continue;
                }
                match i {
                    buttons::OK => {
                        if let Some(protocol) = crate::ui::protocol_of(ui.screen) {
                            let mv = legacy_target_mv(protocol);
                            settings::save_boot(
                                &mut flash,
                                &mut store,
                                settings_core::boot_trigger_bits(protocol.index() as u8, mv),
                            );
                        }
                        if ui.pd_modal_drawn && !pd_task::BUSY.load(Ordering::Relaxed) {
                            ui.draw_pd_modal_rebooting(&mut lcd).await;
                        }
                        sender.push(b"[ui] pd active: reboot accepted\r\n");
                        pd_task::request_reboot();
                        pd_reboot_at = Some(now_ms.wrapping_add(6000));
                    }
                    buttons::BACK => {
                        ui.selecting = true;
                        if pd_task::BUSY.load(Ordering::Relaxed) {
                            // The page's next draw (after the exchange)
                            // repaints the body under the box.
                            ui.pd_modal = false;
                            ui.force_repaint();
                        } else {
                            ui.close_pd_modal(&mut lcd).await;
                        }
                        sender.push(b"[ui] pd active: reboot declined\r\n");
                    }
                    _ => {}
                }
                continue;
            }
            match ui.on_press(i) {
                Press::Switch(screen) => ui.enter(&mut lcd, screen).await,
                Press::Commit => {
                    // r224: the overview's OK resets the session peaks.
                    if ui.screen == Screen::Power {
                        qc_task::reset_peaks();
                        sender.push(b"[meter] peaks reset\r\n");
                        ui.force_repaint();
                    }
                    // r289: a legacy D+/D- trigger while a PD session holds
                    // the port: the QC task would refuse it (FAIL / NO VBUS
                    // or PD BUSY). Offer the reboot into the listener
                    // instead; nothing is requested.
                    else if matches!(
                        ui.screen,
                        Screen::Qc | Screen::Qc3 | Screen::Afc | Screen::Fcp | Screen::Scp
                    ) && pd_task::blocks_legacy()
                    {
                        ui.pd_modal = true;
                        ui.pd_modal_drawn = false;
                        sender.push(b"[ui] pd active: legacy trigger offers reboot\r\n");
                    }
                    // r189/r196: the QC screens' OK requests their target
                    // through the QC task (entry guard inside the task).
                    else if ui.screen == Screen::Qc {
                        qc_task::commit_fixed();
                        sender.push(b"[qc] commit\r\n");
                    } else if ui.screen == Screen::Qc3 {
                        qc_task::commit_continuous();
                        sender.push(b"[qc3] commit\r\n");
                    } else if ui.screen == Screen::Afc {
                        qc_task::commit_afc();
                        sender.push(b"[afc] commit\r\n");
                    } else if ui.screen == Screen::Fcp {
                        qc_task::commit_fcp();
                        sender.push(b"[fcp] commit\r\n");
                    } else if ui.screen == Screen::Scp {
                        qc_task::commit_scp();
                        sender.push(b"[scp] commit\r\n");
                    } else if ui.screen == Screen::Profiles {
                        // r229: request the previewed profile through the
                        // r173 PD-native re-request (a session re-requests
                        // in place; without one the restart's fresh caps
                        // request DESIRED_MV).
                        let mv = pd_task::CAPS_MV[ui.profiles_sel].load(Ordering::Relaxed);
                        pd_task::DESIRED_MV.store(mv, Ordering::Relaxed);
                        if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                            pd_task::commit_desired();
                            sender.push(b"[pd] profile re-request
");
                        } else {
                            // r282: fixed kind, latched for the fresh
                            // session (the listener's remembered offer).
                            pd_task::commit_desired();
                            sender.push(b"[pd] session start
");
                            pd_task::request_restart();
                        }
                    } else if ui.screen == Screen::Settings {
                        // r226: save the edited row's value — the word
                        // packs dim + energy, the calibration rides along
                        // (unchanged fields write nothing); back to the
                        // row cursor after the save.
                        let minutes = settings::DIM_CHOICES
                            .get(ui.set_sel)
                            .copied()
                            .unwrap_or(1);
                        settings::save(
                            &mut flash,
                            &mut store,
                            minutes,
                            ui.set_energy,
                            ui.set_passthrough,
                            ui.set_rec,
                            ui.set_tone_muted,
                            settings::applied(),
                        );
                        ui.set_mode = SetMode::Row;
                        ui.set_drawn = -1; // redraw shows the applied value
                        ui.draw_hint(&mut lcd).await;
                    } else if ui.screen == Screen::Energy {
                        // r226: the energy page's OK resets the totals and
                        // checkpoints the zeros (kws-x1's hold-OK reset;
                        // no long-press here).
                        energy.reset();
                        energy_save_ok = energy_journal
                            .as_mut()
                            .map(|s| s.save(&mut settings::EnergyFlash(&mut flash), energy.totals))
                            .unwrap_or(false);
                        ui.force_repaint();
                        sender.push(b"[en] reset
");
                    } else if ui.screen == Screen::Avs {
                        // r261: the AVS request (the voltage editor's OK).
                        // Like PPS it needs the live session's Selection.
                        // UNTESTED on hardware (no AVS charger yet).
                        if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                            pd_task::commit_avs(ui.avs_mv);
                            let mut d = [0u8; 32];
                            let mut n = 0;
                            for &b in b"[pd] avs req=" {
                                d[n] = b;
                                n += 1;
                            }
                            n = push_dec(&mut d, n, u32::from(ui.avs_mv));
                            for &b in b"mV\r\n" {
                                d[n] = b;
                                n += 1;
                            }
                            sender.push(&d[..n]);
                        } else {
                            // r282: no session yet (the boot listener):
                            // latch the AVS target, start the session.
                            pd_task::commit_avs(ui.avs_mv);
                            sender.push(b"[pd] avs: session start\r\n");
                            pd_task::request_restart();
                        }
                    } else if ui.screen == Screen::Pd {
                        // r235: the PPS request (the amps editor's OK).
                        if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                            pd_task::commit_pps(ui.pps_mv, ui.pps_ma);
                            let mut d = [0u8; 40];
                            let mut n = 0;
                            for &b in b"[pd] pps req=" {
                                d[n] = b;
                                n += 1;
                            }
                            n = push_dec(&mut d, n, u32::from(ui.pps_mv));
                            for &b in b"mV " {
                                d[n] = b;
                                n += 1;
                            }
                            n = push_dec(&mut d, n, u32::from(ui.pps_ma));
                            for &b in b"mA\r\n" {
                                d[n] = b;
                                n += 1;
                            }
                            sender.push(&d[..n]);
                        } else {
                            // r282: no session yet (the boot listener):
                            // latch the PPS target, the fresh session's
                            // pre-contract arm requests it.
                            pd_task::commit_pps(ui.pps_mv, ui.pps_ma);
                            sender.push(b"[pd] pps: session start\r\n");
                            pd_task::request_restart();
                        }
                    } else if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                        pd_task::commit_desired();
                        sender.push(b"[pd] commit\r\n");
                    } else {
                        pd_task::commit_desired();
                        sender.push(b"[pd] session start\r\n");
                        pd_task::request_restart();
                    }
                }
                Press::Hint => {
                    // r172: the PPS screen's selection mode toggled.
                    ui.draw_hint(&mut lcd).await;
                }
                Press::CalAdjust(dir) => {
                    // r221: walk the calibration entry toward the
                    // reference meter's value (±1 per press; the held
                    // repeat above adds ±10). The entered value logs.
                    ui.cal_wizard.step(dir > 0, false);
                    let bit = if dir > 0 {
                        1u8 << buttons::RIGHT
                    } else {
                        1u8 << buttons::LEFT
                    };
                    cal_repeat = Some((bit, dir, now_ms.wrapping_add(500)));
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    for &b in b"[cal] adj=" {
                        d[n] = b;
                        n += 1;
                    }
                    match ui.cal_wizard.step.entered() {
                        Some(v) => n = push_dec(&mut d, n, v),
                        None => {
                            for &b in b"-" {
                                d[n] = b;
                                n += 1;
                            }
                        }
                    }
                    for &b in b"\r\n" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::CalSkip => {
                    // r273: RIGHT on a zero step — keep the applied zero
                    // and go to the gain entry (gain-only recalibration).
                    ui.cal_wizard.skip(cal_average.mean());
                    sender.push(b"[cal] zero skipped\r\n");
                }
                Press::CalOk => {
                    // r221: the wizard's OK — take the zero, confirm the
                    // entry, or (the last step) apply and save the
                    // finished calibration (kws-x1's
                    // input.settings.calibration = calibration plus this
                    // firmware's save-on-OK convention; the dim value
                    // passes unchanged so only changed records append).
                    let mean = cal_average.mean();
                    if let Some(cal) = ui.cal_wizard.ok(mean) {
                        settings::save(
                            &mut flash,
                            &mut store,
                            settings::DIM_MINUTES.load(Ordering::Relaxed),
                            settings::ENERGY_IDX.load(Ordering::Relaxed),
                            settings::PASSTHROUGH.load(Ordering::Relaxed),
                            settings::REC_IDX.load(Ordering::Relaxed),
                            settings::TONE_MUTED.load(Ordering::Relaxed),
                            cal,
                        );
                        // r273: back to the CAL landing (its cards show
                        // the saved fields; the other page is one OK away).
                        ui.enter(&mut lcd, Screen::Cal).await;
                    } else {
                        // Every outcome logs (no silent branches): the
                        // refusal's own message, or the step advance.
                        match ui.cal_wizard.refusal {
                            Some(refusal) => {
                                let mut d = [0u8; 40];
                                let mut n = 0;
                                for &b in b"[cal] refused " {
                                    d[n] = b;
                                    n += 1;
                                }
                                let msg = refusal.message().as_bytes();
                                let take = msg.len().min(d.len() - n - 2);
                                d[n..n + take].copy_from_slice(&msg[..take]);
                                n += take;
                                d[n] = b'\r';
                                d[n + 1] = b'\n';
                                sender.push(&d[..n + 2]);
                            }
                            None => sender.push(b"[cal] ok\r\n"),
                        }
                    }
                }
                Press::AvsVolts(dir) => {
                    // r261: the AVS voltage editor (100 mV per press).
                    ui.avs_step(i32::from(dir) * i32::from(trigger_core::avs::STEP_MV));
                    avs_repeat = Some((
                        if dir > 0 { 1u8 << buttons::RIGHT } else { 1u8 << buttons::LEFT },
                        dir,
                        now_ms.wrapping_add(500),
                    ));
                }
                Press::PpsVolts(dir) => {
                    // r235: the PPS voltage editor (±20 mV per press).
                    ui.pps_step(true, dir, 20);
                    pps_repeat = Some((
                        if dir > 0 { 1u8 << buttons::RIGHT } else { 1u8 << buttons::LEFT },
                        dir,
                        true,
                        now_ms.wrapping_add(500),
                    ));
                }
                Press::PpsAmps(dir) => {
                    // r235: the PPS current editor (±50 mA per press).
                    ui.pps_step(false, dir, 50);
                    pps_repeat = Some((
                        if dir > 0 { 1u8 << buttons::RIGHT } else { 1u8 << buttons::LEFT },
                        dir,
                        false,
                        now_ms.wrapping_add(500),
                    ));
                }
                Press::SetRow(dir) => {
                    // r226: the settings page's row cursor (r253: the row
                    // count is the screen's, not a literal here).
                    ui.set_row =
                        ((ui.set_row as i16 + dir).rem_euclid(crate::ui::SET_ROWS as i16)) as usize;
                    ui.set_drawn = -1;
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    for &b in b"[set] row=" {
                        d[n] = b;
                        n += 1;
                    }
                    d[n] = b'0' + ui.set_row as u8;
                    d[n + 1] = b'\r';
                    d[n + 2] = b'\n';
                    sender.push(&d[..n + 3]);
                }
                Press::GraphTrace(dir) => {
                    // r227: the graph's focused trace (kws-x1
                    // buttons.rs:1677).
                    let all = settings_core::power_history::GraphTrace::ALL;
                    let index = all
                        .iter()
                        .position(|&t| t == ui.graph_trace)
                        .unwrap_or(0);
                    ui.graph_trace = all[((index as i16 + dir).rem_euclid(all.len() as i16)) as usize];
                    ui.set_drawn = -1; // n/a but keeps any cached body redraw honest
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    for &b in b"[graph] trace=" {
                        d[n] = b;
                        n += 1;
                    }
                    for &b in ui.graph_trace.label().as_bytes() {
                        d[n] = b;
                        n += 1;
                    }
                    for &b in b"
" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::GraphWindow(dir) => {
                    // r227: the graph's time window.
                    let all = settings_core::power_history::GraphWindow::ALL;
                    let index = all
                        .iter()
                        .position(|&w| w == ui.graph_window)
                        .unwrap_or(0);
                    ui.graph_window = all[((index as i16 + dir).rem_euclid(all.len() as i16)) as usize];
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    for &b in b"[graph] window=" {
                        d[n] = b;
                        n += 1;
                    }
                    for &b in ui.graph_window.label().as_bytes() {
                        d[n] = b;
                        n += 1;
                    }
                    for &b in b"
" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::Profile(dir) => {
                    // r229: the profiles selector's previewed row.
                    let n = pd_task::CAPS_N.load(Ordering::Relaxed);
                    if n == 0 {
                        continue;
                    }
                    ui.profiles_sel =
                        ((ui.profiles_sel as i16 + dir).rem_euclid(n as i16)) as usize;
                    ui.profiles_drawn = (true, usize::MAX, 0, 0, false); // force redraw
                    let mv = pd_task::CAPS_MV[ui.profiles_sel].load(Ordering::Relaxed);
                    let mut d = [0u8; 24];
                    let mut n2 = 0;
                    for &b in b"[pd] sel=" {
                        d[n2] = b;
                        n2 += 1;
                    }
                    n2 = push_dec(&mut d, n2, u32::from(mv));
                    for &b in b"mV
" {
                        d[n2] = b;
                        n2 += 1;
                    }
                    sender.push(&d[..n2]);
                }
                Press::CablePage(dir) => {
                    // r238: the cable page's section flip. The
                    // section-on-view marker feeds the control closure's
                    // scroll-driven MODES read (kws-x1's
                    // control_cable_selection, armed on its next pass).
                    let data = pd_task::CABLE.lock(|cell| *cell.borrow());
                    // r271: sections that would draw nothing are skipped.
                    ui.cable_page = crate::cable_page::step(
                        &data,
                        u32::from(ui.cable_page),
                        i32::from(dir),
                        &pd_task::CABLE_SVID_STORE,
                    )
                    .min(u32::from(u16::MAX)) as u16;
                    pd_task::CABLE_SECTION.store(
                        ui.cable_page.min(254) as u8 + 1,
                        Ordering::Relaxed,
                    );
                    ui.cable_ident = None; // force redraw
                    // "[cable] page <shown n>/<shown count> s=<section+1>".
                    let (shown, count) = crate::cable_page::position(
                        &data,
                        u32::from(ui.cable_page),
                        &pd_task::CABLE_SVID_STORE,
                    );
                    let mut d = [0u8; 48];
                    let mut n = 0;
                    for &b in b"[cable] page " {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_dec(&mut d, n, shown);
                    for &b in b"/" {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_dec(&mut d, n, count);
                    for &b in b" s=" {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_dec(&mut d, n, u32::from(ui.cable_page) + 1);
                    for &b in b"\r\n" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::CableAsk => {
                    // r238: the cable read's ask (kws-x1's long-OK).
                    // Without a live session, start one (the profiles-OK
                    // precedent): the latched ask survives the session
                    // start (pd_task's documented r238 deviation from
                    // kws-x1's drained PD_COMMANDS) and the fresh
                    // session's control closure consumes it once the
                    // PD 3.0 verdict is known.
                    pd_task::ask_cable();
                    if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                        sender.push(b"[cable] ask\r\n");
                    } else {
                        sender.push(b"[cable] ask: session start\r\n");
                        pd_task::request_restart();
                    }
                }
                Press::RecSel(dir) => {
                    // r239: the REC menu's cursor (wraps the state's
                    // action list).
                    let len = rec::menu(rec::state()).len() as i16;
                    ui.rec_sel =
                        ((ui.rec_sel as i16 + dir).rem_euclid(len.max(1))) as usize;
                    ui.rec_struct = (0xFF, false, false, false, 0, 0, 0);
                    ui.rec_live = (u32::MAX, u16::MAX); // force redraw
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    for &b in b"[rec] sel=" {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_dec(&mut d, n, ui.rec_sel as u32);
                    for &b in b"\r\n" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::RecRun(sel) => {
                    // r239: execute the highlighted action. Every
                    // outcome logs; the menu closes so the state view
                    // shows the result (CLEAR hands the screen to the
                    // CLEARING progress until the step loop finishes).
                    let state = rec::state();
                    let item = rec::menu(state).get(sel).copied().unwrap_or(b"");
                    match (state, item) {
                        (rec::NO_LOG, b"START") => {
                            let seconds = settings::REC_INTERVALS
                                .get(settings::REC_IDX.load(Ordering::Relaxed))
                                .copied()
                                .unwrap_or(1);
                            match rec::start(&mut flash, seconds.min(255) as u8) {
                                Ok(()) => {
                                    let mut d = [0u8; 32];
                                    let mut n = 0;
                                    for &b in b"[rec] start int=" {
                                        d[n] = b;
                                        n += 1;
                                    }
                                    n = push_dec(&mut d, n, seconds);
                                    for &b in b"s\r\n" {
                                        d[n] = b;
                                        n += 1;
                                    }
                                    sender.push(&d[..n]);
                                }
                                Err(()) => sender.push(b"[rec] start FAIL\r\n"),
                            }
                        }
                        (rec::RUNNING, b"STOP") => match rec::stop(&mut flash) {
                            Ok(()) => sender.push(b"[rec] stop\r\n"),
                            Err(()) => sender.push(b"[rec] stop FAIL\r\n"),
                        },
                        (rec::STOPPED, b"RESUME") => {
                            match rec::resume(&mut flash) {
                                Ok(()) => {
                                    let mut d = [0u8; 32];
                                    let mut n = 0;
                                    for &b in b"[rec] resume int=" {
                                        d[n] = b;
                                        n += 1;
                                    }
                                    n = push_dec(&mut d, n, rec::interval());
                                    for &b in b"s\r\n" {
                                        d[n] = b;
                                        n += 1;
                                    }
                                    sender.push(&d[..n]);
                                }
                                Err(()) => sender.push(b"[rec] resume FAIL\r\n"),
                            }
                        }
                        (_, b"CLEAR")
                            if state == rec::RUNNING || state == rec::STOPPED =>
                        {
                            rec::clear_begin(&mut flash);
                        }
                        _ => sender.push(b"[rec] ERR state changed\r\n"),
                    }
                    ui.rec_menu = false;
                    ui.rec_struct = (0xFF, false, false, false, 0, 0, 0);
                    ui.rec_live = (u32::MAX, u16::MAX); // force redraw
                }
                Press::Voltage(dir) => {
                    // r171: the PPS screen's voltage selection. r189/r196:
                    // the QC screens cycle their own targets. r226: the
                    // settings page's Edit mode changes the CURSOR row's
                    // value (dim, or the energy checkpoint interval).
                    if ui.screen == Screen::Settings && ui.set_row == 4 {
                        // r253: the BUTTON TONE row toggles (ON <-> OFF). It
                        // is saved by the OK like every row; the click on
                        // the presses after that follows the saved value.
                        ui.set_tone_muted = !ui.set_tone_muted;
                        ui.set_drawn = -1;
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        for &b in b"[set] button tone=" {
                            d[n] = b;
                            n += 1;
                        }
                        let label: &[u8] = if ui.set_tone_muted { b"OFF" } else { b"ON" };
                        for &b in label {
                            d[n] = b;
                            n += 1;
                        }
                        for &b in b"\r\n" {
                            d[n] = b;
                            n += 1;
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == 3 {
                        // r239: the REC INT row cycles the interval
                        // index (1-2-3-5-10-20-30-60 s; a fresh
                        // recording takes this value).
                        let len = settings::REC_INTERVALS.len() as i16;
                        ui.set_rec =
                            ((ui.set_rec as i16 + dir).rem_euclid(len)) as usize;
                        ui.set_drawn = -1;
                        let seconds = settings::REC_INTERVALS
                            .get(ui.set_rec)
                            .copied()
                            .unwrap_or(1);
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        for &b in b"[set] rec int=" {
                            d[n] = b;
                            n += 1;
                        }
                        n = push_dec(&mut d, n, seconds);
                        for &b in b"s
" {
                            d[n] = b;
                            n += 1;
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == 2 {
                        // r233: the PD PASS row toggles (OFF <-> ON);
                        // the mode applies at the next boot (kws-x1's
                        // boot-chosen passthrough).
                        ui.set_passthrough = !ui.set_passthrough;
                        ui.set_drawn = -1;
                        let mut d = [0u8; 24];
                        let mut n = 0;
                        for &b in b"[set] pd pass=" {
                            d[n] = b;
                            n += 1;
                        }
                        let label: &[u8] = if ui.set_passthrough { b"ON" } else { b"OFF" };
                        for &b in label {
                            d[n] = b;
                            n += 1;
                        }
                        for &b in b"
" {
                            d[n] = b;
                            n += 1;
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == 1 {
                        let all = settings_core::EnergyMemory::ALL;
                        let idx = (ui.set_energy as i16 + dir)
                            .rem_euclid(all.len() as i16) as usize;
                        ui.set_energy = idx;
                        ui.set_drawn = -1;
                        // Previewing intervals must not write checkpoints
                        // on every arrow tap (kws-x1): re-arm the deadline.
                        next_energy_save = None;
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        for &b in b"[set] energy " {
                            d[n] = b;
                            n += 1;
                        }
                        for &b in all[idx].label().as_bytes() {
                            d[n] = b;
                            n += 1;
                        }
                        for &b in b"
" {
                            d[n] = b;
                            n += 1;
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings {
                        let len = settings::DIM_CHOICES.len() as i16;
                        ui.set_sel =
                            ((ui.set_sel as i16 + dir).rem_euclid(len)) as usize;
                        let minutes = settings::DIM_CHOICES[ui.set_sel];
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        for &b in b"[set] sel dim=" {
                            d[n] = b;
                            n += 1;
                        }
                        n = push_dec(&mut d, n, minutes);
                        for &b in b"\r\n" {
                            d[n] = b;
                            n += 1;
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    let (prefix, mv): (&[u8], u32) = match ui.screen {
                        Screen::Qc => (b"[qc] tgt=", u32::from(qc_task::cycle_target(dir))),
                        Screen::Qc3 => (
                            b"[qc3] tgt=",
                            u32::from(qc_task::cycle_m3_target(dir)),
                        ),
                        Screen::Afc => (
                            b"[afc] tgt=",
                            u32::from(qc_task::cycle_afc_target(dir)),
                        ),
                        Screen::Fcp => (
                            b"[fcp] tgt=",
                            u32::from(qc_task::cycle_fcp_target(dir)),
                        ),
                        Screen::Scp => (
                            b"[scp] tgt=",
                            u32::from(qc_task::cycle_scp_target(dir)),
                        ),
                        // r235: no fallback — the PPS page's editors are
                        // PpsVolts/PpsAmps; fixed voltages live on the
                        // profiles screen.
                        _ => {
                            sender.push(b"[pd] no target here\r\n");
                            continue;
                        }
                    };
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    for &b in prefix {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_dec(&mut d, n, mv);
                    for &b in b"mV\r\n" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::RippleTime(dir) => {
                    // r199/kws-x1 buttons.rs:1657: cycling the timebase
                    // drops the hold (a held capture cannot be re-timed).
                    let all = ripple_core::ripple::Timebase::ALL;
                    let index = all
                        .iter()
                        .position(|&t| t == ui.ripple_timebase)
                        .unwrap_or(0);
                    let next = (index as i16 + dir).rem_euclid(all.len() as i16) as usize;
                    ui.ripple_timebase = all[next];
                    ui.ripple_hold = false;
                    ripple::TIMEBASE.store(next as u8, Ordering::Relaxed);
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    for &b in b"[ripple] tb=" {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_dec(&mut d, n, u32::from(all[next].us_per_div()));
                    for &b in b"us\r\n" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::RippleScale(dir) => {
                    // r199/kws-x1 buttons.rs:1666.
                    let all = ripple_core::ripple::Scale::ALL;
                    let index = all
                        .iter()
                        .position(|&s| s == ui.ripple_scale)
                        .unwrap_or(0);
                    let next = (index as i16 + dir).rem_euclid(all.len() as i16) as usize;
                    ui.ripple_scale = all[next];
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    for &b in b"[ripple] scale=" {
                        d[n] = b;
                        n += 1;
                    }
                    match all[next].millivolts() {
                        Some(mv) => n = push_dec(&mut d, n, u32::from(mv)),
                        None => {
                            for &b in b"auto" {
                                d[n] = b;
                                n += 1;
                            }
                        }
                    }
                    for &b in b"\r\n" {
                        d[n] = b;
                        n += 1;
                    }
                    sender.push(&d[..n]);
                }
                Press::RippleHold => {
                    // r199/kws-x1 buttons.rs:1674.
                    ui.ripple_hold = !ui.ripple_hold;
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    for &b in b"[ripple] hold=" {
                        d[n] = b;
                        n += 1;
                    }
                    d[n] = b'0' + u8::from(ui.ripple_hold);
                    n += 1;
                    d[n] = b'\r';
                    d[n + 1] = b'\n';
                    sender.push(&d[..n + 2]);
                }
                Press::None => {}
            }
        }
        pd_task::BTN.store(held, Ordering::Relaxed);
        // r283: the listener's hand-over asks for its boot target in
        // flash (before the session's Hard Reset); a contract made with a
        // target still stored (PC power: no reboot happened) clears it.
        {
            let arm = pd_task::BOOT_ARM.load(Ordering::Relaxed);
            if arm != 0 {
                settings::save_boot(&mut flash, &mut store, arm);
                pd_task::BOOT_ARM.store(0, Ordering::Relaxed);
            } else if settings::boot_target().is_some()
                && pd_task::VIEW.contract.load(Ordering::Relaxed)
                && !pd_task::BUSY.load(Ordering::Relaxed)
            {
                settings::save_boot(&mut flash, &mut store, 0);
                sender.push(b"[pd] boot target cleared (contract)\r\n");
            }
        }
        // r199: captures run only on a live ripple screen (enter() also
        // maintains this on screen switches).
        ripple::LIVE.store(
            ui.screen == Screen::Ripple && !ui.ripple_hold,
            Ordering::Relaxed,
        );

        // r216: idle dim — the settings timeout without a press drops
        // the backlight to 20% (TMR2 CH2 PWM). Presses reset
        // BL_LAST_ACTIVITY in the button loop; the console 'b' toggle
        // writes both statics. r218: the timeout comes from the store
        // (1/2/5/10 minutes, 0 = never).
        let dim_minutes = settings::DIM_MINUTES.load(Ordering::Relaxed);
        if dim_minutes != 0
            && !BL_DIMMED.load(Ordering::Relaxed)
            && now_ms.wrapping_sub(BL_LAST_ACTIVITY.load(Ordering::Relaxed))
                >= dim_minutes * 60_000
        {
            BL_DIMMED.store(true, Ordering::Relaxed);
            backlight::set_percent(20);
            sender.push(b"[bl] dim 20%\r\n");
        }

        // Orientation poll: 200 ms cadence; a flip must hold ~1 s before
        // the screen rotates (kws-x1's settle approach). r172: gated on
        // BUSY (see the draw_pd note) — not on SESSION_ACTIVE.
        if accel_ok && !pd_task::BUSY.load(Ordering::Relaxed) && tick % 20 == 0 {
            MAIN_STAGE.store(3, Ordering::Relaxed); // accel BUS lock
            let mut guard = pd_task::BUS.lock().await;
            if let Some(bus) = guard.0.as_mut() {
                if let Ok(g) = kxtj3::read(bus).await {
                    // r256: absolute orientation from the screen's vertical
                    // axis (kxtj3::Gravity::upside_down). No confident
                    // reading (flat on the desk, on a short end, mid-tilt)
                    // = no evidence: the hold restarts and the screen
                    // keeps its current orientation.
                    let detected = g.upside_down();
                    // The hold counts consecutive polls agreeing with the
                    // detected state; when it has settled for ~1 s and the
                    // settled state differs from the APPLIED one, apply it
                    // (works for the flip AND the un-flip).
                    let now_flipped = detected.unwrap_or(last_seen);
                    if detected.is_some() && now_flipped == last_seen {
                        flip_hold += 1;
                    } else {
                        flip_hold = 0;
                        last_seen = now_flipped;
                    }
                    if flip_hold >= 5 && flipped != now_flipped {
                        flipped = now_flipped;
                        lcd.set_inverted(flipped).await;
                        // Force a full screen refresh (the chrome moved).
                        ui.enter(&mut lcd, ui.screen).await;
                    }
                }
            }
        }

        // Meter: 200 ms cadence (screen values; TPA conversion window).
        // r172: gated on BUSY — a persistent contract must keep the
        // power screen live.
        if !pd_task::BUSY.load(Ordering::Relaxed)
            && now_ms.wrapping_sub(next_meter_ms) as i32 >= 0
        {
            // r281: by the clock, 200 ms from this read (a late pass
            // does not try to catch up).
            next_meter_ms = now_ms.wrapping_add(200);
            MAIN_STAGE.store(4, Ordering::Relaxed); // meter BUS lock
            let mut guard = pd_task::BUS.lock().await;
            let Some(bus) = guard.0.as_mut() else {
                continue;
            };
            // r221: the power register read dropped — the displayed
            // power derives from the calibrated V/I (kws-x1 reads bus +
            // current only), one bus transaction less per read.
            let ok = match (tpa_read(bus, 0x02).await, tpa_read(bus, 0x04).await) {
                (Ok(bus), Ok(cur)) => {
                    // r221: readings go through the applied calibration
                    // (kws-x1's reading(); the default changes nothing —
                    // settings-core's tested invariant). Power derives
                    // from the calibrated values (mV x mA / 1000 = mW),
                    // not the power register, so the three displayed
                    // units agree (kws-x1's Reading::mw).
                    let cal = settings::applied();
                    let mv = cal.millivolts(bus);
                    let ua = cal.milliamps(cur);
                    let mw = ((mv as i64 * ua as i64) / 1000) as i32;
                    // r224: the overview's MAX card (session peaks).
                    qc_task::observe_peak(mv, ua, mw);
                    // r226: the energy integration (kws-x1's
                    // energy.sample — calibrated values, both directions
                    // as throughput; a u64 clock, not the wrapping u32).
                    let now64 = embassy_time::Instant::now().as_millis();
                    energy.sample(now64, Some((mv, ua)));
                    // r227: the graph's per-second averages (kws-x1
                    // main.rs:1225 — current as a mA magnitude).
                    power_history.sample(
                        now64,
                        Some(settings_core::power_history::Sample {
                            mv: mv.min(u16::MAX as u32) as u16,
                            ma: ((ua.unsigned_abs() / 1000).min(u16::MAX as u32)) as u16,
                            mw: mw.max(0) as u32,
                        }),
                    );
                    // r226: the energy checkpoint on the interval (kws-x1
                    // main.rs:1242). The meter block's !BUSY gate keeps
                    // the slow flash erase off a PD exchange.
                    if let Some(seconds) = settings::energy_interval() {
                        let due = match next_energy_save {
                            None => {
                                next_energy_save = Some(now64 + seconds * 1000);
                                false
                            }
                            Some(t) => now64 >= t,
                        };
                        if due {
                            energy_save_ok = energy_journal
                                .as_mut()
                                .map(|s| s.save(&mut settings::EnergyFlash(&mut flash), energy.totals))
                                .unwrap_or(false);
                            if !energy_save_ok {
                                sender.push(b"[en] save FAIL
");
                            }
                            next_energy_save = Some(now64 + seconds * 1000);
                        }
                    } else {
                        next_energy_save = None;
                    }
                    // r239: the offline recorder's sample — one per the
                    // log's interval, from the same calibrated reading
                    // the screens show. Paused time stretches nothing
                    // (no samples while stopped); the meter block's
                    // !BUSY gate keeps the rollover sector erase off a
                    // PD exchange.
                    if rec::state() == rec::RUNNING {
                        let due = match next_rec_at {
                            None => {
                                next_rec_at =
                                    Some(now64 + u64::from(rec::interval()) * 1000);
                                false
                            }
                            Some(t) => now64 >= t,
                        };
                        if due {
                            rec::sample(
                                &mut flash,
                                mv.min(u16::MAX as u32) as u16,
                                ua.unsigned_abs().min(u16::MAX as u32) as u16,
                            );
                            next_rec_at = Some(
                                embassy_time::Instant::now().as_millis()
                                    + u64::from(rec::interval()) * 1000,
                            );
                        }
                    } else {
                        next_rec_at = None;
                    }
                    // The RAW registers publish for the calibration
                    // screen (its rows calibrate at draw time, through
                    // the wizard's pending).
                    qc_task::METER_BUS_RAW.store(bus, Ordering::Relaxed);
                    qc_task::METER_CUR_RAW.store(cur, Ordering::Relaxed);
                    qc_task::METER_FRESH.store(true, Ordering::Relaxed);
                    // The calibration steps take the raw readings'
                    // average (kws-x1 main.rs:1215-1222).
                    cal_average.add(bus, cur);
                    // r189: the QC task follows the output through this
                    // published value (no I2C access of its own) — the
                    // RAW conversion: the QC thresholds were tuned on
                    // it, and kws-x1's calibration is display-path only.
                    qc_task::VBUS_MV.store((bus as u32 * 5 / 4) as u16, Ordering::Relaxed);
                    if ui.screen == Screen::Power {
                        ui.draw_power(&mut lcd, mv, ua, mw).await;
                    }
                    if !METER_WAS_OK.swap(true, Ordering::Relaxed) {
                        sender.push(b"[meter] reads OK\r\n");
                    }
                    true
                }
                _ => {
                    // A failed read leaves no stale live rows: the
                    // calibration screen shows "-.---" and the window
                    // forgets what went before (kws-x1's average.clear).
                    qc_task::METER_FRESH.store(false, Ordering::Relaxed);
                    cal_average.clear();
                    // r239d: the failure was SILENT — a wedged I2C bus
                    // (the FUSB302 NAKing) starved the recorder and the
                    // screen with no trace. Log the Ok->fail transition
                    // once; the recovery likewise.
                    if METER_WAS_OK.swap(false, Ordering::Relaxed) {
                        // r239f: the wedge is here NOW (a slave holds
                        // SDA) — the pin dance releases it without a
                        // power cycle; the BUS mutex is held, so no
                        // transaction can interleave.
                        // (i2c_unwedge re-muxes PB6/PB7 to I2C1 itself.)
                        unsafe { crate::pd_task::i2c_unwedge() };
                        sender.push(b"[meter] reads FAIL (i2c) - unwedged\r\n");
                    }
                    false
                }
            };
            let _ = ok;
        }

        // USB serial commands (r130): 'i' + Enter = JEDEC ID,
        // 'f<sector>' + Enter = dump one 4 KiB flash sector as hex.
        // READ-ONLY by design — the flash driver has no write/erase code
        // at all. PuTTY sends each keystroke as its own packet: commands
        // accumulate in a line buffer and run on Enter (CR/LF). Every
        // completed command is ECHOED first, so a missing response is
        // attributable: echo seen = the bytes arrived and parsed; no
        // echo = they did not.
        {
            let mut rbuf = [0u8; 64];
            let rn = unsafe { fnb58_usb_recv(rbuf.as_mut_ptr()) };
            for &b in &rbuf[..rn.min(64) as usize] {
                if b == b'\r' || b == b'\n' {
                    if cmd_len > 0 {
                        // r185: echo buffer grows with cmd_buf — it writes
                        // "[flash] cmd:" + 2 bytes per command byte (space
                        // separated) + CRLF; at 24 command bytes that is 62.
                        let mut d = [0u8; 64];
                        let mut w = 0;
                        for &b in b"[flash] cmd:" {
                            d[w] = b;
                            w += 1;
                        }
                        for &b2 in &cmd_buf[..cmd_len] {
                            d[w] = b' ';
                            w += 1;
                            d[w] = b2;
                            w += 1;
                        }
                        d[w] = b'\r';
                        d[w + 1] = b'\n';
                        w += 2;
                        send_direct(&d[..w]);
                        run_flash_command(&mut flash, &cmd_buf[..cmd_len], &mut sender);
                        cmd_len = 0;
                    }
                } else if cmd_len < cmd_buf.len() {
                    cmd_buf[cmd_len] = b;
                    cmd_len += 1;
                }
            }
        }

        // Periodic diag heartbeat with the build tag, queue depth, the
        // send-failure count (f>0 = the host is not collecting packets)
        // and the PD power state (pd=1 adds the per-CC receiver diag).
        if tick % 200 == 0 {
            // r140: 128-wide so every field's worst case fits (the old 96
            // could overflow at 5-digit rx_packets / negative temps).
            // r190: 160 — the QC dp=/dm= fields join the line.
            let mut d = [0u8; 160];
            let mut n = 0;
            for &b in b"[diag " {
                d[n] = b;
                n += 1;
            }
            for &b in BUILD {
                d[n] = b;
                n += 1;
            }
            for &b in b"] t=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, tick % 100000);
            for &b in b" q=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, sender.qlen() as u32);
            for &b in b" f=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, sender.take_fails() % 10_000);
            for &b in b" i=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, INT_COUNT.load(Ordering::Relaxed) % 100000);
            for &b in b" pd=" {
                d[n] = b;
                n += 1;
            }
            for &b in b" ph=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.phase.load(Ordering::Relaxed)));
            // r239d: the recorder's live state in every heartbeat.
            for &b in b" rs=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(crate::rec::state()));
            for &b in b" rc=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, crate::rec::count());
            for &b in b" err=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.error.load(Ordering::Relaxed)));
            for &b in b" cc=" {
                d[n] = b;
                n += 1;
            }
            let cc1 = pd_task::VIEW.cc1.load(Ordering::Relaxed);
            let cc2 = pd_task::VIEW.cc2.load(Ordering::Relaxed);
            n = push_hex8(&mut d, n, (u32::from(cc1) << 4) | u32::from(cc2));
            for &b in b" li=" {
                d[n] = b;
                n += 1;
            }
            d[n] = b'0' + pd_task::VIEW.listen.load(Ordering::Relaxed);
            n += 1;
            for &b in b" st=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.boot_step.load(Ordering::Relaxed)));
            d[n] = b'/';
            n += 1;
            d[n] = b'0' + u8::from(pd_task::VIEW.tx_written.load(Ordering::Relaxed));
            n += 1;
            d[n] = b'/';
            n += 1;
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.rx_packets.load(Ordering::Relaxed)));
            for &b in b" rxe=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.rx_error.load(Ordering::Relaxed)));
            // r190: the QC data-line taps (PA3/PA2) — with a charger
            // connected the idle levels name the charger type (QC2 idle:
            // D+ ≈ 600 mV, D− ≈ 0; floating: both ~0) and prove the taps
            // see the connector at all.
            for &b in b" dp=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(qc_task::DP_MV.load(Ordering::Relaxed)));
            for &b in b" dm=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(qc_task::DM_MV.load(Ordering::Relaxed)));
            // r191: the published output (the r191 mux= diagnostic field
            // is gone — PB2 stays untouched per user directive).
            for &b in b" vb=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(qc_task::VBUS_MV.load(Ordering::Relaxed)));
            // r136: die temperature from the internal sensor (the same
            // reading the PC-link reports carry).
            for &b in b" T=" {
                d[n] = b;
                n += 1;
            }
            match adc::read_temp_deci() {
                Some(t) => {
                    if t < 0 {
                        d[n] = b'-';
                        n += 1;
                    }
                    let ta = if t < 0 { -t } else { t };
                    n = push_dec(&mut d, n, (ta / 10) as u32);
                    d[n] = b'.';
                    d[n + 1] = b'0' + (ta % 10) as u8;
                    n += 2;
                }
                None => {
                    d[n] = b'-';
                    d[n + 1] = b'-';
                    n += 2;
                }
            }
            d[n] = b'\r';
            d[n + 1] = b'\n';
            n += 2;
            sender.push(&d[..n]);

            // r199: the ripple capture's own evidence line while its
            // screen is shown — tb/pp/rms in the screen's units, plus
            // the raw min/max (the PA6 diode node should idle around
            // ~745 counts / 0.6 V) and the trigger verdict. 64-byte rule.
            if ui.screen == Screen::Ripple {
                let mut d = [0u8; 64];
                let mut n = 0;
                for &b in b"[ripple]" {
                    d[n] = b;
                    n += 1;
                }
                match (&ripple_reading, ripple::REFERENCE.load(Ordering::Relaxed)) {
                    (Some(r), reference) => {
                        for &b in b" tb=" {
                            d[n] = b;
                            n += 1;
                        }
                        n = push_dec(&mut d, n, u32::from(r.timebase.us_per_div()));
                        for &b in b" pp=" {
                            d[n] = b;
                            n += 1;
                        }
                        // The estimator itself rejects a zero/saturated
                        // reference (Some only when it is usable).
                        match r.peak_to_peak_mv(reference, ripple::REFERENCE_MV) {
                            Some(mv) => {
                                n = push_dec(&mut d, n, u32::from(mv));
                            }
                            None => {
                                for &b in b"--" {
                                    d[n] = b;
                                    n += 1;
                                }
                            }
                        }
                        for &b in b" rms=" {
                            d[n] = b;
                            n += 1;
                        }
                        match r.rms_tenths_mv(reference, ripple::REFERENCE_MV) {
                            Some(tenths) => {
                                n = push_dec(&mut d, n, u32::from(tenths / 10));
                                d[n] = b'.';
                                d[n + 1] = b'0' + (tenths % 10) as u8;
                                n += 2;
                            }
                            None => {
                                for &b in b"--" {
                                    d[n] = b;
                                    n += 1;
                                }
                            }
                        }
                        for &b in b" mn=" {
                            d[n] = b;
                            n += 1;
                        }
                        n = push_dec(&mut d, n, u32::from(r.min));
                        for &b in b" mx=" {
                            d[n] = b;
                            n += 1;
                        }
                        n = push_dec(&mut d, n, u32::from(r.max));
                        for &b in b" tr=" {
                            d[n] = b;
                            n += 1;
                        }
                        d[n] = b'0' + u8::from(r.triggered);
                        n += 1;
                    }
                    _ => {
                        for &b in b" no capture" {
                            d[n] = b;
                            n += 1;
                        }
                    }
                }
                d[n] = b'\r';
                d[n + 1] = b'\n';
                sender.push(&d[..n + 2]);
            }
        }

        // r139: pd_task console lines join the queue (behind the boot-ring
        // flush gate, like everything else). r163: entries are 64 bytes
        // again (long lines are split at push, see pd_log).
        console::drain_pd_log(&mut sender);

        // r138: once the host connects, the boot ring is flushed first
        // (bounded chunks per tick; a busy endpoint retries next tick);
        // live queue lines follow, so the console reads in boot order.
        if boot_log().flush_step(unsafe { fnb58_usb_configured() } == 1) {
            sender.drain();
        }
    }
}

/// Run one assembled console command: 'i' = JEDEC ID, 'f<sect>' =
/// one 4 KiB sector hex dump. Unknown commands are ignored.
fn run_flash_command(flash: &mut flash::Flash, cmd: &[u8], sender: &mut Sender) {
    if cmd.is_empty() {
        return;
    }
    match cmd[0] {
        // r223: arm the screenshot capture — the main loop's next tick
        // forces a full repaint of the CURRENT screen with the capture
        // sink on (tools/fnb58-shot.py collects the primitive stream).
        b's' if cmd == b"shot" => {
            SHOT_ARMED.store(true, Ordering::Relaxed);
            send_direct(b"[shot] armed\r\n");
        }
        // r225: arm one screen advance (consumed by the main loop's
        // next tick - remote navigation for the screenshot workflow).
        b'x' => {
            NEXT_SCREEN.store(true, Ordering::Relaxed);
            send_direct(b"[ui] advance armed\r\n");
        }
        // r261: 'T' opens the TRIGGER picker, 'T0'..'T7' a protocol page
        // by its row (PD FIXED, PD PPS, PD AVS, QC 2.0, QC 3.0, AFC, and
        // r269's HUAWEI FCP, HUAWEI SCP).
        b'T' if cmd.len() == 1 => {
            OPEN_TRIGGER.store(0xFE, Ordering::Relaxed);
            send_direct(b"[ui] trigger armed\r\n");
        }
        b'T' if cmd.len() == 2 && (b'0'..=b'7').contains(&cmd[1]) => {
            OPEN_TRIGGER.store(cmd[1] - b'0', Ordering::Relaxed);
            send_direct(b"[ui] trigger page armed\r\n");
        }
        // r261: an SPR AVS request from the console, "V<mV>" (the AVS
        // page's OK; snapped down to the 100 mV step - the engine refuses
        // a voltage outside the advertised range and logs it).
        b'V' if cmd.len() > 1 && cmd[1..].iter().all(u8::is_ascii_digit) => {
            let mut mv: u32 = 0;
            for &c in &cmd[1..] {
                mv = (mv * 10 + u32::from(c - b'0')).min(99_999);
            }
            let mv = (mv / 100 * 100).min(u32::from(u16::MAX)) as u16;
            if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                pd_task::commit_avs(mv);
                send_direct(b"[pd] console avs commit\r\n");
            } else {
                // r282: from the boot listener: latch + start the session.
                pd_task::commit_avs(mv);
                send_direct(b"[pd] console avs: session start\r\n");
                pd_task::request_restart();
            }
        }
        // r263: a FIXED PD request from the console, "P<mV>" (the PD
        // PROFILES page's OK): only an advertised fixed voltage, re-
        // requested in place on the live session (bench checks of a
        // charger's fixed PDOs without the buttons).
        b'P' if cmd.len() > 1 && cmd[1..].iter().all(u8::is_ascii_digit) => {
            let mut mv: u32 = 0;
            for &c in &cmd[1..] {
                mv = (mv * 10 + u32::from(c - b'0')).min(99_999);
            }
            let count = pd_task::CAPS_N.load(Ordering::Relaxed).min(pd_task::CAPS_MV.len());
            let offered = pd_task::CAPS_MV[..count]
                .iter()
                .any(|slot| u32::from(slot.load(Ordering::Relaxed)) == mv);
            if !offered {
                send_direct(b"[pd] fixed: not offered\r\n");
            } else if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                pd_task::DESIRED_MV.store(mv as u16, Ordering::Relaxed);
                pd_task::commit_desired();
                send_direct(b"[pd] console fixed commit\r\n");
            } else {
                pd_task::DESIRED_MV.store(mv as u16, Ordering::Relaxed);
                pd_task::commit_desired();
                send_direct(b"[pd] console fixed: session start\r\n");
                pd_task::request_restart();
            }
        }
        // r225: arm one screen advance (consumed by the main loop's
        // next tick — remote navigation for the screenshot workflow).
        b'q' => {
            let mut d = [0u8; 64];
            let mut n = 0;
            for &b in b"[pd] count=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(pd_task::CAPS_COUNT.load(Ordering::Relaxed)));
            for &b in b" pps=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(
                &mut d,
                n,
                pd_task::PPS_N.load(Ordering::Relaxed) as u32,
            );
            for &b in b"\r\n" {
                d[n] = b;
                n += 1;
            }
            send_direct(&d[..n]);
            for (i, slot) in pd_task::CAPS_RAW.iter().enumerate() {
                let raw = slot.load(Ordering::Relaxed);
                let mut d = [0u8; 32];
                let mut n = 0;
                d[n] = b'p';
                n += 1;
                d[n] = b'1' + i as u8;
                n += 1;
                d[n] = b'=';
                n += 1;
                for shift in [24u32, 16, 8, 0] {
                    n = push_hex8(&mut d, n, (raw >> shift) & 0xFF);
                }
                d[n] = b'\r';
                d[n + 1] = b'\n';
                n += 2;
                send_direct(&d[..n]);
            }
        }
        b'c' => {
            let cal = settings::applied();
            let bus = qc_task::METER_BUS_RAW.load(Ordering::Relaxed);
            let cur = qc_task::METER_CUR_RAW.load(Ordering::Relaxed);
            let fresh = qc_task::METER_FRESH.load(Ordering::Relaxed);
            let mut d = [0u8; 80];
            let mut n = 0;
            for &b in b"[cal] z=" {
                d[n] = b;
                n += 1;
            }
            if cal.zero_ua < 0 {
                d[n] = b'-';
                n += 1;
            }
            n = push_dec(&mut d, n, cal.zero_ua.unsigned_abs() as u32);
            for &b in b" c=" {
                d[n] = b;
                n += 1;
            }
            if cal.current_ppm < 0 {
                d[n] = b'-';
                n += 1;
            }
            n = push_dec(&mut d, n, cal.current_ppm.unsigned_abs() as u32);
            for &b in b" v=" {
                d[n] = b;
                n += 1;
            }
            if cal.voltage_ppm < 0 {
                d[n] = b'-';
                n += 1;
            }
            n = push_dec(&mut d, n, cal.voltage_ppm.unsigned_abs() as u32);
            // r273: the voltage zero (µV).
            for &b in b" zv=" {
                d[n] = b;
                n += 1;
            }
            if cal.zero_uv < 0 {
                d[n] = b'-';
                n += 1;
            }
            n = push_dec(&mut d, n, cal.zero_uv.unsigned_abs() as u32);
            for &b in b" raw=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(bus));
            d[n] = b'/';
            n += 1;
            n = push_dec(&mut d, n, u32::from(cur));
            for &b in b" f=" {
                d[n] = b;
                n += 1;
            }
            d[n] = b'0' + u8::from(fresh);
            n += 1;
            d[n] = b'\r';
            d[n + 1] = b'\n';
            n += 2;
            send_direct(&d[..n]);
        }
        // r253: flip the button click and save it (the SET screen's
        // BUTTON TONE row, from the console). Armed like 'x': the save
        // needs the settings store, which only the main loop holds.
        // Must stay ABOVE the bare 'b' arm (the r212 rule: a plain
        // b'b' match would swallow "bt").
        b'b' if cmd == b"bt" => {
            TONE_TOGGLE_ARMED.store(true, Ordering::Relaxed);
            send_direct(b"[set] button tone toggle armed\r\n");
        }
        b'p' if cmd == b"pp" => {
            PASS_TOGGLE_ARMED.store(true, Ordering::Relaxed);
            send_direct(b"[set] pd pass toggle armed\r\n");
        }
        // r216: toggle the idle dim immediately (the same 20%/100% the
        // idle logic applies) — hardware verification without waiting
        // the 60 s. Also resets the idle clock so an undim sticks.
        b'b' => {
            let dimmed = !BL_DIMMED.load(Ordering::Relaxed);
            BL_DIMMED.store(dimmed, Ordering::Relaxed);
            backlight::set_percent(if dimmed { 20 } else { 100 });
            BL_LAST_ACTIVITY.store(
                embassy_time::Instant::now().as_millis() as u32,
                Ordering::Relaxed,
            );
            if dimmed {
                send_direct(b"[bl] dim 20% (toggle)\r\n");
            } else {
                send_direct(b"[bl] wake (toggle)\r\n");
            }
        }
        b'i' => {
            let mut d = [0u8; 32];
            let mut n = 0;
            for &b in b"[flash] jedec:" {
                d[n] = b;
                n += 1;
            }
            match flash.read_jedec_id() {
                Ok(id) => {
                    for &b in &id {
                        d[n] = b' ';
                        n += 1;
                        n = push_hex8(&mut d, n, u32::from(b));
                    }
                    d[n] = b'\r';
                    d[n + 1] = b'\n';
                    n += 2;
                    send_direct(&d[..n]);
                }
                Err(_) => sender.push(b"[flash] jedec FAIL
"),
            }
        }
        // r254: 'y' prints the I2C start-delay knob; 'y<n>' sets it (CPU
        // cycles) in the battery domain first. It takes effect at the next
        // boot and survives soft resets, not a power cycle.
        #[cfg(feature = "i2c-trace")]
        b'y' => {
            let mut cycles: u32 = 0;
            let mut any = false;
            for &b in &cmd[1..] {
                if b.is_ascii_digit() {
                    cycles = cycles * 10 + u32::from(b - b'0');
                    any = true;
                } else {
                    break;
                }
            }
            if any {
                console::dbg_set_i2c_delay((cycles & 0xFFFF) as u16);
            }
            let mut d = [0u8; 64];
            let mut n = 0;
            for &b in b"[i2c] start delay=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, u32::from(console::dbg_i2c_delay()));
            for &b in b" cycles\r\n" {
                d[n] = b;
                n += 1;
            }
            send_direct(&d[..n]);
        }
        // r254: the trace's second half — where each transfer's longest
        // poll gap began (the cycle counter) and the flag the driver was
        // waiting for. Must stay above the bare 'z' arm (the r212 rule).
        #[cfg(feature = "i2c-trace")]
        b'z' if cmd == b"z2" => {
            let mut index = 0usize;
            embassy_at32::i2c::trace::with_entries(|entries| {
                for entry in entries {
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    for &b in b"[z2] " {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_hex8(&mut d, n, index as u32);
                    d[n] = b' ';
                    n += 1;
                    n = push_hex16(&mut d, n, entry.gap_start >> 16);
                    n = push_hex16(&mut d, n, entry.gap_start & 0xFFFF);
                    d[n] = b' ';
                    d[n + 1] = b'0' + entry.gap_step;
                    d[n + 2] = b'\r';
                    d[n + 3] = b'\n';
                    send_direct(&d[..n + 4]);
                    index += 1;
                }
            });
        }
        // r254: the I2C trace (embassy-at32 i2c::trace) — one line per
        // transfer since boot, oldest first: the index, the cycle counter
        // at the call and the return, the address (ff = a marker), the
        // operations, their lengths, the result (0 ok, else the driver's
        // error code), the SCL/SDA lines at the call and the return, the
        // longest poll gap inside the transfer, STS1, STS2.
        // fnb58-research/i2ctrace.py sends this and decodes it.
        #[cfg(feature = "i2c-trace")]
        b'z' => {
            fn push_hex32(buf: &mut [u8], pos: usize, v: u32) -> usize {
                let n = push_hex16(buf, pos, v >> 16);
                push_hex16(buf, n, v & 0xFFFF)
            }
            let mut index = 0usize;
            let ((), dropped) = embassy_at32::i2c::trace::with_entries(|entries| {
                for entry in entries {
                    let mut d = [0u8; 64];
                    let mut n = 0;
                    for &b in b"[zt] " {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_hex8(&mut d, n, index as u32);
                    for &b in b" " {
                        d[n] = b;
                        n += 1;
                    }
                    n = push_hex32(&mut d, n, entry.start);
                    d[n] = b' ';
                    n += 1;
                    n = push_hex32(&mut d, n, entry.end);
                    d[n] = b' ';
                    n += 1;
                    n = push_hex8(&mut d, n, u32::from(entry.address));
                    d[n] = b' ';
                    n += 1;
                    n = push_hex8(&mut d, n, u32::from(entry.ops));
                    d[n] = b' ';
                    n += 1;
                    n = push_hex8(&mut d, n, u32::from(entry.lens));
                    d[n] = b' ';
                    n += 1;
                    d[n] = b'0' + entry.result;
                    d[n + 1] = b' ';
                    d[n + 2] = b'0' + entry.pins_in;
                    d[n + 3] = b' ';
                    d[n + 4] = b'0' + entry.pins_out;
                    d[n + 5] = b' ';
                    n += 6;
                    n = push_hex32(&mut d, n, entry.longest_poll_gap);
                    d[n] = b' ';
                    n += 1;
                    n = push_hex16(&mut d, n, u32::from(entry.sts1));
                    d[n] = b' ';
                    n += 1;
                    n = push_hex16(&mut d, n, u32::from(entry.sts2));
                    d[n] = b'\r';
                    d[n + 1] = b'\n';
                    n += 2;
                    send_direct(&d[..n]);
                    index += 1;
                }
            });
            let mut d = [0u8; 64];
            let mut n = 0;
            for &b in b"[zt] n=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, index as u32);
            for &b in b" dropped=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, dropped);
            d[n] = b'\r';
            d[n + 1] = b'\n';
            send_direct(&d[..n + 2]);
        }
        b'f' => {
            let mut sector: u32 = 0;
            let mut any = false;
            for &b in &cmd[1..] {
                if b.is_ascii_digit() {
                    sector = sector * 10 + u32::from(b - b'0');
                    any = true;
                } else {
                    break;
                }
            }
            if any && sector < 4096 {
                send_sector_dump(flash, sector);
            } else {
                sender.push(b"[flash] sector out of range (0..4095)
");
            }
        }
        // r212: the GUARDED 'a' commands must precede the bare 'a' arm —
        // a plain `b'a'` match swallowed "af"/"ad" before their guards
        // could run (match arms take the first that matches).
        b'a' if cmd == b"af" => {
            qc_task::commit_afc();
            send_direct(b"[afc] console commit\r\n");
        }
        // r211: the DIRECT variant — no QC2 handshake, plain D+ 0.6 V
        // then the wire exchange (the Samsung reference phone's shape).
        b'a' if cmd == b"ad" => {
            qc_task::commit_afc_direct();
            send_direct(b"[afc] console direct commit\r\n");
        }
        // r259: QC2 fixed target + commit from the console (Q5 = stop/
        // 5 V, Q9, Q12, Q20) — the QC2 screen's row choice and OK.
        b'Q' if matches!(cmd, b"Q5" | b"Q9" | b"Q12" | b"Q20") => {
            let idx = match cmd {
                b"Q9" => 1,
                b"Q12" => 2,
                b"Q20" => 3,
                _ => 0,
            };
            qc_task::TARGET.store(idx, Ordering::Relaxed);
            qc_task::commit_fixed();
            send_direct(b"[qc] console qc2 commit\r\n");
        }
        // r259: QC3 continuous target + commit, "C<mV>" (clamped to
        // M3_MIN_MV..=M3_MAX_MV, snapped to the 200 mV step).
        b'C' if cmd.len() > 1 && cmd[1..].iter().all(u8::is_ascii_digit) => {
            let mut mv: u32 = 0;
            for &c in &cmd[1..] {
                mv = (mv * 10 + u32::from(c - b'0')).min(99_999);
            }
            let step = u32::from(qc_protocol::qc3::STEP_MV);
            let mv = (mv / step * step).clamp(
                u32::from(qc_task::M3_MIN_MV),
                u32::from(qc_task::M3_MAX_MV),
            ) as u16;
            qc_task::M3_TARGET.store(mv, Ordering::Relaxed);
            qc_task::commit_continuous();
            send_direct(b"[qc] console qc3 commit\r\n");
        }
        // r271: the CABLE screen's ask from the console ("K"), as
        // Press::CableAsk does it (bench repro of the e-marker read).
        // r272: the cable page's section map, "Kp": the raw section count
        // and the sections LEFT/RIGHT stop on ('#' shown, '.' skipped).
        b'K' if cmd == b"Kp" => {
            let data = pd_task::CABLE.lock(|cell| *cell.borrow());
            let sections = crate::cable_page::sections(&data).max(1);
            let mut d = [0u8; 96];
            let mut n = 0;
            for &b in b"[cable] sections " {
                d[n] = b;
                n += 1;
            }
            let mut page = 0;
            loop {
                if n >= d.len() - 2 {
                    break;
                }
                let next =
                    crate::cable_page::step(&data, page, 1, &pd_task::CABLE_SVID_STORE);
                d[n] = b'#';
                n += 1;
                // Every raw section between this shown one and the next
                // is a skipped one.
                let mut skipped = page + 1;
                while skipped < sections && skipped != next && n < d.len() - 2 {
                    d[n] = b'.';
                    n += 1;
                    skipped += 1;
                }
                if next <= page {
                    break;
                }
                page = next;
            }
            d[n] = b'\r';
            d[n + 1] = b'\n';
            send_direct(&d[..n + 2]);
        }
        b'K' if cmd == b"K" => {
            pd_task::ask_cable();
            if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                send_direct(b"[cable] console ask\r\n");
            } else {
                send_direct(b"[cable] console ask: session start\r\n");
                pd_task::request_restart();
            }
        }
        // r257: AFC target + commit from the console (A5 = stop/5 V,
        // A9, A12), the AFC screen's row choice and OK.
        b'A' if cmd == b"A5" || cmd == b"A9" || cmd == b"A12" => {
            let mv = match cmd {
                b"A9" => 9000,
                b"A12" => 12000,
                _ => 5000,
            };
            qc_task::AFC_TARGET.store(mv, Ordering::Relaxed);
            qc_task::commit_afc();
            send_direct(b"[afc] console target commit\r\n");
        }
        // r269: Huawei FCP target + commit (F5 = stop/5 V, F9, F12), the
        // FCP screen's row choice and OK.
        b'F' if cmd == b"F5" || cmd == b"F9" || cmd == b"F12" => {
            let mv = match cmd {
                b"F9" => 9000,
                b"F12" => 12000,
                _ => 5000,
            };
            qc_task::FCP_TARGET.store(mv, Ordering::Relaxed);
            qc_task::commit_fcp();
            send_direct(b"[fcp] console target commit\r\n");
        }
        // r269: 'Fd' toggles the FCP/SCP D+ level experiment (0.6 V
        // BC1.2 source by default, 2.8 V VDP_SRC_SCP when on).
        b'F' if cmd == b"Fd" => {
            let on = !qc_task::SW_DP_SCP.load(Ordering::Relaxed);
            qc_task::SW_DP_SCP.store(on, Ordering::Relaxed);
            send_direct(if on {
                b"[sw] fcp/scp d+ = 2800mV\r\n"
            } else {
                b"[sw] fcp/scp d+ = 600mV\r\n"
            });
        }
        // r269: Huawei SCP setpoint + commit, "S<mV>" (S5000 = stop; the
        // adapter's step and ratings snap the request, an FCP-only
        // adapter falls back to its highest listed level not above it).
        b'S' if cmd.len() > 1 && cmd[1..].iter().all(u8::is_ascii_digit) => {
            let mut mv: u32 = 0;
            for &c in &cmd[1..] {
                mv = (mv * 10 + u32::from(c - b'0')).min(99_999);
            }
            let mv = mv.clamp(
                u32::from(trigger_core::single_wire::SCP_MIN_MV),
                u32::from(trigger_core::single_wire::SCP_MAX_MV),
            ) as u16;
            qc_task::SCP_TARGET.store(mv, Ordering::Relaxed);
            qc_task::commit_scp();
            send_direct(b"[scp] console target commit\r\n");
        }
        // r214: ping-width sweep after the next DCP entry.
        b'a' if cmd == b"ar" => {
            qc_task::AFC_PROBE.store(true, Ordering::Relaxed);
            send_direct(b"[afc] probe armed: next AFC commit probes\r\n");
        }
        b'a' if cmd == b"ap" => {
            qc_task::PING_SWEEP.store(true, Ordering::Relaxed);
            qc_task::commit_afc();
            send_direct(b"[afc] ping sweep armed\r\n");
        }
        // r204: one-shot diagnostic scan of the ADC1 pin block (PA0..PA7
        // = IN0..IN7) with forced long sample windows — read-only. With
        // the DUT charger connected, shows which pin (if any) carries
        // the ~0.6 V / ~745-count diode-bias signature.
        b'a' => {
            for half in 0..2u8 {
                let mut d = [0u8; 64];
                let mut n = 0;
                for &b in b"[adc] " {
                    d[n] = b;
                    n += 1;
                }
                for ch in half * 4..half * 4 + 4 {
                    d[n] = b'c';
                    d[n + 1] = b'0' + ch;
                    d[n + 2] = b'=';
                    n += 3;
                    match adc::probe_raw(ch) {
                        Some(v) => n = push_dec(&mut d, n, u32::from(v)),
                        None => {
                            d[n] = b'-';
                            d[n + 1] = b'-';
                            n += 2;
                        }
                    }
                    d[n] = b' ';
                    n += 1;
                }
                if half == 1 {
                    for &b in b"vr=" {
                        d[n] = b;
                        n += 1;
                    }
                    match adc::read_vref_raw() {
                        Some(v) => n = push_dec(&mut d, n, u32::from(v)),
                        None => {
                            d[n] = b'-';
                            d[n + 1] = b'-';
                            n += 2;
                        }
                    }
                }
                d[n] = b'\r';
                d[n + 1] = b'\n';
                send_direct(&d[..n + 2]);
            }
        }
        // r204: ripple self-test — one CH17 (VREFINT) burst through the
        // exact capture machinery; the ripple task logs the outcome.
        b'r' if cmd == b"rs" => {
            ripple::SELFTEST.store(true, Ordering::Relaxed);
            send_direct(b"[ripple] selftest armed\r\n");
        }
        // r205: the 32-bit-wide variant of the same CH17 burst.
        b'r' if cmd == b"r2" => {
            ripple::SELFTEST2.store(true, Ordering::Relaxed);
            send_direct(b"[ripple] selftest32 armed\r\n");
        }
        // r205: the memory-to-memory DMA probe.
        b'm' => {
            ripple::SELFTEST_M2M.store(true, Ordering::Relaxed);
            send_direct(b"[ripple] m2m armed\r\n");
        }
        // r184: soft-reset into the bootloader's update mode via the
        // battery-domain cookie (BPR DT2 = 0xB007, consumed + cleared by
        // bootloader/src/main.rs). The ack goes out through send_direct
        // (bounded busy retry) and a short drain delay; the USB IRQs die
        // at the reset right after it. r187: the ack carries the DT2
        // read-back — if the backup domain dropped the write, this line
        // says so instead of promising a bootloader handoff that will
        // never happen.
        // r239e: a plain reboot for diagnostics - the `run-bootloader`
        // handoff's little sibling: same reset, no BPR request, so the
        // app restarts (or the bootloader if OK is held at boot).
        // MUST stay before the rec arms' catch-all (match order).
        b'r' if cmd == b"reboot" => {
            send_direct(b"[app] reboot\r\n");
            cortex_m::asm::delay(192_000 * 100); // ~100 ms CDC drain
            cortex_m::peripheral::SCB::sys_reset();
        }
        b'r' if cmd == b"run-bootloader" => {
            let rb = request_bootloader();
            let mut d = [0u8; 64];
            let mut n = 0;
            for &b in b"[app] bootloader requested rb=" {
                d[n] = b;
                n += 1;
            }
            n = push_hex8(&mut d, n, u32::from(rb));
            for &b in b", rebooting\r\n" {
                d[n] = b;
                n += 1;
            }
            send_direct(&d[..n]);
            cortex_m::asm::delay(192_000 * 100); // ~100 ms CDC drain
            cortex_m::peripheral::SCB::sys_reset();
        }
        // r239: the recorder's console commands: `ri` = the log's
        // info line, `rd <first> <count>` = the records as hex lines
        // (6 records = 48 hex chars per 64-byte line; the exporter
        // walks ranges). Read-only over the shared flash - the dump
        // blocks the main loop while it runs (the 'f' dump's
        // precedent), so keep chunks modest.
        b'r' if cmd == b"ri" => {
            let count = rec::count();
            let state: &[u8] = match rec::state() {
                rec::NO_LOG => b"idle",
                rec::RUNNING => b"run",
                rec::STOPPED => b"stop",
                _ => b"clear",
            };
            let mut d = [0u8; 64];
            let mut n = 0;
            for &b in b"[rec] state=" {
                d[n] = b;
                n += 1;
            }
            for &b in state {
                d[n] = b;
                n += 1;
            }
            for &b in b" n=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, count);
            for &b in b" int=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(&mut d, n, rec::interval());
            for &b in b"s cur=" {
                d[n] = b;
                n += 1;
            }
            n = push_dec(
                &mut d,
                n,
                crate::rec::REC_FIRST + count / crate::rec::SAMPLES_PER_SECTOR,
            );
            for &b in b"\r\n" {
                d[n] = b;
                n += 1;
            }
            send_direct(&d[..n]);
        }
        b'r' if cmd.starts_with(b"rd ") => {
            // `rd <first> <count>`: two decimal args, bounded by the
            // log and by one command's reasonable dump size.
            let args = &cmd[3..];
            let mut vals = [0u32; 2];
            let mut got = 0;
            let mut v: u32 = 0;
            let mut in_num = false;
            for &c in args {
                if c.is_ascii_digit() {
                    v = v.saturating_mul(10).saturating_add(u32::from(c - b'0'));
                    in_num = true;
                } else if in_num {
                    if got < 2 {
                        vals[got] = v;
                    }
                    got += 1;
                    v = 0;
                    in_num = false;
                }
            }
            if in_num && got < 2 {
                vals[got] = v;
                got += 1;
            }
            let total = rec::count();
            if got != 2 || rec::state() == rec::NO_LOG {
                sender.push(b"[rec] ERR args (rd <first> <count>)\r\n");
            } else if vals[0] >= total {
                sender.push(b"[rec] ERR past end\r\n");
            } else {
                let first = vals[0];
                let n_dump = vals[1].min(total - first).min(8192);
                let mut d = [0u8; 40];
                let mut w = 0;
                for &b in b"[rec] dump f=" {
                    d[w] = b;
                    w += 1;
                }
                w = push_dec(&mut d, w, first);
                for &b in b" n=" {
                    d[w] = b;
                    w += 1;
                }
                w = push_dec(&mut d, w, n_dump);
                for &b in b"\r\n" {
                    d[w] = b;
                    w += 1;
                }
                send_direct(&d[..w]);
                // 6 records (48 hex chars) per 64-byte line.
                let mut i = first;
                while i < first + n_dump {
                    let mut line = [0u8; 64];
                    let mut w = 0;
                    for &b in b"[rec] d " {
                        line[w] = b;
                        w += 1;
                    }
                    let per = (first + n_dump - i).min(6);
                    let mut ok = true;
                    for _ in 0..per {
                        match rec::read_word(flash, i) {
                            Ok(word) => {
                                for shift in [24u32, 16, 8, 0] {
                                    w = push_hex8(&mut line, w, (word >> shift) & 0xFF);
                                }
                                i += 1;
                            }
                            Err(()) => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if !ok {
                        sender.push(b"[rec] ERR read\r\n");
                        break;
                    }
                    line[w] = b'\r';
                    line[w + 1] = b'\n';
                    send_direct(&line[..w + 2]);
                }
            }
        }
        // r239: the catch-all must NOT swallow `run-bootloader`
        // (match arms run in order; the reset command is registered
        // further down and starts with 'r' too).
        b'r' if cmd != b"run-bootloader" => {
            sender.push(b"[rec] ERR cmd (ri | rd <first> <count>)\r\n");
        }
        // r221: the applied calibration + the meter's raw state (the
        // wizard's inputs) — hardware verification without navigating.
        // r236: the caps/PPS evidence dump — the observation's count,
        // every raw object slot and the PPS store's fields.
        _ => {}
    }
}

/// Send one line directly, retrying while the previous USB packet is
/// still in flight (bounded).
fn send_direct(line: &[u8]) {
    for _ in 0..50_000 {
        if unsafe { fnb58_usb_send(line.as_ptr(), line.len() as u16) } == 0 {
            return;
        }
        cortex_m::asm::delay(2000);
    }
}

/// Dump one 4 KiB flash sector as hex lines (16 bytes per line, direct
/// sends). READ-ONLY: the flash driver has no write/erase code at all.
fn send_sector_dump(flash: &mut flash::Flash, sector: u32) {
    static mut SECTOR: [u8; flash::SECTOR_SIZE] = [0; flash::SECTOR_SIZE];
    // r133: the header buffer was 16 bytes while "[flash] sector 1\r\n"
    // alone is 18 — a bounds panic that killed the device on every
    // f-command before the queued echo could reach the wire.
    let mut d = [0u8; 32];
    let mut n = 0;
    for &b in b"[flash] sector " {
        d[n] = b;
        n += 1;
    }
    n = push_dec(&mut d, n, sector);
    d[n] = b'\r';
    d[n + 1] = b'\n';
    n += 2;
    send_direct(&d[..n]);

    // SAFETY: single task; only this command handler touches the buffer.
    let sector_buf = unsafe { &mut *core::ptr::addr_of_mut!(SECTOR) };
    if flash.read_sector(sector, sector_buf).is_err() {
        send_direct(b"[flash] read FAIL\r\n");
        return;
    }
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    // 16 bytes per line: 8 (addr+colon) + 48 (hex) = 56, inside the
    // 64-byte USB packet AND the line buffer (r126's 24-byte lines
    // overflowed the 64-byte buffer at the 19th byte -> panic).
    let mut line = [0u8; 64];
    for (li, chunk) in sector_buf.chunks(16).enumerate() {
        let mut n = 0;
        let addr = (sector as usize * flash::SECTOR_SIZE) + li * 16;
        // 6-hex-digit address (no alloc: format! would need it).
        for shift in [20u8, 16, 12, 8, 4, 0] {
            line[n] = HEX[((addr as u32) >> shift & 0xF) as usize];
            n += 1;
        }
        line[n] = b':';
        n += 1;
        for &b in chunk {
            line[n] = b' ';
            n += 1;
            n = push_hex8(&mut line, n, u32::from(b));
        }
        line[n] = b'\r';
        line[n + 1] = b'\n';
        n += 2;
        send_direct(&line[..n]);
    }
}


/// r289: the legacy page's pending target in mV (what its OK would
/// request) — stored with the PD-ACTIVE modal's TRIGGER-page boot.
fn legacy_target_mv(protocol: trigger_core::menu::Protocol) -> u16 {
    use trigger_core::menu::Protocol;
    match protocol {
        Protocol::Qc2 => qc_task::TARGETS_MV
            .get(usize::from(qc_task::TARGET.load(Ordering::Relaxed)))
            .copied()
            .unwrap_or(5000),
        Protocol::Qc3 => qc_task::M3_TARGET.load(Ordering::Relaxed),
        Protocol::Afc => qc_task::AFC_TARGET.load(Ordering::Relaxed),
        Protocol::Fcp => qc_task::FCP_TARGET.load(Ordering::Relaxed),
        Protocol::Scp => qc_task::SCP_TARGET.load(Ordering::Relaxed),
        _ => 0,
    }
}

/// r289: put a stored legacy target back after the PD-ACTIVE reboot
/// (only values the page itself can select; anything else keeps the
/// page's default).
fn restore_legacy_target(protocol: trigger_core::menu::Protocol, mv: u16) {
    use trigger_core::menu::Protocol;
    match protocol {
        Protocol::Qc2 => {
            if let Some(i) = qc_task::TARGETS_MV.iter().position(|&t| t == mv) {
                qc_task::TARGET.store(i as u8, Ordering::Relaxed);
            }
        }
        Protocol::Qc3 => {
            if (qc_task::M3_MIN_MV..=qc_task::M3_MAX_MV).contains(&mv) {
                qc_task::M3_TARGET.store(mv, Ordering::Relaxed);
            }
        }
        Protocol::Afc => {
            if qc_task::AFC_TARGETS_MV.contains(&mv) {
                qc_task::AFC_TARGET.store(mv, Ordering::Relaxed);
            }
        }
        Protocol::Fcp => {
            if qc_task::FCP_TARGETS_MV.contains(&mv) {
                qc_task::FCP_TARGET.store(mv, Ordering::Relaxed);
            }
        }
        Protocol::Scp => {
            let (lo, hi) = qc_task::scp_ui_range();
            if (lo..=hi).contains(&mv) {
                qc_task::SCP_TARGET.store(mv, Ordering::Relaxed);
            }
        }
        _ => {}
    }
}
