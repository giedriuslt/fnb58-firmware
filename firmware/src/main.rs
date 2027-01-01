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
mod pc_link;
mod pd_phy;
mod pd_task;
mod qc_task;
mod ufcs_phy;
mod ripple;
mod settings;
mod buttons;
mod buzzer;
mod rec;
mod flash;
mod font;
mod kxtj3;
mod lcd;
mod ui;

// r167: the console/fault glue lives in console.rs, shared verbatim with
// the pdmin probe bin — one source of truth for the log path.
pub(crate) use console::*;

/// r216: idle-dim state, module-level so the console 'b' toggle in
/// `run_flash_command` stays consistent with the main loop's logic.
/// Millis are boot-relative and the arithmetic wraps (the ui.rs
/// qc_dyn_at pattern); BL_LAST_ACTIVITY starts at 0 so the first minute
/// counts from boot.
static BL_LAST_ACTIVITY: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static BL_DIMMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// r340: the idle screen's brightness in percent (SET: IDLE SCREEN), 0 =
/// dark.
fn idle_percent() -> u32 {
    if settings::idle_screen_off() { 0 } else { 20 }
}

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
/// r357: console 'pl' - the SET screen's PC PROTOCOL row, armed like 'pp'.
static LINK_TOGGLE_ARMED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// r239d: the meter arm's last-read health, for the transition logs.
static METER_WAS_OK: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(true);



/// Build tag, carried on every [meter] console line so a paste can
/// never be mistaken for another build (the boot banner is usually lost
/// before the host opens the port). A release build (CI on a vX.Y.Z tag)
/// sets FNB58_VERSION to the tag, so the release reports "v1.0.0"
/// instead of the bench round number.
const BUILD: &[u8] = match option_env!("FNB58_VERSION") {
    Some(v) => v.as_bytes(),
    None => b"r371",
};
/// r363: the least time from the end of one RIPPLE plot to the next.
const RIPPLE_REST: Duration = Duration::from_millis(60);
/// r305: the most missed REC slots one late pass fills before the
/// recorder re-anchors its timeline instead (one minute at the 1 s
/// interval; each fill is one 4-byte program). r306: the fills are GAP
/// records (rec::sample_gap), no longer copies of the late reading.
const REC_CATCHUP_MAX: u64 = 60;
/// r306: boot-relative ms at which the main loop reads the LEXT stable
/// flag once (the old busy-wait probe's bound).
const LEXT_CHECK_MS: u32 = 2_000;

use crate::ui::Press;
use crate::ui::Screen;
use crate::ui::SetMode;
use crate::ui::Ui;
use core::sync::atomic::Ordering;
use embassy_executor::Spawner;
use embassy_time::Duration;
use embassy_time::Timer;
use embassy_time::with_timeout;

// --- the TPA626 meter on the shared I2C1 bus (INA226 protocol) ---
use embedded_hal_async::i2c::Operation;
use embedded_hal_async::i2c::I2c as _;

async fn tpa_write(bus: &mut embassy_at32::i2c::I2c, reg: u8, val: u16) -> Result<(), embassy_at32::i2c::Error> {
    let wr = [reg, (val >> 8) as u8, val as u8];
    bus.transaction(0x40, &mut [Operation::Write(&wr)]).await
}
async fn tpa_read(bus: &mut embassy_at32::i2c::I2c, reg: u8) -> Result<u16, embassy_at32::i2c::Error> {
    let reg_buf = [reg];
    let mut buf = [0u8; 2];
    bus.transaction(
        0x40,
        &mut [Operation::Write(&reg_buf), Operation::Read(&mut buf)],
    )
    .await?;
    Ok(((buf[0] as u16) << 8) | buf[1] as u16)
}

/// The meter's averaging (TPA626 CONFIG, both continuous). The screen: AVG=64,
/// a fresh result every ~140 ms.
const METER_CONFIG: u16 = 0x4897;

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
    // see adc.rs): the PC-link reports and the console heartbeat both read
    // it. ---
    adc::init();

    // --- r216: backlight PWM on PB3 (TMR2 CH2) before any screen work;
    // starts at 100% — the main loop dims on idle. r217: the TMR2_MUX readback
    // lands in the boot ring (0b01 = the remap stuck; the r216 build
    // wrote REMAP before the IOMUX clock was on and the backlight sat
    // dead). ---
    let bl_mux = unsafe { backlight::init(clocks.timer1_hz()) };
    {
        let mut d = [0u8; 40];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"[bl] mux=");
        const HEX: &[u8; 16] = b"0123456789abcdef";
        n = push_byte(&mut d, n, HEX[usize::from(bl_mux & 0xF)]);
        let verdict: &[u8] = if bl_mux == 1 { b" ok\r\n" } else { b" WRONG\r\n" };
        n = push_bytes(&mut d, n, verdict);
        boot_log().push(&d[..n]);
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
        // r314: USART2's clock for the UFCS bit rates.
        ufcs_phy::PCLK1_HZ.store(clocks.pclk1_hz, Ordering::Relaxed);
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
            n = push_bytes(&mut d, n, b"[i2c] start delay=");
            n = push_dec(&mut d, n, u32::from(delay));
            n = push_crlf(&mut d, n);
            console::boot_log().push(&d[..n]);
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
    // Vendor USB init: one device with the CDC console and the PC link's HID
    // interface (r353, c/fnb58_composite.c). r357: after the settings, which
    // say whose USB id it has.
    unsafe { fnb58_usb_init(u32::from(settings::pc_link_k2())) };
    // r233/r238 FIX: the boot-chosen passthrough spawns the receive-only
    // SNIFFER instead of the sink session (the r226 settings row's own
    // contract). r264: the dispatch moved here, after settings::open —
    // before it PASSTHROUGH always read its OFF default. Holding BACK
    // while plugging in skips passthrough for this boot (the escape if
    // the sniffer ever leaves the VBUS-powered meter power-cycling).
    // r284: a sink boot for a stored target opens that target's page
    // (the page whose OK armed it), not POWER.
    let mut boot_screen: Option<(Screen, u16)> = None;
    // r311: set when the stored-target sink boot negotiates from power-on
    // (see the wait before lcd.init below).
    let mut sink_booting = false;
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
            // r328: after an MCU-only reset the listener first makes sure the
            // charger let go of the contract; the page stays stored until then
            // (see pd_task::BOOT_CHECK).
            let flags = unsafe { embassy_at32::pac::at32f403a::CRM::steal() }
                .ctrlsts()
                .read()
                .bits()
                >> 26;
            if fusb302_pd::hard_reset::check_at_boot(flags as u8)
                && (skip || !settings::passthrough())
            {
                pd_task::BOOT_CHECK.store(pd_task::BOOT_CHECK_DUE, Ordering::Relaxed);
            } else {
                settings::save_boot(&mut flash, &mut store, 0);
            }
            if row == DETECT_ROW {
                boot_screen = Some((Screen::Detect, mv));
            } else if let Some(&protocol) =
                trigger_core::menu::Protocol::ALL.get(usize::from(row))
            {
                restore_legacy_target(protocol, mv);
                boot_screen = Some((crate::ui::protocol_screen(protocol), mv));
            }
            let mut d = [0u8; 48];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[ui] boot: trigger page row=");
            n = push_dec(&mut d, n, u32::from(row));
            n = push_bytes(&mut d, n, b" mv=");
            n = push_dec(&mut d, n, u32::from(mv));
            n = push_bytes(&mut d, n, b"\r\n");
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
            n = push_bytes(&mut d, n, head);
            n = push_dec(&mut d, n, embassy_time::Instant::now().as_millis() as u32);
            n = push_bytes(&mut d, n, b" waited=");
            n = push_dec(&mut d, n, wait_from.elapsed().as_millis() as u32);
            n = push_bytes(&mut d, n, b"\r\n");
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
                n = push_bytes(&mut d, n, b"[pd] sink boot: stored target k=");
                n = push_dec(&mut d, n, u32::from(kind));
                n = push_bytes(&mut d, n, b" mv=");
                n = push_dec(&mut d, n, u32::from(mv));
                n = push_bytes(&mut d, n, b"\r\n");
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
                sink_booting = true;
            } else {
                pd_task::SKIP_RESUME.store(skip, Ordering::Relaxed);
                spawner.spawn(pd_task::run().expect("one pd task"));
                // r319: the listener's receiver up first (~25 ms), as the
                // passthrough sniffer above.
                let wait_from = embassy_time::Instant::now();
                while !pd_task::LISTEN_FIRST.load(Ordering::Acquire)
                    && wait_from.elapsed().as_millis() < 100
                {
                    Timer::after_millis(1).await;
                }
            }
        }
    }
    // r226: the energy journal — prepare the pair, recover the newest
    // checkpoint read-only, and start the tracker from it (kws-x1
    // main.rs:1052). The journal keeps only cursor state; the flash is
    // passed per save.
    // r239: the offline recorder's boot recovery — reads the rec meta,
    // recovers the write cursor, auto-resumes an interrupted log. r370: a log
    // of an older format is moved from the main loop.
    rec::recover(&mut flash);
    // r370: a detection run that a restart broke off. One try is used up in
    // flash before anything else, so it can never restart without end.
    let mut detect_log = None;
    let mut detect_resumed = None;
    if !rec::old_log() {
        match trigger_core::detect_log::resume(&mut flash) {
            Ok((log, state)) => {
                detect_log = Some(log);
                detect_resumed = state;
            }
            Err(()) => say(b"[det] log FAIL: no resume\r\n"),
        }
    }
    if let Some(state) = detect_resumed {
        let mut d = [0u8; 48];
        let mut n = push_bytes(&mut d, 0, b"[det] restarted in a run: step=");
        n = push_dec(&mut d, n, u32::from(state.step) + 1);
        n = push_bytes(&mut d, n, b" try=");
        n = push_dec(&mut d, n, u32::from(state.tries));
        n = push_crlf(&mut d, n);
        say(&d[..n]);
        qc_task::detect::restore(state);
        // A page stored for this boot goes first.
        if boot_screen.is_some() {
            qc_task::detect::stop();
            detect_resumed = None;
        } else {
            boot_screen = Some((Screen::Detect, 0));
        }
    }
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
    // drives it; None = not recording). r305: an ABSOLUTE timeline —
    // sample n is due at anchor + n x interval and the next due instant
    // advances by whole intervals, never from the write time, so the
    // log's n x interval axis no longer drifts long. START and RESUME
    // reset it (a pause stretches nothing, as before).
    let mut next_rec_at: Option<u64> = None;
    // r227: the graph's per-second history (RAM only, kws-x1
    // main.rs:1084 — no flash wear, a restart clears it).
    let mut power_history = settings_core::power_history::History::default();
    if let Some(t) = energy_journal.as_ref().map(|s| s.totals()) {
        let mut d = [0u8; 64];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"[en] loaded mah=");
        n = push_dec(&mut d, n, t.milliamp_hours() as u32);
        n = push_bytes(&mut d, n, b" mwh=");
        n = push_dec(&mut d, n, t.milliwatt_hours() as u32);
        for &b in b"
" {
            n = push_byte(&mut d, n, b);
        }
        say(&d[..n]);
    }
    // r311: the stored-target sink boot negotiates from power-on, and the
    // LCD's full-screen fills (init's clear, the first page) are
    // executor-blocking write_busy loops of ~100-230 ms each. Before r307
    // they started ~0.5 s in (behind init's long waits) and the colour
    // bars, dwell and BUS-held gravity sample pushed the first page past
    // ~1.4 s, so the contract landed first. r307 moved them into the
    // caps->Request window: a GoodCRC'd offer with no Request inside
    // tSenderResponse makes the charger Hard Reset, VBUS drops, and on
    // charger power the meter reboots and comes back listening. Hold the
    // draws until the session stops negotiating (BUSY, the main loop's
    // own draw gate), bounded so a stuck session cannot keep the panel
    // dark.
    if sink_booting {
        let wait_from = embassy_time::Instant::now();
        Timer::after_millis(1).await; // the session sets BUSY at its start
        let mut timed_out = false;
        while pd_task::BUSY.load(Ordering::Relaxed) {
            if wait_from.elapsed().as_millis() >= 3_000 {
                timed_out = true;
                break;
            }
            Timer::after_millis(5).await;
        }
        let mut d = [0u8; 48];
        let mut n = 0;
        n = push_bytes(
            &mut d,
            n,
            if timed_out { b"[pd] sink boot: lcd wait TIMEOUT t=" } else { b"[pd] sink boot: lcd after t=" },
        );
        n = push_dec(&mut d, n, embassy_time::Instant::now().as_millis().min(9_999_999) as u32);
        n = push_crlf(&mut d, n);
        say(&d[..n]);
    }
    lcd.init().await;
    // r307: the colour-bar test screen and its 300 ms dwell are gone (user
    // request) — the panel stays black from init until ui.enter draws the
    // first screen.
    say(b"[lcd] init done\r\n");
    // r121: boot beep — audible confirmation of the PA8 buzzer (pin 29).
    buzzer.buzz(500, 30);

    // --- the meter leases the shared I2C1 bus per read (r113) ---
    // (tpa_read / tpa_write live at module scope since r295: the
    // PC-link stream task reads the meter too.)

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
                    n = push_bytes(&mut d, n, b"[meter] rust i2c mfr ODD=");
                    n = push_hex8(&mut d, n, v as u32);
                    n = push_crlf(&mut d, n);
                    say(&d[..n]);
                }
                Err(_) => say(b"[meter] rust i2c read FAIL\r\n"),
            }
            let _ = tpa_write(bus, 0x00, METER_CONFIG).await;
            // r221b: CAL=2048 — the register spans +/-8.19 A through the
            // confirmed 10 mOhm (0-7 A range).
            let cal: u16 = (5_120_000u32 / 2500u32) as u16; // 10 mOhm, 250 uA LSB
            let _ = tpa_write(bus, 0x05, cal).await;
        }
    }
    say(b"[meter] rust tpa configured\r\n");
    // The PC programs' stream (r357: OpenFNB58's or the WITRN K2's).
    spawner.spawn(pc_link::run().expect("one pc-link task"));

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
        // r307: 4 samples at the 50 Hz output rate after one start-up
        // period (~90 ms), instead of 16 x 25 ms (400 ms) — gravity0 only
        // decides the boot orientation (upside_down), a coarse sign test.
        // The BUS is not held across the waits (the boot PD session
        // shares it).
        Timer::after_millis(30).await;
        let (mut sx, mut sy, mut sz, mut got) = (0i32, 0i32, 0i32, 0i32);
        for i in 0..4 {
            if i > 0 {
                Timer::after_millis(20).await;
            }
            let mut guard = pd_task::BUS.lock().await;
            if let Some(bus) = guard.0.as_mut()
                && let Ok(g) = kxtj3::read(bus).await
            {
                sx += i32::from(g.x);
                sy += i32::from(g.y);
                sz += i32::from(g.z);
                got += 1;
            }
        }
        if got > 0 {
            gravity0.x = (sx / got) as i16;
            gravity0.y = (sy / got) as i16;
            gravity0.z = (sz / got) as i16;
        }
        let mut d = [0u8; 80];
        let mut n = 0;
        n = push_bytes(&mut d, n, b"[accel] kxtj3 ok g0=");
        for v in [gravity0.x, gravity0.y, gravity0.z] {
            let u = v as u16;
            n = push_byte(&mut d, n, b' ');
            n = push_hex8(&mut d, n, u32::from(u >> 8));
            n = push_hex8(&mut d, n, u32::from(u & 0xFF));
        }
        n = push_crlf(&mut d, n);
        say(&d[..n]);
    } else {
        say(b"[accel] kxtj3 FAIL\r\n");
    }

    // --- UI: POWER + PD screens; buttons navigate (r70) ---
    // Buttons: to-GND switches, internal pull-ups latched at init
    // (README pin map: LEFT=PA15, OK=PB4, BACK=PB9, RIGHT=PB8).
    let btns = buttons::Buttons::new();
    let mut sender = Sender::new();
    let mut ui = Ui::new();
    // r256: show the right way up from the first frame — the orientation
    // is absolute now, so a tester powered up upside down starts flipped.
    let boot_flipped = accel_ok && gravity0.upside_down() == Some(true);
    if boot_flipped {
        lcd.set_inverted(true).await;
        ui.rotated = true;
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
                Screen::Qc | Screen::Qc3 | Screen::Afc | Screen::Fcp | Screen::Scp | Screen::Ufcs => {
                    if let Some(protocol) = crate::ui::protocol_of(screen) {
                        ui.trig_sel = protocol;
                    }
                    ui.selecting = true;
                }
                // r367: OK starts it; nothing runs by itself. r370: except
                // the rest of a run that a restart broke off.
                Screen::Detect => ui.detect_ask = detect_resumed.is_none(),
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
    spawner.spawn(buttons::run(btns).expect("one button task"));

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
    let mut ripple_drawn = embassy_time::Instant::now();
    // r221: the calibration wizard's raw-reading window (kws-x1's
    // Average, fed by the meter read below; the wizard's OK steps take
    // its mean) and the held-button repeat state for the entry steps
    // (button bit, direction, next repeat's number, its ms).
    let mut cal_average = settings_core::calibration::Average::default();
    let mut cal_repeat: Option<(u8, i16, u32, u32)> = None;
    // r235: the PPS editors' held-button repeat (kws-x1's PPS_MV/A_REPEAT):
    // (button bit, dir, volts?, next-repeat ms).
    let mut pps_repeat: Option<(u8, i16, bool, u32)> = None;
    // r261: the AVS editor's held-button repeat (kws-x1's AVS_MV_REPEAT,
    // 500 mV): (button bit, dir, next-repeat ms).
    let mut avs_repeat: Option<(u8, i16, u32)> = None;
    // r302: the QC3 / SCP target editors' held-button repeat (one
    // 200 mV / 100 mV step per repeat, like the presses): (button bit,
    // dir, screen, next-repeat ms).
    let mut step_repeat: Option<(u8, i16, Screen, u32)> = None;
    // LEXT probe: enable the 32.768 kHz crystal oscillator on PC14/PC15;
    // its stable flag is checked later. If the board has the RTC crystal
    // footprint populated, lextstbl sets within a second; with nothing
    // fitted it never does.
    // r306: no longer a busy-wait here — up to 2 s of asm::delay froze
    // the executor (the boot PD listener spawned above included) on
    // every boot of a crystal-less board. The main loop reads the flag
    // once at LEXT_CHECK_MS and logs "[boot] lext=N".
    {
        let crm = unsafe { embassy_at32::pac::at32f403a::CRM::steal() };
        let pwc = unsafe { embassy_at32::pac::at32f403a::PWC::steal() };
        // r126: BPDC sits in the battery-backed domain — writes are
        // ignored until the PWC clock is on and PWC.CTRL.BPWEN is set
        // (vendor pwc_battery_powered_domain_access). The r86 probe
        // skipped this, so LEXTEN never actually set.
        crm.apb1en().modify(|_, w| w.pwc().bit(true));
        pwc.ctrl().modify(|_, w| w.bpwen().set_bit());
        crm.bpdc().modify(|_, w| w.lexten().set_bit());
    }
    let mut lext_pending = true;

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
        n = push_bytes(&mut d, n, b"[boot] rst=");
        const HEX: &[u8; 16] = b"0123456789abcdef";
        n = push_byte(&mut d, n, HEX[(rst_flags >> 4) as usize]);
        n = push_byte(&mut d, n, HEX[(rst_flags & 0xF) as usize]);
        n = push_bytes(&mut d, n, b" loop start");
        n = push_crlf(&mut d, n);
        sender.push(&d[..n]);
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
        n = push_bytes(&mut d, n, b"[boot] last stage=");
        n = push_dec(&mut d, n, u32::from(last));
        n = push_bytes(&mut d, n, b" boots=");
        n = push_dec(&mut d, n, u32::from(boots));
        n = push_bytes(&mut d, n, b" dt1rb=");
        n = push_byte(&mut d, n, HEX[((dt1_rb >> 12) & 0xF) as usize]);
        n = push_byte(&mut d, n, HEX[((dt1_rb >> 8) & 0xF) as usize]);
        n = push_byte(&mut d, n, HEX[((dt1_rb >> 4) & 0xF) as usize]);
        n = push_byte(&mut d, n, HEX[(dt1_rb & 0xF) as usize]);
        n = push_bytes(&mut d, n, b" dt2=");
        n = push_byte(&mut d, n, HEX[((dt2 >> 12) & 0xF) as usize]);
        n = push_byte(&mut d, n, HEX[((dt2 >> 8) & 0xF) as usize]);
        n = push_byte(&mut d, n, HEX[((dt2 >> 4) & 0xF) as usize]);
        n = push_byte(&mut d, n, HEX[(dt2 & 0xF) as usize]);
        n = push_crlf(&mut d, n);
        sender.push(&d[..n]);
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
    // r333: the pose when the screen dimmed (None = bright, or motion wake
    // off); the accelerometer poll wakes the screen when it changes.
    let mut dim_pose: Option<kxtj3::Gravity> = None;
    // r343: when idle SETTINGS last read its temperature (None = elsewhere).
    let mut temp_read_ms: Option<u32> = None;
    // Held-button bitmask for the PD session's stop gate (persists across
    // loop iterations; r114 reset it every pass, breaking BACK-stop).
    let mut held: u8 = 0;
    // r340: the buttons whose press only woke the dark screen: their release
    // is not reported either.
    let mut swallowed: u8 = 0;
    // r289: set by the PD-ACTIVE modal's OK — the main loop's reboot
    // fallback deadline (boot-relative millis).
    let mut pd_reboot_at: Option<u32> = None;
    let mut source_watch = fusb302_pd::pd_sniff::SourceWatch::new();

    loop {
        // Wake on a button edge (r348: no longer INT_N's) or every 10 ms
        // as the fallback cadence. The ISR latches line bits and rings
        // the doorbell; nothing is lost when several edges coalesce.
        MAIN_STAGE.store(1, Ordering::Relaxed); // stall watch: doorbell
        let _ = with_timeout(Duration::from_millis(10), DOORBELL.wait()).await;
        // r314: a UFCS exchange is in flight - hold the loop (its LCD
        // draws block the executor for up to ~230 ms, and the qc task must
        // ACK the charger within a few ms). Button edges stay latched in
        // EXTI_LATCH. Bounded, so a stuck flag cannot freeze the UI.
        if qc_task::UFCS_EXCHANGE.load(Ordering::Relaxed) {
            let held_from = embassy_time::Instant::now();
            while qc_task::UFCS_EXCHANGE.load(Ordering::Relaxed)
                && held_from.elapsed().as_millis() < 3_000
            {
                MAIN_SEQ.fetch_add(1, Ordering::Relaxed);
                // The console keeps draining (the 24-line log ring
                // overflowed during a held exchange and lost its lines).
                console::drain_pd_log(&mut sender);
                if boot_log().flush_step(unsafe { fnb58_usb_configured() } == 1) {
                    sender.drain();
                }
                Timer::after_millis(2).await;
            }
        }
        let events = EXTI_LATCH.swap(0, Ordering::AcqRel);
        MAIN_STAGE.store(2, Ordering::Relaxed); // loop body
        MAIN_SEQ.fetch_add(1, Ordering::Relaxed);
        tick = tick.wrapping_add(1);
        // r216: this pass's boot-relative millis (idle-dim timestamping).
        let now_ms = embassy_time::Instant::now().as_millis() as u32;

        // r306: the deferred LEXT check (the old boot probe's 2 s bound).
        // The stable flag lives in BPDC.LEXTSTBL (bit 1); CLKINT.LEXTSTBLF
        // is the interrupt flag and only sets with its enable on.
        if lext_pending && now_ms >= LEXT_CHECK_MS {
            lext_pending = false;
            let crm = unsafe { embassy_at32::pac::at32f403a::CRM::steal() };
            let ok = crm.bpdc().read().lextstbl().bit();
            sender.push(if ok { b"[boot] lext=1\r\n" } else { b"[boot] lext=0\r\n" });
        }

        for line in [4u8, 8, 9, 13, 15] {
            if !isr_seen[line as usize] && events & (1u32 << line) != 0 {
                isr_seen[line as usize] = true;
                let mut d = [0u8; 32];
                let mut n = 0;
                n = push_bytes(&mut d, n, b"[exti] isr line=");
                n = push_dec(&mut d, n, line as u32);
                n = push_bytes(&mut d, n, b" ok\r\n");
                sender.push(&d[..n]);
            }
        }
        if events & (1u32 << 13) != 0 {
            INT_COUNT.fetch_add(1, Ordering::Relaxed);
        }

        // r326: a device's own PD contract closes the trigger pages; decided
        // before any of them draws.
        if !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_lock(&mut lcd, now_ms).await;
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
            ui.draw_sniff(&mut lcd, now_ms).await;
        }

        // r325: the flipped-plug tag in the title bar of every screen. One
        // small draw when it changes.
        if !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_flip(&mut lcd, pd_task::FLIP_PLUG.load(Ordering::Relaxed)).await;
        }

        // r342: the current's arrow on the overview: about 1 ms of SPI four
        // times a second, none while the screen is off.
        if ui.screen == Screen::Power
            && !pd_task::BUSY.load(Ordering::Relaxed)
            && !(BL_DIMMED.load(Ordering::Relaxed) && idle_percent() == 0)
        {
            ui.animate_flow(&mut lcd, now_ms).await;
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
        if rec::state() == rec::MOVING && !pd_task::BUSY.load(Ordering::Relaxed) {
            rec::move_step(&mut flash);
        }
        // r370: the detection run waits for its record. Before its first one
        // the log's other sector is erased, with the lines still released.
        if !rec::old_log()
            && !pd_task::BUSY.load(Ordering::Relaxed)
            && let Some(record) = qc_task::detect::record()
        {
            if detect_log.is_none() {
                detect_log = trigger_core::detect_log::open(&mut flash).ok().map(|(log, _)| log);
            }
            let ok = detect_log.as_mut().is_some_and(|log| {
                (!record.new_run || log.begin(&mut flash).is_ok())
                    && log.append(&mut flash, &record.state).is_ok()
            });
            if !ok {
                sender.push(b"[det] log write FAIL\r\n");
            }
            qc_task::detect::recorded(record.revision, ok);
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
        // r314: the UFCS screen - same gate.
        if ui.screen == Screen::Ufcs && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_ufcs(&mut lcd).await;
        }
        // r261: the TRIGGER picker and the AVS page - same gate (the
        // picker's identity redraws on cursor/status change only).
        if ui.screen == Screen::Trigger && !pd_task::BUSY.load(Ordering::Relaxed) {
            ui.draw_trigger(&mut lcd).await;
        }
        if ui.screen == Screen::Detect && !pd_task::BUSY.load(Ordering::Relaxed) && !ui.pd_modal {
            ui.draw_detect(&mut lcd).await;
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
            // r363: and not before RIPPLE_REST has passed since the last draw:
            // the captures go on meanwhile, so each pass would draw.
            let mut fresh = false;
            if ripple_drawn.elapsed() >= RIPPLE_REST
                && let Some(update) = ripple_updates.try_changed()
                && !ui.ripple_hold
            {
                ripple_reading = update;
                fresh = true;
            }
            let reference = Some(ripple::REFERENCE.load(Ordering::Relaxed));
            ui.draw_ripple(&mut lcd, ripple_reading.as_ref(), reference, fresh)
                .await;
            if fresh {
                ripple_drawn = embassy_time::Instant::now();
            }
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
        // r343: its footer's temperature, at once on entry, then every second.
        if ui.screen != Screen::Settings || ui.set_mode != ui::SetMode::Idle {
            temp_read_ms = None;
        } else if !pd_task::BUSY.load(Ordering::Relaxed)
            && temp_read_ms.is_none_or(|at| now_ms.wrapping_sub(at) >= 1_000)
        {
            temp_read_ms = Some(now_ms);
            if let Some(deci) = adc::read_temp_deci_mean() {
                ui.set_temperature(&mut lcd, deci).await;
            }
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
            DETECT_ROW => {
                ui.enter(&mut lcd, Screen::Detect).await;
                sender.push(b"[ui] detection\r\n");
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
            }
        }

        if LINK_TOGGLE_ARMED.swap(false, Ordering::Relaxed) {
            settings::PC_LINK_K2.fetch_xor(true, Ordering::Relaxed);
            settings::save(
                &mut flash,
                &mut store,
                settings::DIM_MINUTES.load(Ordering::Relaxed),
                settings::ENERGY_IDX.load(Ordering::Relaxed),
                settings::passthrough(),
                settings::REC_IDX.load(Ordering::Relaxed),
                settings::tone_muted(),
                settings::applied(),
            );
            console::HID_COMMAND.signal(());
            if ui.screen == Screen::Settings {
                ui.set_link_k2 = settings::pc_link_k2();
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
                ui.draw_lock(&mut lcd, now_ms).await;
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
                    Screen::Sniff => ui.draw_sniff(&mut lcd, now_ms).await,
                    Screen::Rec => ui.draw_rec(&mut lcd).await,
                    Screen::Cable => ui.draw_cable(&mut lcd).await,
                    Screen::Profiles => ui.draw_profiles(&mut lcd).await,
                    Screen::Qc => ui.draw_qc(&mut lcd).await,
                    Screen::Qc3 => ui.draw_qc3(&mut lcd).await,
                    Screen::Afc => ui.draw_afc(&mut lcd).await,
                    Screen::Fcp => ui.draw_fcp(&mut lcd).await,
                    Screen::Scp => ui.draw_scp(&mut lcd).await,
                    Screen::Ufcs => ui.draw_ufcs(&mut lcd).await,
                    Screen::Trigger => ui.draw_trigger(&mut lcd).await,
                    Screen::Detect => ui.draw_detect(&mut lcd).await,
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
                n = push_bytes(&mut d, n, b"[shot] done n=");
                n = push_dec(&mut d, n, lcd.capture_n);
                n = push_bytes(&mut d, n, b"\r\n");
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
        // r302: the QC3 / SCP target editors' held repeat - one step
        // every 100 ms after a 500 ms delay (the PPS/AVS editors had one,
        // these stepped once per press only).
        if let Some((bit, dir, screen, next_ms)) = step_repeat {
            if ui.screen != screen || held & bit == 0 {
                step_repeat = None;
            } else if (now_ms.wrapping_sub(next_ms) as i32) >= 0 {
                match screen {
                    Screen::Qc3 => {
                        qc_task::cycle_m3_target(dir);
                    }
                    Screen::Ufcs => {
                        qc_task::cycle_ufcs_target(dir);
                    }
                    Screen::Sniff => ui.sniff_step(dir),
                    _ => {
                        qc_task::cycle_scp_target(dir);
                    }
                }
                step_repeat = Some((bit, dir, screen, now_ms.wrapping_add(100)));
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
        // ±10 (one display decade) every 150 ms after a 500 ms delay, and
        // after ten of those (r371) ±100 every 100 ms.
        if let Some((bit, dir, repeat, next_ms)) = cal_repeat {
            if ui.screen != Screen::Cal || held & bit == 0 {
                cal_repeat = None;
            } else if (now_ms.wrapping_sub(next_ms) as i32) >= 0 {
                ui.cal_wizard.step(dir > 0, repeat);
                // From the due time, so the pass length does not slow the
                // rate; a pass longer than the wait drops the lost steps.
                let wait = settings_core::calibration::repeat_wait_ms(repeat + 1);
                let late = now_ms.wrapping_sub(next_ms).min(wait);
                cal_repeat = Some((bit, dir, repeat + 1, now_ms.wrapping_add(wait - late)));
            }
        }

        // Buttons: the button task's debounced changes (r363); events
        // to the console queue, presses drive the UI screens.
        while let Some((i, down)) = buttons::next_event() {
            if !down && swallowed & (1 << i) != 0 {
                swallowed &= !(1 << i);
                continue;
            }
            // r340: on a dark screen the user cannot see what a press would
            // do: it only wakes the screen. No click, no page action, no
            // held bit, no release event.
            if down && BL_DIMMED.load(Ordering::Relaxed) && idle_percent() == 0 {
                swallowed |= 1 << i;
                BL_LAST_ACTIVITY.store(now_ms, Ordering::Relaxed);
                BL_DIMMED.store(false, Ordering::Relaxed);
                backlight::set_percent(100);
                sender.push(b"[bl] wake (button)\r\n");
                continue;
            }
            let name = buttons::Buttons::name(i);
            let mut line = [0u8; 64];
            let mut w = 0;
            w = push_bytes(&mut line, w, b"[btn] ");
            if down {
                w = push_bytes(&mut line, w, name);
            }
            for &b in if down { &b" down\r\n"[..] } else { &b" up\r\n"[..] } {
                w = push_byte(&mut line, w, b);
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
                        let page = if ui.screen == Screen::Detect {
                            Some((DETECT_ROW, 0))
                        } else {
                            crate::ui::protocol_of(ui.screen).map(|protocol| {
                                (protocol.index() as u8, legacy_target_mv(protocol))
                            })
                        };
                        if let Some((row, mv)) = page {
                            settings::save_boot(
                                &mut flash,
                                &mut store,
                                settings_core::boot_trigger_bits(row, mv),
                            );
                        }
                        if ui.pd_modal_drawn && !pd_task::BUSY.load(Ordering::Relaxed) {
                            ui.draw_pd_modal_rebooting(&mut lcd).await;
                        }
                        sender.push(b"[ui] pd active: reboot accepted\r\n");
                        pd_task::request_reboot();
                        // r328: past the 1 s stop hold and the detach (r345).
                        pd_reboot_at = Some(now_ms.wrapping_add(8000));
                    }
                    buttons::BACK => {
                        if ui.screen == Screen::Detect {
                            ui.detect_ask = true;
                        } else {
                            ui.selecting = true;
                        }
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
                        Screen::Qc
                            | Screen::Qc3
                            | Screen::Afc
                            | Screen::Fcp
                            | Screen::Scp
                            | Screen::Ufcs
                    ) && pd_task::blocks_legacy()
                        // r319: a device's own PD contract is not ours to
                        // end by a reboot: the QC task refuses (PD BUSY).
                        && !pd_task::external_pd()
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
                    } else if ui.screen == Screen::Ufcs {
                        qc_task::commit_ufcs();
                        sender.push(b"[ufcs] commit\r\n");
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
                        settings::MOTION_WAKE_OFF.store(ui.set_wake_off, Ordering::Relaxed);
                        settings::IDLE_SCREEN_OFF.store(ui.set_idle_off, Ordering::Relaxed);
                        settings::PC_LINK_K2.store(ui.set_link_k2, Ordering::Relaxed);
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
                        console::HID_COMMAND.signal(()); // pc_link looks at the setting
                        ui.set_mode = SetMode::Row;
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
                        // Bench-verified r315 (VBUS follows 9-20 V).
                        if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                            pd_task::commit_avs(ui.avs_mv);
                            let mut d = [0u8; 32];
                            let mut n = 0;
                            n = push_bytes(&mut d, n, b"[pd] avs req=");
                            n = push_dec(&mut d, n, u32::from(ui.avs_mv));
                            n = push_bytes(&mut d, n, b"mV\r\n");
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
                            n = push_bytes(&mut d, n, b"[pd] pps req=");
                            n = push_dec(&mut d, n, u32::from(ui.pps_mv));
                            n = push_bytes(&mut d, n, b"mV ");
                            n = push_dec(&mut d, n, u32::from(ui.pps_ma));
                            n = push_bytes(&mut d, n, b"mA\r\n");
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
                Press::DetectStart => {
                    // As a legacy trigger's OK: a PD session of ours holds the
                    // port, so offer the reboot out of it.
                    if pd_task::blocks_legacy() && !pd_task::external_pd() {
                        ui.pd_modal = true;
                        ui.pd_modal_drawn = false;
                        sender.push(b"[ui] pd active: detection offers reboot\r\n");
                    } else {
                        qc_task::detect::start();
                    }
                }
                Press::DetectStop => qc_task::detect::stop(),
                Press::CalAdjust(dir) => {
                    // r221: walk the calibration entry toward the
                    // reference meter's value (±1 per press; the held
                    // repeat above adds more). The entered value logs.
                    ui.cal_wizard.step(dir > 0, 0);
                    let bit = if dir > 0 {
                        1u8 << buttons::RIGHT
                    } else {
                        1u8 << buttons::LEFT
                    };
                    let wait = settings_core::calibration::repeat_wait_ms(1);
                    cal_repeat = Some((bit, dir, 1, now_ms.wrapping_add(wait)));
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, b"[cal] adj=");
                    match ui.cal_wizard.step.entered() {
                        Some(v) => n = push_dec(&mut d, n, v),
                        None => {
                            n = push_bytes(&mut d, n, b"-");
                        }
                    }
                    n = push_bytes(&mut d, n, b"\r\n");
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
                                n = push_bytes(&mut d, n, b"[cal] refused ");
                                let msg = refusal.message().as_bytes();
                                n = push_bytes(&mut d, n, msg);
                                n = push_crlf(&mut d, n);
                                sender.push(&d[..n]);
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
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, b"[set] row=");
                    n = push_byte(&mut d, n, b'0' + ui.set_row as u8);
                    n = push_crlf(&mut d, n);
                    sender.push(&d[..n]);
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
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, b"[graph] trace=");
                    n = push_bytes(&mut d, n, ui.graph_trace.label().as_bytes());
                    for &b in b"
" {
                        n = push_byte(&mut d, n, b);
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
                    n = push_bytes(&mut d, n, b"[graph] window=");
                    n = push_bytes(&mut d, n, ui.graph_window.label().as_bytes());
                    for &b in b"
" {
                        n = push_byte(&mut d, n, b);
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
                    let mv = pd_task::CAPS_MV[ui.profiles_sel].load(Ordering::Relaxed);
                    let mut d = [0u8; 24];
                    let mut n2 = 0;
                    n2 = push_bytes(&mut d, n2, b"[pd] sel=");
                    n2 = push_dec(&mut d, n2, u32::from(mv));
                    for &b in b"mV
" {
                        n2 = push_byte(&mut d, n2, b);
                    }
                    sender.push(&d[..n2]);
                }
                Press::SniffScroll(dir) => {
                    // r349: one message per press, ten a second while held.
                    ui.sniff_step(dir);
                    step_repeat = Some((
                        if dir > 0 { 1u8 << buttons::RIGHT } else { 1u8 << buttons::LEFT },
                        dir,
                        ui.screen,
                        now_ms.wrapping_add(500),
                    ));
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
                    n = push_bytes(&mut d, n, b"[cable] page ");
                    n = push_dec(&mut d, n, shown);
                    n = push_bytes(&mut d, n, b"/");
                    n = push_dec(&mut d, n, count);
                    n = push_bytes(&mut d, n, b" s=");
                    n = push_dec(&mut d, n, u32::from(ui.cable_page) + 1);
                    n = push_bytes(&mut d, n, b"\r\n");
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
                    n = push_bytes(&mut d, n, b"[rec] sel=");
                    n = push_dec(&mut d, n, ui.rec_sel as u32);
                    n = push_bytes(&mut d, n, b"\r\n");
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
                                    // r305: a fresh timeline anchor.
                                    next_rec_at = None;
                                    let mut d = [0u8; 32];
                                    let mut n = 0;
                                    n = push_bytes(&mut d, n, b"[rec] start int=");
                                    n = push_dec(&mut d, n, seconds);
                                    n = push_bytes(&mut d, n, b"s\r\n");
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
                                    // r305: re-anchor — a STOP + RESUME
                                    // between two meter reads must not
                                    // count the pause as missed slots.
                                    next_rec_at = None;
                                    let mut d = [0u8; 32];
                                    let mut n = 0;
                                    n = push_bytes(&mut d, n, b"[rec] resume int=");
                                    n = push_dec(&mut d, n, rec::interval());
                                    n = push_bytes(&mut d, n, b"s\r\n");
                                    sender.push(&d[..n]);
                                }
                                Err(()) => sender.push(b"[rec] resume FAIL\r\n"),
                            }
                        }
                        (_, b"CLEAR")
                            if matches!(state, rec::RUNNING | rec::STOPPED | rec::MOVE_FAILED) =>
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
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_IDLE {
                        // r340: the IDLE SCREEN row toggles (20% <-> OFF),
                        // saved by the OK.
                        ui.set_idle_off = !ui.set_idle_off;
                        sender.push(if ui.set_idle_off {
                            b"[set] idle screen=OFF\r\n"
                        } else {
                            b"[set] idle screen=20%\r\n"
                        });
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_LINK {
                        // r357: the PC PROTOCOL row toggles (FNB58 <-> K2);
                        // the OK that saves it changes the USB device.
                        ui.set_link_k2 = !ui.set_link_k2;
                        sender.push(if ui.set_link_k2 {
                            b"[set] pc protocol=K2\r\n"
                        } else {
                            b"[set] pc protocol=FNB58\r\n"
                        });
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_WAKE {
                        // r333: the MOTION WAKE row toggles (ON <-> OFF),
                        // saved by the OK.
                        ui.set_wake_off = !ui.set_wake_off;
                        sender.push(if ui.set_wake_off {
                            b"[set] motion wake=OFF\r\n"
                        } else {
                            b"[set] motion wake=ON\r\n"
                        });
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_TONE {
                        // r253: the BUTTON TONE row toggles (ON <-> OFF). It
                        // is saved by the OK like every row; the click on
                        // the presses after that follows the saved value.
                        ui.set_tone_muted = !ui.set_tone_muted;
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        n = push_bytes(&mut d, n, b"[set] button tone=");
                        let label: &[u8] = if ui.set_tone_muted { b"OFF" } else { b"ON" };
                        n = push_bytes(&mut d, n, label);
                        n = push_bytes(&mut d, n, b"\r\n");
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_REC {
                        // r239: the REC INT row cycles the interval
                        // index (1-2-3-5-10-20-30-60 s; a fresh
                        // recording takes this value).
                        let len = settings::REC_INTERVALS.len() as i16;
                        ui.set_rec =
                            ((ui.set_rec as i16 + dir).rem_euclid(len)) as usize;
                        let seconds = settings::REC_INTERVALS
                            .get(ui.set_rec)
                            .copied()
                            .unwrap_or(1);
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        n = push_bytes(&mut d, n, b"[set] rec int=");
                        n = push_dec(&mut d, n, seconds);
                        for &b in b"s
" {
                            n = push_byte(&mut d, n, b);
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_PASS {
                        // r233: the PD PASS row toggles (OFF <-> ON);
                        // the mode applies at the next boot (kws-x1's
                        // boot-chosen passthrough).
                        ui.set_passthrough = !ui.set_passthrough;
                        let mut d = [0u8; 24];
                        let mut n = 0;
                        n = push_bytes(&mut d, n, b"[set] pd pass=");
                        let label: &[u8] = if ui.set_passthrough { b"ON" } else { b"OFF" };
                        n = push_bytes(&mut d, n, label);
                        for &b in b"
" {
                            n = push_byte(&mut d, n, b);
                        }
                        sender.push(&d[..n]);
                        continue;
                    }
                    if ui.screen == Screen::Settings && ui.set_row == crate::ui::SET_ENERGY {
                        let all = settings_core::EnergyMemory::ALL;
                        let idx = (ui.set_energy as i16 + dir)
                            .rem_euclid(all.len() as i16) as usize;
                        ui.set_energy = idx;
                        // Previewing intervals must not write checkpoints
                        // on every arrow tap (kws-x1): re-arm the deadline.
                        next_energy_save = None;
                        let mut d = [0u8; 32];
                        let mut n = 0;
                        n = push_bytes(&mut d, n, b"[set] energy ");
                        n = push_bytes(&mut d, n, all[idx].label().as_bytes());
                        for &b in b"
" {
                            n = push_byte(&mut d, n, b);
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
                        n = push_bytes(&mut d, n, b"[set] sel dim=");
                        n = push_dec(&mut d, n, minutes);
                        n = push_bytes(&mut d, n, b"\r\n");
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
                        Screen::Ufcs => (
                            b"[ufcs] tgt=",
                            u32::from(qc_task::cycle_ufcs_target(dir)),
                        ),
                        // r235: no fallback — the PPS page's editors are
                        // PpsVolts/PpsAmps; fixed voltages live on the
                        // profiles screen.
                        _ => {
                            sender.push(b"[pd] no target here\r\n");
                            continue;
                        }
                    };
                    // r302: QC3 and SCP take a held-button repeat (their
                    // ranges are 3.6-20 V / 3.3-12 V in 200 / 100 mV
                    // steps; the other QC pages cycle a short list).
                    if matches!(ui.screen, Screen::Qc3 | Screen::Scp | Screen::Ufcs) {
                        step_repeat = Some((
                            if dir > 0 { 1u8 << buttons::RIGHT } else { 1u8 << buttons::LEFT },
                            dir,
                            ui.screen,
                            now_ms.wrapping_add(500),
                        ));
                    }
                    let mut d = [0u8; 32];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, prefix);
                    n = push_dec(&mut d, n, mv);
                    n = push_bytes(&mut d, n, b"mV\r\n");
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
                    n = push_bytes(&mut d, n, b"[ripple] tb=");
                    n = push_dec(&mut d, n, all[next].us_per_div());
                    n = push_bytes(&mut d, n, b"us\r\n");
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
                    n = push_bytes(&mut d, n, b"[ripple] scale=");
                    match all[next].millivolts() {
                        Some(mv) => n = push_dec(&mut d, n, u32::from(mv)),
                        None => {
                            n = push_bytes(&mut d, n, b"auto");
                        }
                    }
                    n = push_bytes(&mut d, n, b"\r\n");
                    sender.push(&d[..n]);
                }
                Press::RippleHold => {
                    // r199/kws-x1 buttons.rs:1674.
                    ui.ripple_hold = !ui.ripple_hold;
                    let mut d = [0u8; 24];
                    let mut n = 0;
                    n = push_bytes(&mut d, n, b"[ripple] hold=");
                    n = push_byte(&mut d, n, b'0' + u8::from(ui.ripple_hold));
                    n = push_crlf(&mut d, n);
                    sender.push(&d[..n]);
                }
                Press::None => {}
            }
        }
        // r332: the charger is gone: no editor stays open on its offer.
        if pd_task::SOURCE_FORGOTTEN.swap(false, Ordering::Relaxed) {
            ui.close_pd_editors();
            if matches!(ui.screen, Screen::Profiles | Screen::Pd | Screen::Avs) {
                ui.draw_hint(&mut lcd).await;
            }
        }
        // r283: the listener's hand-over asks for its boot target in
        // flash (before the session's Hard Reset); a contract made with a
        // target still stored (PC power: no reboot happened) clears it.
        {
            let arm = pd_task::BOOT_ARM.load(Ordering::Relaxed);
            // r328: the boot check is over, the stored trigger page is used up.
            if pd_task::BOOT_CHECK.load(Ordering::Relaxed) == pd_task::BOOT_CHECK_DONE {
                pd_task::BOOT_CHECK.store(0, Ordering::Relaxed);
                settings::save_boot(&mut flash, &mut store, 0);
            }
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
        // the backlight to 20% (TMR2 CH2 PWM), or r340 to 0 (SET: IDLE
        // SCREEN); everything else keeps running. Presses reset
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
            let percent = idle_percent();
            backlight::set_percent(percent);
            sender.push(if percent == 0 { b"[bl] off\r\n" } else { b"[bl] dim 20%\r\n" });
        }

        // Orientation poll: 200 ms cadence; a flip must hold ~1 s before
        // the screen rotates (kws-x1's settle approach). r172: gated on
        // BUSY (see the draw_pd note) — not on SESSION_ACTIVE.
        if accel_ok && !pd_task::BUSY.load(Ordering::Relaxed) && tick.is_multiple_of(20) {
            MAIN_STAGE.store(3, Ordering::Relaxed); // accel BUS lock
            let mut guard = pd_task::BUS.lock().await;
            if let Some(bus) = guard.0.as_mut()
                && let Ok(g) = kxtj3::read(bus).await
            {
                // r333: motion wakes the dimmed screen. The first poll after
                // the dim takes the pose and drops what the engine latched
                // while the screen was bright.
                if !BL_DIMMED.load(Ordering::Relaxed) || !settings::motion_wake() {
                    dim_pose = None;
                } else {
                    let knocked = kxtj3::take_motion(bus).await.unwrap_or(false);
                    match dim_pose {
                        None => dim_pose = Some(g),
                        Some(pose) => {
                            let moved = g.moved_from(&pose);
                            if knocked || moved {
                                dim_pose = None;
                                BL_LAST_ACTIVITY.store(now_ms, Ordering::Relaxed);
                                BL_DIMMED.store(false, Ordering::Relaxed);
                                backlight::set_percent(100);
                                sender.push(if knocked {
                                    b"[bl] wake (motion)\r\n"
                                } else {
                                    b"[bl] wake (tilt)\r\n"
                                });
                            }
                        }
                    }
                }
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
                    ui.rotated = flipped;
                    // Force a full screen refresh (the chrome moved).
                    ui.enter(&mut lcd, ui.screen).await;
                }
            }
        }

        // Meter: 200 ms cadence (screen values; TPA conversion window).
        // r172: gated on BUSY — a persistent contract must keep the
        // power screen live.
        // r305: a due REC sample pulls the read forward onto its due
        // instant instead of waiting for the next 200 ms read (the
        // sample's timing error drops to the loop's latency).
        // r306: only while the meter reads OK — a failing bus left the
        // sample due forever (next_rec_at advances on a good read only),
        // and every loop pass hammered the dead bus with no 200 ms
        // throttle. Failing, the plain cadence retries.
        let rec_due = rec::state() == rec::RUNNING
            && METER_WAS_OK.load(Ordering::Relaxed)
            && next_rec_at
                .is_some_and(|t| embassy_time::Instant::now().as_millis() >= t);
        if !pd_task::BUSY.load(Ordering::Relaxed)
            && (now_ms.wrapping_sub(next_meter_ms) as i32 >= 0 || rec_due)
        {
            // r281: by the clock, 200 ms from this read (a late pass
            // does not try to catch up).
            next_meter_ms = now_ms.wrapping_add(200);
            MAIN_STAGE.store(4, Ordering::Relaxed); // meter BUS lock
            let mut guard = pd_task::BUS.lock().await;
            let Some(bus) = guard.0.as_mut() else {
                continue;
            };
            // r332: is the session's charger still there?
            pd_task::watch_source(
                bus,
                &mut source_watch,
                u32::from(qc_task::VBUS_MV.load(Ordering::Relaxed)),
            )
            .await;
            // r221: the power register read dropped — the displayed
            // power derives from the calibrated V/I (kws-x1 reads bus +
            // current only), one bus transaction less per read.
            let mut overview = None;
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
                    pc_link::publish_energy(energy.totals);
                    // r227: the graph's per-second averages (kws-x1
                    // main.rs:1225 — current and, r355, power as magnitudes).
                    power_history.sample(
                        now64,
                        Some(settings_core::power_history::Sample {
                            mv: mv.min(u16::MAX as u32) as u16,
                            // r306: `ua` is already mA (cal.milliamps); the
                            // old /1000 made GRAPH's current read in amps
                            // under a 3-decimal "A" label (2.5 A -> 0.002).
                            ma: ua.unsigned_abs().min(u16::MAX as u32) as u16,
                            mw: mw.unsigned_abs(),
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
                        // r305: the absolute timeline. A pass more than
                        // one interval late (a long PD exchange, a
                        // blocking erase, a failed meter read) fills each
                        // missed slot so n x interval stays true; past
                        // REC_CATCHUP_MAX slots it re-anchors loudly
                        // instead (the axis then shifts by the gap).
                        // r306: a missed slot gets a GAP record, not this
                        // reading — nothing was measured then, and a
                        // copy made a meter outage look like flat data.
                        // The reading goes into the current slot only.
                        let step = u64::from(rec::interval().max(1)) * 1000;
                        match next_rec_at {
                            None => next_rec_at = Some(now64 + step),
                            Some(t) if now64 >= t => {
                                let missed = (now64 - t) / step;
                                let fill = missed.min(REC_CATCHUP_MAX);
                                let rec_mv = mv.min(u16::MAX as u32) as u16;
                                let rec_ma = ua.unsigned_abs().min(u16::MAX as u32) as u16;
                                for _ in 0..fill {
                                    if rec::state() != rec::RUNNING {
                                        break; // FLASH FULL stopped it
                                    }
                                    rec::sample_gap(&mut flash);
                                }
                                rec::sample(&mut flash, rec_mv, rec_ma);
                                if missed > fill {
                                    next_rec_at = Some(now64 + step);
                                    let mut d = [0u8; 48];
                                    let mut n = 0;
                                    n = push_bytes(&mut d, n, b"[rec] gap ");
                                    n = push_dec(&mut d, n, missed.min(u64::from(u32::MAX)) as u32);
                                    n = push_bytes(&mut d, n, b" slots, re-anchored\r\n");
                                    sender.push(&d[..n]);
                                } else {
                                    next_rec_at = Some(t + (missed + 1) * step);
                                    if missed > 0 {
                                        let mut d = [0u8; 40];
                                        let mut n = 0;
                                        n = push_bytes(&mut d, n, b"[rec] late, gap slots ");
                                        n = push_dec(&mut d, n, missed as u32);
                                        n = push_crlf(&mut d, n);
                                        sender.push(&d[..n]);
                                    }
                                }
                            }
                            Some(_) => {}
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
                    overview = Some((mv, ua, mw));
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
            // r364: the bus is free before the draw: the PD listener waited
            // for all of it (up to 33 ms from INT_N to its read, bench).
            drop(guard);
            if ui.screen == Screen::Power
                && let Some((mv, ua, mw)) = overview
            {
                ui.draw_power(&mut lcd, mv, ua, mw).await;
            }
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
                        w = push_bytes(&mut d, w, b"[flash] cmd:");
                        for &b2 in &cmd_buf[..cmd_len] {
                            w = push_byte(&mut d, w, b' ');
                            w = push_byte(&mut d, w, b2);
                        }
                        w = push_crlf(&mut d, w);
                        send_direct(&d[..w]);
                        run_flash_command(&mut flash, &cmd_buf[..cmd_len], &mut sender);
                        cmd_len = 0;
                    }
                } else if cmd_len < cmd_buf.len() {
                    cmd_len = push_byte(&mut cmd_buf, cmd_len, b);
                }
            }
        }

        // Periodic diag heartbeat with the build tag, queue depth, the
        // send-failure count (f>0 = the host is not collecting packets)
        // and the PD power state (pd=1 adds the per-CC receiver diag).
        if tick.is_multiple_of(200) {
            // r361b: the FUSB302's interrupts since the last line: the
            // listener's reads and its longest wait from INT_N to the read.
            let (reads, max_us) = pd_task::int_stats();
            if reads != 0 {
                let mut d = [0u8; 48];
                let mut n = push_bytes(&mut d, 0, b"[int] reads=");
                n = push_dec(&mut d, n, reads);
                n = push_bytes(&mut d, n, b" max=");
                n = push_dec(&mut d, n, max_us);
                n = push_bytes(&mut d, n, b"us\r\n");
                sender.push(&d[..n]);
            }
            // r140: 128-wide so every field's worst case fits (the old 96
            // could overflow at 5-digit rx_packets / negative temps).
            // r190: 160 — the QC dp=/dm= fields join the line.
            let mut d = [0u8; 160];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[diag ");
            n = push_bytes(&mut d, n, BUILD);
            n = push_bytes(&mut d, n, b"] t=");
            n = push_dec(&mut d, n, tick % 100000);
            n = push_bytes(&mut d, n, b" q=");
            n = push_dec(&mut d, n, sender.qlen() as u32);
            n = push_bytes(&mut d, n, b" f=");
            n = push_dec(&mut d, n, sender.take_fails() % 10_000);
            n = push_bytes(&mut d, n, b" i=");
            n = push_dec(&mut d, n, INT_COUNT.load(Ordering::Relaxed) % 100000);
            n = push_bytes(&mut d, n, b" pd=");
            n = push_bytes(&mut d, n, b" ph=");
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.phase.load(Ordering::Relaxed)));
            // r239d: the recorder's live state in every heartbeat.
            n = push_bytes(&mut d, n, b" rs=");
            n = push_dec(&mut d, n, u32::from(crate::rec::state()));
            n = push_bytes(&mut d, n, b" rc=");
            n = push_dec(&mut d, n, crate::rec::count());
            n = push_bytes(&mut d, n, b" err=");
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.error.load(Ordering::Relaxed)));
            n = push_bytes(&mut d, n, b" cc=");
            let cc1 = pd_task::VIEW.cc1.load(Ordering::Relaxed);
            let cc2 = pd_task::VIEW.cc2.load(Ordering::Relaxed);
            n = push_hex8(&mut d, n, (u32::from(cc1) << 4) | u32::from(cc2));
            n = push_bytes(&mut d, n, b" li=");
            n = push_byte(&mut d, n, b'0' + pd_task::VIEW.listen.load(Ordering::Relaxed));
            n = push_bytes(&mut d, n, b" st=");
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.boot_step.load(Ordering::Relaxed)));
            n = push_byte(&mut d, n, b'/');
            n = push_byte(&mut d, n, b'0' + u8::from(pd_task::VIEW.tx_written.load(Ordering::Relaxed)));
            n = push_byte(&mut d, n, b'/');
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.rx_packets.load(Ordering::Relaxed)));
            n = push_bytes(&mut d, n, b" rxe=");
            n = push_dec(&mut d, n, u32::from(pd_task::VIEW.rx_error.load(Ordering::Relaxed)));
            // r190: the QC data-line taps (PA3/PA2) — with a charger
            // connected the idle levels name the charger type (QC2 idle:
            // D+ ≈ 600 mV, D− ≈ 0; floating: both ~0) and prove the taps
            // see the connector at all.
            n = push_bytes(&mut d, n, b" dp=");
            n = push_dec(&mut d, n, u32::from(qc_task::DP_MV.load(Ordering::Relaxed)));
            n = push_bytes(&mut d, n, b" dm=");
            n = push_dec(&mut d, n, u32::from(qc_task::DM_MV.load(Ordering::Relaxed)));
            // r191: the published output (the r191 mux= diagnostic field
            // is gone — PB2 stays untouched per user directive).
            n = push_bytes(&mut d, n, b" vb=");
            n = push_dec(&mut d, n, u32::from(qc_task::VBUS_MV.load(Ordering::Relaxed)));
            // r136: die temperature from the internal sensor (the same
            // reading the PC-link reports carry).
            n = push_bytes(&mut d, n, b" T=");
            match adc::read_temp_deci() {
                Some(t) => {
                    if t < 0 {
                        n = push_byte(&mut d, n, b'-');
                    }
                    let ta = if t < 0 { -t } else { t };
                    n = push_dec(&mut d, n, (ta / 10) as u32);
                    n = push_byte(&mut d, n, b'.');
                    n = push_byte(&mut d, n, b'0' + (ta % 10) as u8);
                }
                None => {
                    n = push_byte(&mut d, n, b'-');
                    n = push_byte(&mut d, n, b'-');
                }
            }
            n = push_crlf(&mut d, n);
            sender.push(&d[..n]);

            // r199: the ripple capture's own evidence line while its
            // screen is shown — tb/pp/rms in the screen's units, plus
            // the raw min/max (the PA6 diode node should idle around
            // ~745 counts / 0.6 V) and the trigger verdict. 64-byte rule.
            if ui.screen == Screen::Ripple {
                let mut d = [0u8; 64];
                let mut n = 0;
                n = push_bytes(&mut d, n, b"[ripple]");
                match (&ripple_reading, ripple::REFERENCE.load(Ordering::Relaxed)) {
                    (Some(r), reference) => {
                        n = push_bytes(&mut d, n, b" tb=");
                        n = push_dec(&mut d, n, r.timebase.us_per_div());
                        n = push_bytes(&mut d, n, b" pp=");
                        // The estimator itself rejects a zero/saturated
                        // reference (Some only when it is usable).
                        match r.peak_to_peak_mv(reference, ripple::REFERENCE_MV) {
                            Some(mv) => {
                                n = push_dec(&mut d, n, u32::from(mv));
                            }
                            None => {
                                n = push_bytes(&mut d, n, b"--");
                            }
                        }
                        n = push_bytes(&mut d, n, b" rms=");
                        match r.rms_tenths_mv(reference, ripple::REFERENCE_MV) {
                            Some(tenths) => {
                                n = push_dec(&mut d, n, u32::from(tenths / 10));
                                n = push_byte(&mut d, n, b'.');
                                n = push_byte(&mut d, n, b'0' + (tenths % 10) as u8);
                            }
                            None => {
                                n = push_bytes(&mut d, n, b"--");
                            }
                        }
                        n = push_bytes(&mut d, n, b" mn=");
                        n = push_dec(&mut d, n, u32::from(r.min));
                        n = push_bytes(&mut d, n, b" mx=");
                        n = push_dec(&mut d, n, u32::from(r.max));
                        n = push_bytes(&mut d, n, b" tr=");
                        n = push_byte(&mut d, n, b'0' + u8::from(r.triggered));
                    }
                    _ => {
                        n = push_bytes(&mut d, n, b" no capture");
                    }
                }
                n = push_crlf(&mut d, n);
                sender.push(&d[..n]);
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
        // r261: 'T' opens the TRIGGER picker, 'T0'..'T8' a protocol page
        // by its row (PD FIXED, PD PPS, PD AVS, QC 2.0, QC 3.0, AFC, and
        // r269's HUAWEI FCP, HUAWEI SCP, r314's UFCS).
        b'T' if cmd.len() == 1 => {
            OPEN_TRIGGER.store(0xFE, Ordering::Relaxed);
            send_direct(b"[ui] trigger armed\r\n");
        }
        // r367: 'T9' the DETECTION screen; 'D' starts its run, 'D0' stops it.
        b'D' if cmd == b"D" => {
            qc_task::detect::start();
            send_direct(b"[det] console start\r\n");
        }
        b'D' if cmd == b"D0" => {
            qc_task::detect::stop();
            send_direct(b"[det] console stop\r\n");
        }
        b'T' if cmd.len() == 2 && cmd[1].is_ascii_digit() => {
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
        // r299: a PPS request from the console, "W<mV>" or "W<mV>,<mA>"
        // (the PPS page's OK; 0 mA / no mA = the range's maximum). The
        // values go to pd_task unclamped, so the engine's own checks
        // (range, 20 mV / 50 mA steps, the APDO's current) are what is
        // exercised; pd_task logs the object it picks.
        b'W' if cmd.len() > 1
            && cmd[1..].iter().all(|c| c.is_ascii_digit() || *c == b',')
            && cmd[1].is_ascii_digit()
            && cmd[1..].iter().filter(|c| **c == b',').count() <= 1 =>
        {
            let mut mv: u32 = 0;
            let mut ma: u32 = 0;
            let mut in_ma = false;
            for &c in &cmd[1..] {
                if c == b',' {
                    in_ma = true;
                } else if in_ma {
                    ma = (ma * 10 + u32::from(c - b'0')).min(65_535);
                } else {
                    mv = (mv * 10 + u32::from(c - b'0')).min(65_535);
                }
            }
            pd_task::commit_pps(mv as u16, ma as u16);
            let mut d = [0u8; 64];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[pd] console pps ");
            n = push_dec(&mut d, n, mv);
            n = push_bytes(&mut d, n, b"mV ");
            n = push_dec(&mut d, n, ma);
            if pd_task::SESSION_ACTIVE.load(Ordering::Relaxed) {
                n = push_bytes(&mut d, n, b"mA commit\r\n");
                send_direct(&d[..n]);
            } else {
                n = push_bytes(&mut d, n, b"mA: session start\r\n");
                send_direct(&d[..n]);
                pd_task::request_restart();
            }
        }
        // r225: arm one screen advance (consumed by the main loop's
        // next tick — remote navigation for the screenshot workflow).
        b'q' => {
            let mut d = [0u8; 64];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[pd] count=");
            n = push_dec(&mut d, n, u32::from(pd_task::CAPS_COUNT.load(Ordering::Relaxed)));
            n = push_bytes(&mut d, n, b" pps=");
            n = push_dec(
                &mut d,
                n,
                pd_task::PPS_N.load(Ordering::Relaxed) as u32,
            );
            n = push_bytes(&mut d, n, b"\r\n");
            send_direct(&d[..n]);
            for (i, slot) in pd_task::CAPS_RAW.iter().enumerate() {
                let raw = slot.load(Ordering::Relaxed);
                let mut d = [0u8; 32];
                let mut n = 0;
                n = push_byte(&mut d, n, b'p');
                n = push_byte(&mut d, n, b'1' + i as u8);
                n = push_byte(&mut d, n, b'=');
                for shift in [24u32, 16, 8, 0] {
                    n = push_hex8(&mut d, n, (raw >> shift) & 0xFF);
                }
                n = push_crlf(&mut d, n);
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
            n = push_bytes(&mut d, n, b"[cal] z=");
            if cal.zero_ua < 0 {
                n = push_byte(&mut d, n, b'-');
            }
            n = push_dec(&mut d, n, cal.zero_ua.unsigned_abs());
            n = push_bytes(&mut d, n, b" c=");
            if cal.current_ppm < 0 {
                n = push_byte(&mut d, n, b'-');
            }
            n = push_dec(&mut d, n, cal.current_ppm.unsigned_abs());
            n = push_bytes(&mut d, n, b" v=");
            if cal.voltage_ppm < 0 {
                n = push_byte(&mut d, n, b'-');
            }
            n = push_dec(&mut d, n, cal.voltage_ppm.unsigned_abs());
            // r273: the voltage zero (µV).
            n = push_bytes(&mut d, n, b" zv=");
            if cal.zero_uv < 0 {
                n = push_byte(&mut d, n, b'-');
            }
            n = push_dec(&mut d, n, cal.zero_uv.unsigned_abs());
            n = push_bytes(&mut d, n, b" raw=");
            n = push_dec(&mut d, n, u32::from(bus));
            n = push_byte(&mut d, n, b'/');
            n = push_dec(&mut d, n, u32::from(cur));
            n = push_bytes(&mut d, n, b" f=");
            n = push_byte(&mut d, n, b'0' + u8::from(fresh));
            n = push_crlf(&mut d, n);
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
        b'p' if cmd == b"pl" => {
            LINK_TOGGLE_ARMED.store(true, Ordering::Relaxed);
            send_direct(b"[set] pc protocol toggle armed\r\n");
        }
        // r216: toggle the idle dim immediately (the same level the
        // idle logic applies, r340: 20% or off) — hardware verification without waiting
        // the 60 s. Also resets the idle clock so an undim sticks.
        b'b' => {
            let dimmed = !BL_DIMMED.load(Ordering::Relaxed);
            BL_DIMMED.store(dimmed, Ordering::Relaxed);
            backlight::set_percent(if dimmed { idle_percent() } else { 100 });
            BL_LAST_ACTIVITY.store(
                embassy_time::Instant::now().as_millis() as u32,
                Ordering::Relaxed,
            );
            if dimmed && idle_percent() == 0 {
                send_direct(b"[bl] off (toggle)\r\n");
            } else if dimmed {
                send_direct(b"[bl] dim 20% (toggle)\r\n");
            } else {
                send_direct(b"[bl] wake (toggle)\r\n");
            }
        }
        b'i' => {
            let mut d = [0u8; 32];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[flash] jedec:");
            match flash.read_jedec_id() {
                Ok(id) => {
                    for &b in &id {
                        n = push_byte(&mut d, n, b' ');
                        n = push_hex8(&mut d, n, u32::from(b));
                    }
                    n = push_crlf(&mut d, n);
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
            n = push_bytes(&mut d, n, b"[i2c] start delay=");
            n = push_dec(&mut d, n, u32::from(console::dbg_i2c_delay()));
            n = push_bytes(&mut d, n, b" cycles\r\n");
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
                    n = push_bytes(&mut d, n, b"[z2] ");
                    n = push_hex8(&mut d, n, index as u32);
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex16(&mut d, n, entry.gap_start >> 16);
                    n = push_hex16(&mut d, n, entry.gap_start & 0xFFFF);
                    n = push_byte(&mut d, n, b' ');
                    n = push_byte(&mut d, n, b'0' + entry.gap_step);
                    n = push_crlf(&mut d, n);
                    send_direct(&d[..n]);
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
                    n = push_bytes(&mut d, n, b"[zt] ");
                    n = push_hex8(&mut d, n, index as u32);
                    n = push_bytes(&mut d, n, b" ");
                    n = push_hex32(&mut d, n, entry.start);
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex32(&mut d, n, entry.end);
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex8(&mut d, n, u32::from(entry.address));
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex8(&mut d, n, u32::from(entry.ops));
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex8(&mut d, n, u32::from(entry.lens));
                    n = push_byte(&mut d, n, b' ');
                    n = push_byte(&mut d, n, b'0' + entry.result);
                    n = push_byte(&mut d, n, b' ');
                    n = push_byte(&mut d, n, b'0' + entry.pins_in);
                    n = push_byte(&mut d, n, b' ');
                    n = push_byte(&mut d, n, b'0' + entry.pins_out);
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex32(&mut d, n, entry.longest_poll_gap);
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex16(&mut d, n, u32::from(entry.sts1));
                    n = push_byte(&mut d, n, b' ');
                    n = push_hex16(&mut d, n, u32::from(entry.sts2));
                    n = push_crlf(&mut d, n);
                    send_direct(&d[..n]);
                    index += 1;
                }
            });
            let mut d = [0u8; 64];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[zt] n=");
            n = push_dec(&mut d, n, index as u32);
            n = push_bytes(&mut d, n, b" dropped=");
            n = push_dec(&mut d, n, dropped);
            n = push_crlf(&mut d, n);
            send_direct(&d[..n]);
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
            n = push_bytes(&mut d, n, b"[cable] sections ");
            let mut page = 0;
            loop {
                if n >= d.len() - 2 {
                    break;
                }
                let next =
                    crate::cable_page::step(&data, page, 1, &pd_task::CABLE_SVID_STORE);
                n = push_byte(&mut d, n, b'#');
                // Every raw section between this shown one and the next
                // is a skipped one.
                let mut skipped = page + 1;
                while skipped < sections && skipped != next && n < d.len() - 2 {
                    n = push_byte(&mut d, n, b'.');
                    skipped += 1;
                }
                if next <= page {
                    break;
                }
                page = next;
            }
            n = push_crlf(&mut d, n);
            send_direct(&d[..n]);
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
        // r314: UFCS target + commit, "U<mV>" (U0 = stop: Exit_UFCS_Mode).
        // The first commit runs the handshake and reads the source's
        // output modes (logged as `[ufcs] cap ...`); a target outside
        // every mode is logged as not offered and nothing is requested.
        // r314 bench knob: "Um<n>" puts mode number n in the next Requests
        // (Um0 = the target's own mode).
        b'U' if cmd.len() > 2 && cmd[1] == b'm' && cmd[2..].iter().all(u8::is_ascii_digit) => {
            let n = cmd[2..].iter().fold(0u8, |a, &c| a.saturating_mul(10).saturating_add(c - b'0'));
            qc_task::UFCS_MODE_OVERRIDE.store(n.min(15), Ordering::Relaxed);
            send_direct(b"[ufcs] request mode override set\r\n");
        }
        b'U' if cmd.len() > 1 && cmd[1..].iter().all(u8::is_ascii_digit) => {
            let mut mv: u32 = 0;
            for &c in &cmd[1..] {
                mv = (mv * 10 + u32::from(c - b'0')).min(65_000);
            }
            qc_task::UFCS_TARGET.store(mv as u16, Ordering::Relaxed);
            qc_task::commit_ufcs();
            send_direct(b"[ufcs] console target commit\r\n");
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
                n = push_bytes(&mut d, n, b"[adc] ");
                for ch in half * 4..half * 4 + 4 {
                    n = push_byte(&mut d, n, b'c');
                    n = push_byte(&mut d, n, b'0' + ch);
                    n = push_byte(&mut d, n, b'=');
                    match adc::probe_raw(ch) {
                        Some(v) => n = push_dec(&mut d, n, u32::from(v)),
                        None => {
                            n = push_byte(&mut d, n, b'-');
                            n = push_byte(&mut d, n, b'-');
                        }
                    }
                    n = push_byte(&mut d, n, b' ');
                }
                if half == 1 {
                    n = push_bytes(&mut d, n, b"vr=");
                    match adc::read_vref_raw() {
                        Some(v) => n = push_dec(&mut d, n, u32::from(v)),
                        None => {
                            n = push_byte(&mut d, n, b'-');
                            n = push_byte(&mut d, n, b'-');
                        }
                    }
                }
                n = push_crlf(&mut d, n);
                send_direct(&d[..n]);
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
            n = push_bytes(&mut d, n, b"[app] bootloader requested rb=");
            n = push_hex8(&mut d, n, u32::from(rb));
            n = push_bytes(&mut d, n, b", rebooting\r\n");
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
                rec::MOVING => b"moving",
                rec::MOVE_FAILED => b"movefail",
                _ => b"clear",
            };
            let mut d = [0u8; 64];
            let mut n = 0;
            n = push_bytes(&mut d, n, b"[rec] state=");
            n = push_bytes(&mut d, n, state);
            n = push_bytes(&mut d, n, b" n=");
            n = push_dec(&mut d, n, count);
            n = push_bytes(&mut d, n, b" int=");
            n = push_dec(&mut d, n, rec::interval());
            n = push_bytes(&mut d, n, b"s cur=");
            n = push_dec(
                &mut d,
                n,
                rec::sector(count / rec::SAMPLES_PER_SECTOR),
            );
            n = push_bytes(&mut d, n, b"\r\n");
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
            if rec::old_log() {
                sender.push(b"[rec] ERR old log not moved\r\n");
            } else if got != 2 || rec::state() == rec::NO_LOG {
                sender.push(b"[rec] ERR args (rd <first> <count>)\r\n");
            } else if vals[0] >= total {
                sender.push(b"[rec] ERR past end\r\n");
            } else {
                let first = vals[0];
                let n_dump = vals[1].min(total - first).min(8192);
                let mut d = [0u8; 40];
                let mut w = 0;
                w = push_bytes(&mut d, w, b"[rec] dump f=");
                w = push_dec(&mut d, w, first);
                w = push_bytes(&mut d, w, b" n=");
                w = push_dec(&mut d, w, n_dump);
                w = push_bytes(&mut d, w, b"\r\n");
                send_direct(&d[..w]);
                // 6 records (48 hex chars) per 64-byte line.
                let mut i = first;
                while i < first + n_dump {
                    let mut line = [0u8; 64];
                    let mut w = 0;
                    w = push_bytes(&mut line, w, b"[rec] d ");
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
                    w = push_crlf(&mut line, w);
                    send_direct(&line[..w]);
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
        if unsafe { fnb58_usb_configured() } == 0 {
            return; // no host: drop the line
        }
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
    n = push_bytes(&mut d, n, b"[flash] sector ");
    n = push_dec(&mut d, n, sector);
    n = push_crlf(&mut d, n);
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
            n = push_byte(&mut line, n, HEX[((addr as u32) >> shift & 0xF) as usize]);
        }
        n = push_byte(&mut line, n, b':');
        for &b in chunk {
            n = push_byte(&mut line, n, b' ');
            n = push_hex8(&mut line, n, u32::from(b));
        }
        n = push_crlf(&mut line, n);
        send_direct(&line[..n]);
    }
}


/// r367: the DETECTION screen where a TRIGGER row is stored or typed (the PD
/// ACTIVE reboot's page, console `T9`): the one after the protocols'.
const DETECT_ROW: u8 = trigger_core::menu::Protocol::ALL.len() as u8;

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
        Protocol::Ufcs => qc_task::UFCS_TARGET.load(Ordering::Relaxed),
        Protocol::PdFixed | Protocol::Pps | Protocol::Avs => 0,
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
        Protocol::Ufcs => {
            let (lo, hi) = qc_task::ufcs_ui_range();
            if (lo..=hi).contains(&mv) {
                qc_task::UFCS_TARGET.store(mv, Ordering::Relaxed);
            }
        }
        Protocol::PdFixed | Protocol::Pps | Protocol::Avs => {}
    }
}
