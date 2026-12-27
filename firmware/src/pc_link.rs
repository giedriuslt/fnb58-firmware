//! The PC link: the live stream for PC programs, on the HID interface beside
//! the console. SETTINGS > PC PROTOCOL picks whose protocol, and with it whose
//! USB id, the tester has: the FNB58's (r134) or the WITRN K2's (r357).

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Ticker, Timer};
use trigger_core::witrn::{self, Measurement};

use crate::console::{
    HID_COMMAND, fnb58_hid_rx, fnb58_hid_tx, fnb58_usb_leave, fnb58_usb_return, push_bytes,
    push_crlf, push_dec,
};
use crate::pd_phy::{CC_DV, WIRE, WIRE_LOST, WIRE_ON};
use crate::{METER_CONFIG, adc, pd_log, pd_task, qc_task, settings, tpa_read, tpa_write};

/// The PC-link stream: AVG=4, VBUS 1.1 ms, shunt 4.2 ms, a fresh result every
/// ~21 ms. The screen reads the same registers, so its values are less
/// smoothed while a PC program streams.
const METER_CONFIG_STREAM: u16 = 0x0337;
/// The stream ends this long after the PC program's last command. OpenFNB58
/// and fnirsi-usb-power-data-logger poll about once a second.
const POLL_TIMEOUT: Duration = Duration::from_secs(5);

/// True when INIT1, INIT2 or POLL waited in the PC link's mailbox.
fn polled() -> bool {
    let mut cmd = [0u8; 64];
    let mut any = false;
    while unsafe { fnb58_hid_rx(cmd.as_mut_ptr()) } == 64 {
        any |= cmd[0] == 0xAA && matches!(cmd[1], 0x81..=0x83);
    }
    any
}

/// Keep the USB device what the PC PROTOCOL setting says (the boot started it
/// that way) and serve its programs.
#[embassy_executor::task]
pub async fn run() {
    let mut k2 = settings::pc_link_k2();
    loop {
        if k2 { k2_link().await } else { fnb58_link().await }
        k2 = settings::pc_link_k2();
        pd_log(if k2 { b"[pclink] USB: WITRN K2\r\n" } else { b"[pclink] USB: FNB58\r\n" });
        // Time for the console to send its last lines, then for the PC to see
        // the old device gone.
        Timer::after_millis(200).await;
        unsafe { fnb58_usb_leave() };
        Timer::after_millis(500).await;
        unsafe { fnb58_usb_return(u32::from(k2)) };
    }
}

/// The FNB58's link (OpenFNB58 protocol, r134). r353: the HID interface is
/// always there beside the console, so the stream runs only while a PC program
/// asks for it: from its first command until [`POLL_TIMEOUT`] after the last.
/// Otherwise the task sleeps and the meter keeps the screen's averaging.
async fn fnb58_link() {
    while !settings::pc_link_k2() {
        HID_COMMAND.wait().await;
        if !polled() || settings::pc_link_k2() {
            continue;
        }
        pd_log(b"[pclink] stream on\r\n");
        meter_config(METER_CONFIG_STREAM).await;
        fnb58_stream().await;
        meter_config(METER_CONFIG).await;
        pd_log(b"[pclink] stream off\r\n");
    }
}

/// Set the meter's averaging, off a PD exchange (its answer window needs the
/// bus).
async fn meter_config(config: u16) {
    while pd_task::BUSY.load(Ordering::Relaxed) {
        Timer::after_millis(5).await;
    }
    let mut guard = pd_task::BUS.lock().await;
    if let Some(bus) = guard.0.as_mut() {
        let _ = tpa_write(bus, 0x00, config).await;
    }
}

/// One calibrated meter reading (uV, uA). `None` during a PD exchange or on a
/// bus error: the last one stands.
async fn read_meter() -> Option<(i64, i64)> {
    if pd_task::BUSY.load(Ordering::Relaxed) {
        return None;
    }
    let mut guard = pd_task::BUS.lock().await;
    let bus = guard.0.as_mut()?;
    let (Ok(v), Ok(i)) = (tpa_read(bus, 0x02).await, tpa_read(bus, 0x04).await) else {
        return None;
    };
    let cal = settings::applied();
    Some((cal.microvolts(v), cal.microamps(i)))
}

/// 25 reports/s of `AA 04` + 4 x 15-byte samples: voltage u32/100000 V,
/// current u32/100000 A, D+ u16/1000 V, D- u16/1000 V, unknown u8 (0), temp
/// u16/10 C. Returns when the PC program stops polling.
///
/// Samples: one meter read per 10 ms tick (100/s), through the applied
/// calibration at the register's native resolution - the same
/// calibration the screen uses (settings::applied, loaded by the normal
/// boot). While pd_task::BUSY (a PD exchange's answer window) the tick
/// repeats the previous sample instead of taking the shared bus, the
/// main loop meter's own gate. D+/D- come from the QC task's published
/// taps (qc_task::DP_MV/DM_MV, 20 Hz): ADC3 has no lock, so the QC task
/// stays its only reader. Temperature: one internal-sensor read per
/// report (ADC1, locked).
async fn fnb58_stream() {
    let mut report = [0u8; 64];
    report[0] = 0xAA;
    report[1] = 0x04;
    let mut temp_deci: u16 = 0;
    let (mut uv, mut ua): (i64, i64) = (0, 0);
    let mut slot = 0usize;
    let mut polled_at = Instant::now();
    let mut ticker = Ticker::every(Duration::from_millis(10));
    loop {
        ticker.next().await;
        if polled() {
            polled_at = Instant::now();
        } else if polled_at.elapsed() >= POLL_TIMEOUT || settings::pc_link_k2() {
            return;
        }
        if let Some(read) = read_meter().await {
            (uv, ua) = read;
        }
        let off = 2 + slot * 15;
        report[off..off + 4].copy_from_slice(&((uv.max(0) / 10) as u32).to_le_bytes()); // V * 100000
        // The size only, as on the screen: the protocol has no sign.
        let amps_100k = (ua.unsigned_abs() / 10) as u32;
        report[off + 4..off + 8].copy_from_slice(&amps_100k.to_le_bytes()); // A * 100000
        let dp = qc_task::DP_MV.load(Ordering::Relaxed);
        let dm = qc_task::DM_MV.load(Ordering::Relaxed);
        report[off + 8..off + 10].copy_from_slice(&dp.to_le_bytes()); // D+ V * 1000
        report[off + 10..off + 12].copy_from_slice(&dm.to_le_bytes()); // D- V * 1000
        // off + 12: the unknown byte, a 0 sentinel (never written).
        slot += 1;
        if slot == 4 {
            slot = 0;
            if let Some(t) = adc::read_temp_deci() {
                temp_deci = t.clamp(0, 6553) as u16;
            }
            for s in 0..4 {
                let off = 2 + s * 15;
                report[off + 13..off + 15].copy_from_slice(&temp_deci.to_le_bytes());
            }
            // Still busy: drop it. At 25 Hz a lost report costs 40 ms of
            // the stream, stalling costs more.
            let _ = unsafe { fnb58_hid_tx(report.as_ptr()) };
        }
    }
}

/// Charge (Ah) and energy (Wh) as f32 bits, and the seconds they cover: the
/// ENERGY screen's totals, for the K2's reports.
static AMP_HOURS: AtomicU32 = AtomicU32::new(0);
static WATT_HOURS: AtomicU32 = AtomicU32::new(0);
static ENERGY_S: AtomicU32 = AtomicU32::new(0);

pub fn publish_energy(totals: settings_core::energy::Totals) {
    let amp_hours = totals.ma_ms as f32 / 3.6e9;
    let watt_hours = totals.uw_ms as f32 / 3.6e12;
    AMP_HOURS.store(amp_hours.to_bits(), Ordering::Relaxed);
    WATT_HOURS.store(watt_hours.to_bits(), Ordering::Relaxed);
    ENERGY_S.store((totals.elapsed_ms / 1000) as u32, Ordering::Relaxed);
}

/// A program that takes no report for this long has gone.
const READER_TIMEOUT: Duration = Duration::from_secs(1);

/// The K2's link. Its programs send nothing, they only read. So while nobody
/// does, a report waits in the endpoint and a new one is offered every 100 ms:
/// two taken in a row mean a reader (one is taken whenever the PC sets the
/// device up).
async fn k2_link() {
    let mut source = Source::new();
    let mut taken = 0;
    while settings::pc_link_k2() {
        // The setting's change also wakes this; a program's command is ignored.
        let _ = embassy_time::with_timeout(Duration::from_millis(100), HID_COMMAND.wait()).await;
        let report = source.report();
        taken = if unsafe { fnb58_hid_tx(report.as_ptr()) } == 0 { taken + 1 } else { 0 };
        if taken < 2 {
            continue;
        }
        taken = 0;
        pd_log(b"[pclink] stream on\r\n");
        meter_config(METER_CONFIG_STREAM).await;
        WIRE.clear();
        WIRE_LOST.store(0, Ordering::Relaxed);
        WIRE_ON.store(true, Ordering::Relaxed);
        k2_stream(&mut source).await;
        WIRE_ON.store(false, Ordering::Relaxed);
        meter_config(METER_CONFIG).await;
        let mut d = [0u8; 48];
        let mut n = push_bytes(&mut d, 0, b"[pclink] stream off, PD lost=");
        n = push_dec(&mut d, n, WIRE_LOST.load(Ordering::Relaxed));
        n = push_crlf(&mut d, n);
        pd_log(&d[..n]);
    }
}

/// 100 measurements a second, and every PD message as soon as the endpoint is
/// free. Returns when the program stops reading or the setting changes.
async fn k2_stream(source: &mut Source) {
    let mut taken_at = Instant::now();
    let mut ticker = Ticker::every(Duration::from_millis(10));
    while settings::pc_link_k2() && taken_at.elapsed() < READER_TIMEOUT {
        match select(WIRE.receive(), ticker.next()).await {
            // A PD message is never dropped here: wait for the endpoint.
            Either::First(message) => {
                while unsafe { fnb58_hid_tx(message.as_ptr()) } != 0 {
                    if taken_at.elapsed() >= READER_TIMEOUT {
                        return;
                    }
                    Timer::after_millis(1).await;
                }
                taken_at = Instant::now();
            }
            Either::Second(()) => {
                source.read().await;
                if unsafe { fnb58_hid_tx(source.report().as_ptr()) } == 0 {
                    taken_at = Instant::now();
                }
            }
        }
    }
}

/// The measurement report's slowly changing part.
struct Source {
    uv: i64,
    ua: i64,
    temp_deci: i32,
    reads: u8,
}

impl Source {
    fn new() -> Self {
        Self { uv: 0, ua: 0, temp_deci: 0, reads: 0 }
    }

    async fn read(&mut self) {
        if let Some(read) = read_meter().await {
            (self.uv, self.ua) = read;
        }
        // The temperature twice a second.
        if self.reads == 0
            && let Some(t) = adc::read_temp_deci()
        {
            self.temp_deci = t;
        }
        self.reads = (self.reads + 1) % 50;
    }

    fn report(&self) -> [u8; witrn::REPORT] {
        let volts = |mv: &core::sync::atomic::AtomicU16| {
            f32::from(mv.load(Ordering::Relaxed)) / 1000.0
        };
        let now = Instant::now();
        witrn::measurement(&Measurement {
            tick: now.as_millis() as u32,
            amp_hours: f32::from_bits(AMP_HOURS.load(Ordering::Relaxed)),
            watt_hours: f32::from_bits(WATT_HOURS.load(Ordering::Relaxed)),
            record_s: ENERGY_S.load(Ordering::Relaxed),
            uptime_s: now.as_secs() as u32,
            dp_v: volts(&qc_task::DP_MV),
            dm_v: volts(&qc_task::DM_MV),
            temp_c: self.temp_deci as f32 / 10.0,
            vbus_v: self.uv.max(0) as f32 / 1e6,
            // The size only, as on the screen and in the FNB58's stream.
            amps: self.ua.unsigned_abs() as f32 / 1e6,
            cc_dv: [&CC_DV[0], &CC_DV[1]].map(|dv| dv.load(Ordering::Relaxed)),
        })
    }
}
