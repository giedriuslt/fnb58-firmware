//! Renders the README's simulated screenshots: the REAL firmware ui.rs
//! (compiled into the lib against the recording fake Lcd) drawn with the
//! firmware statics set to a realistic bench state, exactly as the console
//! `shot` command repaints a screen (fill, chrome, the screen's draw).
//!
//! Usage: cargo run --manifest-path tools/docs-shots/Cargo.toml -- docs/screens

use std::sync::atomic::Ordering::Relaxed;

use pd_protocol::pd_sniff;
use settings_core::energy::Totals;
use settings_core::power_history::{History, Sample};
use docs_shots::lcd::{H, Lcd, W};
use docs_shots::ui::{Screen, Ui};
use docs_shots::{block_on, pd_task as pd, qc_task as qc, rec, settings};

// --- a 65 W USB PD 3.0 charger with PPS ---------------------------------

const fn fixed(mv: u32, ma: u32, flags: u32) -> u32 {
    flags | ((mv / 50) << 10) | (ma / 10)
}
const fn pps(min_mv: u32, max_mv: u32, ma: u32) -> u32 {
    0xC000_0000 | ((max_mv / 100) << 17) | ((min_mv / 100) << 8) | (ma / 50)
}
const CAPS: [u32; 7] = [
    // 5 V: unconstrained power, USB comms, dual-role data.
    fixed(5000, 3000, (1 << 27) | (1 << 26) | (1 << 25)),
    fixed(9000, 3000, 0),
    fixed(12000, 3000, 0),
    fixed(15000, 3000, 0),
    fixed(20000, 3250, 0),
    pps(3300, 11000, 5000),
    pps(3300, 21000, 3250),
];

fn charger() {
    for (slot, &raw) in pd::CAPS_RAW.iter().zip(CAPS.iter()) {
        slot.store(raw, Relaxed);
    }
    pd::CAPS_COUNT.store(CAPS.len() as u8, Relaxed);
    let fixed = [(5000, 3000), (9000, 3000), (12000, 3000), (15000, 3000), (20000, 3250)];
    for (i, (mv, ma)) in fixed.into_iter().enumerate() {
        pd::CAPS_MV[i].store(mv, Relaxed);
        pd::CAPS_MA[i].store(ma, Relaxed);
    }
    pd::CAPS_N.store(fixed.len(), Relaxed);
    let ranges = [(6, 3300, 11000, 5000), (7, 3300, 21000, 3250)];
    for (i, (obj, min, max, ma)) in ranges.into_iter().enumerate() {
        pd::PPS_OBJ[i].store(obj, Relaxed);
        pd::PPS_MIN_MV[i].store(min, Relaxed);
        pd::PPS_MAX_MV[i].store(max, Relaxed);
        pd::PPS_MAX_MA[i].store(ma, Relaxed);
    }
    pd::PPS_N.store(ranges.len(), Relaxed);
}

/// A PD 3.0 contract (phase 11 = Contracted), `kind` 0 fixed / 1 PPS.
fn contract(mv: u16, ma: u16, kind: u8) {
    let v = &pd::VIEW;
    v.phase.store(11, Relaxed);
    v.selected_mv.store(mv, Relaxed);
    v.selected_ma.store(ma, Relaxed);
    v.accept.store(true, Relaxed);
    v.psrdy.store(true, Relaxed);
    v.contract.store(true, Relaxed);
    v.peer_rev.store(3, Relaxed);
    v.rx_packets.store(14, Relaxed);
    v.vbus_mv.store(mv, Relaxed);
    pd::CONTRACT_KIND.store(kind, Relaxed);
}

/// The meter's raw registers for a calibrated reading (TPA626: 1.25 mV
/// bus LSB, 250 µA current LSB; the default calibration is identity).
fn meter(mv: u32, ma: u32) {
    qc::METER_BUS_RAW.store(((mv * 1000 + 625) / 1250) as u16, Relaxed);
    qc::METER_CUR_RAW.store(((ma * 1000 + 125) / 250) as u16, Relaxed);
    qc::METER_FRESH.store(true, Relaxed);
    qc::VBUS_MV.store(mv as u16, Relaxed);
}

fn peaks(mv: u32, ma: u32, mw: u32) {
    qc::PEAK_MV.store(mv, Relaxed);
    qc::PEAK_UA.store(ma, Relaxed);
    qc::PEAK_MW.store(mw, Relaxed);
}

fn lines(dp: u16, dm: u16) {
    qc::DP_MV.store(dp, Relaxed);
    qc::DM_MV.store(dm, Relaxed);
}

fn reset() {
    qc::STATE.store(0, Relaxed);
    qc::MODE.store(0, Relaxed);
    qc::OUTCOME.store(0, Relaxed);
    qc::FAILURE.store(0, Relaxed);
    pd::SNIFFING.store(false, Relaxed);
    pd::SNIFF_WAITING.store(0, Relaxed);
}

// --- output ---------------------------------------------------------------

fn rgb(v: u16) -> [u8; 3] {
    let r = (v >> 11) & 0x1F;
    let g = (v >> 5) & 0x3F;
    let b = v & 0x1F;
    [((r << 3) | (r >> 2)) as u8, ((g << 2) | (g >> 4)) as u8, ((b << 3) | (b >> 2)) as u8]
}

/// Save at 2x (nearest neighbour, so the 5x7 font stays crisp).
fn save(lcd: &Lcd, path: &str) {
    const S: usize = 2;
    let (w, h) = (W as usize, H as usize);
    let mut data = vec![0u8; w * S * h * S * 3];
    for y in 0..h * S {
        for x in 0..w * S {
            let c = rgb(lcd.pixel((x / S) as u16, (y / S) as u16));
            let at = (y * w * S + x) * 3;
            data[at..at + 3].copy_from_slice(&c);
        }
    }
    let file = std::fs::File::create(path).expect("png");
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), (w * S) as u32, (h * S) as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.set_compression(png::Compression::Best);
    enc.write_header().unwrap().write_image_data(&data).unwrap();
}

/// enter() = the screen switch (fill + chrome); then the screen's draw,
/// as main.rs's `shot` branch does it.
fn shoot(out: &str, name: &str, ui: &mut Ui, screen: Screen, draw: impl FnOnce(&mut Ui, &mut Lcd)) {
    let mut lcd = Lcd::new();
    block_on(ui.enter(&mut lcd, screen));
    draw(ui, &mut lcd);
    let stats = lcd.reset_stats();
    if !stats.unknown_glyphs.is_empty() || stats.oob_pixels != 0 {
        println!(
            "{name}: unknown glyphs {:?}, {} off-panel px",
            String::from_utf8_lossy(&stats.unknown_glyphs),
            stats.oob_pixels
        );
    }
    save(&lcd, &format!("{out}/{name}.png"));
    println!("{out}/{name}.png");
}

fn power(ui: &mut Ui, lcd: &mut Lcd) {
    let cal = settings::applied();
    let mv = cal.millivolts(qc::METER_BUS_RAW.load(Relaxed));
    let ma = cal.milliamps(qc::METER_CUR_RAW.load(Relaxed));
    let mw = ((mv as i64 * ma as i64) / 1000) as i32;
    block_on(ui.draw_power(lcd, mv, ma, mw));
}

/// Deterministic noise in [-1, 1).
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    }
}

fn main() {
    let out = std::env::args().nth(1).expect("usage: docs-shots <out-dir>");
    std::fs::create_dir_all(&out).expect("out dir");
    let mut ui = Ui::new();

    // 1. OVERVIEW: a laptop charging on a 20 V PD 3.0 contract.
    reset();
    charger();
    contract(20000, 3250, 0);
    meter(19_874, 2_817);
    peaks(20_112, 3_108, 61_742);
    lines(4, 2);
    shoot(&out, "01-overview", &mut ui, Screen::Power, power);

    // 2. TRIGGER picker, cursor on PD PPS, the fixed contract live.
    ui.trig_pick = true;
    ui.trig_sel = trigger_core::menu::Protocol::ALL[1];
    shoot(&out, "02-trigger", &mut ui, Screen::Trigger, |ui, lcd| block_on(ui.draw_trigger(lcd)));
    ui.trig_pick = false;

    // 21. DETECTION: before, during and after a run on a charger with most of it.
    {
        use trigger_core::detect::{Dcp, End, Info, Verdict};
        let set = |running, step, end, verdicts| {
            *qc::detect::REPORT.lock().unwrap() =
                qc::detect::Report {
                    running,
                    step,
                    end,
                    verdicts,
                    apple: (running || end != End::None).then_some(24),
                    idle_mv: (running || end != End::None).then_some((2_700, 2_700)),
                    dcp: (running || end != End::None).then_some(Dcp::Short),
                    resumes_in: 0,
                };
        };
        let draw = |ui: &mut Ui, lcd: &mut Lcd| block_on(ui.draw_detect(lcd));
        let hit = |info| Verdict::Found { mv: 8_970, info };
        shoot(&out, "21-detect-idle", &mut ui, Screen::Detect, draw);
        shoot(&out, "22-detect-ask", &mut ui, Screen::Detect, |ui, lcd| {
            ui.detect_ask = true;
            block_on(ui.draw_detect(lcd));
        });
        let mut verdicts = [Verdict::Untested; 6];
        verdicts[..3].copy_from_slice(&[
            hit(Info([90, 120, 0, 0])),
            Verdict::Found { mv: 12_040, info: Info::default() },
            Verdict::Testing,
        ]);
        set(true, 2, End::None, verdicts);
        shoot(&out, "23-detect-running", &mut ui, Screen::Detect, draw);
        verdicts[2..].copy_from_slice(&[
            hit(Info([90, 120, 0, 0])),
            hit(Info([50, 90, 120, 18])),
            Verdict::Found { mv: 0, info: Info([34, 110, 50, 0]) },
            Verdict::No,
        ]);
        set(false, 5, End::Done, verdicts);
        shoot(&out, "24-detect-done", &mut ui, Screen::Detect, draw);
        verdicts[2..].copy_from_slice(&[
            Verdict::Refused,
            Verdict::Broken,
            Verdict::Cut,
            Verdict::No,
        ]);
        set(true, 4, End::None, verdicts);
        qc::detect::REPORT.lock().unwrap().resumes_in = 3;
        shoot(&out, "26-detect-restarted", &mut ui, Screen::Detect, draw);
        set(false, 5, End::Overvoltage, verdicts);
        shoot(&out, "25-detect-odd", &mut ui, Screen::Detect, draw);
        set(false, 0, End::None, [Verdict::Untested; 6]);
    }

    // 3. PD PROFILES: the charger's fixed PDOs, 20 V held.
    shoot(&out, "03-pd-profiles", &mut ui, Screen::Profiles, |ui, lcd| {
        block_on(ui.draw_profiles(lcd))
    });

    // 4. PPS: an 8.40 V / 3.00 A PPS contract (e.g. a phone's direct charge).
    contract(8400, 3000, 1);
    meter(8_392, 2_964);
    shoot(&out, "04-pps", &mut ui, Screen::Pd, |ui, lcd| {
        ui.pps_mv = 8400;
        ui.pps_ma = 3000;
        block_on(ui.draw_pd(lcd, &pd::VIEW))
    });

    // 5. QC 3.0: a QC3 charger stepped to 7.2 V.
    reset();
    pd::VIEW.phase.store(9, Relaxed);
    pd::VIEW.contract.store(false, Relaxed);
    pd::CONTRACT_KIND.store(0xFF, Relaxed);
    pd::CAPS_COUNT.store(0, Relaxed);
    pd::CAPS_N.store(0, Relaxed);
    pd::PPS_N.store(0, Relaxed);
    qc::MODE.store(1, Relaxed);
    qc::STATE.store(3, Relaxed);
    qc::OUTCOME.store(2, Relaxed);
    qc::M3_TARGET.store(7200, Relaxed);
    qc::SET_MV.store(7200, Relaxed);
    meter(7_214, 1_482);
    lines(598, 3_291);
    shoot(&out, "05-qc3", &mut ui, Screen::Qc3, |ui, lcd| block_on(ui.draw_qc3(lcd)));

    // 6. GRAPH: ten minutes of a phone charging at 9 V (power trace).
    reset();
    charger();
    contract(9000, 2220, 0);
    let mut history = History::default();
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    for s in 0..600u64 {
        let t = s as f64;
        // Fast charge at ~19.5 W, a thermal step-down at ~4 min, then
        // a slow taper.
        let base = if t < 240.0 {
            19.4
        } else if t < 255.0 {
            19.4 - (t - 240.0) / 15.0 * 4.2
        } else {
            15.2 - (t - 255.0) * 0.004
        };
        let w = base + rng.next() * 0.35;
        let mv = 8_980.0 + rng.next() * 25.0;
        let ma = w * 1e6 / mv;
        for k in 0..5 {
            history.sample(s * 1000 + k * 200, Some(Sample {
                mv: mv as u16,
                ma: ma as u16,
                mw: (mv * ma / 1000.0) as u32,
            }));
        }
    }
    history.sample(600_000, None);
    ui.graph_window = settings_core::power_history::GraphWindow::Min10;
    shoot(&out, "06-graph", &mut ui, Screen::Graph, |ui, lcd| block_on(ui.draw_graph(lcd, &history)));

    // 7. ENERGY: 1 h 52 min of a 9 V charge.
    let totals = Totals {
        ma_ms: 3_412 * 3_600_000,
        uw_ms: 30_284_000 * 3_600_000,
        elapsed_ms: (3600 + 52 * 60 + 13) * 1000,
    };
    shoot(&out, "07-energy", &mut ui, Screen::Energy, |ui, lcd| {
        block_on(ui.draw_energy(lcd, totals, true))
    });

    // 8. REC: the offline recorder running at 1 s.
    rec::STATE.store(rec::RUNNING, Relaxed);
    rec::COUNT.store(6_733, Relaxed);
    rec::INTERVAL.store(1, Relaxed);
    meter(9_012, 2_143);
    shoot(&out, "08-rec", &mut ui, Screen::Rec, |ui, lcd| block_on(ui.draw_rec(lcd)));

    // 9. PD SNIFF: a charger and a laptop negotiating through the meter.
    pd::SNIFFING.store(true, Relaxed);
    {
        let mut head = [0u8; 24];
        head[..21].copy_from_slice(b"SNIFF CC1 RP3.0A M:27");
        *block_on(pd::SNIFF_HEAD.lock()) = head;
        // PD message headers: type | data role | spec rev 3.0 | power
        // role | message id | object count.
        let hdr = |kind: u16, src: bool, id: u16, n: u16| {
            kind | (u16::from(src) << 5) | (2 << 6) | (u16::from(src) << 8) | (id << 9) | (n << 12)
        };
        let rdo = |pos: u32, ma: u32| (pos << 28) | (1 << 25) | (1 << 24) | ((ma / 10) << 10) | (ma / 10);
        let caps_bytes: Vec<u8> = CAPS.iter().flat_map(|w| w.to_le_bytes()).collect();
        let msgs: [(u16, Vec<u8>); 7] = [
            (hdr(1, true, 0, 7), caps_bytes),
            (hdr(2, false, 0, 1), rdo(2, 3000).to_le_bytes().to_vec()),
            (hdr(3, true, 1, 0), vec![]),
            (hdr(6, true, 2, 0), vec![]),
            (hdr(2, false, 1, 1), rdo(5, 3250).to_le_bytes().to_vec()),
            (hdr(3, true, 3, 0), vec![]),
            (hdr(6, true, 4, 0), vec![]),
        ];
        let mut rows = [[0u8; 24]; 7];
        for (row, (header, data)) in rows.iter_mut().zip(msgs.iter()) {
            let entry = pd_sniff::Entry::classify(*header, data, &CAPS);
            *row = pd_sniff::describe(&entry);
        }
        pd::SNIFF_HISTORY.lock(|history| history.borrow_mut().publish(1, 27, &rows));
    }
    shoot(&out, "09-sniff", &mut ui, Screen::Sniff, |ui, lcd| block_on(ui.draw_sniff(lcd, 0)));
    pd::SNIFFING.store(false, Relaxed);

    // 10. RIPPLE: a switching charger's ripple at 20 us/div.
    {
        use ripple_core::ripple::{SAMPLE_COUNT, Timebase, analyze};
        let tb = Timebase::Us20;
        let sampling = tb.sampling(docs_shots::ripple::ADC_CLOCK_HZ).expect("sampling");
        let rate = f64::from(sampling.rate_hz(docs_shots::ripple::ADC_CLOCK_HZ));
        let reference: u16 = 1489; // VREFINT counts (1.2 V)
        let per_mv = f64::from(reference) / 1200.0;
        let mut samples = [0u16; SAMPLE_COUNT];
        let mut rng = Rng(0x1234_5678_9ABC_DEF1);
        for (n, s) in samples.iter_mut().enumerate() {
            let t = n as f64 / rate;
            // 65 kHz flyback ripple (sawtooth, 38 mV p-p), its switching
            // spikes, plus a little noise.
            let phase = (t * 65_000.0).fract();
            let saw = if phase < 0.72 { phase / 0.72 } else { 1.0 - (phase - 0.72) / 0.28 };
            let spike = if phase < 0.03 { 14.0 } else { 0.0 };
            let mv = 1812.0 + (saw - 0.5) * 38.0 + spike + rng.next() * 2.5;
            *s = (mv * per_mv).round() as u16;
        }
        let reading = analyze(&samples, tb, sampling.window);
        ui.ripple_timebase = tb;
        shoot(&out, "10-ripple", &mut ui, Screen::Ripple, |ui, lcd| {
            block_on(ui.draw_ripple(lcd, Some(&reading), Some(reference), true))
        });
    }

    // 11. SETTINGS: the stored settings, with the firmware's build tag and the
    // temperature.
    shoot(&out, "11-settings", &mut ui, Screen::Settings, |ui, lcd| {
        block_on(async {
            ui.draw_settings(lcd).await;
            ui.set_temperature(lcd, 314).await;
        })
    });

    // 12. CALIBRATION: the calibration landing page.
    meter(5_103, 0);
    shoot(&out, "12-cal", &mut ui, Screen::Cal, |ui, lcd| block_on(ui.draw_cal(lcd)));

    // 13. A device's own contract: OVERVIEW shows it, TRIGGER is closed.
    reset();
    pd::VIEW.phase.store(8, Relaxed);
    pd::VIEW.contract.store(false, Relaxed);
    pd::SNIFFING.store(true, Relaxed);
    pd::AUTO_PASS.store(true, Relaxed);
    pd::EXTERNAL_PD.store(true, Relaxed);
    let device = |supply| {
        pd::DEVICE.lock(|d| *d.borrow_mut() = Some(pd::DevicePd { revision: 3, supply }))
    };
    device(Some((20_000, 1_500)));
    meter(19_902, 1_244);
    peaks(20_051, 1_480, 29_410);
    shoot(&out, "13-device-overview", &mut ui, Screen::Power, power);
    let lock = |ui: &mut Ui, lcd: &mut Lcd| block_on(ui.draw_lock(lcd, 0));
    shoot(&out, "14-device-trigger", &mut ui, Screen::Trigger, lock);
    device(None);
    shoot(&out, "15-device-unknown", &mut ui, Screen::Power, power);

    // 16. The current's arrow: each sign, the panel upright and rotated,
    // the widest reading, and none at 0.000 A.
    let signed = |ma: i32| {
        meter(19_902, 0);
        qc::METER_CUR_RAW.store((ma * 4) as i16 as u16, Relaxed);
    };
    for (name, ma, rotated) in [
        ("16-flow-positive", 1_244, false),
        ("17-flow-negative", -1_244, false),
        ("18-flow-positive-rotated", 1_244, true),
        ("19-flow-negative-rotated", -1_244, true),
        ("20-flow-zero", 0, false),
    ] {
        signed(ma);
        ui.rotated = rotated;
        shoot(&out, name, &mut ui, Screen::Power, power);
    }
    ui.rotated = false;

    // One run of the arrow's glint in each direction, 250 ms a frame, beside
    // the longest PROTOCOL text.
    device(Some((20_000, 12_000)));
    for (name, ma) in [("right", 1_244), ("left", -1_244)] {
        signed(ma);
        let mut lcd = Lcd::new();
        block_on(ui.enter(&mut lcd, Screen::Power));
        power(&mut ui, &mut lcd);
        for frame in 0..8 {
            block_on(ui.animate_flow(&mut lcd, frame * 250));
            save(&lcd, &format!("{out}/flow-{name}-{frame}.png"));
        }
    }
}
