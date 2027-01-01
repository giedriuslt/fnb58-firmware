//! r367: whole detection runs against a simulated charger. r370: and with the
//! tester restarting at any moment of them.
use settings_core::nor::sim::Sim as Flash;
use trigger_core::detect::{
    Action, Dcp, Detector, End, Info, Probe, Seen, Session, Verdict, Why, apple, apple_text,
    dcp_text, fixed_text, text,
};
use trigger_core::detect_log::{self, Log};

/// How the charger takes one probe.
#[derive(Clone, Copy, PartialEq)]
enum Does {
    Follow,
    /// Follows from the second request on.
    FollowLater,
    Ignore,
    Silent,
    Refuse,
    Break,
    /// Cuts VBUS for this long, each time / the first time only.
    Cut(u64),
    CutOnce(u64),
    /// Its list, then a session that never gets a verdict.
    List,
    /// Never says anything.
    Hang,
}

struct Sim {
    now: u64,
    does: [Does; 6],
    asked: Option<(Probe, u64)>,
    tries: [u32; 6],
    down_until: u64,
    /// VBUS never returns below this after a raise.
    stuck: bool,
    vbus: u16,
    load: u32,
    pd: bool,
    max_mv: u16,
    /// The QC 2.0 and QC 3.0 maximum; a voltage QC 2.0 lacks below it.
    cap: u16,
    lacks: u16,
    /// When the running probe was last raised, and from what output.
    raised: (u64, u16),
    /// The output runs away once this voltage is asked for.
    wild: u16,
    /// The bench charger: its next UFCS handshake after an AFC one cuts the
    /// output, which clears this.
    touchy: bool,
    afc_used: bool,
    /// The last revision in flash, one tick late; `None`: the flash fails.
    saved: Option<u32>,
    lines: (u16, u16),
    short: Option<bool>,
    started: Vec<Probe>,
}

const LIST: Info = Info([34, 110, 30, 0]);

impl Sim {
    fn new(does: [Does; 6]) -> Self {
        Self {
            now: 50_000,
            does,
            asked: None,
            tries: [0; 6],
            down_until: 0,
            stuck: false,
            vbus: 5_100,
            load: 0,
            pd: false,
            max_mv: 0,
            cap: 20_000,
            lacks: 0,
            raised: (0, 0),
            wild: u16::MAX,
            touchy: false,
            afc_used: false,
            saved: Some(0),
            lines: (2_700, 2_700),
            short: None,
            started: Vec::new(),
        }
    }

    fn seen(&mut self, target: u16) -> Seen {
        let mut session = Session::Starting;
        let mut info = None;
        let mut idle = self.asked.is_none();
        if !self.stuck || idle && self.vbus <= 5_500 {
            self.vbus = 5_100;
        }
        if let Some((probe, at)) = self.asked {
            let t = self.now - at;
            let first = self.tries[probe.index()] == 1;
            let does = match self.does[probe.index()] {
                Does::FollowLater if first => Does::Hang,
                Does::FollowLater => Does::Follow,
                Does::CutOnce(ms) if first => Does::Cut(ms),
                Does::CutOnce(_) => Does::Follow,
                _ if self.touchy && self.afc_used && probe == Probe::Ufcs => Does::Cut(730),
                does => does,
            };
            if t >= 1_500 {
                match does {
                    Does::Follow => {
                        let t = self.now - self.raised.0.max(at + 1_500);
                        let from = self.raised.1;
                        (self.vbus, session) = match probe {
                            // One step in 0.1 s.
                            Probe::Qc3 => {
                                let ramp = from as u64 + t / 100 * 200;
                                let vbus = ramp.min(target.min(self.cap).into()) as u16;
                                let there = trigger_core::single_wire::output_reached(target, vbus);
                                (vbus, if there { Session::Followed } else { Session::Live })
                            }
                            Probe::Qc2 if t < 200 => (from, Session::Live),
                            Probe::Qc2 if target > self.cap || target == self.lacks => {
                                (from, if t < 650 { Session::Live } else { Session::Ignored })
                            }
                            Probe::Afc if t < 200 => (from, Session::Live),
                            // A 9 V adapter does not answer the 12 V byte.
                            Probe::Afc if target > self.cap => (from, Session::Failed(Why::Refused)),
                            _ => (target, if t < 200 { Session::Live } else { Session::Followed }),
                        };
                        if target >= self.wild {
                            self.vbus = target + 2_000;
                        }
                        info = matches!(probe, Probe::Scp | Probe::Ufcs).then_some(LIST);
                    }
                    Does::Ignore => session = Session::Ignored,
                    Does::Silent => session = Session::Failed(Why::Silent),
                    Does::Refuse => session = Session::Failed(Why::Refused),
                    Does::Break => session = Session::Failed(Why::Broken),
                    Does::Cut(ms) => self.down_until = self.down_until.max(at + 1_500 + ms),
                    Does::List => {
                        session = Session::Live;
                        info = Some(LIST);
                    }
                    _ => {}
                }
                if let Session::Failed(_) = session {
                    idle = true;
                }
            }
        }
        if self.now < self.down_until {
            self.vbus = 0;
            self.afc_used = false;
        }
        self.max_mv = self.max_mv.max(self.vbus);
        Seen {
            now_ms: self.now,
            vbus_mv: self.vbus,
            load_ma: self.load,
            pd: self.pd,
            idle,
            session,
            info,
            dp_mv: self.lines.0,
            dm_mv: self.lines.1,
            short: self.short,
            saved: self.saved.unwrap_or(0),
            save_failed: self.saved.is_none(),
        }
    }

    /// One 50 ms tick. A request never starts unless the lines are free and
    /// VBUS is at 5 V.
    fn tick(&mut self, d: &mut Detector) {
        self.now += 50;
        let seen = self.seen(d.target_mv());
        match d.poll(&seen) {
            Action::None => {}
            Action::Raise(probe) => {
                assert_eq!(self.asked.map(|(asked, _)| asked), Some(probe));
                assert!(d.target_mv() > 6_000);
                assert_eq!(self.saved, Some(d.revision()), "the raise is not in flash");
                self.raised = (self.now, seen.vbus_mv);
            }
            Action::Start(probe) => {
                assert!(seen.idle && self.asked.is_none(), "{probe:?} started on a running one");
                assert!((4_500..=5_500).contains(&seen.vbus_mv));
                self.asked = Some((probe, self.now));
                self.raised = (0, seen.vbus_mv);
                self.tries[probe.index()] += 1;
                assert_eq!(self.saved, Some(d.revision()), "{probe:?} is not in flash");
                assert!(self.tries[probe.index()] <= 2, "{probe:?} tried more than twice");
                self.afc_used |= probe == Probe::Afc;
                self.started.push(probe);
            }
            Action::Stop => self.asked = None,
        }
        if seen.idle {
            self.asked = self.asked.filter(|&(_, at)| at == self.now);
        }
        if self.saved.is_some() {
            self.saved = Some(d.revision());
        }
        assert!(d.running() || self.asked.is_none(), "the run ended with a request in force");
    }

    fn run(&mut self, d: &mut Detector) -> u64 {
        let from = self.now;
        let seen = self.seen(0);
        d.start(&seen);
        while d.running() {
            self.tick(d);
            assert!(self.now - from < 200_000, "the run never ends");
        }
        self.now - from
    }
}

fn rows(d: &Detector) -> Vec<String> {
    let text = |p: Probe| text(p, d.verdicts()[p.index()]).0.bytes().to_vec();
    Probe::ALL.map(|p| String::from_utf8(text(p)).unwrap()).to_vec()
}

/// The levels a charger does not have are left out, and nothing is asked twice.
#[test]
fn the_quick_charge_maximum() {
    for (cap, lacks, qc2, qc3) in [
        (12_000, 0, "5/9/12V", "UP TO 12V"),
        (9_000, 0, "5/9V", "UP TO 9V"),
        (10_400, 0, "5/9V", "UP TO 10.4V"),
        (20_000, 12_000, "5/9/20V", "UP TO 20V"),
        (16_000, 0, "5/9/12V", "UP TO 16V"),
    ] {
        let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
        (sim.cap, sim.lacks) = (cap, lacks);
        let took = sim.run(&mut d);
        println!("{cap}: {took} ms");
        assert_eq!(d.end(), End::Done);
        assert_eq!(rows(&d)[..2], [qc2, qc3]);
        assert_eq!(rows(&d)[2], if cap < 12_000 { "5/9V" } else { "5/9/12V" });
        assert_eq!(sim.tries, [1; 6]);
    }
}

/// A charger that cuts its output on UFCS after AFC answers the second time.
#[test]
fn a_ufcs_cut_after_afc_is_tried_again() {
    let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
    sim.touchy = true;
    sim.run(&mut d);
    assert_eq!((d.end(), sim.tries), (End::Done, [1, 1, 1, 1, 1, 2]));
    assert!(d.verdicts().iter().all(|&v| found(v)));
}

/// More than 1.5 V above the voltage asked for ends the run.
#[test]
fn an_output_above_the_request_ends_the_run() {
    for (wild, asked) in [(9_000, 1), (12_000, 1), (20_000, 1)] {
        let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
        sim.wild = wild;
        sim.run(&mut d);
        assert_eq!((d.end(), sim.started.len()), (End::Overvoltage, asked));
    }
}

fn found(v: Verdict) -> bool {
    matches!(v, Verdict::Found { .. })
}

#[test]
fn a_charger_with_everything() {
    let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
    let took = sim.run(&mut d);
    assert_eq!(d.end(), End::Done);
    assert!(d.verdicts().iter().all(|&v| found(v)));
    assert_eq!(sim.started, Probe::ALL);
    assert_eq!(d.apple(), Some(24));
    assert_eq!(sim.max_mv, 20_000);
    assert_eq!(rows(&d)[..2], ["5/9/12/20V", "UP TO 20V"]);
    println!("{took} ms");
    assert!(took < 45_000, "{took} ms");
}

#[test]
fn a_plain_5v_charger() {
    let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Silent; 6]));
    sim.run(&mut d);
    assert_eq!((d.end(), *d.verdicts()), (End::Done, [Verdict::No; 6]));
    assert_eq!(sim.tries, [1; 6]);
}

#[test]
fn every_answer_has_its_verdict() {
    let does = [Does::Follow, Does::Hang, Does::Refuse, Does::Ignore, Does::Break, Does::List];
    let (mut d, mut sim) = (Detector::new(), Sim::new(does));
    sim.run(&mut d);
    let v = d.verdicts();
    assert!(found(v[0]));
    // Asked twice, since QC 2.0 works.
    assert_eq!((v[1], sim.tries[1]), (Verdict::No, 2));
    assert_eq!((v[2], v[3]), (Verdict::Refused, Verdict::Refused));
    assert_eq!((v[4], sim.tries[4]), (Verdict::Broken, 2));
    assert_eq!(v[5], Verdict::Found { mv: 0, info: LIST });
}

#[test]
fn a_qc3_miss_is_asked_again() {
    let mut does = [Does::Silent; 6];
    does[0] = Does::Follow;
    does[1] = Does::FollowLater;
    let (mut d, mut sim) = (Detector::new(), Sim::new(does));
    sim.run(&mut d);
    assert!(found(d.verdicts()[1]));
}

#[test]
fn a_charger_that_cuts_its_output_is_waited_for() {
    let mut does = [Does::Silent; 6];
    does[2] = Does::CutOnce(1_700);
    does[4] = Does::Cut(1_700);
    let (mut d, mut sim) = (Detector::new(), Sim::new(does));
    sim.run(&mut d);
    assert_eq!(d.end(), End::Done);
    assert!(found(d.verdicts()[2]));
    assert_eq!((d.verdicts()[4], sim.tries[4]), (Verdict::Cut, 2));
}

#[test]
fn an_unplugged_charger_ends_the_run() {
    let mut does = [Does::Follow; 6];
    does[2] = Does::Cut(1_000_000);
    let (mut d, mut sim) = (Detector::new(), Sim::new(does));
    sim.run(&mut d);
    assert_eq!(d.end(), End::Gone);
    assert!(found(d.verdicts()[0]) && found(d.verdicts()[1]));
    d.forget();
    assert_eq!((d.end(), *d.verdicts()), (End::None, [Verdict::Untested; 6]));
}

#[test]
fn an_output_that_stays_up_gets_no_more_requests() {
    let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
    sim.stuck = true;
    sim.run(&mut d);
    assert_eq!((d.end(), sim.started.len()), (End::High, 1));
}

#[test]
fn refusals_at_the_start() {
    let start = |change: fn(&mut Seen)| {
        let mut seen = Sim::new([Does::Follow; 6]).seen(0);
        change(&mut seen);
        let mut d = Detector::new();
        d.start(&seen);
        assert!(!d.running());
        d.end()
    };
    assert_eq!(start(|s| s.vbus_mv = 0), End::NoInput);
    assert_eq!(start(|s| s.vbus_mv = 9_000), End::NoInput);
    assert_eq!(start(|s| s.load_ma = 500), End::Load);
    assert_eq!(start(|s| s.pd = true), End::Pd);
}

/// Whatever goes wrong at whatever moment: the request is stopped, the run
/// ends, and no further request starts.
#[test]
fn an_interruption_at_any_moment_ends_clean() {
    let breaks: [(fn(&mut Sim, &mut Detector), End); 3] = [
        (|sim, d| d.abort(sim.now), End::Stopped),
        (|sim, _| sim.pd = true, End::Pd),
        (|sim, _| sim.load = 900, End::Load),
    ];
    let does = [Does::Follow, Does::Hang, Does::Break, Does::Follow, Does::Break, Does::List];
    for (interrupt, end) in breaks {
        for ticks in (0..900).step_by(3) {
            let (mut d, mut sim) = (Detector::new(), Sim::new(does));
            let seen = sim.seen(0);
            d.start(&seen);
            for _ in 0..ticks {
                sim.tick(&mut d);
            }
            if !d.running() {
                break;
            }
            interrupt(&mut sim, &mut d);
            let from = sim.now;
            while d.running() {
                sim.tick(&mut d);
            }
            assert!(sim.now - from < 3_000);
            assert!(sim.asked.is_none());
            if d.end() != End::Done {
                assert_eq!(d.end(), end);
            }
            assert!(!d.verdicts().contains(&Verdict::Testing));
        }
    }
}

/// A trigger page's session still runs: it is stopped before the first probe.
#[test]
fn a_running_trigger_is_stopped_first() {
    let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
    let mut seen = sim.seen(0);
    (seen.idle, seen.vbus_mv) = (false, 12_000);
    d.start(&seen);
    assert_eq!(d.poll(&seen), Action::Stop);
    while d.running() {
        sim.tick(&mut d);
    }
    assert_eq!(d.end(), End::Done);
}

#[test]
fn apple_dividers() {
    assert_eq!(apple(2_700, 2_700), Some(24));
    assert_eq!(apple(2_720, 2_010), Some(21));
    assert_eq!(apple(2_000, 2_690), Some(10));
    assert_eq!(apple(2_000, 2_000), Some(5));
    assert_eq!(apple(600, 600), None);
    assert_eq!(apple(3_300, 3_300), None);
    assert_eq!(apple(35, 10), None);
    // A resistor divider at 4.6 V and 5.4 V.
    assert_eq!((apple(2_480, 1_840), apple(2_160, 2_920)), (Some(21), Some(10)));
    let row = |amps, read| {
        String::from_utf8(apple_text(amps, read).0.bytes().to_vec()).unwrap()
    };
    assert_eq!(row(Some(24), true), "2.4A");
    assert_eq!(row(Some(21), true), "2.1A");
    assert_eq!(row(Some(10), true), "1A");
    assert_eq!(row(None, true), "NO");
    assert_eq!(row(None, false), "-");
}

#[test]
fn row_texts() {
    let row = |probe, verdict| String::from_utf8(text(probe, verdict).0.bytes().to_vec()).unwrap();
    let hit = |info| Verdict::Found { mv: 8_970, info };
    // Levels, not the reading: 9.1 V is 9 V.
    assert_eq!(row(Probe::Afc, Verdict::Found { mv: 9_100, info: Info([90, 0, 0, 0]) }), "5/9V");
    assert_eq!(row(Probe::Afc, Verdict::Found { mv: 12_060, info: Info([90, 120, 0, 0]) }), "5/9/12V");
    assert_eq!(row(Probe::Qc2, hit(Info([90, 120, 200, 0]))), "5/9/12/20V");
    let qc3 = |mv| row(Probe::Qc3, Verdict::Found { mv, info: Info::default() });
    assert_eq!((qc3(12_040), qc3(11_780), qc3(19_880)), ("UP TO 12V".into(), "UP TO 12V".into(), "UP TO 20V".into()));
    let fcp = Info::levels([5_000, 9_000, 12_000], 18_000).unwrap();
    assert_eq!(row(Probe::Fcp, hit(fcp)), "5/9/12V 18W");
    assert_eq!(row(Probe::Fcp, hit(Info::levels([5_200, 9_000, 0], 0).unwrap())), "5.2/9V");
    assert_eq!(row(Probe::Scp, hit(Info::range(3_400, 5_500, 5_000).unwrap())), "3.4-5.5V 5A");
    assert_eq!(row(Probe::Afc, Verdict::Refused), "NO 9V");
    let pd = [(5_000, 3_000), (9_000, 3_000), (12_000, 3_000), (15_000, 3_000), (20_000, 5_000)];
    assert_eq!(fixed_text(pd.into_iter()).bytes(), b"5/9/12/15/20V 100W");
}

#[test]
fn dedicated_ports() {
    let dcp = |lines, short| {
        let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Silent; 6]));
        assert_eq!(dcp_text(d.dcp()).0.bytes(), b"-");
        (sim.lines, sim.short) = (lines, short);
        sim.run(&mut d);
        d.dcp()
    };
    assert_eq!(dcp((2_700, 2_700), Some(true)), Some(Dcp::Short));
    assert_eq!(dcp((30, 10), Some(false)), Some(Dcp::No));
    assert_eq!(dcp((1_200, 1_190), Some(true)), Some(Dcp::Bias));
    // An open input floats, but not on both lines.
    assert_eq!(dcp((1_220, 370), Some(false)), Some(Dcp::No));
}

#[test]
fn nothing_is_asked_without_the_flash() {
    let (mut d, mut sim) = (Detector::new(), Sim::new([Does::Follow; 6]));
    sim.saved = None;
    sim.run(&mut d);
    assert_eq!((d.end(), sim.started.len()), (End::Store, 0));
}

/// The tester with its flash. `boot` is what the firmware does at a restart.
struct Tester {
    d: Detector,
    flash: Flash,
    log: Log,
    written: u32,
    new_run: bool,
}

impl Tester {
    fn boot(mut flash: Flash, now: u64) -> Option<Self> {
        let (log, state) = detect_log::resume(&mut flash).ok()?;
        let mut d = Detector::new();
        if let Some(state) = state {
            d.restore(&state, now);
        }
        let written = d.revision();
        Some(Self { d, flash, log, written, new_run: true })
    }

    /// False: the power went while writing.
    fn tick(&mut self, sim: &mut Sim) -> bool {
        sim.saved = Some(self.written);
        sim.tick(&mut self.d);
        let revision = self.d.revision();
        if revision != self.written {
            if core::mem::take(&mut self.new_run) && self.log.begin(&mut self.flash).is_err() {
                return false;
            }
            if self.log.append(&mut self.flash, &self.d.state()).is_err() {
                return false;
            }
            self.written = revision;
        }
        true
    }
}

/// The charger sees the tester go: its lines are free, its output is back.
fn restart(t: Tester, sim: &mut Sim) -> Option<Tester> {
    let mut flash = t.flash;
    flash.left = u32::MAX;
    sim.asked = None;
    sim.afc_used = false;
    sim.now += 3_000;
    let mut t = Tester::boot(flash, sim.now)?;
    t.new_run = !t.d.running();
    Some(t)
}

fn start(sim: &mut Sim) -> Tester {
    let mut t = Tester::boot(Flash::default(), sim.now).unwrap();
    assert!(!t.d.running());
    let seen = sim.seen(0);
    t.d.start(&seen);
    t
}

/// On charger power: every cut restarts the tester.
#[test]
fn a_restart_goes_on_with_the_run() {
    let (mut sim, mut does) = (Sim::new([Does::Follow; 6]), [Does::Follow; 6]);
    sim.touchy = true;
    for always in [false, true] {
        if always {
            does[3] = Does::Cut(730);
            sim = Sim::new(does);
        }
        let mut t = start(&mut sim);
        let mut boots = 0;
        while t.d.running() {
            assert!(t.tick(&mut sim));
            if sim.vbus == 0 {
                t = restart(t, &mut sim).unwrap();
                boots += 1;
                assert!(t.d.resumes_in(sim.now) == 3 && t.d.resuming());
            }
        }
        assert_eq!(t.d.end(), End::Done);
        let fcp = if always { Verdict::Cut } else { t.d.verdicts()[3] };
        assert_eq!((boots, t.d.verdicts()[3]), (if always { 2 } else { 1 }, fcp));
        for i in [0, 1, 2, 4, 5] {
            assert!(found(t.d.verdicts()[i]), "{i}: {:?}", t.d.verdicts());
        }
        assert_eq!(rows(&t.d)[..3], ["5/9/12/20V", "UP TO 20V", "5/9/12V"]);
        assert_eq!(sim.tries, if always { [1, 1, 1, 2, 1, 1] } else { [1, 1, 1, 1, 1, 2] });
        // A finished run is not taken up again.
        assert!(!restart(t, &mut sim).unwrap().d.running());
    }
}

/// A charger whose 20 V takes the tester down has still shown 9 and 12 V.
#[test]
fn levels_before_a_restart_are_kept() {
    let mut sim = Sim::new([Does::Follow; 6]);
    let mut t = start(&mut sim);
    while t.d.running() {
        assert!(t.tick(&mut sim));
        if t.d.asking() == Some(Probe::Qc2) && sim.vbus > 15_000 {
            t = restart(t, &mut sim).unwrap();
        }
    }
    assert_eq!((t.d.end(), rows(&t.d)[0].as_str(), sim.tries[0]), (End::Done, "5/9/12V", 2));
}

/// The power goes after any time, and again after any time of every boot: the
/// run ends, and no step is begun more than twice (`Sim::tick`).
#[test]
fn restarts_at_any_moment_end() {
    let mut most = 0;
    for first in (1..900).step_by(7) {
        for again in [0, 1, 30, 62, 64, 90, 100, 130, 200] {
            let mut sim = Sim::new([Does::Follow; 6]);
            let mut t = start(&mut sim);
            let (mut left, mut boots) = (first, 0);
            while t.d.running() {
                if left == 0 {
                    t = restart(t, &mut sim).unwrap();
                    boots += 1;
                    left = again;
                    continue;
                }
                left -= 1;
                assert!(t.tick(&mut sim));
            }
            most = most.max(boots);
            assert!(boots <= 12, "{boots} boots");
        }
    }
    println!("at most {most} boots");
}

/// And in the middle of every write, at every boot.
#[test]
fn restarts_while_writing_end() {
    for first in 1..60 {
        for again in 1..6 {
            let mut sim = Sim::new([Does::Follow; 6]);
            let mut t = start(&mut sim);
            t.flash.left = first;
            t.flash.rng = first * 31 + again;
            let mut boots = 0;
            while t.d.running() {
                if t.tick(&mut sim) {
                    continue;
                }
                boots += 1;
                assert!(boots <= 13);
                let Some(next) = restart(t, &mut sim) else { panic!("log unreadable") };
                t = next;
                t.flash.left = again;
            }
            // Power going while the boot writes its record: no run then.
            let mut flash = t.flash;
            flash.left = again;
            let _ = Tester::boot(flash, sim.now);
        }
    }
}

/// Somebody plugged in something else meanwhile.
#[test]
fn a_restart_with_a_device_does_not_go_on() {
    for (load, pd, vbus, end) in [
        (60, false, false, End::Load),
        (0, true, false, End::Pd),
        (0, false, true, End::Gone),
    ] {
        let mut sim = Sim::new([Does::Follow; 6]);
        let mut t = start(&mut sim);
        while t.d.asking() != Some(Probe::Qc3) {
            t.tick(&mut sim);
        }
        t = restart(t, &mut sim).unwrap();
        (sim.load, sim.pd) = (load, pd);
        if vbus {
            sim.down_until = u64::MAX;
        }
        let asked = sim.started.len();
        while t.d.running() {
            assert!(t.tick(&mut sim));
        }
        assert_eq!((t.d.end(), sim.started.len()), (end, asked));
        assert!(!restart(t, &mut sim).unwrap().d.running());
    }
}

/// BACK in the pause after a restart.
#[test]
fn a_restart_can_be_stopped() {
    let mut sim = Sim::new([Does::Follow; 6]);
    let mut t = start(&mut sim);
    while t.d.asking() != Some(Probe::Afc) {
        t.tick(&mut sim);
    }
    t = restart(t, &mut sim).unwrap();
    for _ in 0..20 {
        t.tick(&mut sim);
    }
    t.d.abort(sim.now);
    let asked = sim.started.len();
    while t.d.running() {
        assert!(t.tick(&mut sim));
    }
    assert_eq!((t.d.end(), sim.started.len()), (End::Stopped, asked));
    assert!(found(t.d.verdicts()[1]));
    assert!(!restart(t, &mut sim).unwrap().d.running());
}
