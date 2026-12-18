//! r314: the UFCS sink (trigger_core::ufcs) - frame bytes against frames
//! captured from real UFCS sources (published by the open-k2-firmware
//! project's tests: a Baseus FH22's Ping / ACK / Output_Capabilities), the
//! parser, the capability decode and the request choice, the electrical
//! handshake against simulated lines, and whole sessions against a
//! simulated source.

use trigger_core::ufcs::{
    self, ACK_WAIT_MS, BAUDS, Event, Failure, Frame, HsAttempt, HsPins, KEEPALIVE_MS, MAX_MODES,
    Mode, Packet, Parser, Phase, Pick, Refusal, Session, crc8, ctrl, data, decode_caps, hs_attempt,
    pick, request_payload,
};

/// r314 bench (2026-12-18): the multi-protocol charger's Output_Capabilities,
/// modes numbered 1, 3, 4 (3.4-5 V, 5-11 V, 11-20 V, 1-3 A, 10 mV / 50 mA).
const BENCH_CAPS: [u8; 30] = [
    0xAA, 0x40, 0x09, 0x01, 0x18, 0x18, 0x01, 0xF4, 0x01, 0x54, 0x01, 0x2C, 0x64, 0x38, 0x04,
    0x4C, 0x01, 0xF4, 0x01, 0x2C, 0x64, 0x48, 0x07, 0xD0, 0x04, 0x4C, 0x01, 0x2C, 0x64, 0x7B,
];

const FH22_CAPS: [u8; 22] = [
    0xAA, 0x40, 0x09, 0x01, 0x10, 0x18, 0x02, 0x26, 0x01, 0x54, 0x01, 0x2C, 0x64, 0x28, 0x04,
    0x4C, 0x02, 0x26, 0x01, 0x90, 0x64, 0xDD,
];

fn parse(bytes: &[u8]) -> Vec<Result<Frame, ufcs::Drop>> {
    let mut p = Parser::new();
    let mut out = Vec::new();
    for &b in bytes {
        p.push(b);
        while let Some(r) = p.next() {
            out.push(r);
        }
    }
    out
}

fn frames(bytes: &[u8]) -> Vec<Frame> {
    parse(bytes).into_iter().filter_map(Result::ok).collect()
}

#[test]
fn control_frames_match_real_traffic() {
    // Sink -> source Ping, message 0.
    assert_eq!(Packet::control(1, 0, ctrl::PING).bytes(), &[0xAA, 0x20, 0x08, 0x00, 0x63]);
    // Source -> sink ACK, message 0.
    assert_eq!(Packet::control(2, 0, ctrl::ACK).bytes(), &[0xAA, 0x40, 0x08, 0x01, 0xDF]);
    // Get_Output_Capabilities, message 1, and its ACK.
    assert_eq!(Packet::control(1, 1, ctrl::GET_OUTPUT_CAPS).bytes(), &[0xAA, 0x22, 0x08, 0x06, 0xD6]);
    assert_eq!(Packet::control(2, 1, ctrl::ACK).bytes(), &[0xAA, 0x42, 0x08, 0x01, 0x9C]);
    // Accept, message 1.
    assert_eq!(Packet::control(2, 1, ctrl::ACCEPT).bytes(), &[0xAA, 0x42, 0x08, 0x03, 0xCE]);
    // The CRC covers the header and body, not the sync byte.
    assert_eq!(crc8(&[0x20, 0x08, 0x00]), 0x63);
    assert_ne!(crc8(&[0xAA, 0x20, 0x08, 0x00]), 0x63);
}

#[test]
fn request_frame_matches_reference_bytes() {
    let p = Pick { mode: 1, number: 1, mv: 5000, ma: 1000 };
    assert_eq!(request_payload(&p), [0x10, 0, 0, 0, 0x01, 0xF4, 0x00, 0x64]);
    let pkt = Packet::data(1, 5, data::REQUEST, &request_payload(&p));
    assert_eq!(
        pkt.bytes(),
        &[0xAA, 0x2A, 0x09, 0x02, 8, 0x10, 0, 0, 0, 0x01, 0xF4, 0x00, 0x64, 0xB6]
    );
    // Mode 2, 9.00 V, 2.00 A.
    let p = Pick { mode: 2, number: 2, mv: 9000, ma: 2000 };
    assert_eq!(request_payload(&p), [0x20, 0, 0, 0, 0x03, 0x84, 0x00, 0xC8]);
}

#[test]
fn parses_real_output_capabilities() {
    let f = frames(&FH22_CAPS);
    assert_eq!(f.len(), 1);
    let f = f[0];
    assert_eq!(f.addr, ufcs::ADDR_SINK);
    assert_eq!(f.kind, ufcs::TYPE_DATA);
    assert_eq!(f.cmd, data::OUTPUT_CAPS);
    assert_eq!(f.id, 0);
    assert_eq!(f.version, 1);
    assert_eq!(f.payload().len(), 16);
    assert_eq!(f.raw.bytes(), &FH22_CAPS);
    let mut modes = [Mode::default(); MAX_MODES];
    assert_eq!(decode_caps(f.payload(), &mut modes), 2);
    assert_eq!(
        modes[0],
        Mode { number: 1, min_mv: 3400, max_mv: 5500, min_ma: 1000, max_ma: 3000, step_mv: 10, step_ma: 50 }
    );
    assert_eq!(
        modes[1],
        Mode { number: 2, min_mv: 5500, max_mv: 11000, min_ma: 1000, max_ma: 4000, step_mv: 10, step_ma: 50 }
    );
    // A payload that is not whole modes decodes nothing.
    assert_eq!(decode_caps(&f.payload()[..12], &mut modes), 0);
}

#[test]
fn parser_resyncs_after_garbage_split_bytes_and_bad_crc() {
    let ack = Packet::control(2, 3, ctrl::ACK);
    let mut stream = vec![0x00, 0x55, 0xFF];
    // A frame with a broken CRC, then a good one.
    let mut bad = ack.bytes().to_vec();
    bad[4] ^= 1;
    stream.extend_from_slice(&bad);
    stream.extend_from_slice(&FH22_CAPS);
    stream.extend_from_slice(ack.bytes());
    let out = parse(&stream);
    let good: Vec<_> = out.iter().filter_map(|r| r.as_ref().ok()).collect();
    assert_eq!(good.len(), 2);
    assert!(good[0].is_data(data::OUTPUT_CAPS));
    assert!(good[1].is_control(ctrl::ACK));
    assert_eq!(good[1].id, 3);
    assert!(out.contains(&Err(ufcs::Drop::NoSync)));
    assert!(out.contains(&Err(ufcs::Drop::Crc)));

    // A partial frame waits; reset() drops it.
    let mut p = Parser::new();
    for &b in &FH22_CAPS[..10] {
        p.push(b);
    }
    assert!(p.next().is_none());
    assert_eq!(p.pending(), 10);
    assert!(p.reset());
    assert_eq!(p.pending(), 0);
}

#[test]
fn pick_follows_modes_steps_and_current_limits() {
    let mut modes = [Mode::default(); MAX_MODES];
    let n = decode_caps(&frames(&FH22_CAPS)[0].payload().to_vec(), &mut modes);
    let modes = &modes[..n];
    // 9 V lies in mode 2; 2 A default inside 1-4 A.
    assert_eq!(pick(modes, 9000, 5000, 2000), Some(Pick { mode: 2, number: 2, mv: 9000, ma: 2000 }));
    // The shared 5.5 V boundary belongs to the lower mode.
    assert_eq!(pick(modes, 5500, 5000, 2000).unwrap().mode, 1);
    // Outside every mode.
    assert_eq!(pick(modes, 12000, 5000, 2000), None);
    assert_eq!(pick(modes, 3000, 5000, 2000), None);
    // A big step keeps the current at 2 A even when more is wanted.
    assert_eq!(pick(modes, 9000, 5000, 3500).unwrap().ma, 2000);
    assert_eq!(pick(modes, 9000, 8000, 3500).unwrap().ma, 3500);
    // Current clamped into the mode's range and onto its 50 mA step.
    assert_eq!(pick(modes, 9000, 8000, 9000).unwrap().ma, 4000);
    assert_eq!(pick(modes, 9000, 8000, 500).unwrap().ma, 1000);
    assert_eq!(pick(modes, 9000, 8000, 2025).unwrap().ma, 2000);
    // 20 mV voltage step: rounded down onto the grid.
    let coarse = [Mode { number: 1, min_mv: 3300, max_mv: 21000, min_ma: 500, max_ma: 3000, step_mv: 20, step_ma: 10 }];
    assert_eq!(pick(&coarse, 9010, 9000, 2000).unwrap().mv, 9000);
    assert_eq!(pick(&coarse, 9030, 9000, 2000).unwrap().mv, 9020);
    // A reserved current step code cannot be requested.
    let reserved = [Mode { step_ma: 0, ..coarse[0] }];
    assert_eq!(pick(&reserved, 9000, 5000, 2000), None);
}

#[test]
fn refusal_round_trip() {
    let r = Refusal { id: 7, kind: 0, cmd: ctrl::GET_SINK_INFO, reason: 2 };
    assert_eq!(Refusal::decode(&r.payload()), Some(r));
    assert_eq!(Refusal::decode(&[1, 2, 3]), None);
    assert_eq!(ufcs::reason_name(4), "OUT OF RANGE");
}

// --- the handshake against simulated lines ---

#[derive(Clone, Copy, PartialEq)]
enum Line {
    /// A plain DCP short, no pull-up: D+ is D-, a released D- reads low.
    Short,
    /// A DCP short with the charger's divider: a released pair floats high.
    ShortDivider,
    /// A UFCS source: shorted until it sees the 4th signal, then it opens
    /// the short and drives D+ high `answer_us` after the 4th signal's start.
    Ufcs { answer_us: u32 },
    /// Nothing on the lines.
    Open,
}

struct Sim {
    t: u32,
    dm: Option<bool>,
    line: Line,
    falls: u32,
    t4: Option<u32>,
}

impl Sim {
    fn new(line: Line) -> Self {
        // Both lines were held low for 50 ms by the caller.
        Self { t: 0, dm: Some(false), line, falls: 0, t4: None }
    }
}

impl HsPins for Sim {
    fn drive_dm(&mut self, high: bool) {
        if self.dm == Some(true) && !high {
            self.falls += 1;
            if self.falls == 2 {
                self.t4 = Some(self.t);
            }
        }
        self.dm = Some(high);
    }
    fn release_dm(&mut self) {
        self.dm = None;
    }
    fn dp_high(&mut self) -> bool {
        self.t += 3;
        match self.line {
            Line::Short => self.dm == Some(true),
            Line::ShortDivider => self.dm.unwrap_or(true),
            Line::Ufcs { answer_us } => match self.t4 {
                Some(t4) if self.t.wrapping_sub(t4) >= answer_us => true,
                _ => self.dm == Some(true),
            },
            Line::Open => false,
        }
    }
    fn now_us(&mut self) -> u32 {
        self.t += 1;
        self.t
    }
}

fn attempt(line: Line) -> HsAttempt {
    let mut sim = Sim::new(line);
    let a = hs_attempt(&mut sim);
    assert_eq!(sim.dm, None, "D- is released after every attempt");
    a
}

#[test]
fn handshake_up_on_a_ufcs_source() {
    let a = attempt(Line::Ufcs { answer_us: 1000 });
    assert!(a.ok);
    assert!(!a.pre_high);
    assert!(!a.after_release);
    let up = a.up_us.unwrap();
    assert!((990..1100).contains(&up), "{up}");
    assert!(a.rise_us.iter().all(|e| e.is_some_and(|us| us < 50)));
    assert!(a.fall_us.iter().all(|e| e.is_some_and(|us| us < 50)));
    assert!(a.mirrored());
    // An answer after the 8 ms 4th signal still counts (D- released first).
    let late = attempt(Line::Ufcs { answer_us: 12_000 });
    assert!(late.ok && late.after_release);
}

#[test]
fn handshake_fails_on_a_plain_short_and_open_lines() {
    let a = attempt(Line::Short);
    assert!(!a.ok);
    assert!(a.rise_us[1].is_some() && a.fall_us[1].is_some());
    assert_eq!(a.up_us, None);
    let open = attempt(Line::Open);
    assert!(!open.ok);
    assert_eq!(open.rise_us[0], None);
    assert_eq!(open.rise_us[1], None, "a failed first pulse ends the attempt");
}

#[test]
fn a_divider_short_passes_only_after_release() {
    // The trap the Ping must catch: D+ rises when D- is let go.
    let a = attempt(Line::ShortDivider);
    assert!(a.ok);
    assert!(a.after_release);
    assert!(a.up_us.unwrap() >= ufcs::HS_LOW_PULSE_US);
}

// --- whole sessions against a simulated source ---

#[test]
fn bench_caps_with_gapped_mode_numbers() {
    let f = frames(&BENCH_CAPS);
    assert_eq!(f.len(), 1, "CRC as captured");
    let mut modes = [Mode::default(); MAX_MODES];
    assert_eq!(decode_caps(f[0].payload(), &mut modes), 3);
    let numbers: Vec<u8> = modes[..3].iter().map(|m| m.number).collect();
    assert_eq!(numbers, vec![1, 3, 4]);
    assert_eq!((modes[2].min_mv, modes[2].max_mv, modes[2].max_ma), (11000, 20000, 3000));
    // The Request carries the position; the listed number rides along.
    assert_eq!(pick(&modes[..3], 9000, 5000, 2000), Some(Pick { mode: 2, number: 3, mv: 9000, ma: 2000 }));
    assert_eq!(pick(&modes[..3], 12000, 9000, 2000), Some(Pick { mode: 3, number: 4, mv: 12000, ma: 2000 }));
    assert_eq!(pick(&modes[..3], 4500, 5000, 2000), Some(Pick { mode: 1, number: 1, mv: 4500, ma: 2000 }));
    // Bench request bytes: 9 V as mode 2 was accepted.
    let pkt = Packet::data(1, 2, data::REQUEST, &request_payload(&Pick { mode: 2, number: 3, mv: 9000, ma: 2000 }));
    assert_eq!(pkt.bytes(), &[0xAA, 0x24, 0x09, 0x02, 0x08, 0x20, 0, 0, 0, 0x03, 0x84, 0x00, 0xC8, 0x6F]);
}

/// How the simulated source checks a Request's mode field.
#[derive(Clone, Copy, PartialEq)]
enum ModeRule {
    /// The 1-based position in its list (the bench charger).
    Position,
    /// The number it listed.
    Number,
}

/// A source that answers on the next poll: ACK (own number echoed), then
/// the answer a few ms later.
struct Source {
    modes: Vec<[u8; 8]>,
    /// Ping ACKs only start at this bit rate index.
    baud_from: usize,
    /// Refuse every Request with this reason.
    refuse: Option<u8>,
    /// Never send Power_Ready.
    no_power_ready: bool,
    /// How the Request's mode field is checked.
    mode_rule: ModeRule,
    /// Echo every frame (a plain DCP short).
    echo: bool,
    /// Stay silent (no ACKs at all).
    silent: bool,
    queue: Vec<(u64, Packet)>,
    next_id: u8,
    sink_acks: Vec<u8>,
    sink_refusals: Vec<Refusal>,
    requests: Vec<[u8; 8]>,
    exits: u32,
    voltage: u32,
}

impl Source {
    fn fh22() -> Self {
        let p = frames(&FH22_CAPS)[0].payload().to_vec();
        Self {
            modes: vec![p[..8].try_into().unwrap(), p[8..].try_into().unwrap()],
            baud_from: 0,
            refuse: None,
            no_power_ready: false,
            mode_rule: ModeRule::Position,
            echo: false,
            silent: false,
            queue: Vec::new(),
            next_id: 0,
            sink_acks: Vec::new(),
            sink_refusals: Vec::new(),
            requests: Vec::new(),
            exits: 0,
            voltage: 5000,
        }
    }

    fn send(&mut self, at: u64, p: Packet) {
        self.queue.push((at, p));
    }

    fn msg(&mut self, at: u64, cmd: u8) {
        let id = self.next_id;
        self.next_id = (self.next_id + 1) & 0xF;
        self.send(at, Packet::control(2, id, cmd));
    }

    fn data(&mut self, at: u64, cmd: u8, payload: &[u8]) {
        let id = self.next_id;
        self.next_id = (self.next_id + 1) & 0xF;
        self.send(at, Packet::data(2, id, cmd, payload));
    }

    /// What the source does with a packet the sink sent at `now` (bit rate
    /// index `baud`).
    fn hear(&mut self, now: u64, baud: usize, pkt: &Packet) {
        if self.echo {
            self.send(now, *pkt);
            return;
        }
        if self.silent || baud < self.baud_from {
            return;
        }
        let f = frames(pkt.bytes())[0];
        assert_eq!(f.addr, ufcs::ADDR_SOURCE);
        if f.is_control(ctrl::ACK) {
            self.sink_acks.push(f.id);
            return;
        }
        self.send(now + 1, Packet::control(2, f.id, ctrl::ACK));
        match (f.kind, f.cmd) {
            (ufcs::TYPE_CONTROL, ctrl::GET_OUTPUT_CAPS) => {
                let payload: Vec<u8> = self.modes.iter().flatten().copied().collect();
                self.data(now + 4, data::OUTPUT_CAPS, &payload);
            }
            (ufcs::TYPE_DATA, data::REQUEST) => {
                let p: [u8; 8] = f.payload().try_into().unwrap();
                self.requests.push(p);
                let mv = u32::from(u16::from_be_bytes([p[4], p[5]])) * 10;
                let mode = p[0] >> 4;
                let index = match self.mode_rule {
                    ModeRule::Position => usize::from(mode).checked_sub(1),
                    ModeRule::Number => self.modes.iter().position(|m| m[0] >> 4 == mode),
                };
                let in_range = index.and_then(|i| self.modes.get(i)).is_some_and(|m| {
                    let w = u64::from_be_bytes(*m);
                    let lo = ((w >> 24) & 0xFFFF) as u32 * 10;
                    let hi = ((w >> 40) & 0xFFFF) as u32 * 10;
                    (lo..=hi).contains(&mv)
                });
                let refuse = self.refuse.or((!in_range).then_some(4));
                if let Some(reason) = refuse {
                    let r = Refusal { id: f.id, kind: 1, cmd: data::REQUEST, reason };
                    self.data(now + 4, data::REFUSE, &r.payload());
                } else {
                    self.msg(now + 4, ctrl::ACCEPT);
                    if !self.no_power_ready {
                        self.voltage = u32::from(u16::from_be_bytes([p[4], p[5]])) * 10;
                        self.msg(now + 80, ctrl::POWER_READY);
                    }
                }
            }
            (ufcs::TYPE_DATA, data::REFUSE) => {
                self.sink_refusals.push(Refusal::decode(f.payload()).unwrap());
            }
            (ufcs::TYPE_CONTROL, ctrl::EXIT) => {
                self.exits += 1;
                self.voltage = 5000;
            }
            _ => {}
        }
    }
}

struct Run {
    s: Session,
    src: Source,
    now: u64,
    events: Vec<Event>,
    sent: Vec<Packet>,
}

impl Run {
    fn new(src: Source, target: u32) -> Self {
        Self { s: Session::new(0, target, ufcs::DEFAULT_MA), src, now: 0, events: Vec::new(), sent: Vec::new() }
    }

    fn baud_index(&self) -> usize {
        BAUDS.iter().position(|&b| b == self.s.baud()).unwrap()
    }

    /// Run `ms` milliseconds of 1 ms polling.
    fn run(&mut self, ms: u64) {
        let end = self.now + ms;
        while self.now < end {
            self.now += 1;
            let now = self.now;
            let mut due: Vec<Packet> = Vec::new();
            self.src.queue.retain(|&(at, p)| {
                if at <= now {
                    due.push(p);
                    false
                } else {
                    true
                }
            });
            for p in due {
                for f in frames(p.bytes()) {
                    self.s.receive(now, &f);
                }
            }
            if let Some(p) = self.s.poll(now) {
                self.sent.push(p);
                let baud = self.baud_index();
                self.src.hear(now, baud, &p);
            }
            while let Some(e) = self.s.take_event() {
                self.events.push(e);
            }
        }
    }

    fn sent_cmds(&self) -> Vec<(u8, u8)> {
        self.sent
            .iter()
            .map(|p| {
                let f = frames(p.bytes())[0];
                (f.kind, f.cmd)
            })
            .collect()
    }
}

#[test]
fn session_reads_caps_requests_and_holds() {
    let mut r = Run::new(Source::fh22(), 9000);
    r.run(300);
    assert_eq!(r.s.phase(), Phase::Holding);
    assert_eq!(r.s.modes().len(), 2);
    assert_eq!(r.s.held(), Some(Pick { mode: 2, number: 2, mv: 9000, ma: 2000 }));
    assert_eq!(r.src.voltage, 9000);
    assert_eq!(r.src.requests, vec![[0x20, 0, 0, 0, 0x03, 0x84, 0x00, 0xC8]]);
    // The sink ACKed Output_Capabilities, Accept and Power_Ready.
    assert_eq!(r.src.sink_acks.len(), 3);
    let cmds = r.sent_cmds();
    assert_eq!(cmds[0], (ufcs::TYPE_CONTROL, ctrl::PING));
    assert_eq!(cmds[1], (ufcs::TYPE_CONTROL, ctrl::GET_OUTPUT_CAPS));
    assert!(r.events.contains(&Event::Caps(2)));
    assert!(r.events.contains(&Event::Accepted));
    assert!(r.events.contains(&Event::PowerReady(Pick { mode: 2, number: 2, mv: 9000, ma: 2000 })));
    // Our packets keep >= 2 ms apart (each one is sent on a fresh poll).
    // Message numbers count up and wrap.
    let ids: Vec<u8> = r.sent.iter().map(|p| frames(p.bytes())[0].id).collect();
    assert_eq!(ids[0], 0);
    assert_eq!(ids[1], 1);

    // The keep-alive: one Ping per KEEPALIVE_MS for 60 s, every one ACKed.
    let before = r.s.pings();
    r.run(60_000);
    assert_eq!(r.s.phase(), Phase::Holding);
    let pings = r.s.pings() - before;
    assert!(pings >= (60_000 / KEEPALIVE_MS) as u32 - 2, "{pings}");
    assert!(!r.events.iter().any(|e| matches!(e, Event::Retry { .. } | Event::Failed(_))));

    // Retarget across the modes, then a fine step.
    r.s.set_target(5000);
    r.run(300);
    assert_eq!(r.s.held().unwrap(), Pick { mode: 1, number: 1, mv: 5000, ma: 2000 });
    r.s.set_target(9100);
    r.run(300);
    assert_eq!(r.s.held().unwrap().mv, 9100);
    assert_eq!(r.src.voltage, 9100);

    // Exit: Exit_UFCS_Mode is ACKed and the session ends.
    r.s.exit();
    r.run(50);
    assert_eq!(r.s.phase(), Phase::Exited { acked: true });
    assert_eq!(r.src.exits, 1);
    assert_eq!(r.src.voltage, 5000);
    assert!(r.s.done());
    assert_eq!(r.s.poll(r.now + 1000), None);
}

fn bench_source(rule: ModeRule) -> Source {
    let p = frames(&BENCH_CAPS)[0].payload().to_vec();
    let mut src = Source::fh22();
    src.modes = p.chunks(8).map(|c| c.try_into().unwrap()).collect();
    src.mode_rule = rule;
    src
}

#[test]
fn gapped_mode_numbers_request_by_position() {
    let mut r = Run::new(bench_source(ModeRule::Position), 9000);
    r.run(300);
    assert_eq!(r.s.held(), Some(Pick { mode: 2, number: 3, mv: 9000, ma: 2000 }));
    assert_eq!(r.src.requests.len(), 1);
    r.s.set_target(12000);
    r.run(300);
    assert_eq!(r.s.held().unwrap().mode, 3);
    assert_eq!(r.src.voltage, 12000);
    assert!(!r.events.iter().any(|e| matches!(e, Event::ModeRetry { .. })));
}

/// r314: the firmware asks the mode's maximum current. A step of 3 V or
/// more is requested at DEFAULT_MA first, then (after Power_Ready) once
/// more at the full current; a small step asks the full current at once.
#[test]
fn mode_max_current_after_a_big_step() {
    let mut r = Run::new(bench_source(ModeRule::Position), 9000);
    r.s = Session::new(0, 9000, ufcs::MODE_MAX_MA);
    r.run(400);
    // 5 V -> 9 V: 2 A first, then 3 A at the same voltage.
    let ma = |p: &[u8; 8]| u32::from(u16::from_be_bytes([p[6], p[7]])) * 10;
    let mv = |p: &[u8; 8]| u32::from(u16::from_be_bytes([p[4], p[5]])) * 10;
    assert_eq!(r.src.requests.len(), 2);
    assert_eq!((mv(&r.src.requests[0]), ma(&r.src.requests[0])), (9000, 2000));
    assert_eq!((mv(&r.src.requests[1]), ma(&r.src.requests[1])), (9000, 3000));
    assert_eq!(r.s.held(), Some(Pick { mode: 2, number: 3, mv: 9000, ma: 3000 }));
    // A small step: the full current straight away.
    r.s.set_target(9100);
    r.run(300);
    assert_eq!(r.src.requests.len(), 3);
    assert_eq!((mv(&r.src.requests[2]), ma(&r.src.requests[2])), (9100, 3000));
    // 9.1 V -> 20 V: capped, then full.
    r.s.set_target(20000);
    r.run(400);
    assert_eq!(r.src.requests.len(), 5);
    assert_eq!(ma(&r.src.requests[3]), 2000);
    assert_eq!((mv(&r.src.requests[4]), ma(&r.src.requests[4])), (20000, 3000));
    assert_eq!(r.s.held().unwrap().ma, 3000);
    assert_eq!(r.src.voltage, 20000);
    assert!(r.s.refusal().is_none());
}

#[test]
fn a_source_wanting_its_own_numbers_gets_one_retry() {
    let mut r = Run::new(bench_source(ModeRule::Number), 9000);
    r.run(300);
    assert!(r.events.contains(&Event::ModeRetry { from: 2, to: 3 }));
    assert_eq!(r.s.held(), Some(Pick { mode: 3, number: 3, mv: 9000, ma: 2000 }));
    assert_eq!(r.src.requests.len(), 2);
    assert_eq!(r.src.voltage, 9000);
    // A real out-of-range refusal (same number and position) is reported.
    let mut r = Run::new(bench_source(ModeRule::Number), 4500);
    r.src.refuse = Some(4);
    r.run(300);
    assert_eq!(r.s.refusal().unwrap().reason, 4);
    assert_eq!(r.src.requests.len(), 1);
}

#[test]
fn caps_only_session_holds_without_a_request() {
    let mut r = Run::new(Source::fh22(), 0);
    r.run(200);
    assert_eq!(r.s.phase(), Phase::Holding);
    assert!(r.src.requests.is_empty());
    assert_eq!(r.s.held(), None);
}

#[test]
fn not_offered_target_is_reported_and_session_holds() {
    let mut r = Run::new(Source::fh22(), 15000);
    r.run(200);
    assert_eq!(r.s.phase(), Phase::Holding);
    assert!(r.events.contains(&Event::NotOffered(15000)));
    assert!(r.src.requests.is_empty());
}

#[test]
fn falls_back_to_slower_bit_rates() {
    let mut src = Source::fh22();
    src.baud_from = 1;
    let mut r = Run::new(src, 9000);
    r.run(500);
    assert!(r.events.contains(&Event::Baud(57_600)));
    assert_eq!(r.s.baud(), 57_600);
    assert_eq!(r.s.held().unwrap().mv, 9000);
}

#[test]
fn silent_source_fails_after_every_rate() {
    let mut src = Source::fh22();
    src.silent = true;
    let mut r = Run::new(src, 9000);
    r.run(1000);
    assert_eq!(r.s.phase(), Phase::Failed(Failure::NoAck));
    let pings = r.sent_cmds().iter().filter(|c| **c == (ufcs::TYPE_CONTROL, ctrl::PING)).count();
    assert_eq!(pings, 3 * BAUDS.len());
    assert!(r.events.contains(&Event::Baud(38_400)));
    // Within ~ 9 x ACK_WAIT_MS.
    assert!(r.now > 9 * ACK_WAIT_MS);
}

#[test]
fn echoed_frames_mean_a_dcp_short() {
    let mut src = Source::fh22();
    src.echo = true;
    let mut r = Run::new(src, 9000);
    r.run(50);
    assert_eq!(r.s.phase(), Phase::Failed(Failure::Echo));
    assert!(r.events.contains(&Event::Echo));
}

#[test]
fn refused_request_keeps_the_session() {
    let mut src = Source::fh22();
    src.refuse = Some(4);
    let mut r = Run::new(src, 9000);
    r.run(300);
    assert_eq!(r.s.phase(), Phase::Holding);
    assert_eq!(r.s.held(), None);
    assert_eq!(r.s.refusal().unwrap().reason, 4);
    assert!(r.events.iter().any(|e| matches!(e, Event::Refused(x) if x.reason == 4)));
    // The keep-alive still runs.
    r.run(1000);
    assert_eq!(r.s.phase(), Phase::Holding);
    assert!(r.s.pings() >= 3);
}

#[test]
fn missing_power_ready_fails() {
    let mut src = Source::fh22();
    src.no_power_ready = true;
    let mut r = Run::new(src, 9000);
    r.run(1000);
    assert_eq!(r.s.phase(), Phase::Failed(Failure::NoPowerReady));
}

#[test]
fn unsupported_source_requests_get_ack_and_refuse() {
    let mut r = Run::new(Source::fh22(), 0);
    r.run(200);
    let acks = r.src.sink_acks.len();
    // The source asks for the sink's information.
    r.src.msg(r.now + 1, ctrl::GET_SINK_INFO);
    let asked_id = (r.src.next_id + 15) & 0xF;
    r.run(50);
    assert_eq!(r.src.sink_acks.len(), acks + 1);
    assert_eq!(*r.src.sink_acks.last().unwrap(), asked_id);
    assert_eq!(
        r.src.sink_refusals,
        vec![Refusal { id: asked_id, kind: 0, cmd: ctrl::GET_SINK_INFO, reason: 2 }]
    );
    assert_eq!(r.s.phase(), Phase::Holding);
}

#[test]
fn source_going_quiet_ends_in_soft_reset_then_failure() {
    let mut r = Run::new(Source::fh22(), 9000);
    r.run(300);
    assert_eq!(r.s.phase(), Phase::Holding);
    r.src.silent = true;
    r.run(1000);
    assert!(r.events.contains(&Event::SoftReset { ours: true }));
    assert_eq!(r.s.phase(), Phase::Failed(Failure::Wire));
}

#[test]
fn nck_resends_at_once() {
    let mut s = Session::new(0, 0, ufcs::DEFAULT_MA);
    let first = s.poll(1).unwrap();
    let nck = frames(Packet::control(2, 0, ctrl::NCK).bytes())[0];
    s.receive(2, &nck);
    assert_eq!(s.poll(3), None, "the 2 ms gap still holds");
    let again = s.poll(4).unwrap();
    assert_eq!(again, first);
}

#[test]
fn exit_before_the_link_is_up_ends_quietly() {
    let mut src = Source::fh22();
    src.silent = true;
    let mut r = Run::new(src, 9000);
    r.run(5);
    r.s.exit();
    r.run(100);
    assert!(matches!(r.s.phase(), Phase::Exited { acked: false } | Phase::Failed(Failure::NoAck)));
}

