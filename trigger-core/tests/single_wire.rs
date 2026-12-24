//! r269: the FCP/SCP trigger driver (trigger_core::single_wire) against a
//! simulated adapter at the WIRE level: the scheduled source below is the
//! vendored crate's own test simulator (vendor/single-wire-protocols
//! tests/detection.rs) - pings, 1/4-UI syncs, MSB-first bytes, parity and
//! an independent bit-by-bit CRC-8/0x39 - with a register file behind it,
//! plus NACKed registers and a parity assertion on every command byte.
#![allow(dead_code, unused_imports)]

use trigger_core::single_wire::{
    Failure, Kind, Phase, REFRESH_MS, SCP_DEFAULT_MA, Trigger, fcp_fallback_level, fcp_level,
    scp_output, scp_range,
};

use single_wire_protocols::{Error, Transport};
use std::collections::VecDeque;

const UI: u64 = 160;
const Q: u64 = 40;

#[derive(Clone, Copy)]
enum Reply {
    Ack(u8),
    Nack,
    BadCrc,
    BadParity,
    WriteAck,
    /// r270: a write acknowledgement with a damaged CRC.
    BadWriteCrc,
}

struct Source {
    now: u64,
    level: Option<bool>,
    edges: Vec<(u64, bool)>,
    replies: VecDeque<Reply>,
    pings: usize,
    pending: bool,
    silent: bool,
    slow: bool,
    read_bits: Vec<bool>,
    contention: bool,
    stretch_sync: bool,
    registers: Option<[u8; 256]>,
    commands: Vec<Vec<u8>>,
    command_start: usize,
    reject_write: bool,
    corrupt_readback: bool,
    /// r269: registers this adapter NACKs (an FCP-only adapter's SCP
    /// identification registers).
    nack: Vec<u8>,
    /// r318: registers whose writes are ACKed but not stored (an adapter
    /// without a current setpoint: ISET reads 0) ...
    ignore_write: Vec<u8>,
    /// ... and registers whose writes are NACKed (its boundaries).
    nack_write: Vec<u8>,
    /// r270: damage the CRC of this many next replies (after decoding
    /// and applying the command, as a real adapter would).
    bad_crc_next: u32,
}

impl Source {
    fn new(replies: impl IntoIterator<Item = Reply>) -> Self {
        Self {
            now: 0,
            level: None,
            edges: vec![],
            replies: replies.into_iter().collect(),
            pings: 0,
            pending: false,
            silent: false,
            slow: false,
            read_bits: vec![],
            contention: false,
            stretch_sync: false,
            registers: None,
            commands: vec![],
            command_start: 0,
            reject_write: false,
            corrupt_readback: false,
            nack: vec![],
            ignore_write: vec![],
            nack_write: vec![],
            bad_crc_next: 0,
        }
    }

    fn response(&mut self) {
        self.edges.clear();
        if self.silent {
            return;
        }
        let mut at = self.now + UI;
        self.edges.push((at, true));
        at += 16 * UI;
        self.edges.push((at, false));
        if self.pings % 3 != 2 {
            return;
        }
        at += 3 * UI;
        let reply = if let Some(registers) = &mut self.registers {
            let packet: Vec<u8> = self.read_bits[self.command_start + 1..]
                .as_chunks::<9>()
                .0
                .iter()
                .map(|bits| {
                    // r269: every command byte carries ODD parity: data
                    // ones plus the parity bit (Appendix B.3.5).
                    assert!(
                        bits.iter().filter(|b| **b).count() % 2 == 1,
                        "even parity on a command byte"
                    );
                    bits[..8]
                        .iter()
                        .fold(0, |value, bit| (value << 1) | u8::from(*bit))
                })
                .collect();
            self.command_start = self.read_bits.len();
            let (crc, command) = packet.split_last().unwrap();
            assert_eq!(*crc, checksum(command));
            self.commands.push(command.to_vec());
            match command {
                [0x0c, address] if self.nack.contains(address) => Reply::Nack,
                [0x0c, address] => Reply::Ack(registers[usize::from(*address)]),
                [0x0b | 0x1b, address, ..] if self.nack_write.contains(address) => Reply::Nack,
                [0x0b | 0x1b, address, ..] if self.ignore_write.contains(address) => {
                    Reply::WriteAck
                }
                [0x0b, address, value] if !self.reject_write => {
                    registers[usize::from(*address)] = value ^ u8::from(self.corrupt_readback);
                    Reply::WriteAck
                }
                [0x1b, address, 2, high, low] if !self.reject_write => {
                    registers[usize::from(*address)] = *high;
                    registers[usize::from(*address) + 1] = low ^ u8::from(self.corrupt_readback);
                    Reply::WriteAck
                }
                _ => Reply::Nack,
            }
        } else {
            self.replies.pop_front().unwrap_or(Reply::Nack)
        };
        let reply = if self.bad_crc_next > 0 {
            self.bad_crc_next -= 1;
            match reply {
                Reply::WriteAck => Reply::BadWriteCrc,
                other => other,
            }
        } else {
            reply
        };
        let mut packet = match reply {
            Reply::Ack(data) => vec![0x08, data],
            Reply::Nack => vec![0x03],
            Reply::WriteAck | Reply::BadWriteCrc => vec![0x08],
            Reply::BadCrc | Reply::BadParity => vec![0x08, 0x98],
        };
        let checksum = checksum(&packet);
        packet.push(if matches!(reply, Reply::BadCrc | Reply::BadWriteCrc) {
            checksum ^ 1
        } else {
            checksum
        });
        let mut previous = false;
        for (index, byte) in packet.into_iter().enumerate() {
            let next = byte & 0x80 != 0;
            sync(&mut self.edges, &mut at, previous, next);
            for bit in (0..8).rev() {
                self.edges.push((at, byte & (1 << bit) != 0));
                at += UI;
            }
            previous = byte.count_ones().is_multiple_of(2);
            if matches!(reply, Reply::BadParity) && index == 0 {
                previous = !previous;
            }
            self.edges.push((at, previous));
            at += UI;
        }
        sync(&mut self.edges, &mut at, previous, true);
        self.edges.push((at, true));
        at += 16 * UI;
        self.edges.push((at, false));
    }
}

fn sync(edges: &mut Vec<(u64, bool)>, at: &mut u64, previous: bool, next: bool) {
    for high in [!previous, previous] {
        edges.push((*at, high));
        *at += Q;
    }
    if previous == next {
        edges.push((*at, !previous));
        *at += Q;
    }
}

// Independent bit-by-bit reference, not the library's CRC implementation.
fn checksum(bytes: &[u8]) -> u8 {
    let mut value = 0u8;
    for byte in bytes {
        value ^= byte;
        for _ in 0..8 {
            value = if value & 0x80 != 0 {
                (value << 1) ^ 0x39
            } else {
                value << 1
            };
        }
    }
    value
}

impl Transport for Source {
    type Error = ();
    fn drive(&mut self, high: Option<bool>) -> Result<(), ()> {
        if high.is_some()
            && self
                .edges
                .last()
                .is_some_and(|(at, _)| self.now >= *at && self.now < *at + UI)
        {
            self.contention = true;
        }
        self.level = high;
        if high.is_none() && self.pending {
            self.pending = false;
            self.response();
        }
        Ok(())
    }
    fn sample(&mut self) -> Result<bool, ()> {
        if self.slow {
            self.now += 9;
        }
        Ok(self
            .edges
            .iter()
            .rev()
            .find(|(at, _)| *at <= self.now)
            .is_some_and(|(_, high)| *high))
    }
    fn now_us(&self) -> u32 {
        self.now as u32
    }
    fn delay_us(&mut self, us: u32) {
        if self.level == Some(true) && us == 2_560 {
            self.pings += 1;
            self.pending = true;
        }
        if self.pings % 3 == 1
            && us == 160
            && let Some(high) = self.level
        {
            self.read_bits.push(high);
        }
        self.now += u64::from(us);
        if self.stretch_sync && us == 40 && self.level.is_some() {
            self.now += 5;
        }
    }
}

// ---------------------------------------------------------------------
// r269 adapters and helpers
// ---------------------------------------------------------------------

/// An FCP adapter listing 5.2, 9 and 12 V at 18 W (draft Table B.11's
/// 5.2 V first level), with no SCP type registers.
fn fcp_registers() -> [u8; 256] {
    let mut r = [0u8; 256];
    r[0x21] = 2; // highest output-voltage index: three levels
    r[0x22] = 36; // 36 x 0.5 W = 18 W
    r[0x30] = 52;
    r[0x31] = 90;
    r[0x32] = 120;
    r
}

/// A high-voltage SCP adapter that also speaks FCP: Type0 0x1c (type B,
/// SC mode, no LVC), 3-20 V in 20 mV steps, 0.1-3.2 A in 50 mA steps,
/// 40 W, in ordinary mode with a one-second default watchdog.
fn scp_registers() -> [u8; 256] {
    let mut r = fcp_registers();
    r[0x7e] = 0x1c;
    r[0x92] = 0xc3; // 3 x 10^3 mV
    r[0x93] = 0xd4; // 20 x 10^3 mV
    r[0x94] = 0x4a; // 10 x 10^1 mA
    r[0x95] = 0xa0; // 32 x 10^2 mA
    r[0x96] = 20; // 20 mV
    r[0x97] = 50; // 50 mA
    r[0x90] = 0x80 | 40; // 40 x 10 dW = 40 W
    r[0xa0] = 0x80;
    r[0xa1] = 2;
    r
}

fn source(registers: [u8; 256]) -> Source {
    let mut s = Source::new([]);
    s.registers = Some(registers);
    s
}

fn regs(s: &Source) -> &[u8; 256] {
    s.registers.as_ref().unwrap()
}

/// Poll every 50 ms (the firmware's qc_task tick) until `until` holds or
/// `limit` ticks pass; returns the tick time reached.
fn drive(
    t: &mut Trigger,
    s: &mut Source,
    now: &mut u64,
    limit: usize,
    until: impl Fn(Phase) -> bool,
) -> Phase {
    for _ in 0..limit {
        let phase = t.poll(s, *now);
        *now += 50;
        if until(phase) {
            return phase;
        }
    }
    t.phase()
}

fn holding(p: Phase) -> bool {
    matches!(p, Phase::Holding | Phase::Failed(_) | Phase::Stopped)
}

fn writes(s: &Source, from: usize) -> Vec<Vec<u8>> {
    s.commands[from..]
        .iter()
        .filter(|c| c[0] != 0x0c)
        .cloned()
        .collect()
}

// ---------------------------------------------------------------------
// pure selection logic
// ---------------------------------------------------------------------

#[test]
fn fcp_level_matches_listed_levels_within_tolerance() {
    let levels = [5_200, 9_000, 12_000];
    assert_eq!(fcp_level(&levels, 5_000), Some(5_200));
    assert_eq!(fcp_level(&levels, 9_000), Some(9_000));
    assert_eq!(fcp_level(&levels, 12_000), Some(12_000));
    assert_eq!(fcp_level(&levels, 20_000), None);
    assert_eq!(fcp_level(&levels[..2], 12_000), None);
    // The fallback takes the highest level not above the target.
    assert_eq!(fcp_fallback_level(&levels, 10_000), Some(9_000));
    assert_eq!(fcp_fallback_level(&levels, 15_000), Some(12_000));
    assert_eq!(fcp_fallback_level(&levels, 3_300), Some(5_200));
    assert_eq!(fcp_fallback_level(&[], 9_000), None);
}

fn scp_adapter(registers: [u8; 256]) -> single_wire_protocols::scp::Adapter {
    single_wire_protocols::scp::detect(&mut source(registers)).unwrap()
}

#[test]
fn scp_setpoints_snap_clamp_and_respect_power() {
    let adapter = scp_adapter(scp_registers());
    assert_eq!(scp_range(adapter), Some((3_000, 20_000, 20)));
    let out = scp_output(adapter, 9_000, SCP_DEFAULT_MA).unwrap();
    assert_eq!((out.millivolts(), out.milliamps()), (9_000, 2_000));
    // Snapped down to the 20 mV step.
    let out = scp_output(adapter, 9_019, SCP_DEFAULT_MA).unwrap();
    assert_eq!(out.millivolts(), 9_000);
    // Clamped into the range.
    assert_eq!(scp_output(adapter, 25_000, 1_000).unwrap().millivolts(), 20_000);
    assert_eq!(scp_output(adapter, 1_000, 1_000).unwrap().millivolts(), 3_000);
    // 40 W at 20 V caps 3.2 A at 2 A.
    let out = scp_output(adapter, 20_000, 3_200).unwrap();
    assert_eq!(out.milliamps(), 2_000);
    // Every chosen setpoint is one the crate itself accepts.
    for mv in (3_000..=20_000).step_by(260) {
        let out = scp_output(adapter, mv, SCP_DEFAULT_MA).unwrap();
        assert!(single_wire_protocols::scp::control::Output::new(
            adapter,
            out.millivolts(),
            out.milliamps()
        )
        .is_ok());
    }
}

#[test]
fn scp_low_voltage_adapters_stay_inside_the_one_byte_encoding() {
    let mut r = scp_registers();
    r[0x7e] = 0x10; // type B, LVC only
    r[0x92] = 0xc3; // 3 V
    r[0x93] = 0xc5; // 5 V... capped at 5.5 V anyway
    r[0x96] = 5; // 5 mV step: odd 5 mV values are not representable
    let adapter = scp_adapter(r);
    let (lo, hi, _) = scp_range(adapter).unwrap();
    assert!(lo >= 3_000 && hi <= 5_500);
    let out = scp_output(adapter, 4_505, 1_000).unwrap();
    assert_eq!(out.millivolts(), 4_500);
    assert_eq!(out.milliamps() % 50, 0);
}

#[test]
fn scp_without_ratings_has_no_setpoint() {
    let mut r = scp_registers();
    r[0x96] = 0; // no voltage step reported
    let adapter = scp_adapter(r);
    assert_eq!(scp_range(adapter), None);
    assert!(scp_output(adapter, 9_000, 1_000).is_none());
}

// ---------------------------------------------------------------------
// the driver over the simulated wire
// ---------------------------------------------------------------------

#[test]
fn fcp_trigger_detects_sets_holds_refreshes_and_stops() {
    let mut s = source(fcp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Fcp, 9_000, 0, now);
    let phase = drive(&mut t, &mut s, &mut now, 40, holding);
    assert_eq!(phase, Phase::Holding);
    assert_eq!(t.in_use(), Kind::Fcp);
    assert!(!t.fell_back());
    assert_eq!(t.fcp_adapter().unwrap().levels(), [5_200, 9_000, 12_000]);
    assert_eq!(t.fcp_adapter().unwrap().max_power_mw, Some(18_000));
    assert_eq!(t.setpoint(), Some((9_000, None)));
    // Detection: capability, three levels, power; then the session.
    let reads: Vec<u8> = s.commands.iter().filter(|c| c[0] == 0x0c).map(|c| c[1]).collect();
    assert_eq!(&reads[..5], &[0x21, 0x30, 0x31, 0x32, 0x22]);
    assert_eq!(regs(&s)[0x2c], 90);
    assert_eq!(regs(&s)[0x2b], 1);
    // Idle until REFRESH_MS has passed, then one status read.
    let before = s.commands.len();
    t.poll(&mut s, now);
    assert_eq!(s.commands.len(), before);
    t.poll(&mut s, now + REFRESH_MS);
    assert_eq!(s.commands[before..], [vec![0x0c, 0x28]]);
    // Retarget 12 V, then 5 V via the stop.
    now += REFRESH_MS + 50;
    assert_eq!(t.retarget(12_000), Ok(12_000));
    assert_eq!(drive(&mut t, &mut s, &mut now, 20, holding), Phase::Holding);
    assert_eq!(regs(&s)[0x2c], 120);
    t.stop();
    let phase = drive(&mut t, &mut s, &mut now, 20, |p| p == Phase::Stopped);
    assert_eq!(phase, Phase::Stopped);
    assert!(t.done());
    assert_eq!(regs(&s)[0x2c], 52); // the lowest listed level
    assert_eq!(s.level, None, "D- released after every transaction");
    assert!(!s.contention);
}

#[test]
fn fcp_refuses_an_unlisted_voltage_and_reports_protection() {
    let mut s = source(fcp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Fcp, 20_000, 0, now);
    let phase = drive(&mut t, &mut s, &mut now, 40, holding);
    assert_eq!(phase, Phase::Failed(Failure::NotOffered));
    assert!(writes(&s, 0).is_empty(), "nothing written for an unlisted level");

    let mut s = source(fcp_registers());
    let mut t = Trigger::new(Kind::Fcp, 9_000, 0, 0);
    let mut now = 0;
    assert_eq!(drive(&mut t, &mut s, &mut now, 40, holding), Phase::Holding);
    // A retarget to an unlisted level is refused without traffic.
    assert!(t.retarget(20_000).is_err());
    s.registers.as_mut().unwrap()[0x28] = 0x04; // overvoltage flag
    let phase = drive(&mut t, &mut s, &mut now, 40, |p| matches!(p, Phase::Failed(_)));
    assert_eq!(phase, Phase::Failed(Failure::Protection));
}

#[test]
fn scp_trigger_programs_the_watchdog_and_keeps_it_fed() {
    let mut s = source(scp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    let phase = drive(&mut t, &mut s, &mut now, 80, holding);
    assert_eq!(phase, Phase::Holding);
    assert_eq!(t.in_use(), Kind::Scp);
    assert_eq!(t.setpoint(), Some((9_000, Some(2_000))));
    let r = regs(&s);
    assert_eq!(r[0xa0], 0xc1, "output + protocol mode + temperature protection");
    assert_eq!(r[0xa1], 4, "2 s watchdog");
    assert_eq!(&r[0xb8..=0xb9], &9_000u16.to_be_bytes());
    assert_eq!(&r[0xba..=0xbb], &2_000u16.to_be_bytes());
    // Ten seconds of 50 ms ticks: traffic never pauses near the watchdog.
    let mut last = now;
    let mut refreshes = 0;
    for _ in 0..200 {
        let before = s.commands.len();
        t.poll(&mut s, now);
        if s.commands.len() > before {
            assert!(now - last < 2_000 - 500, "watchdog gap {} ms", now - last);
            if s.commands[before] == [0x0c, 0xa0] {
                refreshes += 1;
            }
            last = now;
        }
        now += 50;
    }
    assert!(refreshes >= 15, "{refreshes} refreshes in 10 s");
    assert_eq!(t.phase(), Phase::Holding);
    // A retarget down lowers the current before the voltage.
    let start = s.commands.len();
    assert_eq!(t.retarget(5_000), Ok(5_000));
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    let w = writes(&s, start);
    assert_eq!(w.last().unwrap(), &vec![0x1b, 0xba, 2, 0x07, 0xd0]);
    // r318: a high-voltage-only adapter (Type0 0x1c: no low-voltage mode)
    // takes 5 V in the two-byte VSET; the one-byte LVC register stays
    // untouched (the bench type 0xbc adapter failed its readback there).
    assert_eq!(&regs(&s)[0xb8..=0xb9], &5_000u16.to_be_bytes());
    assert_eq!(regs(&s)[0xca], 0, "no LVC write");
    // The stop leaves protocol mode; the adapter's watchdog is moot then.
    t.stop();
    assert_eq!(drive(&mut t, &mut s, &mut now, 20, |p| p == Phase::Stopped), Phase::Stopped);
    assert_eq!(regs(&s)[0xa0], 0x81);
}

#[test]
fn scp_watchdog_reset_is_detected_on_the_next_refresh() {
    let mut s = source(scp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 12_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    // The adapter dropped back to ordinary mode (as after a missed
    // watchdog): the control readback no longer matches.
    s.registers.as_mut().unwrap()[0xa0] = 0x80;
    now += REFRESH_MS;
    let phase = drive(&mut t, &mut s, &mut now, 20, |p| matches!(p, Phase::Failed(_)));
    assert_eq!(phase, Phase::Failed(Failure::Protection));
}

#[test]
fn scp_falls_back_to_fcp_on_an_fcp_only_adapter() {
    // Type registers read as zero: not type B.
    let mut s = source(fcp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 10_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert!(t.fell_back());
    assert_eq!(t.in_use(), Kind::Fcp);
    assert_eq!(t.setpoint(), Some((9_000, None)));
    assert_eq!(regs(&s)[0x2c], 90);
    // A retarget in fallback mode picks the highest listed level again
    // (retarget takes no time input, so no clock step is needed).
    assert_eq!(t.retarget(15_000), Ok(12_000));

    // An adapter that NACKs the SCP identification registers.
    let mut s = source(fcp_registers());
    s.nack = vec![0x7e, 0x80, 0x81];
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert!(t.fell_back());
    assert_eq!(t.setpoint(), Some((9_000, None)));
}

#[test]
fn scp_without_ratings_falls_back_to_fcp() {
    // No rated power: no setpoint can be checked against it.
    let mut r = scp_registers();
    r[0x90] = 0;
    let mut s = source(r);
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert!(t.fell_back());
    assert!(t.scp_adapter().is_some());
}

/// r270: the bench adapter (2026-12-03), a Huawei 22.5 W SuperCharge
/// charger: Type0 0xb8 (type B, SC, LVC allowed), 3.3-10 V, 5 A, 23 W,
/// FCP 5.2/9/12 V at 24 W - and VStep/IStep read as 0 (not reported).
/// SCP must still run, on the fallback steps, not fall back to FCP.
fn bench_scp_registers() -> [u8; 256] {
    let mut r = fcp_registers();
    r[0x22] = 48; // 24 W
    r[0x7e] = 0xb8;
    r[0x92] = 0x80 | 33; // 33 x 10^2 mV
    r[0x93] = 0xc0 | 10; // 10 x 10^3 mV
    r[0x94] = 0;
    r[0x95] = 0xc0 | 5; // 5 x 10^3 mA
    r[0x96] = 0;
    r[0x97] = 0;
    r[0x90] = 0x80 | 23; // 23 x 10 dW
    r[0xa0] = 0x80;
    r[0xa1] = 2;
    r
}

#[test]
fn scp_without_reported_steps_uses_the_fallback_grid() {
    let mut s = source(bench_scp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert!(!t.fell_back());
    assert!(t.scp_steps_defaulted());
    assert_eq!(t.setpoint(), Some((9_000, Some(2_000))));
    assert_eq!(&regs(&s)[0xb8..=0xb9], &9_000u16.to_be_bytes());
    assert_eq!(&regs(&s)[0xba..=0xbb], &2_000u16.to_be_bytes());
    let adapter = t.scp_adapter().unwrap();
    assert_eq!(scp_range(adapter), Some((3_300, 10_000, 100)));
    // 10 V at 2 A fits 23 W; 12 V clamps to the 10 V maximum.
    now += 100;
    assert_eq!(t.retarget(12_000), Ok(10_000));
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert_eq!(&regs(&s)[0xb8..=0xb9], &10_000u16.to_be_bytes());
}

/// r270: an FCP adapter holding the undervoltage flag (bit 3) on every
/// status read (the bench adapter at 9 V, output followed) keeps its
/// session; overvoltage still ends it.
#[test]
fn fcp_undervoltage_flag_is_not_fatal() {
    let mut s = source(fcp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Fcp, 9_000, 0, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 40, holding), Phase::Holding);
    s.registers.as_mut().unwrap()[0x28] = 0x08;
    for _ in 0..60 {
        t.poll(&mut s, now);
        now += 50;
    }
    assert_eq!(t.phase(), Phase::Holding);
    assert_eq!(t.fcp_status(), 0x08);
    s.registers.as_mut().unwrap()[0x28] = 0x0c;
    let phase = drive(&mut t, &mut s, &mut now, 40, |p| matches!(p, Phase::Failed(_)));
    assert_eq!(phase, Phase::Failed(Failure::Protection));
}

#[test]
fn neither_protocol_and_silence_are_reported() {
    // Answers every read with zero: no SCP type, no FCP levels.
    let mut s = source([0; 256]);
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    let phase = drive(&mut t, &mut s, &mut now, 80, holding);
    assert_eq!(phase, Phase::Failed(Failure::NotScp));

    let mut s = source([0; 256]);
    let mut t = Trigger::new(Kind::Fcp, 9_000, 0, 0);
    let mut now = 0;
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Failed(Failure::NotFcp));

    for kind in [Kind::Fcp, Kind::Scp] {
        let mut s = source(scp_registers());
        s.silent = true;
        let mut t = Trigger::new(kind, 9_000, SCP_DEFAULT_MA, 0);
        let mut now = 0;
        assert_eq!(drive(&mut t, &mut s, &mut now, 10, holding), Phase::Failed(Failure::Silent));
        assert!(writes(&s, 0).is_empty());
        assert_eq!(s.level, None);
    }
}

#[test]
fn a_busy_session_refuses_a_retarget_and_detection_stops_cleanly() {
    let mut s = source(scp_registers());
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, 0);
    // r318: during detection a retarget replaces the start target.
    assert_eq!(t.retarget(5_000), Ok(5_000));
    t.poll(&mut s, 0);
    t.stop();
    assert_eq!(t.phase(), Phase::Stopped);
    assert!(writes(&s, 0).is_empty());

    let mut s = source(scp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    t.poll(&mut s, now);
    assert_eq!(t.phase(), Phase::Detecting);
    assert_eq!(t.retarget(9_600), Ok(9_600));
    drive(&mut t, &mut s, &mut now, 80, |p| p == Phase::Setting);
    assert_eq!(t.phase(), Phase::Setting);
    assert_eq!(t.setpoint().map(|s| s.0), Some(9_600), "started at the retarget");
    // r318: a retarget while the queue is busy is kept, not dropped, and
    // applied once the queue drains (bench: OK presses landing on a
    // keepalive were lost - the page showed 10 V, the output held 9.8 V).
    assert_eq!(t.retarget(6_000), Ok(6_000));
    assert!(t.retarget_pending());
    // Only the latest counts.
    assert_eq!(t.retarget(5_000), Ok(5_000));
    assert_eq!(drive(&mut t, &mut s, &mut now, 200, |p| p == Phase::Holding), Phase::Holding);
    assert!(!t.retarget_pending());
    assert_eq!(t.setpoint().map(|s| s.0), Some(5_000));
    assert_eq!(&regs(&s)[0xb8..=0xb9], &5_000u16.to_be_bytes());
}

/// r318: bench type 0xbd adapter (5.5-10 V): ISET reads back 0 and the
/// boundary writes are NACKed, but VSET works. The session drops current
/// control at the start's ISET readback and runs voltage-only, with every
/// other readback still strict.
#[test]
fn an_adapter_without_current_registers_runs_voltage_only() {
    let mut s = source(scp_registers());
    s.ignore_write = vec![0xba, 0xbb];
    s.nack_write = vec![0xb0, 0xb2];
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 120, holding), Phase::Holding);
    assert_eq!(t.setpoint(), Some((9_000, None)), "no current limit claimed");
    assert_eq!(&regs(&s)[0xb8..=0xb9], &9_000u16.to_be_bytes());
    let start = s.commands.len();
    assert_eq!(t.retarget(5_600), Ok(5_600));
    assert_eq!(drive(&mut t, &mut s, &mut now, 120, holding), Phase::Holding);
    assert_eq!(&regs(&s)[0xb8..=0xb9], &5_600u16.to_be_bytes());
    assert!(
        writes(&s, start).iter().all(|w| w[1] == 0xb8),
        "only VSET written: {:?}",
        writes(&s, start)
    );
    // A real readback failure on VSET still ends the session.
    s.corrupt_readback = true;
    assert!(t.retarget(6_000).is_ok());
    let phase = drive(&mut t, &mut s, &mut now, 120, |p| matches!(p, Phase::Failed(_)));
    assert_eq!(phase, Phase::Failed(Failure::Readback));
    assert_eq!(t.readback(), Some((0xb9, (6_000u16 & 0xff) as u8, (6_000u16 & 0xff) as u8 ^ 1)));
}

/// r318: a retarget that lands on a keepalive refresh (busy for three
/// reads every REFRESH_MS) is applied right after it, every time.
#[test]
fn retargets_during_keepalives_are_never_lost() {
    let mut s = source(scp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    for k in 0..20u16 {
        let target = 9_000 + (k % 6) * 200;
        // Let a keepalive start, then retarget in the middle of it.
        while !(t.phase() == Phase::Holding && s.commands.last() == Some(&vec![0x0c, 0xa0])) {
            t.poll(&mut s, now);
            now += 50;
        }
        assert!(t.retarget(target).is_ok(), "{target}");
        assert_eq!(drive(&mut t, &mut s, &mut now, 200, holding), Phase::Holding);
        assert_eq!(t.setpoint().map(|s| s.0), Some(target));
        assert_eq!(&regs(&s)[0xb8..=0xb9], &target.to_be_bytes());
    }
}

/// The simulator's CRC is an independent bit-by-bit implementation:
/// check it against the CRC-8/0x39 check value the crate's profile
/// declares (ASCII "123456789" -> 0x8f).
#[test]
fn crc_reference_check_value() {
    assert_eq!(checksum(b"123456789"), 0x8f);
    // A single-byte read of FCP's capability register as framed on the
    // wire: SBRRD 0x0c, address 0x21, CRC.
    let frame = [0x0c, 0x21];
    let crc = checksum(&frame);
    let mut with = frame.to_vec();
    with.push(crc);
    assert_eq!(checksum(&with), 0, "a frame plus its CRC leaves no remainder");
}

/// r270: the follow verdict's window, with the bench readings.
#[test]
fn output_reached_tolerates_drop_but_not_the_old_voltage() {
    use trigger_core::single_wire::output_reached;
    assert!(output_reached(9_000, 8_912));
    assert!(output_reached(10_000, 9_906));
    assert!(output_reached(5_500, 5_468));
    assert!(output_reached(12_000, 12_083));
    assert!(!output_reached(9_000, 5_128));
    assert!(!output_reached(5_500, 9_906));
    assert!(!output_reached(12_000, 9_103));
}

/// r339: what is shown as held after a request the charger ignored.
#[test]
fn an_ignored_request_shows_the_measured_output() {
    use trigger_core::single_wire::held_after_ignored;
    let afc: Option<&[u16]> = Some(&[5_000, 9_000, 12_000]);
    // 12 V asked of a 9 V adapter: it stays at 9 V, or falls to 5 V.
    assert_eq!(held_after_ignored(afc, 9_000, 8_960), 9_000);
    assert_eq!(held_after_ignored(afc, 9_000, 5_120), 5_000);
    // Between levels on the way down: the last one stands.
    assert_eq!(held_after_ignored(afc, 9_000, 7_000), 9_000);
    // FCP: the adapter's own listed level.
    assert_eq!(held_after_ignored(Some(&[5_200, 9_000]), 0, 5_080), 5_200);
    // A range: 100 mV steps, still while the reading wobbles.
    assert_eq!(held_after_ignored(None, 0, 5_126), 5_100);
    assert_eq!(held_after_ignored(None, 9_000, 9_099), 9_000);
    assert_eq!(held_after_ignored(None, 9_000, 8_901), 9_000);
    assert_eq!(held_after_ignored(None, 9_000, 9_100), 9_100);
    assert_eq!(held_after_ignored(None, 9_000, 5_460), 5_500);
}

/// r270: a damaged write reply is retried (the write is absolute and read
/// back), instead of ending the session - bench: ~1 in 100 SCP write
/// replies failed framing.
#[test]
fn a_damaged_write_reply_is_retried() {
    let mut s = source(scp_registers());
    let mut now = 0;
    let mut t = Trigger::new(Kind::Scp, 9_000, SCP_DEFAULT_MA, now);
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert_eq!(t.retarget(6_000), Ok(6_000));
    // The set's three checks (reads), then its first write.
    for _ in 0..3 {
        t.poll(&mut s, now);
        now += 50;
    }
    let start = s.commands.len();
    s.bad_crc_next = 1;
    assert_eq!(drive(&mut t, &mut s, &mut now, 80, holding), Phase::Holding);
    assert_eq!(&regs(&s)[0xb8..=0xb9], &6_000u16.to_be_bytes());
    let w = writes(&s, start);
    assert_eq!(w[0], w[1], "the damaged write was sent again");
}
