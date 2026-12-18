//! r314: UFCS (T/TAF 083, "Universal Fast Charging Specification") sink.
//!
//! Pure logic, no hardware: the frame format and its CRC-8, the receive
//! parser, Output_Capabilities decoding, the Request choice, the D+/D-
//! electrical handshake (over a small pin trait) and the session engine
//! (Ping, Get_Output_Capabilities, Request / Accept / Power_Ready, the
//! keep-alive, Exit_UFCS_Mode). The firmware glue (firmware/src/qc_task.rs
//! and ufcs_phy.rs) owns the pins, the UART and the clock.
//!
//! Written from the protocol facts of T/TAF 083-2024 (sections 7-9) as
//! summarised for this project; the byte vectors in the tests were
//! captured from real UFCS sources by the open-k2-firmware project. No
//! code was taken from it.
//!
//! Wire summary:
//! - UART 115200 8N1 (fallback 57600 / 38400), sink TX on D-, RX on D+,
//!   at least 2 ms idle between two of our packets.
//! - Frame: 0xAA, header (16 bits, big-endian: receiver address [15:13],
//!   message number [12:9], protocol version [8:3], type [2:0]), command,
//!   for a data message a length byte and the payload, then CRC-8
//!   (poly 0x29, init 0, MSB first) over everything after the 0xAA.
//! - Every message that is not an ACK / NCK is ACKed, echoing its number.

/// The training / sync byte every packet starts with.
pub const SYNC: u8 = 0xAA;
/// Receiver addresses (header bits 15:13).
pub const ADDR_SOURCE: u8 = 1;
pub const ADDR_SINK: u8 = 2;
pub const ADDR_CABLE: u8 = 3;
/// Protocol version announced in our headers (000001b = V1.0).
pub const VERSION: u8 = 1;
/// Message types (header bits 2:0).
pub const TYPE_CONTROL: u8 = 0;
pub const TYPE_DATA: u8 = 1;
pub const TYPE_VENDOR: u8 = 2;

/// Control commands (table 14).
pub mod ctrl {
    pub const PING: u8 = 0x00;
    pub const ACK: u8 = 0x01;
    pub const NCK: u8 = 0x02;
    pub const ACCEPT: u8 = 0x03;
    pub const SOFT_RESET: u8 = 0x04;
    pub const POWER_READY: u8 = 0x05;
    pub const GET_OUTPUT_CAPS: u8 = 0x06;
    pub const GET_SOURCE_INFO: u8 = 0x07;
    pub const GET_SINK_INFO: u8 = 0x08;
    pub const GET_CABLE_INFO: u8 = 0x09;
    pub const GET_DEVICE_INFO: u8 = 0x0A;
    pub const GET_ERROR_INFO: u8 = 0x0B;
    pub const DETECT_CABLE_INFO: u8 = 0x0C;
    pub const START_CABLE_DETECT: u8 = 0x0D;
    pub const END_CABLE_DETECT: u8 = 0x0E;
    pub const EXIT: u8 = 0x0F;
    pub const GET_SINK_INFO_EXT: u8 = 0x10;
}

/// Data commands (table 15).
pub mod data {
    pub const OUTPUT_CAPS: u8 = 0x01;
    pub const REQUEST: u8 = 0x02;
    pub const SOURCE_INFO: u8 = 0x03;
    pub const SINK_INFO: u8 = 0x04;
    pub const CABLE_INFO: u8 = 0x05;
    pub const DEVICE_INFO: u8 = 0x06;
    pub const ERROR_INFO: u8 = 0x07;
    pub const CONFIG_WATCHDOG: u8 = 0x08;
    pub const REFUSE: u8 = 0x09;
    pub const VERIFY_REQUEST: u8 = 0x0A;
    pub const VERIFY_RESPONSE: u8 = 0x0B;
    pub const POWER_CHANGE: u8 = 0x0C;
    pub const SINK_INFO_EXT: u8 = 0x0D;
    pub const TEST_REQUEST: u8 = 0xFF;
}

/// Refuse reasons (table 24).
pub mod reason {
    pub const UNKNOWN: u8 = 1;
    pub const UNSUPPORTED: u8 = 2;
    pub const BUSY: u8 = 3;
    pub const OUT_OF_RANGE: u8 = 4;
    pub const OTHER: u8 = 5;
}

/// The bit rates, default first (7.4.6): after three unanswered Pings
/// the sender moves to the next one.
pub const BAUDS: [u32; 3] = [115_200, 57_600, 38_400];

/// CRC-8, polynomial 0x29 (x^8 + x^5 + x^3 + 1), init 0, MSB first, no
/// reflection, no final XOR (7.5, appendix A).
pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x29 } else { crc << 1 };
        }
    }
    crc
}

/// A message header (8.2.2, table 13).
pub fn header(addr: u8, id: u8, kind: u8) -> u16 {
    (u16::from(addr & 7) << 13)
        | (u16::from(id & 0xF) << 9)
        | (u16::from(VERSION & 0x3F) << 3)
        | u16::from(kind & 7)
}

/// The largest packet either side sends here: a data message is 6 bytes
/// plus at most 59 bytes of payload (a vendor message 7 plus 58).
pub const MAX_PACKET: usize = 66;
/// The largest payload a frame keeps.
pub const MAX_PAYLOAD: usize = 60;

/// One packet to send (or one received, raw).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    bytes: [u8; MAX_PACKET],
    len: u8,
}

impl Packet {
    /// A control message to `addr`.
    pub fn control(addr: u8, id: u8, cmd: u8) -> Self {
        let mut bytes = [0u8; MAX_PACKET];
        let h = header(addr, id, TYPE_CONTROL);
        bytes[0] = SYNC;
        bytes[1] = (h >> 8) as u8;
        bytes[2] = h as u8;
        bytes[3] = cmd;
        bytes[4] = crc8(&bytes[1..4]);
        Self { bytes, len: 5 }
    }

    /// A data message to `addr` (the payload is cut to MAX_PAYLOAD).
    pub fn data(addr: u8, id: u8, cmd: u8, payload: &[u8]) -> Self {
        let payload = &payload[..payload.len().min(MAX_PAYLOAD)];
        let mut bytes = [0u8; MAX_PACKET];
        let h = header(addr, id, TYPE_DATA);
        bytes[0] = SYNC;
        bytes[1] = (h >> 8) as u8;
        bytes[2] = h as u8;
        bytes[3] = cmd;
        bytes[4] = payload.len() as u8;
        bytes[5..5 + payload.len()].copy_from_slice(payload);
        let end = 5 + payload.len();
        bytes[end] = crc8(&bytes[1..end]);
        Self {
            bytes,
            len: (end + 1) as u8,
        }
    }

    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}

/// One decoded frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Receiver address (header bits 15:13).
    pub addr: u8,
    /// Message number (bits 12:9).
    pub id: u8,
    /// Protocol version (bits 8:3).
    pub version: u8,
    /// Message type (bits 2:0): TYPE_CONTROL, TYPE_DATA or TYPE_VENDOR.
    pub kind: u8,
    /// The command (0 for a vendor message).
    pub cmd: u8,
    payload: [u8; MAX_PAYLOAD],
    payload_len: u8,
    /// The whole packet as received (for the console's hex lines).
    pub raw: Packet,
}

impl Frame {
    pub fn payload(&self) -> &[u8] {
        &self.payload[..usize::from(self.payload_len)]
    }

    pub fn is_control(&self, cmd: u8) -> bool {
        self.kind == TYPE_CONTROL && self.cmd == cmd
    }

    pub fn is_data(&self, cmd: u8) -> bool {
        self.kind == TYPE_DATA && self.cmd == cmd
    }
}

/// Why the parser threw bytes away.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drop {
    /// Bytes before a 0xAA.
    NoSync,
    /// A reserved message type.
    Type,
    /// A length the frame buffer cannot hold.
    Length,
    /// The CRC did not match.
    Crc,
    /// A partial frame went stale (the glue's idle timeout).
    Stale,
}

/// The receive side: bytes in, frames (or drop reasons) out. After a bad
/// frame only its 0xAA is dropped, so a real frame behind it is found.
#[derive(Clone, Copy, Debug)]
pub struct Parser {
    buf: [u8; MAX_PACKET + 8],
    n: usize,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_PACKET + 8],
            n: 0,
        }
    }

    /// Bytes held (a partial frame).
    pub fn pending(&self) -> usize {
        self.n
    }

    /// Drop a partial frame (the glue's tFrameReceive timeout). Returns
    /// whether anything was held.
    pub fn reset(&mut self) -> bool {
        let had = self.n > 0;
        self.n = 0;
        had
    }

    /// Add one received byte. A full buffer drops its oldest byte (only a
    /// garbage stream can fill it: next() empties it at every frame).
    pub fn push(&mut self, byte: u8) {
        if self.n == self.buf.len() {
            self.buf.copy_within(1.., 0);
            self.n -= 1;
        }
        self.buf[self.n] = byte;
        self.n += 1;
    }

    fn consume(&mut self, k: usize) {
        let k = k.min(self.n);
        self.buf.copy_within(k..self.n, 0);
        self.n -= k;
    }

    /// The next frame or drop from the bytes held; None when more bytes
    /// are needed. Call until None after each push.
    pub fn next(&mut self) -> Option<Result<Frame, Drop>> {
        if self.n == 0 {
            return None;
        }
        if self.buf[0] != SYNC {
            let skip = self.buf[..self.n].iter().position(|&b| b == SYNC).unwrap_or(self.n);
            self.consume(skip);
            return Some(Err(Drop::NoSync));
        }
        if self.n < 5 {
            return None;
        }
        let h = u16::from(self.buf[1]) << 8 | u16::from(self.buf[2]);
        let kind = (h & 7) as u8;
        let len = match kind {
            TYPE_CONTROL => 5,
            TYPE_DATA => usize::from(self.buf[4]) + 6,
            TYPE_VENDOR => {
                if self.n < 6 {
                    return None;
                }
                usize::from(self.buf[5]) + 7
            }
            _ => {
                self.consume(1);
                return Some(Err(Drop::Type));
            }
        };
        if len > MAX_PACKET {
            self.consume(1);
            return Some(Err(Drop::Length));
        }
        if self.n < len {
            return None;
        }
        if crc8(&self.buf[1..len - 1]) != self.buf[len - 1] {
            self.consume(1);
            return Some(Err(Drop::Crc));
        }
        let mut raw = [0u8; MAX_PACKET];
        raw[..len].copy_from_slice(&self.buf[..len]);
        let (cmd, start) = match kind {
            TYPE_CONTROL => (self.buf[3], 4),
            TYPE_DATA => (self.buf[3], 5),
            _ => (0, 6),
        };
        let body = &self.buf[start..len - 1];
        let mut payload = [0u8; MAX_PAYLOAD];
        let m = body.len().min(MAX_PAYLOAD);
        payload[..m].copy_from_slice(&body[..m]);
        let frame = Frame {
            addr: (h >> 13) as u8,
            id: ((h >> 9) & 0xF) as u8,
            version: ((h >> 3) & 0x3F) as u8,
            kind,
            cmd,
            payload,
            payload_len: m as u8,
            raw: Packet {
                bytes: raw,
                len: len as u8,
            },
        };
        self.consume(len);
        Some(Ok(frame))
    }
}

/// One output mode of Output_Capabilities (8.2.4.1, table 16).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mode {
    /// The mode number (1..7).
    pub number: u8,
    pub min_mv: u32,
    pub max_mv: u32,
    pub min_ma: u32,
    pub max_ma: u32,
    /// Voltage step: 10 or 20 mV.
    pub step_mv: u32,
    /// Current step: 10..50 mA (0 = a reserved code: not requestable).
    pub step_ma: u32,
}

/// An Output_Capabilities message holds 1..7 modes.
pub const MAX_MODES: usize = 7;

/// Decode an Output_Capabilities payload (8 big-endian bytes per mode):
/// number [63:60], current step [59:57] (0..4 = 10..50 mA), voltage step
/// [56] (0 = 10 mV, 1 = 20 mV), max V [55:40], min V [39:24] (10 mV),
/// max I [23:8], min I [7:0] (10 mA). Returns the modes decoded; 0 for a
/// length that is not a multiple of 8.
pub fn decode_caps(payload: &[u8], out: &mut [Mode; MAX_MODES]) -> usize {
    if payload.is_empty() || payload.len() % 8 != 0 {
        return 0;
    }
    let n = (payload.len() / 8).min(MAX_MODES);
    for (i, slot) in out.iter_mut().enumerate().take(n) {
        let mut w: u64 = 0;
        for &b in &payload[i * 8..i * 8 + 8] {
            w = w << 8 | u64::from(b);
        }
        let istep = ((w >> 57) & 7) as u32;
        *slot = Mode {
            number: (w >> 60) as u8,
            step_ma: if istep <= 4 { (istep + 1) * 10 } else { 0 },
            step_mv: if (w >> 56) & 1 != 0 { 20 } else { 10 },
            max_mv: ((w >> 40) & 0xFFFF) as u32 * 10,
            min_mv: ((w >> 24) & 0xFFFF) as u32 * 10,
            max_ma: ((w >> 8) & 0xFFFF) as u32 * 10,
            min_ma: (w & 0xFF) as u32 * 10,
        };
    }
    n
}

/// The most current asked for across a big voltage step (BIG_STEP_MV).
/// A limit, not a load.
pub const DEFAULT_MA: u32 = 2_000;
/// `want_ma` for "the mode's maximum" (pick clamps to the mode's range).
/// r314: the firmware asks this - a 2 A cap under 3 A modes was a
/// surprise on the page (user, 2026-12-18).
pub const MODE_MAX_MA: u32 = u32::MAX;
/// A voltage change of this much or more keeps the current at or under
/// DEFAULT_MA (9.2.2.4).
pub const BIG_STEP_MV: u32 = 3_000;

/// A Request's content.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pick {
    /// The mode number the Request carries: the mode's 1-based position
    /// in Output_Capabilities (see [`pick`]).
    pub mode: u8,
    /// The number the source listed for that mode (bits 63:60).
    pub number: u8,
    pub mv: u32,
    pub ma: u32,
}

/// `v` on the step grid, rounded down, or up one step when that fell
/// below `lo`.
fn on_grid(v: u32, step: u32, lo: u32) -> u32 {
    let r = v / step * step;
    if r < lo { r + step } else { r }
}

/// The request for `target_mv`: the first mode whose range holds it (a
/// shared boundary belongs to the lower mode), the voltage on the mode's
/// step, DEFAULT_MA held to the mode's current range on its step. None
/// when no mode holds the target. (`from_mv`, the output now, only
/// matters for the 3 V rule, which DEFAULT_MA already satisfies; it is
/// kept so a caller asking more current stays within it.)
///
/// The Request's mode field is the mode's POSITION in the list (1-based).
/// The spec numbers modes 1..n in order, so on a compliant source the two
/// agree. Bench, 2026-12-18 (r314): a source listed its modes as 1, 3, 4
/// (3.4-5 V, 5-11 V, 11-20 V), refused "out of range" a 9 V Request for
/// mode 3 and a 12 V one for mode 4, and accepted the same requests as
/// modes 2 and 3. The session retries a refused Request once with the
/// listed number when the two differ.
pub fn pick(modes: &[Mode], target_mv: u32, from_mv: u32, want_ma: u32) -> Option<Pick> {
    let want_ma = if target_mv.abs_diff(from_mv) >= BIG_STEP_MV {
        want_ma.min(DEFAULT_MA)
    } else {
        want_ma
    };
    for (i, m) in modes.iter().enumerate() {
        if m.step_ma == 0 || m.step_mv == 0 || m.max_ma == 0 {
            continue;
        }
        if target_mv < m.min_mv || target_mv > m.max_mv {
            continue;
        }
        let mv = on_grid(target_mv, m.step_mv, m.min_mv);
        let ma = on_grid(want_ma.clamp(m.min_ma, m.max_ma), m.step_ma, m.min_ma);
        if mv > m.max_mv || ma > m.max_ma {
            continue;
        }
        return Some(Pick {
            mode: i as u8 + 1,
            number: m.number,
            mv,
            ma,
        });
    }
    None
}

/// The Request payload (8.2.4.2, table 17): mode [63:60], reserved
/// [59:32], voltage [31:16] in 10 mV, current [15:0] in 10 mA,
/// big-endian.
pub fn request_payload(p: &Pick) -> [u8; 8] {
    let w: u64 = (u64::from(p.mode & 0xF) << 60)
        | (u64::from((p.mv / 10) & 0xFFFF) << 16)
        | u64::from((p.ma / 10) & 0xFFFF);
    w.to_be_bytes()
}

/// A Refuse (8.2.4.9, table 24): the refused message's number, type and
/// command, and the reason.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Refusal {
    pub id: u8,
    pub kind: u8,
    pub cmd: u8,
    pub reason: u8,
}

impl Refusal {
    pub fn decode(p: &[u8]) -> Option<Self> {
        (p.len() == 4).then(|| Self {
            id: p[0] & 0xF,
            kind: p[1] & 7,
            cmd: p[2],
            reason: p[3],
        })
    }

    pub fn payload(&self) -> [u8; 4] {
        [self.id & 0xF, self.kind & 7, self.cmd, self.reason]
    }
}

/// A Refuse reason's name for the console.
pub fn reason_name(reason: u8) -> &'static str {
    match reason {
        reason::UNKNOWN => "UNKNOWN",
        reason::UNSUPPORTED => "UNSUPPORTED",
        reason::BUSY => "BUSY",
        reason::OUT_OF_RANGE => "OUT OF RANGE",
        reason::OTHER => "OTHER",
        _ => "RESERVED",
    }
}

/// A command's name for the console.
pub fn cmd_name(kind: u8, cmd: u8) -> &'static str {
    match (kind, cmd) {
        (TYPE_CONTROL, ctrl::PING) => "PING",
        (TYPE_CONTROL, ctrl::ACK) => "ACK",
        (TYPE_CONTROL, ctrl::NCK) => "NCK",
        (TYPE_CONTROL, ctrl::ACCEPT) => "ACCEPT",
        (TYPE_CONTROL, ctrl::SOFT_RESET) => "SOFT_RESET",
        (TYPE_CONTROL, ctrl::POWER_READY) => "POWER_READY",
        (TYPE_CONTROL, ctrl::GET_OUTPUT_CAPS) => "GET_OUTPUT_CAPS",
        (TYPE_CONTROL, ctrl::GET_SOURCE_INFO) => "GET_SOURCE_INFO",
        (TYPE_CONTROL, ctrl::GET_SINK_INFO) => "GET_SINK_INFO",
        (TYPE_CONTROL, ctrl::GET_CABLE_INFO) => "GET_CABLE_INFO",
        (TYPE_CONTROL, ctrl::GET_DEVICE_INFO) => "GET_DEVICE_INFO",
        (TYPE_CONTROL, ctrl::GET_ERROR_INFO) => "GET_ERROR_INFO",
        (TYPE_CONTROL, ctrl::DETECT_CABLE_INFO) => "DETECT_CABLE_INFO",
        (TYPE_CONTROL, ctrl::START_CABLE_DETECT) => "START_CABLE_DETECT",
        (TYPE_CONTROL, ctrl::END_CABLE_DETECT) => "END_CABLE_DETECT",
        (TYPE_CONTROL, ctrl::EXIT) => "EXIT_UFCS",
        (TYPE_CONTROL, ctrl::GET_SINK_INFO_EXT) => "GET_SINK_INFO_EXT",
        (TYPE_DATA, data::OUTPUT_CAPS) => "OUTPUT_CAPS",
        (TYPE_DATA, data::REQUEST) => "REQUEST",
        (TYPE_DATA, data::SOURCE_INFO) => "SOURCE_INFO",
        (TYPE_DATA, data::SINK_INFO) => "SINK_INFO",
        (TYPE_DATA, data::CABLE_INFO) => "CABLE_INFO",
        (TYPE_DATA, data::DEVICE_INFO) => "DEVICE_INFO",
        (TYPE_DATA, data::ERROR_INFO) => "ERROR_INFO",
        (TYPE_DATA, data::CONFIG_WATCHDOG) => "CONFIG_WATCHDOG",
        (TYPE_DATA, data::REFUSE) => "REFUSE",
        (TYPE_DATA, data::VERIFY_REQUEST) => "VERIFY_REQUEST",
        (TYPE_DATA, data::VERIFY_RESPONSE) => "VERIFY_RESPONSE",
        (TYPE_DATA, data::POWER_CHANGE) => "POWER_CHANGE",
        (TYPE_DATA, data::SINK_INFO_EXT) => "SINK_INFO_EXT",
        (TYPE_DATA, data::TEST_REQUEST) => "TEST_REQUEST",
        (TYPE_VENDOR, _) => "VENDOR",
        _ => "?",
    }
}

// --- the electrical handshake (7.3) ---

/// Both lines held at 0 V before the pulses (ms).
pub const HS_LOW_MS: u64 = 50;
/// The 1st / 3rd signal: D- high (us).
pub const HS_HIGH_US: u32 = 2_000;
/// The 2nd / 4th signal: D- low (us).
pub const HS_LOW_PULSE_US: u32 = 8_000;
/// From the start of the 4th signal the sink watches D+ this long (tDpDet
/// max 15 ms); D- is released when the 4th signal's 8 ms end.
pub const HS_WATCH_US: u32 = 15_000;
/// Attempts (7.3: at most 3) and the pause between two (tdetRetry 0-10 ms).
pub const HS_ATTEMPTS: u8 = 3;
pub const HS_GAP_MS: u64 = 5;
/// A D+ edge this soon after the D- edge that caused it is a mirror (the
/// BC1.2 short), not a source decision.
pub const HS_MIRROR_US: u32 = 50;
/// The first Ping goes out this long after the handshake (tSendping max
/// 100 ms; the source resets after tWaitPing, 110-120 ms).
pub const FIRST_PING_MS: u64 = 10;

/// The pins the handshake drives and reads.
pub trait HsPins {
    /// Drive D- to 0 V (false) or 3.3 V (true).
    fn drive_dm(&mut self, high: bool);
    /// Release D- (high impedance).
    fn release_dm(&mut self);
    /// D+ reads high.
    fn dp_high(&mut self) -> bool;
    /// A free-running microsecond clock (wrapping).
    fn now_us(&mut self) -> u32;
}

/// One handshake attempt's record (microseconds, each relative to the D-
/// edge it follows; None = never seen).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HsAttempt {
    /// D+ was high before D- moved (something else drives it).
    pub pre_high: bool,
    /// D+ rising after the 1st / 3rd signal's D- rise.
    pub rise_us: [Option<u32>; 2],
    /// D+ falling after the 2nd / 4th signal's D- fall.
    pub fall_us: [Option<u32>; 2],
    /// D+ high again in the 4th signal: the source's answer (from the start
    /// of the 4th signal).
    pub up_us: Option<u32>,
    /// The answer came after D- was released (a released D- on a plain
    /// DCP with a divider can look like this: the Ping decides).
    pub after_release: bool,
    pub ok: bool,
}

impl HsAttempt {
    /// Every D+ edge followed its D- edge within HS_MIRROR_US: the lines
    /// behaved as one shorted pair up to the answer.
    pub fn mirrored(&self) -> bool {
        let edges = [self.rise_us[0], self.rise_us[1], self.fall_us[0], self.fall_us[1]];
        edges.iter().all(|e| e.is_some_and(|us| us <= HS_MIRROR_US))
    }
}

fn wait_dp<P: HsPins>(p: &mut P, level: bool, from: u32, timeout_us: u32) -> Option<u32> {
    loop {
        let el = p.now_us().wrapping_sub(from);
        if p.dp_high() == level {
            return Some(el);
        }
        if el >= timeout_us {
            return None;
        }
    }
}

fn spin_until<P: HsPins>(p: &mut P, from: u32, us: u32) {
    while p.now_us().wrapping_sub(from) < us {}
}

/// One attempt's pulses and watch, after the caller held both lines at
/// 0 V for HS_LOW_MS and released D+ (D+ is read, never driven, here).
/// D- toggles high 2 ms / low 8 ms / high 2 ms / low; D+ must follow each
/// edge (the DCP short). From the start of the 4th signal (D- low) D+
/// must fall and then go high: the source opened the short and pulls its
/// TX (D+) high. With no answer inside the 4th signal's 8 ms D- is
/// released and D+ watched up to HS_WATCH_US. D- is left released on
/// return, D+ untouched. Busy-waits about 27 ms at most.
pub fn hs_attempt<P: HsPins>(p: &mut P) -> HsAttempt {
    let mut a = HsAttempt {
        pre_high: p.dp_high(),
        ..HsAttempt::default()
    };
    let mut t4 = 0;
    for i in 0..2 {
        p.drive_dm(true);
        let t = p.now_us();
        a.rise_us[i] = wait_dp(p, true, t, HS_HIGH_US);
        spin_until(p, t, HS_HIGH_US);
        if !p.dp_high() {
            p.release_dm();
            return a;
        }
        p.drive_dm(false);
        let t = p.now_us();
        if i == 1 {
            t4 = t;
            break;
        }
        a.fall_us[0] = wait_dp(p, false, t, HS_LOW_PULSE_US);
        spin_until(p, t, HS_LOW_PULSE_US);
        if p.dp_high() {
            p.release_dm();
            return a;
        }
    }
    let mut released = false;
    loop {
        let el = p.now_us().wrapping_sub(t4);
        let high = p.dp_high();
        if a.fall_us[1].is_none() {
            if !high {
                a.fall_us[1] = Some(el);
            }
        } else if high {
            a.up_us = Some(el);
            a.after_release = released;
            a.ok = true;
            break;
        }
        if !released && el >= HS_LOW_PULSE_US {
            p.release_dm();
            released = true;
        }
        if el >= HS_WATCH_US {
            break;
        }
    }
    p.release_dm();
    a
}

// --- the session engine (8.2-8.7, 9.2) ---

/// Retransmit when our message's ACK has not come after this (tACKReceive
/// 10 ms plus the glue's polling and UART slack).
pub const ACK_WAIT_MS: u64 = 20;
/// The answer after the ACK (tSenderResponse 50 ms plus slack).
pub const RESPONSE_WAIT_MS: u64 = 60;
/// Accept to Power_Ready (tPowerSupply 550 ms plus slack).
pub const POWER_READY_WAIT_MS: u64 = 600;
/// Keep-alive Ping period while a voltage is held (the source's watchdog
/// is 1 s by default).
pub const KEEPALIVE_MS: u64 = 250;
/// Idle between two of our packets: tMsgTransDelay is 2 ms; on a 1 ms
/// clock 3 ms guarantees it.
pub const TX_GAP_MS: u64 = 3;
/// Retransmits of a message before Soft_Reset (nMsgRetryCount).
pub const RETRIES: u8 = 3;
/// Unanswered Pings before the next bit rate.
pub const PINGS_PER_BAUD: u8 = 3;
/// How long Exit_UFCS_Mode's ACK is waited for.
pub const EXIT_WAIT_MS: u64 = 200;

/// Why a session ended without a voltage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// No ACK to Ping at any bit rate.
    NoAck,
    /// Our own frames came back on RX: D+/D- are still shorted (a plain
    /// DCP, no UFCS source).
    Echo,
    /// No (usable) Output_Capabilities.
    NoCaps,
    /// No Accept / Refuse to a Request.
    NoAccept,
    /// Accepted but no Power_Ready in time (the spec's answer is a hardware
    /// reset).
    NoPowerReady,
    /// Retransmits and a Soft_Reset all unanswered.
    Wire,
    /// The source sent Exit_UFCS_Mode.
    SourceExit,
}

impl Failure {
    pub fn name(self) -> &'static str {
        match self {
            Self::NoAck => "NO ACK",
            Self::Echo => "SHORTED",
            Self::NoCaps => "NO CAPS",
            Self::NoAccept => "NO ACCEPT",
            Self::NoPowerReady => "NO PWR RDY",
            Self::Wire => "WIRE",
            Self::SourceExit => "SRC EXIT",
        }
    }
}

/// Where the session is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Pinging for the first ACK.
    Ping,
    /// Get_Output_Capabilities sent / Output_Capabilities awaited.
    Caps,
    /// Idle in UFCS mode; keep-alive Pings run; a new target is requested.
    Holding,
    /// A Request is out (ACK / Accept awaited).
    Request,
    /// Accepted; Power_Ready awaited.
    PowerReady,
    /// Exit_UFCS_Mode sent.
    Exiting,
    /// Left UFCS mode (ACKed or not).
    Exited { acked: bool },
    Failed(Failure),
}

/// What happened, for the console.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// The source ACKed our message (`cmd`, our message type).
    Acked { kind: u8, cmd: u8 },
    /// An ACK whose number did not match the message it answered.
    AckId { got: u8, want: u8 },
    Nck,
    /// A retransmission (`try_no` = 1 for the first resend).
    Retry { kind: u8, cmd: u8, try_no: u8 },
    /// No answer at this bit rate: the next one.
    Baud(u32),
    /// Output_Capabilities decoded (`n` modes).
    Caps(u8),
    /// A Request is going out.
    Requesting(Pick),
    /// The Request by position was refused "out of range": it goes again
    /// with the source's own number for the mode.
    ModeRetry { from: u8, to: u8 },
    /// The target is outside every mode.
    NotOffered(u32),
    Accepted,
    Refused(Refusal),
    PowerReady(Pick),
    /// A source message the sink only ACKs, or ACKs and refuses.
    SourceMsg { kind: u8, cmd: u8, refused: bool },
    /// Source_Information: output voltage / current as the source reads them.
    SourceInfo { mv: u32, ma: u32 },
    /// Soft_Reset: sent by us (`ours`) after retransmits failed, or by the
    /// source.
    SoftReset { ours: bool },
    /// One of our own frames came back.
    Echo,
    Failed(Failure),
    Exited { acked: bool },
}

#[derive(Clone, Copy, Debug)]
struct Outstanding {
    packet: Packet,
    kind: u8,
    cmd: u8,
    id: u8,
    sent_at: u64,
    /// Sends so far (1 = only the first).
    sends: u8,
    /// A keep-alive Ping (the glue keeps those off the console).
    keepalive: bool,
    /// An NCK came back: resend at once.
    nck: bool,
}

const EVENTS: usize = 12;

/// A sink session from the first Ping to Exit_UFCS_Mode. Drive it with
/// [`Session::receive`] for every frame and [`Session::poll`] every
/// millisecond or so; send what poll returns.
#[derive(Clone, Copy, Debug)]
pub struct Session {
    phase: Phase,
    baud: u8,
    next_id: u8,
    out: Option<Outstanding>,
    /// Deadline of the answer awaited after an ACK (Caps, Request,
    /// PowerReady), if any.
    answer_by: Option<u64>,
    /// Resends of a message whose answer never came.
    answer_tries: u8,
    ack_due: Option<u8>,
    refuse_due: Option<Refusal>,
    last_tx: Option<u64>,
    last_msg: u64,
    modes: [Mode; MAX_MODES],
    mode_n: u8,
    target_mv: u32,
    want_ma: u32,
    /// A new target waiting for Holding.
    pending: bool,
    exit_requested: bool,
    /// Bench knob: the mode number every Request carries (None = the
    /// chosen mode's own number).
    mode_override: Option<u8>,
    pick: Option<Pick>,
    held: Option<Pick>,
    refusal: Option<Refusal>,
    soft_reset_sent: bool,
    exit_at: u64,
    pings: u32,
    events: [Option<Event>; EVENTS],
    ev_head: usize,
    ev_n: usize,
}

impl Session {
    /// A session for `target_mv` (0 = only read the capabilities). The
    /// handshake has just succeeded; the first Ping goes out at once
    /// (the glue waits FIRST_PING_MS before its first poll).
    pub fn new(now: u64, target_mv: u32, want_ma: u32) -> Self {
        Self {
            phase: Phase::Ping,
            baud: 0,
            next_id: 0,
            out: None,
            answer_by: None,
            answer_tries: 0,
            ack_due: None,
            refuse_due: None,
            last_tx: None,
            last_msg: now,
            modes: [Mode::default(); MAX_MODES],
            mode_n: 0,
            target_mv,
            want_ma,
            pending: target_mv != 0,
            exit_requested: false,
            mode_override: None,
            pick: None,
            held: None,
            refusal: None,
            soft_reset_sent: false,
            exit_at: 0,
            pings: 0,
            events: [None; EVENTS],
            ev_head: 0,
            ev_n: 0,
        }
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// The bit rate in use (the glue reprograms the UART when it changes).
    pub fn baud(&self) -> u32 {
        BAUDS[usize::from(self.baud)]
    }

    pub fn modes(&self) -> &[Mode] {
        &self.modes[..usize::from(self.mode_n)]
    }

    /// The request the source confirmed with Power_Ready.
    pub fn held(&self) -> Option<Pick> {
        self.held
    }

    /// The last Refuse of one of our requests.
    pub fn refusal(&self) -> Option<Refusal> {
        self.refusal
    }

    /// Keep-alive Pings ACKed so far.
    pub fn pings(&self) -> u32 {
        self.pings
    }

    /// The message awaiting its ACK is a keep-alive Ping.
    pub fn keepalive_outstanding(&self) -> bool {
        self.out.is_some_and(|o| o.keepalive)
    }

    pub fn done(&self) -> bool {
        matches!(self.phase, Phase::Exited { .. } | Phase::Failed(_))
    }

    /// Ask for another voltage (requested once the session is Holding).
    pub fn set_target(&mut self, mv: u32) {
        self.target_mv = mv;
        self.pending = true;
        self.refusal = None;
    }

    /// Bench knob: put `mode` in every Request's mode field (None = the
    /// mode the target falls in).
    pub fn set_mode_override(&mut self, mode: Option<u8>) {
        self.mode_override = mode;
    }

    /// Leave UFCS mode (Exit_UFCS_Mode once the session is Holding; at
    /// once if it is still finding the source).
    pub fn exit(&mut self) {
        self.exit_requested = true;
    }

    pub fn take_event(&mut self) -> Option<Event> {
        if self.ev_n == 0 {
            return None;
        }
        let e = self.events[self.ev_head];
        self.ev_head = (self.ev_head + 1) % EVENTS;
        self.ev_n -= 1;
        e
    }

    fn event(&mut self, e: Event) {
        if self.ev_n == EVENTS {
            self.ev_head = (self.ev_head + 1) % EVENTS;
            self.ev_n -= 1;
        }
        self.events[(self.ev_head + self.ev_n) % EVENTS] = Some(e);
        self.ev_n += 1;
    }

    fn fail(&mut self, f: Failure) {
        if !self.done() {
            self.phase = Phase::Failed(f);
            self.out = None;
            self.answer_by = None;
            self.event(Event::Failed(f));
        }
    }

    fn take_id(&mut self) -> u8 {
        let id = self.next_id;
        self.next_id = (self.next_id + 1) & 0xF;
        id
    }

    fn send_control(&mut self, now: u64, cmd: u8, keepalive: bool) -> Packet {
        let id = self.take_id();
        self.track(now, Packet::control(ADDR_SOURCE, id, cmd), TYPE_CONTROL, cmd, id, keepalive)
    }

    fn send_data(&mut self, now: u64, cmd: u8, payload: &[u8]) -> Packet {
        let id = self.take_id();
        self.track(now, Packet::data(ADDR_SOURCE, id, cmd, payload), TYPE_DATA, cmd, id, false)
    }

    fn track(&mut self, now: u64, packet: Packet, kind: u8, cmd: u8, id: u8, keepalive: bool) -> Packet {
        self.out = Some(Outstanding {
            packet,
            kind,
            cmd,
            id,
            sent_at: now,
            sends: 1,
            keepalive,
            nck: false,
        });
        self.last_tx = Some(now);
        self.last_msg = now;
        packet
    }

    fn gap_ok(&self, now: u64) -> bool {
        self.last_tx.is_none_or(|t| now >= t + TX_GAP_MS)
    }

    /// One received frame.
    pub fn receive(&mut self, now: u64, f: &Frame) {
        if self.done() {
            return;
        }
        if f.addr == ADDR_SOURCE {
            // Addressed to the source: our own frame, back through the
            // D+/D- short.
            self.event(Event::Echo);
            self.fail(Failure::Echo);
            return;
        }
        if f.addr != ADDR_SINK {
            return;
        }
        if f.kind == TYPE_CONTROL && f.cmd == ctrl::ACK {
            if let Some(out) = self.out {
                if f.id != out.id {
                    self.event(Event::AckId { got: f.id, want: out.id });
                }
                self.acked(now, out);
            }
            return;
        }
        if f.kind == TYPE_CONTROL && f.cmd == ctrl::NCK {
            if let Some(out) = self.out.as_mut() {
                // Resend at once (after the 2 ms gap).
                out.nck = true;
            }
            self.event(Event::Nck);
            return;
        }
        // Every other message is ACKed with its own number.
        self.ack_due = Some(f.id);
        match (f.kind, f.cmd) {
            (TYPE_CONTROL, ctrl::PING) => {}
            (TYPE_CONTROL, ctrl::ACCEPT) => {
                if self.phase == Phase::Request {
                    // An Accept before our Request's ACK implies the ACK.
                    self.out = None;
                    self.phase = Phase::PowerReady;
                    self.answer_by = Some(now + POWER_READY_WAIT_MS);
                    self.event(Event::Accepted);
                } else {
                    self.event(Event::SourceMsg {
                        kind: f.kind,
                        cmd: f.cmd,
                        refused: false,
                    });
                }
            }
            (TYPE_CONTROL, ctrl::POWER_READY) => {
                if self.phase == Phase::PowerReady {
                    self.phase = Phase::Holding;
                    self.answer_by = None;
                    self.held = self.pick;
                    if let Some(p) = self.pick {
                        self.event(Event::PowerReady(p));
                        // A big step asked at most DEFAULT_MA; with the
                        // output there, ask the full current once.
                        let full = pick(self.modes(), self.target_mv, p.mv, self.want_ma);
                        if full.is_some_and(|f| f.ma > p.ma) {
                            self.pending = true;
                        }
                    }
                } else {
                    self.event(Event::SourceMsg {
                        kind: f.kind,
                        cmd: f.cmd,
                        refused: false,
                    });
                }
            }
            (TYPE_CONTROL, ctrl::SOFT_RESET) => {
                self.next_id = 0;
                self.event(Event::SoftReset { ours: false });
            }
            (TYPE_CONTROL, ctrl::EXIT) => {
                self.event(Event::SourceMsg {
                    kind: f.kind,
                    cmd: f.cmd,
                    refused: false,
                });
                self.fail(Failure::SourceExit);
            }
            (TYPE_DATA, data::OUTPUT_CAPS) => {
                let mut modes = [Mode::default(); MAX_MODES];
                let n = decode_caps(f.payload(), &mut modes);
                if n > 0 {
                    self.modes = modes;
                    self.mode_n = n as u8;
                    self.event(Event::Caps(n as u8));
                    if self.phase == Phase::Caps {
                        self.out = None;
                        self.answer_by = None;
                        self.answer_tries = 0;
                        self.phase = Phase::Holding;
                    }
                } else if self.phase == Phase::Caps {
                    self.fail(Failure::NoCaps);
                }
            }
            (TYPE_DATA, data::REFUSE) => {
                let r = Refusal::decode(f.payload()).unwrap_or_default();
                // A source that wants its own mode numbers (see pick): one
                // retry with the listed number.
                if self.phase == Phase::Request
                    && r.reason == reason::OUT_OF_RANGE
                    && self.mode_override.is_none()
                    && let Some(p) = self.pick.as_mut()
                    && p.mode != p.number
                {
                    let from = p.mode;
                    p.mode = p.number;
                    let to = p.mode;
                    self.out = None;
                    self.answer_by = None;
                    self.event(Event::ModeRetry { from, to });
                    return;
                }
                self.event(Event::Refused(r));
                match self.phase {
                    Phase::Request | Phase::PowerReady => {
                        self.refusal = Some(r);
                        self.out = None;
                        self.answer_by = None;
                        self.phase = Phase::Holding;
                    }
                    Phase::Caps => self.fail(Failure::NoCaps),
                    _ => {}
                }
            }
            (TYPE_DATA, data::SOURCE_INFO) => {
                let p = f.payload();
                if p.len() == 8 {
                    let mv = u32::from(u16::from_be_bytes([p[4], p[5]])) * 10;
                    let ma = u32::from(u16::from_be_bytes([p[6], p[7]])) * 10;
                    self.event(Event::SourceInfo { mv, ma });
                }
            }
            // Notifications: ACK only.
            (TYPE_DATA, data::POWER_CHANGE | data::ERROR_INFO | data::CABLE_INFO | data::DEVICE_INFO)
            | (TYPE_CONTROL, ctrl::END_CABLE_DETECT) => {
                self.event(Event::SourceMsg {
                    kind: f.kind,
                    cmd: f.cmd,
                    refused: false,
                });
            }
            // Everything else asks for something the tester does not have
            // (Get_Sink_Info, Get_Device_Info, Verify_Request, ...): ACK and
            // Refuse "unsupported" (8.2.4.9).
            _ => {
                self.refuse_due = Some(Refusal {
                    id: f.id,
                    kind: f.kind,
                    cmd: f.cmd,
                    reason: reason::UNSUPPORTED,
                });
                self.event(Event::SourceMsg {
                    kind: f.kind,
                    cmd: f.cmd,
                    refused: true,
                });
            }
        }
    }

    fn acked(&mut self, now: u64, out: Outstanding) {
        self.out = None;
        if !out.keepalive {
            self.event(Event::Acked {
                kind: out.kind,
                cmd: out.cmd,
            });
        }
        match (out.kind, out.cmd) {
            (TYPE_CONTROL, ctrl::PING) => {
                if self.phase == Phase::Ping {
                    self.phase = Phase::Caps;
                } else if out.keepalive {
                    self.pings += 1;
                }
            }
            (TYPE_CONTROL, ctrl::GET_OUTPUT_CAPS) | (TYPE_DATA, data::REQUEST) => {
                self.answer_by = Some(now + RESPONSE_WAIT_MS);
            }
            (TYPE_CONTROL, ctrl::SOFT_RESET) => {
                self.next_id = 0;
                // Resume: the phase sends its message again.
                self.answer_by = None;
                if self.phase == Phase::Request || self.phase == Phase::PowerReady {
                    self.phase = Phase::Holding;
                    self.pending = true;
                }
            }
            (TYPE_CONTROL, ctrl::EXIT) => {
                self.phase = Phase::Exited { acked: true };
                self.event(Event::Exited { acked: true });
            }
            _ => {}
        }
        // A message got through: the next failure may Soft_Reset again.
        if out.cmd != ctrl::SOFT_RESET || out.kind != TYPE_CONTROL {
            self.soft_reset_sent = false;
        }
    }

    /// The packet to send now, if any. Call about every millisecond.
    pub fn poll(&mut self, now: u64) -> Option<Packet> {
        if self.done() {
            return None;
        }
        if !self.gap_ok(now) {
            return None;
        }
        // Our ACK of a source message goes first.
        if let Some(id) = self.ack_due.take() {
            self.last_tx = Some(now);
            self.last_msg = now;
            return Some(Packet::control(ADDR_SOURCE, id, ctrl::ACK));
        }
        if let Some(out) = self.out {
            if !out.nck && now < out.sent_at + ACK_WAIT_MS {
                return None;
            }
            return self.retransmit(now, out);
        }
        if let Some(r) = self.refuse_due.take() {
            return Some(self.send_data(now, data::REFUSE, &r.payload()));
        }
        if let Some(by) = self.answer_by {
            if now < by {
                return None;
            }
            self.answer_by = None;
            match self.phase {
                Phase::Caps | Phase::Request if self.answer_tries < RETRIES => {
                    // The answer never came: ask again.
                    self.answer_tries += 1;
                }
                Phase::Caps => {
                    self.fail(Failure::NoCaps);
                    return None;
                }
                Phase::Request => {
                    self.fail(Failure::NoAccept);
                    return None;
                }
                Phase::PowerReady => {
                    self.fail(Failure::NoPowerReady);
                    return None;
                }
                _ => {}
            }
        }
        match self.phase {
            Phase::Ping => {
                if self.exit_requested {
                    self.phase = Phase::Exited { acked: false };
                    self.event(Event::Exited { acked: false });
                    return None;
                }
                Some(self.send_control(now, ctrl::PING, false))
            }
            Phase::Caps => Some(self.send_control(now, ctrl::GET_OUTPUT_CAPS, false)),
            Phase::Request => {
                // A resend after the answer did not come.
                let p = self.pick?;
                Some(self.send_data(now, data::REQUEST, &request_payload(&p)))
            }
            Phase::Holding => {
                if self.exit_requested {
                    self.phase = Phase::Exiting;
                    self.exit_at = now;
                    return Some(self.send_control(now, ctrl::EXIT, false));
                }
                if self.pending {
                    self.pending = false;
                    if self.target_mv != 0 {
                        let from = self.held.map_or(5_000, |h| h.mv);
                        match pick(self.modes(), self.target_mv, from, self.want_ma) {
                            Some(mut p) => {
                                if let Some(m) = self.mode_override {
                                    p.mode = m;
                                }
                                self.pick = Some(p);
                                self.phase = Phase::Request;
                                self.answer_tries = 0;
                                self.event(Event::Requesting(p));
                                return Some(self.send_data(now, data::REQUEST, &request_payload(&p)));
                            }
                            None => self.event(Event::NotOffered(self.target_mv)),
                        }
                    }
                }
                if now >= self.last_msg + KEEPALIVE_MS {
                    return Some(self.send_control(now, ctrl::PING, true));
                }
                None
            }
            Phase::PowerReady => None,
            Phase::Exiting => {
                if now >= self.exit_at + EXIT_WAIT_MS {
                    self.phase = Phase::Exited { acked: false };
                    self.event(Event::Exited { acked: false });
                }
                None
            }
            Phase::Exited { .. } | Phase::Failed(_) => None,
        }
    }

    fn retransmit(&mut self, now: u64, out: Outstanding) -> Option<Packet> {
        let is_ping = out.kind == TYPE_CONTROL && out.cmd == ctrl::PING;
        if self.phase == Phase::Ping && is_ping {
            if out.sends >= PINGS_PER_BAUD {
                if usize::from(self.baud) + 1 >= BAUDS.len() {
                    self.fail(Failure::NoAck);
                    return None;
                }
                self.baud += 1;
                self.event(Event::Baud(self.baud()));
                self.out = None;
                // Next poll (after the glue switched rate) pings afresh.
                return None;
            }
        } else if self.phase == Phase::Exiting && out.cmd == ctrl::EXIT {
            if now >= self.exit_at + EXIT_WAIT_MS || out.sends > RETRIES {
                self.out = None;
                self.phase = Phase::Exited { acked: false };
                self.event(Event::Exited { acked: false });
                return None;
            }
        } else if out.sends > RETRIES {
            // nMsgRetryCount exhausted: Soft_Reset once, then give up.
            if self.soft_reset_sent || (out.kind == TYPE_CONTROL && out.cmd == ctrl::SOFT_RESET) {
                self.fail(Failure::Wire);
                return None;
            }
            self.soft_reset_sent = true;
            self.event(Event::SoftReset { ours: true });
            if self.phase == Phase::Request || self.phase == Phase::PowerReady {
                self.pending = true;
                self.phase = Phase::Holding;
            }
            return Some(self.send_control(now, ctrl::SOFT_RESET, false));
        }
        let mut out = out;
        out.sends += 1;
        out.sent_at = now;
        out.nck = false;
        self.out = Some(out);
        self.last_tx = Some(now);
        self.last_msg = now;
        if !out.keepalive {
            self.event(Event::Retry {
                kind: out.kind,
                cmd: out.cmd,
                try_no: out.sends - 1,
            });
        }
        Some(out.packet)
    }
}
